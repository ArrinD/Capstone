#include <Arduino.h>
#include <SPI.h>
#include <string.h>
#include "dw3000.h"   // your library header (brings in DWT_TIME_UNITS, SPEED_OF_LIGHT)

#define APP_NAME "SS TWR INIT v1.2 (Tag)"

// ---- ESP32 <-> DWM3000 pins ----
const uint8_t PIN_RST = 27;   // RSTn
const uint8_t PIN_IRQ = 34;   // IRQ (input-only OK)
const uint8_t PIN_SS  = 4;    // CSn

// ---- PHY config (same as your original) ----
static dwt_config_t config = {
  5,                // Channel
  DWT_PLEN_128,     // Preamble len
  DWT_PAC8,         // PAC
  9,                // TX preamble code
  9,                // RX preamble code
  1,                // SFD type
  DWT_BR_6M8,       // Data rate
  DWT_PHRMODE_STD,  // PHR mode
  DWT_PHRRATE_STD,  // PHR rate
  (129 + 8 - 8),    // SFD timeout
  DWT_STS_MODE_OFF, // STS off
  DWT_STS_LEN_64,   // STS len
  DWT_PDOA_M0       // PDoA off
};

#define RNG_DELAY_MS  1000
#define TX_ANT_DLY    16385
#define RX_ANT_DLY    16385

// IEEE 802.15.4 MAC headers + app codes (your originals)
static uint8_t tx_poll_msg[] = {0x41,0x88,0,0xCA,0xDE,'W','A','V','E',0xE0,0,0};
static uint8_t rx_resp_msg[] = {0x41,0x88,0,0xCA,0xDE,'V','E','W','A',0xE1,0,0,0,0,0,0,0,0,0,0};

#define ALL_MSG_COMMON_LEN       10
#define ALL_MSG_SN_IDX           2
#define RESP_MSG_POLL_RX_TS_IDX  10
#define RESP_MSG_RESP_TX_TS_IDX  14
#define RESP_MSG_TS_LEN          4

#define RX_BUF_LEN  20
static uint8_t  rx_buffer[RX_BUF_LEN];
static uint8_t  frame_seq_nb = 0;
static uint32_t status_reg   = 0;

// Timeouts/delays in UWB µs
#define POLL_TX_TO_RESP_RX_DLY_UUS  240
#define RESP_RX_TIMEOUT_UUS         400

// Provided by Qorvo example projects
extern dwt_txconfig_t txconfig_options;

// ---- helpers ----
static inline void resp_msg_get_ts(const uint8_t *ts_field, uint32_t *ts_val) {
  uint32_t v = 0;
  v |= (uint32_t)ts_field[0];
  v |= (uint32_t)ts_field[1] << 8;
  v |= (uint32_t)ts_field[2] << 16;
  v |= (uint32_t)ts_field[3] << 24;
  *ts_val = v;
}

void setup() {
  Serial.begin(115200);
  delay(200);
  Serial.println();
  Serial.println(APP_NAME);

  // If your BSP provides these, keep them; otherwise comment both and use SPI.begin(...)
  spiBegin(PIN_IRQ, PIN_RST);
  spiSelect(PIN_SS);
  // If you do NOT have spiBegin/spiSelect, use:
  // pinMode(PIN_RST, OUTPUT); digitalWrite(PIN_RST, HIGH);
  // SPI.begin(/*SCK*/, /*MISO*/, /*MOSI*/, PIN_SS);  // e.g., SPI.begin(18,19,23,4);

  delay(2);
  while (!dwt_checkidlerc()) {
    Serial.println("IDLE_RC failed");
    delay(1000);
  }

  if (dwt_initialise(DWT_DW_INIT) == DWT_ERROR) {
    Serial.println("INIT FAILED");
    while (1) delay(1000);
  }

  dwt_setleds(DWT_LEDS_ENABLE | DWT_LEDS_INIT_BLINK);

  if (dwt_configure(&config)) {
    Serial.println("CONFIG FAILED");
    while (1) delay(1000);
  }

  dwt_configuretxrf(&txconfig_options);
  dwt_setrxantennadelay(RX_ANT_DLY);
  dwt_settxantennadelay(TX_ANT_DLY);

  dwt_setrxaftertxdelay(POLL_TX_TO_RESP_RX_DLY_UUS);
  dwt_setrxtimeout(RESP_RX_TIMEOUT_UUS);

  dwt_setlnapamode(DWT_LNA_ENABLE | DWT_PA_ENABLE);

  Serial.println("Tag ready. Starting ranging…");
}

void loop() {
  // --- Send POLL ---
  tx_poll_msg[ALL_MSG_SN_IDX] = frame_seq_nb;
  dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_TXFRS_BIT_MASK); // clear TX done
  dwt_writetxdata(sizeof(tx_poll_msg), tx_poll_msg, 0);
  dwt_writetxfctrl(sizeof(tx_poll_msg), 0, 1);
  dwt_starttx(DWT_START_TX_IMMEDIATE | DWT_RESPONSE_EXPECTED);

  // Wait for RX good / timeout / error
  while (!((status_reg = dwt_read32bitreg(SYS_STATUS_ID)) &
           (SYS_STATUS_RXFCG_BIT_MASK | SYS_STATUS_ALL_RX_TO | SYS_STATUS_ALL_RX_ERR))) {
    // spin
  }

  frame_seq_nb++;

  if (status_reg & SYS_STATUS_RXFCG_BIT_MASK) {
    // Got a good frame
    dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_RXFCG_BIT_MASK);

    uint32_t frame_len = dwt_read32bitreg(RX_FINFO_ID) & RXFLEN_MASK; // if your lib uses RX_FINFO_RXFLEN_BIT_MASK, swap here
    if (frame_len <= sizeof(rx_buffer)) {
      dwt_readrxdata(rx_buffer, frame_len, 0);

      // Validate common header (ignore sequence number)
      rx_buffer[ALL_MSG_SN_IDX] = 0;
      if (memcmp(rx_buffer, rx_resp_msg, ALL_MSG_COMMON_LEN) == 0) {
        // Local timestamps
        uint32_t poll_tx_ts = dwt_readtxtimestamplo32();
        uint32_t resp_rx_ts = dwt_readrxtimestamplo32();

        // Carrier integrator -> clock offset ratio
        float clockOffsetRatio = ((float)dwt_readclockoffset()) / (uint32_t)(1 << 26);

        // Remote timestamps from anchor payload
        uint32_t poll_rx_ts, resp_tx_ts;
        resp_msg_get_ts(&rx_buffer[RESP_MSG_POLL_RX_TS_IDX], &poll_rx_ts);
        resp_msg_get_ts(&rx_buffer[RESP_MSG_RESP_TX_TS_IDX], &resp_tx_ts);

        // SS-TWR ToF with clock offset correction
        int32_t rtd_init = (int32_t)(resp_rx_ts - poll_tx_ts);
        int32_t rtd_resp = (int32_t)(resp_tx_ts - poll_rx_ts);

        // Use library macros: DWT_TIME_UNITS and SPEED_OF_LIGHT (already defined)
        double tof_s  = ((double)rtd_init - (double)rtd_resp * (1.0 - clockOffsetRatio)) * 0.5 * DWT_TIME_UNITS;
        double dist_m = tof_s * SPEED_OF_LIGHT;

        Serial.print("Distance (m): ");
        Serial.println(dist_m, 2);
      } else {
        Serial.println("Unexpected frame signature");
      }
    } else {
      Serial.println("RX frame too long");
    }
  } else {
    // Timeout or RX error
    dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_ALL_RX_TO | SYS_STATUS_ALL_RX_ERR);
    Serial.println("No RESP (timeout/err)");
  }

  delay(RNG_DELAY_MS);
}



