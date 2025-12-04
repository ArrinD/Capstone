#include "dw3000.h"

#define APP_NAME "SS TWR RESP v1.1"

// connection pins
const uint8_t PIN_RST = 27; // reset pin
const uint8_t PIN_IRQ = 34; // irq pin (input-only OK)
const uint8_t PIN_SS  = 4;  // spi select pin

/* Default communication configuration (non-STS). */
static dwt_config_t config = {
  5,               /* Channel number. */
  DWT_PLEN_128,    /* Preamble length. Used in TX only. */
  DWT_PAC8,        /* Preamble acquisition chunk size. Used in RX only. */
  9,               /* TX preamble code. Used in TX only. */
  9,               /* RX preamble code. Used in RX only. */
  1,               /* SFD type: 0 std8, 1 ns8, 2 ns16, 3 4z8 */
  DWT_BR_6M8,      /* Data rate. */
  DWT_PHRMODE_STD, /* PHY header mode. */
  DWT_PHRRATE_STD, /* PHY header rate. */
  (129 + 8 - 8),   /* SFD timeout (PLEN + 1 + SFD - PAC). RX only. */
  DWT_STS_MODE_OFF,/* STS disabled */
  DWT_STS_LEN_64,  /* STS length */
  DWT_PDOA_M0      /* PDOA mode off */
};

/* Antenna delays (set your calibrated values later). */
#define TX_ANT_DLY 16385
#define RX_ANT_DLY 16385

/* Frames (must match Tag). */
static uint8_t rx_poll_msg[] = {0x41,0x88,0,0xCA,0xDE,'W','A','V','E',0xE0,0,0};
static uint8_t tx_resp_msg[] = {0x41,0x88,0,0xCA,0xDE,'V','E','W','A',0xE1,0,0,0,0,0,0,0,0,0,0};

#define ALL_MSG_COMMON_LEN      10
#define ALL_MSG_SN_IDX          2
#define RESP_MSG_POLL_RX_TS_IDX 10
#define RESP_MSG_RESP_TX_TS_IDX 14
#define RESP_MSG_TS_LEN         4

/* Buffer to store received messages. */
#define RX_BUF_LEN 12
static uint8_t rx_buffer[RX_BUF_LEN];

/* Status shadow. */
static uint32_t status_reg = 0;

/* Schedule response a bit later to avoid missing the slot. */
#define POLL_RX_TO_RESP_TX_DLY_UUS 550   // was 450; more margin

/* Timestamps. */
static uint64_t poll_rx_ts;
static uint64_t resp_tx_ts;

/* TX power config from Qorvo examples. */
extern dwt_txconfig_t txconfig_options;

/* Helpers from Qorvo examples (already provided by the library/examples): */
extern uint64_t get_rx_timestamp_u64(void);
extern void resp_msg_set_ts(uint8_t *ts_field, uint64_t ts_val);

void setup() {
  UART_init();
  test_run_info((unsigned char *)APP_NAME);

  /* SPI/DW reset + select (from your BSP). */
  spiBegin(PIN_IRQ, PIN_RST);
  spiSelect(PIN_SS);

  delay(2);
  while (!dwt_checkidlerc()) {
    UART_puts("IDLE FAILED\r\n");
    while (1) {}
  }

  if (dwt_initialise(DWT_DW_INIT) == DWT_ERROR) {
    UART_puts("INIT FAILED\r\n");
    while (1) {}
  }

  dwt_setleds(DWT_LEDS_ENABLE | DWT_LEDS_INIT_BLINK);

  if (dwt_configure(&config)) {
    UART_puts("CONFIG FAILED\r\n");
    while (1) {}
  }

  dwt_configuretxrf(&txconfig_options);
  dwt_setrxantennadelay(RX_ANT_DLY);
  dwt_settxantennadelay(TX_ANT_DLY);

  dwt_setlnapamode(DWT_LNA_ENABLE | DWT_PA_ENABLE);
}

void loop() {
  /* Clear old RX events before re-arming RX. */
  dwt_write32bitreg(SYS_STATUS_ID,
    SYS_STATUS_ALL_RX_TO | SYS_STATUS_ALL_RX_ERR | SYS_STATUS_RXFCG_BIT_MASK);

  /* Arm RX immediately. */
  dwt_rxenable(DWT_START_RX_IMMEDIATE);

  /* Wait for good RX or error. */
  while (!((status_reg = dwt_read32bitreg(SYS_STATUS_ID)) &
           (SYS_STATUS_RXFCG_BIT_MASK | SYS_STATUS_ALL_RX_ERR))) { }

  if (status_reg & SYS_STATUS_RXFCG_BIT_MASK) {
    uint32_t frame_len;

    /* Clear good RX flag. */
    dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_RXFCG_BIT_MASK);

    /* Read frame length and data. */
    frame_len = dwt_read32bitreg(RX_FINFO_ID) & RXFLEN_MASK;
    if (frame_len <= sizeof(rx_buffer)) {
      dwt_readrxdata(rx_buffer, frame_len, 0);

      /* Validate POLL header (ignore sequence number). */
      rx_buffer[ALL_MSG_SN_IDX] = 0;
      if (memcmp(rx_buffer, rx_poll_msg, ALL_MSG_COMMON_LEN) == 0) {
        // UART_puts("POLL RX\r\n");

        /* Get POLL RX timestamp. */
        poll_rx_ts = get_rx_timestamp_u64();

        /* Program delayed TX time for RESP. */
        uint32_t resp_tx_time =
          (uint32_t)((poll_rx_ts + (POLL_RX_TO_RESP_TX_DLY_UUS * UUS_TO_DWT_TIME)) >> 8);
        dwt_setdelayedtrxtime(resp_tx_time);

        /* RESP TX timestamp (programmed time <<8 + TX antenna delay). */
        resp_tx_ts = (((uint64_t)(resp_tx_time & 0xFFFFFFFEUL)) << 8) + TX_ANT_DLY;

        /* Put timestamps into payload. */
        resp_msg_set_ts(&tx_resp_msg[RESP_MSG_POLL_RX_TS_IDX], poll_rx_ts);
        resp_msg_set_ts(&tx_resp_msg[RESP_MSG_RESP_TX_TS_IDX], resp_tx_ts);

        /* Send RESP (try delayed; fall back to immediate if we missed the slot). */
        tx_resp_msg[ALL_MSG_SN_IDX] = (uint8_t)(tx_resp_msg[ALL_MSG_SN_IDX] + 1);
        dwt_writetxdata(sizeof(tx_resp_msg), tx_resp_msg, 0);
        dwt_writetxfctrl(sizeof(tx_resp_msg), 0, 1);

        int ret = dwt_starttx(DWT_START_TX_DELAYED);
        if (ret != DWT_SUCCESS) {
          dwt_starttx(DWT_START_TX_IMMEDIATE);
          // UART_puts("WARN: missed delayed TX, sent immediate\r\n");
        }

        /* Wait TX done, then clear. */
        while (!(dwt_read32bitreg(SYS_STATUS_ID) & SYS_STATUS_TXFRS_BIT_MASK)) { }
        dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_TXFRS_BIT_MASK);
        // UART_puts("RESP TX OK\r\n");

      } else {
        // Not our frame; ignore
      }
    }
  } else {
    /* RX error: clear and continue. */
    dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_ALL_RX_ERR);
  }
}


