import serial
import re

# ========= CONFIGURE THESE =========
PORT_TAG = "/dev/cu.usbserial-02D717BC"      # <-- change this
PORT_ANCHOR = "/dev/cu.usbserial-02D717B1"
BAUD = 115200
# ===================================

def wrap_to_180(angle):
    return (angle + 180) % 360 - 180

def parse_heading(line: str):
    """Extract first float from 'HEADING: -12.34'."""
    m = re.search(r"(-?\d+(\.\d+)?)", line)
    return float(m.group(1)) if m else None

def read_one_heading(ser, label):
    """Block until we get a HEADING line from this serial port."""
    while True:
        line = ser.readline().decode(errors="ignore").strip()
        if not line:
            continue
        # Only accept lines that start with HEADING
        if line.startswith("HEADING"):
            h = parse_heading(line)
            if h is not None:
                # Uncomment if you want to see individual values:
                # print(f"[{label}] {line} -> {h:.2f}")
                return h

def main():
    print("Opening ports...")
    ser_tag = serial.Serial(PORT_TAG, BAUD, timeout=0.1)
    ser_anchor = serial.Serial(PORT_ANCHOR, BAUD, timeout=0.1)
    print(f"TAG    on {PORT_TAG}")
    print(f"ANCHOR on {PORT_ANCHOR}")
    print("Using zeroed HEADING from both boards.")
    print("Output: anchor_rel_to_tag_deg\n")

    try:
        while True:
            # 1 fresh reading from each board
            tag_h    = read_one_heading(ser_tag,    "TAG")
            anchor_h = read_one_heading(ser_anchor, "ANCHOR")

            # anchor relative to tag (both already zeroed in Arduino)
            rel = wrap_to_180(anchor_h - tag_h)

            # *** ONLY OUTPUT YOU ASKED FOR ***
            print(f"{rel:.2f}")

    except KeyboardInterrupt:
        print("\nStopping.")
    finally:
        ser_tag.close()
        ser_anchor.close()

if __name__ == "__main__":
    main()
