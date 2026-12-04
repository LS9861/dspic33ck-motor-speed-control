#!/usr/bin/env python3
"""
tx_test.py - send one command byte repeatedly, to check the PC -> board link.

The firmware protocol is one byte repeated six times:
    bit 7      : direction (0 forward / 1 reverse)
    bits 0..6  : duty in percent (0..50)

With the splitter blocks wired to the plot tiles, every tile that shows a
received byte must read the same value as this tool sends.

Usage:
    python tx_test.py --port COM4            # sends 0x55 (85) 10x per second
    python tx_test.py --port COM4 --byte 25  # 25 % forward
    python tx_test.py --port COM4 --byte 153 # 25 % reverse
    python tx_test.py --port COM4 --byte 0   # stop
"""
import argparse
import sys
import time

try:
    import serial
except ImportError:
    sys.exit("pyserial is missing.\nRun:  python -m pip install pyserial")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="COM4")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--byte", type=lambda s: int(s, 0), default=0x55,
                    help="command byte (default 0x55 = 85); accepts 25, 0x19 ...")
    ap.add_argument("--period", type=float, default=0.1, help="seconds between frames")
    args = ap.parse_args()

    value = args.byte & 0xFF
    frame = bytes([value]) * 6

    try:
        ser = serial.Serial(args.port, args.baud, timeout=0.2)
    except Exception as exc:
        sys.exit("cannot open %s: %s" % (args.port, exc))

    print("port %s, sending %s (0x%02X = %d) every %.0f ms - Ctrl+C to stop"
          % (args.port, " ".join("%02X" % b for b in frame), value, value,
             args.period * 1000.0))
    count = 0
    try:
        while True:
            ser.write(frame)
            count += 1
            if count % 10 == 0:
                print("  sent %d frames" % count, end="\r")
            time.sleep(args.period)
    except KeyboardInterrupt:
        pass
    finally:
        ser.close()
        print("\nsent %d frames total" % count)


if __name__ == "__main__":
    main()
