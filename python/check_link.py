#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Raw serial dump - use this when the plotter says "waiting for data".

It ignores framing completely: it just counts what arrives and shows the first
bytes in hex. That tells you whether the problem is the wire (nothing arrives)
or the frame format (bytes arrive but the header is wrong).

Usage:
    python check_link.py
    python check_link.py --port COM4 --seconds 5
"""

import argparse
import sys
import time

try:
    import serial
except ImportError:
    sys.exit("pyserial is missing.\nRun:  python -m pip install pyserial")

SYNC = 0xA5


def main():
    ap = argparse.ArgumentParser(description="raw serial dump")
    ap.add_argument("--port", default="COM4")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--seconds", type=float, default=3.0)
    args = ap.parse_args()

    try:
        ser = serial.Serial(args.port, args.baud, timeout=0.1)
    except Exception as exc:
        sys.exit("Cannot open {}: {}".format(args.port, exc))

    time.sleep(0.3)
    ser.reset_input_buffer()

    print("Listening on {} at {} for {:.0f} s...".format(
        args.port, args.baud, args.seconds))

    t0 = time.time()
    buf = bytearray()
    while time.time() - t0 < args.seconds:
        chunk = ser.read(4096)
        if chunk:
            buf += chunk
    ser.close()

    print("")
    print("bytes received : {}".format(len(buf)))

    if not buf:
        print("")
        print("NOTHING ARRIVED")
        print("  - is the board actually running? (LED alive)")
        print("  - did you click 'Release from Reset' in IPE after programming?")
        print("  - is {} really the Curiosity Nano CDC port?".format(args.port))
        print("  - is the model flashed with the version that has the UART block?")
        return 1

    print("rate           : {:.0f} B/s".format(len(buf) / args.seconds))
    print("0xA5 count     : {}".format(buf.count(SYNC)))
    print("")
    print("first 64 bytes :")
    print(" ".join("{:02X}".format(b) for b in buf[:64]))
    print("")
    print("first 64 chars (non-printable shown as '.'):")
    print("".join(chr(b) if 32 <= b <= 126 else "." for b in buf[:64]))
    return 0


if __name__ == "__main__":
    sys.exit(main() or 0)
