#!/usr/bin/env python3
"""
encoder_cal.py - accumulate the raw QEI position across 16-bit wraps.

The telemetry slot that carries the encoder (slot 8, ``cnt_frame``) is an
int16, so the absolute count rolls over every 65 536 counts.  This tool
re-reads the frame, unwraps the deltas and prints the total travel, which is
what you need for the C_rev calibration.

Usage:
    python encoder_cal.py --port COM4
    python encoder_cal.py --port COM4 --slot 8 --seconds 60

Turn the output shaft by hand; press Ctrl+C when done and the script prints
the total travel and C_rev for the number of turns you made.
"""
import argparse
import struct
import sys
import time

try:
    import serial
except ImportError:
    sys.exit("pyserial is missing.\nRun:  python -m pip install pyserial")

SYNC = 0xA5
WRAP = 1 << 16


def unwrap(prev, new):
    """Signed 16-bit difference, valid across the roll-over."""
    return ((new - prev + (WRAP // 2)) % WRAP) - (WRAP // 2)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="COM4")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--slot", type=int, default=8, help="1-based frame slot (8 = cnt_frame)")
    ap.add_argument("--turns", type=float, default=10.0, help="turns you will make for C_rev")
    args = ap.parse_args()

    idx = args.slot - 1
    ser = serial.Serial(args.port, args.baud, timeout=0.2)
    ser.reset_input_buffer()

    buf = b""
    prev = None
    start = None
    total = 0
    frames = 0
    last_print = 0.0
    t0 = time.time()

    print("Reading %s, slot %d. Turn the shaft, Ctrl+C to finish." % (args.port, args.slot))
    try:
        for _ in range(10 ** 9):
            buf += ser.read(256)
            while len(buf) >= 17:
                i = buf.find(b"\xA5")
                if i < 0:
                    buf = b""
                    break
                if i:
                    buf = buf[i:]
                    if len(buf) < 17:
                        break
                vals = struct.unpack("<8h", buf[1:17])
                pos = vals[idx]
                buf = buf[17:]
                frames += 1
                if prev is None:
                    prev = pos
                    start = pos
                    continue
                total += unwrap(prev, pos)
                prev = pos
                now = time.time()
                if now - last_print > 0.5:
                    last_print = now
                    print("pos=%7d  travel=%8d" % (pos, total), end="\r")
    except KeyboardInterrupt:
        pass
    finally:
        ser.close()

    print("\n")
    print("frames=%d  seconds=%.1f" % (frames, time.time() - t0))
    print("start position : %d" % start)
    print("total travel   : %d counts" % total)
    print("turns entered  : %.2f" % args.turns)
    if args.turns > 0:
        print("C_rev          : %.1f counts per output revolution" % (total / args.turns))
        print("gain (10 ms)   : %.4f rpm per count" % (6000.0 / (total / args.turns)))


if __name__ == "__main__":
    main()
