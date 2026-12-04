#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Live UART monitor for dsPIC33CK64MC105 motor signals.

Frame layout (little-endian, 7 bytes total):

    byte 0      : 0xA5        sync byte (constant, always first)
    bytes 1-2   : ref   int16  = reference speed  * 10   [rpm]
    bytes 3-4   : rpm   int16  = measured speed   * 10   [rpm]
    bytes 5-6   : u     int16  = control output   * 1000 [ -1..+1 ]

Why int16: 2 bytes each, range -32768..+32767.
    rpm*10  -> 0.1 rpm resolution, overflows above 3276.7 rpm
    u*1000  -> 0.001 duty resolution

Usage:
    python uart_monitor.py                       # auto-detect port, live plot
    python uart_monitor.py --port COM4           # explicit port
    python uart_monitor.py --port COM4 --raw     # no plot, just print numbers
    python uart_monitor.py --port COM4 --log run1.csv
    python uart_monitor.py --list                # list serial ports

--raw is the mode to use FIRST: it proves you are receiving bytes before you
fight with any plotting library.

Requires:  pip install pyserial
           pip install pyqtgraph numpy     (only needed for the plot)
"""

import argparse
import collections
import csv
import struct
import sys
import time

try:
    import serial
    from serial.tools import list_ports
except ImportError:
    sys.exit("pyserial is missing.  Run:  pip install pyserial")

SYNC = 0xA5
FRAME_SIZE = 7
FRAME = struct.Struct("<Bhhh")      # < little-endian, B uint8, hhh three int16

SCALE_REF = 10.0
SCALE_RPM = 10.0
SCALE_U = 1000.0


def list_serial_ports():
    ports = list(list_ports.comports())
    if not ports:
        sys.exit("No serial ports found. Is the board plugged in?")
    print("Available serial ports:")
    for p in ports:
        print("  {:<10s} {}".format(p.device, p.description))
    return ports


def pick_port():
    ports = list(list_ports.comports())
    if not ports:
        sys.exit("No serial ports found. Is the board plugged in?")
    if len(ports) == 1:
        print("Using {}".format(ports[0].device))
        return ports[0].device
    print("Several ports found, choose one with --port:")
    for p in ports:
        print("  {:<10s} {}".format(p.device, p.description))
    sys.exit(1)


class FrameParser(object):
    """Resynchronising parser: skips bytes until a 0xA5 header is found."""

    def __init__(self):
        self.good = 0
        self.skipped = 0

    def read_available(self, ser):
        frames = []
        while ser.in_waiting >= FRAME_SIZE:
            head = ser.read(1)
            if not head:
                break
            if head[0] != SYNC:
                self.skipped += 1
                continue
            body = ser.read(FRAME_SIZE - 1)
            if len(body) < FRAME_SIZE - 1:
                break
            _, ref, rpm, u = FRAME.unpack(head + body)
            self.good += 1
            frames.append((ref / SCALE_REF, rpm / SCALE_RPM, u / SCALE_U))
        return frames


def open_serial(port, baud):
    try:
        ser = serial.Serial(port, baud, timeout=0.05)
    except Exception as exc:
        sys.exit("Cannot open {}: {}".format(port, exc))
    time.sleep(0.2)
    ser.reset_input_buffer()
    return ser


def run_raw(ser, logfile):
    """No plotting. Print the parsed values - use this to test the link."""
    parser = FrameParser()
    writer = None
    fh = None
    if logfile:
        fh = open(logfile, "w", newline="")
        writer = csv.writer(fh)
        writer.writerow(["t_s", "ref_rpm", "rpm", "u"])

    t0 = time.time()
    last_report = t0
    sample_count = 0
    last = (0.0, 0.0, 0.0)

    print("Listening on {} at {}. Ctrl+C to stop.\n".format(ser.port, ser.baudrate))
    print("{:>8s} {:>10s} {:>10s} {:>8s}   {:>7s}".format(
        "t[s]", "ref[rpm]", "rpm", "u", "Hz"))

    try:
        while True:
            for ref, rpm, u in parser.read_available(ser):
                last = (ref, rpm, u)
                sample_count += 1
                if writer:
                    writer.writerow(
                        ["{:.3f}".format(time.time() - t0), ref, rpm, u])

            now = time.time()
            if now - last_report >= 1.0:
                rate = sample_count / (now - last_report)
                print("{:8.2f} {:10.1f} {:10.1f} {:8.3f}   {:7.1f}".format(
                    now - t0, last[0], last[1], last[2], rate))
                sample_count = 0
                last_report = now
            time.sleep(0.01)
    except KeyboardInterrupt:
        print("\nStopped. Good frames: {}, skipped bytes: {}".format(
            parser.good, parser.skipped))
    finally:
        if writer:
            fh.close()
            print("Log written to {}".format(logfile))
        ser.close()


def run_plot(ser, window_s, logfile):
    try:
        import numpy as np
        import pyqtgraph as pg
        from pyqtgraph.Qt import QtCore, QtWidgets
    except ImportError:
        print("pyqtgraph/numpy not installed - falling back to --raw mode.")
        print("Install with:  pip install pyqtgraph numpy\n")
        return run_raw(ser, logfile)

    parser = FrameParser()
    maxlen = int(100 * window_s) + 10

    buf_ref = collections.deque(maxlen=maxlen)
    buf_rpm = collections.deque(maxlen=maxlen)
    buf_u = collections.deque(maxlen=maxlen)

    writer = None
    fh = None
    if logfile:
        fh = open(logfile, "w", newline="")
        writer = csv.writer(fh)
        writer.writerow(["t_s", "ref_rpm", "rpm", "u"])

    t0 = time.time()
    state = {"samples": 0, "last": time.time(), "rate": 0.0}

    app = QtWidgets.QApplication.instance() or QtWidgets.QApplication([])
    win = pg.GraphicsLayoutWidget(show=True, title="dsPIC motor monitor")
    win.resize(1000, 620)

    p1 = win.addPlot(title="Reference vs measured speed [rpm]")
    p1.showGrid(x=True, y=True, alpha=0.3)
    p1.addLegend()
    curve_ref = p1.plot(pen=pg.mkPen("y", width=2), name="ref")
    curve_rpm = p1.plot(pen=pg.mkPen("g", width=2), name="rpm")

    win.nextRow()
    p2 = win.addPlot(title="Control output u [-1..1]")
    p2.showGrid(x=True, y=True, alpha=0.3)
    curve_u = p2.plot(pen=pg.mkPen("c", width=2))

    label = pg.LabelItem(justify="left")
    win.addItem(label)

    def on_timer():
        for ref, rpm, u in parser.read_available(ser):
            buf_ref.append(ref)
            buf_rpm.append(rpm)
            buf_u.append(u)
            state["samples"] += 1
            if writer:
                writer.writerow(
                    ["{:.3f}".format(time.time() - t0), ref, rpm, u])

        now = time.time()
        if now - state["last"] >= 1.0:
            state["rate"] = state["samples"] / (now - state["last"])
            state["samples"] = 0
            state["last"] = now
            label.setText(
                "frames <b>{}</b>   skipped bytes <b>{}</b>   rate <b>{:.0f} Hz</b>"
                .format(parser.good, parser.skipped, state["rate"]))

        if buf_ref:
            curve_ref.setData(np.fromiter(buf_ref, float, len(buf_ref)))
            curve_rpm.setData(np.fromiter(buf_rpm, float, len(buf_rpm)))
            curve_u.setData(np.fromiter(buf_u, float, len(buf_u)))

    timer = QtCore.QTimer()
    timer.timeout.connect(on_timer)
    timer.start(30)

    print("Plotting. Close the window to stop.")
    try:
        app.exec_()
    finally:
        if fh:
            fh.close()
            print("Log written to {}".format(logfile))
        ser.close()


def main():
    ap = argparse.ArgumentParser(description="dsPIC motor UART monitor")
    ap.add_argument("--port", help="serial port, e.g. COM4")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--raw", action="store_true", help="print numbers, no plot")
    ap.add_argument("--log", help="write received samples to this CSV file")
    ap.add_argument("--window", type=float, default=10.0, help="plot window [s]")
    ap.add_argument("--list", action="store_true", help="list serial ports")
    args = ap.parse_args()

    if args.list:
        list_serial_ports()
        return

    port = args.port or pick_port()
    ser = open_serial(port, args.baud)

    if args.raw:
        run_raw(ser, args.log)
    else:
        run_plot(ser, args.window, args.log)


if __name__ == "__main__":
    main()
