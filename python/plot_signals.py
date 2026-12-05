#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Dynamic multi-signal plotter for the dsPIC33CK motor project.

Every tile has TWO selectors (A and B), so you can overlay reference vs measured
speed, or controller output vs current, without editing any code.

Frame formats
-------------
v2 (recommended):

    byte 0      : 0xA5                     sync
    byte 1      : LEN = N                  number of int16 fields that follow
    bytes 2..   : N x int16 little-endian  payload
    byte 2+2N   : CHK                      XOR of all previous bytes

v1 (the old 7-byte test frame, still accepted):

    byte 0      : 0xA5
    bytes 1-2   : ref  int16 (rpm x 10)
    bytes 3-4   : rpm  int16 (rpm x 10)
    bytes 5-6   : u    int16 (duty x 1000)

Usage
-----
    python plot_signals.py                     # frame v2, auto port
    python plot_signals.py --port COM4
    python plot_signals.py --frame v1          # old 3-channel frame
    python plot_signals.py --tiles 6
    python plot_signals.py --list

Controls
--------
    wheel        zoom at cursor
    left drag    pan
    A key        toggle auto-range on the tile under the cursor
    Space        pause / resume (data is discarded while paused, so resuming is live)
    S            save PNG snapshot to ./plots/
    Save CSV     dump the current buffer window to ./data/

Requires:  pip install pyserial pyqtgraph PyQt6 numpy
"""

import argparse
import collections
import csv
import datetime
import os
import struct
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
PLOT_DIR = os.path.join(HERE, "plots")
DATA_DIR = os.path.join(HERE, "data")

KEEP_DUTY_ON_STOP = False   # True only after the model gates PWM with the en bit

SYNC = 0xA5
REFRESH_MS = 30
DATA_RATE_HZ = 100.0
# Command frame rate.  The firmware's UART Rx drains at most 6 bytes / 10 ms
# (= 600 B/s), and every command frame is 6 bytes, so ~90 Hz is the ceiling.
CMD_RATE_HZ = 50.0

# Channel table - order MUST match the firmware payload order.
#   (name, unit, scale)   python divides the raw int16 by 'scale'
CHANNELS = [
    ("n_ref",        "rpm", 10.0),
    ("n_shaft_f",    "rpm", 10.0),
    ("u_sat",        "-",   1000.0),
    ("duty_cmd",     "-",   1000.0),
    ("i_motor_meas", "A",   100.0),
    ("v_bus_meas",   "V",   100.0),
    ("e_n",          "rpm", 10.0),
    ("cnt_frame",    "-",   1.0),
    ("err",          "rpm", 10.0),
    ("mode",         "-",   1.0),
    ("faults",       "-",   1.0),
]

V1_CHANNELS = [
    ("ref", "rpm", 10.0),
    ("rpm", "rpm", 10.0),
    ("u",   "-",   1000.0),
]

COLOR_A = "#f0d040"
COLOR_B = "#40c060"
LEGEND_FG = "#e8e8e8"

try:
    import serial
    from serial.tools import list_ports
except ImportError:
    sys.exit("pyserial is missing.\nRun:  python -m pip install pyserial")

try:
    import numpy as np
except ImportError as exc:
    sys.exit("numpy is missing ({}).\nRun:  python -m pip install numpy".format(exc))

try:
    import pyqtgraph as pg
    from pyqtgraph.Qt import QtCore, QtGui, QtWidgets
except ImportError as exc:
    sys.exit("pyqtgraph or a Qt binding is missing ({}).\n"
             "Run:  python -m pip install pyqtgraph PyQt6".format(exc))

# --- Qt5 / Qt6 compatible enum access -------------------------------------- #
try:
    RICH_TEXT = QtCore.Qt.TextFormat.RichText
except AttributeError:
    RICH_TEXT = QtCore.Qt.RichText

try:
    KEY_SPACE = QtCore.Qt.Key.Key_Space
    KEY_S = QtCore.Qt.Key.Key_S
except AttributeError:
    KEY_SPACE = QtCore.Qt.Key_Space
    KEY_S = QtCore.Qt.Key_S


# --------------------------------------------------------------------------- #
#  serial
# --------------------------------------------------------------------------- #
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


def open_serial(port, baud):
    try:
        ser = serial.Serial(port, baud, timeout=0.05)
    except Exception as exc:
        sys.exit("Cannot open {}: {}".format(port, exc))
    time.sleep(0.2)
    ser.reset_input_buffer()
    return ser


class FrameReader(object):
    """Reads v1 or v2 frames, re-synchronising on the 0xA5 marker."""

    def __init__(self, frame_version, channels):
        self.version = frame_version
        self.channels = channels
        self.nchan = len(channels)
        self.good = 0
        self.skipped = 0
        self.bad_chk = 0

    def read(self, ser):
        if self.version in ("v1", "raw"):
            return self._read_v1(ser)
        return self._read_v2(ser)

    def _scale(self, raw):
        return [raw[i] / self.channels[i][2] for i in range(min(len(raw), self.nchan))]

    def _read_v1(self, ser):
        out = []
        size = 1 + 2 * self.nchan
        while ser.in_waiting >= size:
            head = ser.read(1)
            if not head:
                break
            if head[0] != SYNC:
                self.skipped += 1
                continue
            body = ser.read(size - 1)
            if len(body) < size - 1:
                break
            vals = struct.unpack("<%dh" % self.nchan, body)
            self.good += 1
            out.append(self._scale(vals))
        return out

    def _read_v2(self, ser):
        out = []
        while ser.in_waiting >= 4:
            head = ser.read(1)
            if not head:
                break
            if head[0] != SYNC:
                self.skipped += 1
                continue
            ln = ser.read(1)
            if not ln:
                break
            n = ln[0]
            if n == 0 or n > 64:
                self.skipped += 1
                continue
            if ser.in_waiting < 2 * n + 1:
                break
            payload = ser.read(2 * n)
            chk = ser.read(1)
            if len(payload) < 2 * n or len(chk) < 1:
                break
            calc = SYNC ^ n
            for b in payload:
                calc ^= b
            if calc != chk[0]:
                self.bad_chk += 1
                continue
            vals = list(struct.unpack("<%dh" % n, payload))
            vals += [0] * (self.nchan - len(vals))
            self.good += 1
            out.append(self._scale(vals[:self.nchan]))
        return out


def build_frame(cmd, direction, duty, rpm=0.0, manual=False):
    """Six-byte frame.

        b0 : 0xA5 sync
        b1 : flags     bit0: 1 = run, 0 = stop
                       bit1: 1 = manual duty, 0 = closed-loop speed
        b2 : direction 0 = forward, 1 = reverse
        b3 : duty      percent, 0..100  (used when bit1 = 1)
        b4 : rpm ref   round(rpm * 2), so 0..127.5 rpm in 0.5 rpm steps
        b5 : checksum  b0 ^ b1 ^ b2 ^ b3 ^ b4

    Run/Stop is the enable. The Manual checkbox decides whether the duty slider
    or the speed controller drives the motor.
    """
    run = 1 if cmd else 0
    man = 2 if manual else 0
    flags = run | man
    dirn = 1 if direction else 0
    duty = max(0, min(100, int(duty)))
    rpmc = max(0, min(255, int(round(float(rpm) * 2.0))))
    head = bytes([SYNC, flags, dirn, duty, rpmc])
    chk = 0
    for b in head:
        chk ^= b
    return head + bytes([chk])


# --------------------------------------------------------------------------- #
#  one tile = two selectors + one plot
# --------------------------------------------------------------------------- #
class Tile(QtWidgets.QWidget):

    def __init__(self, channels, default_a=0, default_b=None, parent=None):
        super(Tile, self).__init__(parent)
        self.channels = channels

        lay = QtWidgets.QVBoxLayout(self)
        lay.setContentsMargins(2, 2, 2, 2)
        lay.setSpacing(2)

        row = QtWidgets.QHBoxLayout()
        row.setSpacing(4)

        self.combo_a = QtWidgets.QComboBox()
        self.combo_b = QtWidgets.QComboBox()
        for combo in (self.combo_a, self.combo_b):
            combo.addItem("- none -", -1)
            for i, ch in enumerate(channels):
                combo.addItem(ch[0], i)
        self.combo_a.setCurrentIndex(default_a + 1)
        self.combo_b.setCurrentIndex((default_b + 1) if default_b is not None else 0)

        row.addWidget(QtWidgets.QLabel("A"))
        row.addWidget(self.combo_a, 1)
        row.addWidget(QtWidgets.QLabel("B"))
        row.addWidget(self.combo_b, 1)
        lay.addLayout(row)

        self.plot = pg.PlotWidget()
        self.plot.showGrid(x=True, y=True, alpha=0.3)
        self.plot.setLabel("bottom", "time [s]")
        self.plot.setMenuEnabled(False)
        lay.addWidget(self.plot, 1)
        self.rate = 100.0

        self.curve_a = self.plot.plot(pen=pg.mkPen(COLOR_A, width=2))
        self.curve_b = self.plot.plot(pen=pg.mkPen(COLOR_B, width=2))

        # colour-coded legend (line sample + name + unit)
        self.legend = self.plot.addLegend(offset=(-8, 8))
        self.legend.setLabelTextColor(LEGEND_FG)
        self.legend.setVisible(False)

        self.vline = pg.InfiniteLine(angle=90, movable=False,
                                     pen=pg.mkPen("#909090"))
        self.vline.setVisible(False)
        self.plot.addItem(self.vline, ignoreBounds=True)

        self.combo_a.currentIndexChanged.connect(self.refresh_title)
        self.combo_b.currentIndexChanged.connect(self.refresh_title)
        self.refresh_title()

    def index_a(self):
        return self.combo_a.currentData()

    def index_b(self):
        return self.combo_b.currentData()

    def refresh_title(self, *_):
        parts = []
        ia, ib = self.index_a(), self.index_b()
        if ia >= 0:
            parts.append("A {} [{}]".format(self.channels[ia][0], self.channels[ia][1]))
        if ib >= 0:
            parts.append("B {} [{}]".format(self.channels[ib][0], self.channels[ib][1]))
        self.plot.setTitle("    ".join(parts) if parts else "(no channel selected)")

        self.legend.clear()
        if ia >= 0:
            self.legend.addItem(
                self.curve_a, "A  {} [{}]".format(self.channels[ia][0], self.channels[ia][1]))
        if ib >= 0:
            self.legend.addItem(
                self.curve_b, "B  {} [{}]".format(self.channels[ib][0], self.channels[ib][1]))
        self.legend.setVisible(bool(parts))

    def update_curves(self, buffers):
        ia, ib = self.index_a(), self.index_b()

        if ia >= 0:
            buf = buffers[ia]
            n = len(buf)
            if n:
                self.curve_a.setData(np.arange(n, dtype=float) / self.rate,
                                     np.fromiter(buf, float, n))
            else:
                self.curve_a.setData([], [])
        else:
            self.curve_a.setData([], [])

        if ib >= 0:
            buf = buffers[ib]
            n = len(buf)
            if n:
                self.curve_b.setData(np.arange(n, dtype=float) / self.rate,
                                     np.fromiter(buf, float, n))
            else:
                self.curve_b.setData([], [])
        else:
            self.curve_b.setData([], [])

    def hover(self, scene_pos, buffers, report):
        if not self.plot.sceneBoundingRect().contains(scene_pos):
            self.vline.setVisible(False)
            return False
        pt = self.plot.getViewBox().mapSceneToView(scene_pos)
        self.vline.setPos(pt.x())
        self.vline.setVisible(True)

        idx = int(round(pt.x() * self.rate))
        parts = []
        for tag, ci in (("A", self.index_a()), ("B", self.index_b())):
            if ci < 0:
                continue
            buf = buffers[ci]
            if 0 <= idx < len(buf):
                parts.append("{} = {:.3f} {}".format(
                    self.channels[ci][0], buf[idx], self.channels[ci][1]))
            else:
                parts.append("{} = --".format(self.channels[ci][0]))
        report("t = {:.2f} s   {}".format(idx / self.rate, "   ".join(parts)))
        return True


# --------------------------------------------------------------------------- #
#  main window
# --------------------------------------------------------------------------- #
class Monitor(QtWidgets.QMainWindow):

    def __init__(self, ser, frame_version, channels, window_s, tiles, rate=100.0):
        super(Monitor, self).__init__()
        self.ser = ser
        self.channels = channels
        self.reader = FrameReader(frame_version, channels)
        self.window_s = float(window_s)
        self.rate_nominal = float(rate)
        self.rec_file = None
        self.rec_writer = None
        self.rec_rows = 0
        self.rec_path = None

        self.setWindowTitle("Motor monitor - {} - frame {}".format(ser.port, frame_version))

        maxlen = max(200, int(round(self.rate_nominal * self.window_s)))
        self.buffers = [collections.deque(maxlen=maxlen) for _ in channels]

        self.paused = False
        self.frames_in_second = 0
        self.rate = 0.0
        self.t_start = time.time()
        self.last_report = time.time()
        self.last_frame_time = 0.0
        self.total = 0

        central = QtWidgets.QWidget()
        outer = QtWidgets.QVBoxLayout(central)
        outer.setContentsMargins(6, 6, 6, 6)
        outer.setSpacing(4)

        bar = QtWidgets.QHBoxLayout()
        bar.setSpacing(6)

        self.btn_pause = QtWidgets.QPushButton("Pause")
        self.btn_pause.setCheckable(True)
        self.btn_pause.clicked.connect(self.toggle_pause)
        bar.addWidget(self.btn_pause)

        self.chk_freeze = QtWidgets.QCheckBox("Freeze Y")
        self.chk_freeze.toggled.connect(self.toggle_freeze)
        bar.addWidget(self.chk_freeze)

        bar.addWidget(QtWidgets.QLabel("Tiles"))
        self.combo_tiles = QtWidgets.QComboBox()
        for n in (1, 2, 4, 6):
            self.combo_tiles.addItem(str(n), n)
        idx = (1, 2, 4, 6).index(tiles) if tiles in (1, 2, 4, 6) else 2
        self.combo_tiles.setCurrentIndex(idx)
        self.combo_tiles.currentIndexChanged.connect(self.rebuild_tiles)
        bar.addWidget(self.combo_tiles)

        bar.addWidget(QtWidgets.QLabel("History [s]"))
        self.spin_window = QtWidgets.QSpinBox()
        self.spin_window.setRange(1, 600)
        self.spin_window.setValue(int(self.window_s))
        self.spin_window.valueChanged.connect(self.change_window)
        bar.addWidget(self.spin_window)

        bar.addStretch(1)

        self.btn_rec = QtWidgets.QPushButton("Record")
        self.btn_rec.setCheckable(True)
        self.btn_rec.clicked.connect(self.toggle_record)
        bar.addWidget(self.btn_rec)

        self.btn_png = QtWidgets.QPushButton("Save PNG")
        self.btn_png.clicked.connect(self.save_png)
        bar.addWidget(self.btn_png)

        self.btn_csv = QtWidgets.QPushButton("Export window")
        self.btn_csv.clicked.connect(self.save_csv)
        bar.addWidget(self.btn_csv)

        self.btn_clear = QtWidgets.QPushButton("Clear")
        self.btn_clear.clicked.connect(self.clear_data)
        bar.addWidget(self.btn_clear)

        outer.addLayout(bar)

        self._sync = False

        cmdbar = QtWidgets.QHBoxLayout()
        cmdbar.setSpacing(6)

        cmdbar.addWidget(QtWidgets.QLabel("Motor"))
        self.btn_run = QtWidgets.QPushButton("Run")
        self.btn_run.clicked.connect(self.cmd_run)
        cmdbar.addWidget(self.btn_run)

        self.btn_stop = QtWidgets.QPushButton("Stop")
        self.btn_stop.clicked.connect(self.cmd_stop)
        cmdbar.addWidget(self.btn_stop)

        self.combo_prof = QtWidgets.QComboBox()
        self.combo_prof.addItem("Closed loop", 0)
        self.combo_prof.addItem("Open loop", 1)
        self.combo_prof.addItem("Open low", 2)
        cmdbar.addWidget(self.combo_prof)

        self.btn_prof = QtWidgets.QPushButton("Profile")
        self.btn_prof.clicked.connect(self.profile_toggle)
        cmdbar.addWidget(self.btn_prof)

        self.chk_manual = QtWidgets.QCheckBox("Manual")
        self.chk_manual.setToolTip("checked: duty slider drives the PWM; "
                                   "unchecked: speed PI drives the PWM")
        self.chk_manual.stateChanged.connect(self.cmd_changed)
        cmdbar.addWidget(self.chk_manual)

        self.combo_dir = QtWidgets.QComboBox()
        self.combo_dir.addItem("Forward", 0)
        self.combo_dir.addItem("Reverse", 1)
        self.combo_dir.currentIndexChanged.connect(self.cmd_changed)
        cmdbar.addWidget(self.combo_dir)

        self.slider = QtWidgets.QSlider(QtCore.Qt.Horizontal)
        self.slider.setRange(0, 100)
        self.slider.setValue(0)
        self.slider.setMinimumWidth(200)
        self.slider.valueChanged.connect(self.cmd_changed)
        cmdbar.addWidget(self.slider, 1)

        self.lbl_duty = QtWidgets.QLabel("0.0 %")
        self.lbl_duty.setMinimumWidth(55)
        cmdbar.addWidget(self.lbl_duty)

        cmdbar.addWidget(QtWidgets.QLabel("ref"))
        self.spin_rpm = QtWidgets.QDoubleSpinBox()
        self.spin_rpm.setRange(0.0, 30.0)
        self.spin_rpm.setSingleStep(0.5)
        self.spin_rpm.setDecimals(1)
        self.spin_rpm.setSuffix(" rpm")
        self.spin_rpm.setMaximumWidth(95)
        self.spin_rpm.setKeyboardTracking(False)   # apply only on Enter / arrows
        self.spin_rpm.valueChanged.connect(self.rpm_changed)
        cmdbar.addWidget(self.spin_rpm)

        self.edit_cmd = QtWidgets.QLineEdit()
        self.edit_cmd.setPlaceholderText("d 50 | n 12 | f | r | s")
        self.edit_cmd.setMaximumWidth(140)
        self.edit_cmd.returnPressed.connect(self.cmd_typed)
        cmdbar.addWidget(self.edit_cmd)

        self.lbl_link = QtWidgets.QLabel("cmd: stopped")
        self.lbl_link.setMinimumWidth(170)
        cmdbar.addWidget(self.lbl_link)

        outer.addLayout(cmdbar)

        self.grid_host = QtWidgets.QWidget()
        self.grid = QtWidgets.QGridLayout(self.grid_host)
        self.grid.setContentsMargins(0, 0, 0, 0)
        self.grid.setSpacing(4)
        outer.addWidget(self.grid_host, 1)

        self.status = QtWidgets.QLabel("waiting for data")
        self.status.setTextFormat(RICH_TEXT)
        outer.addWidget(self.status)

        self.setCentralWidget(central)
        self.resize(1250, 820)

        self.tiles = []
        self.build_tiles(tiles)

        self.timer = QtCore.QTimer()
        self.timer.timeout.connect(self.tick)
        self.timer.start(REFRESH_MS)

        self.cmd_running = False
        self.tx_count = 0
        self.prof_active = False
        self.prof_kind = 0
        self.prof_idx = 0
        self.prof_t0 = 0.0
        self.prof_table = []
        self.prof_seg = 0
        self.prof_target = 0.0
        self.prof_timer = QtCore.QTimer()
        self.prof_timer.timeout.connect(self.profile_tick)
        self.prof_timer.start(100)
        self.cmd_timer = QtCore.QTimer()
        self.cmd_timer.timeout.connect(self.send_frame)
        self.cmd_timer.start(max(10, int(round(1000.0 / CMD_RATE_HZ))))

    # ------------------------------------------------------------------ #
    #  motor command link  (6-byte frame, 20 Hz heartbeat)
    # ------------------------------------------------------------------ #
    def send_frame(self):
        if self.ser is None or not getattr(self.ser, "is_open", False):
            return
        cmd = 1 if self.cmd_running else 0
        try:
            self.tx_count += 1
            self.ser.write(build_frame(cmd, int(self.combo_dir.currentData()),
                                       int(self.slider.value()),
                                       float(self.spin_rpm.value()),
                                       bool(self.chk_manual.isChecked())))
        except Exception:
            self.lbl_link.setText("cmd: port error")

    # ------------------------------------------------------------------ #
    #  scripted step profiles for data collection
    # ------------------------------------------------------------------ #
    PROFILES = {
        0: [(2.0, 0.0), (5.0, 5.0), (5.0, 10.0), (5.0, 15.0), (5.0, 20.0), (2.0, 0.0)],
        1: [(2.0, 0.0), (5.0, 60.0), (5.0, 70.0), (5.0, 80.0), (5.0, 90.0), (2.0, 0.0)],
        # open loop, low-speed band - where the identified model is weakest
        2: [(2.0, 0.0), (5.0, 50.0), (5.0, 52.0), (5.0, 55.0), (5.0, 58.0), (2.0, 0.0)],
    }

    def profile_toggle(self, *_):
        if self.prof_active:
            self.profile_finish(aborted=True)
        else:
            self.profile_start()

    def profile_start(self):
        self.prof_kind = int(self.combo_prof.currentData())
        self.prof_table = list(self.PROFILES[self.prof_kind])
        self.chk_manual.setChecked(self.prof_kind >= 1)
        self.cmd_running = True
        self.prof_idx = 0
        self.prof_seg = 0
        self.prof_t0 = time.time()
        self.prof_active = True
        self.btn_prof.setText("Abort")
        if not self.btn_rec.isChecked():
            self.btn_rec.setChecked(True)
            self.toggle_record()
        self._profile_apply()
        names = {0: "CLOSED", 1: "OPEN", 2: "OPEN-LOW"}
        print("profile started: {} mode, {} segments".format(
            names.get(self.prof_kind, "?"), len(self.prof_table)))

    def _profile_apply(self):
        _dur, val = self.prof_table[self.prof_idx]
        self.prof_target = float(val)
        if self.prof_kind >= 1:
            self.slider.setValue(int(val))
        else:
            self.spin_rpm.setValue(float(val))
        self.cmd_changed()

    def profile_tick(self):
        if not self.prof_active:
            return
        elapsed = time.time() - self.prof_t0
        limit = sum(seg[0] for seg in self.prof_table[:self.prof_idx + 1])
        if elapsed >= limit:
            self.prof_idx += 1
            if self.prof_idx >= len(self.prof_table):
                self.profile_finish()
                return
            self.prof_seg = self.prof_idx
            self._profile_apply()

    def profile_finish(self, aborted=False):
        self.prof_active = False
        self.btn_prof.setText("Profile")
        self.prof_target = 0.0
        self.cmd_running = False
        if self.prof_kind >= 1:
            self.slider.setValue(0)
        else:
            self.spin_rpm.setValue(0.0)
        self.send_frame()
        if self.btn_rec.isChecked():
            self.btn_rec.setChecked(False)
            self.toggle_record()
        print("profile finished" + (" (aborted)" if aborted else ""))

    def _status(self):
        mode = "MANUAL" if self.chk_manual.isChecked() else "PI"
        if self.cmd_running:
            way = "rev" if int(self.combo_dir.currentData()) else "fwd"
            self.lbl_link.setText("{} RUN {} % {} | ref {} rpm".format(
                mode, self.slider.value(), way, self.spin_rpm.value()))
        else:
            self.lbl_link.setText("{} STOP | duty {} % ref {} rpm".format(
                mode, self.slider.value(), self.spin_rpm.value()))

    def rpm_changed(self, rpm):
        # the rpm reference is completely independent of the manual duty
        self._status()
        self.send_frame()

    def cmd_changed(self, *_):
        # the slider changes ONLY the manual duty, never the enable state
        self.lbl_duty.setText("{} %".format(self.slider.value()))
        self._status()
        self.send_frame()

    def cmd_run(self, *_):
        self.cmd_running = True
        self._status()
        self.send_frame()

    def cmd_stop(self, *_):
        self.cmd_running = False
        self._status()
        self.send_frame()

    def cmd_typed(self, *_):
        text = self.edit_cmd.text().strip().lower()
        self.edit_cmd.clear()
        if not text:
            return
        parts = text.replace(",", " ").split()
        try:
            if parts[0] in ("d", "duty") and len(parts) > 1:
                token = parts[1]
                if token.endswith("%"):
                    value = int(round(float(token[:-1])))
                else:
                    value = int(round(float(token)))
                self.slider.setValue(max(0, min(100, value)))
                self.cmd_changed()
            elif parts[0] in ("n", "rpm", "speed") and len(parts) > 1:
                self.spin_rpm.setValue(max(0.0, min(30.0, float(parts[1].rstrip("rpm")))))
            elif parts[0] in ("f", "fwd", "forward"):
                self.combo_dir.setCurrentIndex(0)
                self.cmd_run()
            elif parts[0] in ("r", "rev", "reverse"):
                self.combo_dir.setCurrentIndex(1)
                self.cmd_run()
            elif parts[0] in ("s", "stop", "off"):
                self.cmd_stop()
            else:
                self.lbl_link.setText("cmd: d 50 | n 12 | f | r | s")
        except (ValueError, IndexError):
            self.lbl_link.setText("cmd: bad value")

    def closeEvent(self, event):
        try:
            if self.ser is not None and getattr(self.ser, "is_open", False):
                self.ser.write(build_frame(0, 0, 0, 0.0))
        except Exception:
            pass
        super(Monitor, self).closeEvent(event)

    # ------------------------------------------------------------------ #
    def default_pair(self, i):
        pairs = [(0, 1), (2, None), (4, None), (5, None), (6, None), (3, None)]
        return pairs[i % len(pairs)]

    def build_tiles(self, count):
        for t in self.tiles:
            t.setParent(None)
            t.deleteLater()
        self.tiles = []

        cols = 1 if count == 1 else (2 if count in (2, 4) else 3)
        for i in range(count):
            a, b = self.default_pair(i)
            if a >= len(self.channels):
                a = 0
            if b is not None and b >= len(self.channels):
                b = None
            tile = Tile(self.channels, a, b)
            tile.rate = self.rate_nominal
            tile.plot.scene().sigMouseMoved.connect(
                lambda pos, tt=tile: self.on_hover(tt, pos))
            self.tiles.append(tile)
            self.grid.addWidget(tile, i // cols, i % cols)

        if self.chk_freeze.isChecked():
            self.toggle_freeze(True)

    def rebuild_tiles(self, *_):
        self.build_tiles(self.combo_tiles.currentData())

    def change_window(self, *_):
        self.window_s = float(self.spin_window.value())
        maxlen = max(200, int(round(self.rate_nominal * self.window_s)))
        for i, b in enumerate(self.buffers):
            self.buffers[i] = collections.deque(b, maxlen=maxlen)

    # ------------------------------------------------------------------ #
    def keyPressEvent(self, event):
        key = event.key()
        if key == KEY_SPACE:
            self.btn_pause.toggle()
            self.toggle_pause()
        elif key == KEY_S:
            self.save_png()
        else:
            super(Monitor, self).keyPressEvent(event)

    def toggle_pause(self, *_):
        self.paused = self.btn_pause.isChecked()
        self.btn_pause.setText("Resume" if self.paused else "Pause")
        if not self.paused:
            try:
                self.ser.reset_input_buffer()
            except Exception:
                pass
        self.update_status()

    def toggle_freeze(self, on, *_):
        for t in self.tiles:
            vb = t.plot.getViewBox()
            if on:
                y0, y1 = vb.viewRange()[1]
                vb.enableAutoRange(axis="y", enable=False)
                vb.setYRange(y0, y1, padding=0)
            else:
                vb.enableAutoRange(axis="y", enable=True)

    def clear_data(self, *_):
        for b in self.buffers:
            b.clear()
        self.reader.good = 0
        self.reader.skipped = 0
        self.reader.bad_chk = 0
        self.frames_in_second = 0
        self.total = 0
        self.last_report = time.time()
        self.update_status()

    # ------------------------------------------------------------------ #
    def on_hover(self, tile, scene_pos):
        if not tile.hover(scene_pos, self.buffers, self.update_status):
            self.update_status()

    def tick(self):
        now = time.time()

        if not self.paused:
            for vals in self.reader.read(self.ser):
                for i, v in enumerate(vals):
                    if i < len(self.buffers):
                        self.buffers[i].append(v)
                self.frames_in_second += 1
                self.total += 1
                self.last_frame_time = now
                if self.rec_writer is not None:
                    self.rec_writer.writerow(
                        ["{:.4f}".format(now - self.t_start),
                         self.prof_seg,
                         "{:.2f}".format(self.prof_target)] +
                        ["{:.4f}".format(v) for v in vals])
                    self.rec_rows += 1

        if now - self.last_report >= 1.0:
            self.rate = self.frames_in_second / (now - self.last_report)
            self.frames_in_second = 0
            self.last_report = now
            if not self.paused:
                self.update_status()

        if not self.paused:
            for t in self.tiles:
                t.update_curves(self.buffers)

    # ------------------------------------------------------------------ #
    #  fault word (telemetry channel 11) decoding
    # ------------------------------------------------------------------ #
    # bit -> (name, colour)  for the fault word (telemetry channel 11)
    FAULT_BITS = [
        (1,   "COMM",    "#d33"),
        (2,   "OVERCUR", "#d33"),
        (4,   "OVERV",   "#d33"),
        (8,   "MOTFLT",  "#d33"),
        (16,  "b4",      "#d90"),
        (32,  "RUN",     "#3a3"),
        (64,  "MANUAL",  "#3a9"),
        (128, "b7",      "#d90"),
    ]

    # Diagnostic trouble codes, in priority order (lower number = more severe).
    # A single code cannot express two faults at once, so the DTC is derived from
    # the bitmask: it reports the most severe active fault while every other flag
    # stays visible next to it.
    DTC_TABLE = [
        (1, 2,   "over-current"),
        (2, 4,   "over-voltage"),
        (3, 1,   "comm fault"),
        (4, 8,   "motor fault"),
        (5, 16,  "reserved"),
        (6, 128, "reserved"),
    ]

    def _faults_html(self):
        """Decode the last fault word into 'DTC n: name' plus secondary flags."""
        if len(self.channels) < 11:
            return ""
        try:
            w = int(self.buffers[10][-1])
        except (IndexError, ValueError, TypeError):
            return ""
        if w <= 0:
            return "<span style='color:#888;'>faults: idle</span>"

        dtc = None
        for code, bit, name in self.DTC_TABLE:
            if w & bit:
                dtc = (code, bit, name)
                break

        parts = []
        if dtc:
            parts.append("<span style='color:#d33;'><b>DTC {}: {}</b></span>".format(
                dtc[0], dtc[2]))
        for bit, name, colour in self.FAULT_BITS:
            if not (w & bit):
                continue
            if dtc and bit == dtc[1]:
                continue          # already shown as the DTC
            parts.append("<span style='color:{};'><b>{}</b></span>".format(colour, name))
        return "faults: " + " ".join(parts)

    def update_status(self, hover_text=""):
        if self.total == 0 or (time.time() - self.last_frame_time) > 2.0:
            state = "<span style='color:#d33;'><b>waiting for data</b></span>"
        elif self.paused:
            state = "<span style='color:#d90;'><b>paused</b></span>"
        else:
            state = "<span style='color:#3a3;'><b>receiving</b></span>"

        text = ("{} &nbsp; rate <b>{:.0f} Hz</b> &nbsp; frames <b>{}</b> &nbsp; "
                "skipped <b>{}</b> &nbsp; bad chk <b>{}</b> &nbsp; tx <b>{}</b>"
                .format(state, self.rate, self.reader.good,
                        self.reader.skipped, self.reader.bad_chk, self.tx_count))
        fw = self._faults_html()
        if fw:
            text += " &nbsp;&nbsp;|&nbsp;&nbsp; " + fw
        if hover_text:
            text += " &nbsp;&nbsp;|&nbsp;&nbsp; " + hover_text
        self.status.setText(text)

    # ------------------------------------------------------------------ #
    def toggle_record(self, *_):
        if self.btn_rec.isChecked():
            if not os.path.isdir(DATA_DIR):
                os.makedirs(DATA_DIR)
            base = "rec_{}".format(
                datetime.datetime.now().strftime("%Y%m%d_%H%M%S"))
            self.rec_path = os.path.join(DATA_DIR, base + ".csv")
            _k = 1
            while os.path.exists(self.rec_path):
                self.rec_path = os.path.join(DATA_DIR, "{}_{}.csv".format(base, _k))
                _k += 1
            self.rec_file = open(self.rec_path, "w", newline="")
            self.rec_writer = csv.writer(self.rec_file)
            self.rec_writer.writerow(["t_s", "segment", "target"] + [ch[0] for ch in self.channels])
            self.rec_rows = 0
            self.t_start = time.time()
            self.btn_rec.setText("Stop REC")
            print("Recording to {}".format(self.rec_path))
        else:
            if self.rec_file is not None:
                self.rec_file.close()
                print("Recording stopped: {} rows -> {}".format(
                    self.rec_rows, self.rec_path))
            self.rec_file = None
            self.rec_writer = None
            self.btn_rec.setText("Record")
        self.update_status()

    def _ask_path(self, title, start_dir, default_name, filt, ext):
        if not os.path.isdir(start_dir):
            os.makedirs(start_dir)
        default = os.path.join(start_dir, default_name)
        path, _ = QtWidgets.QFileDialog.getSaveFileName(self, title, default, filt)
        if not path:
            print("{} cancelled.".format(title))
            return None
        if not path.lower().endswith(ext):
            path += ext
        return path

    def save_png(self, *_):
        default = "plot_{}.png".format(
            datetime.datetime.now().strftime("%Y%m%d_%H%M%S"))
        path = self._ask_path("Save plot image", PLOT_DIR, default,
                              "PNG image (*.png)", ".png")
        if path is None:
            return
        if self.centralWidget().grab().save(path, "PNG"):
            print("Saved {}".format(path))
        else:
            print("Could not save {}".format(path))

    def save_csv(self, *_):
        n = max((len(b) for b in self.buffers), default=0)
        if n == 0:
            print("Nothing to save yet.")
            return
        default = "log_{}.csv".format(
            datetime.datetime.now().strftime("%Y%m%d_%H%M%S"))
        path = self._ask_path("Export window", DATA_DIR, default,
                              "CSV file (*.csv)", ".csv")
        if path is None:
            return
        with open(path, "w", newline="") as fh:
            fh.write(",".join(ch[0] for ch in self.channels) + "\n")
            for i in range(n):
                row = []
                for b in self.buffers:
                    row.append("{:.4f}".format(b[i]) if i < len(b) else "")
                fh.write(",".join(row) + "\n")
        print("Saved {} ({} rows)".format(path, n))

    def closeEvent(self, event):
        self.timer.stop()
        if self.rec_file is not None:
            self.rec_file.close()
            self.rec_file = None
            print("Recording closed: {}".format(self.rec_path))
        try:
            self.ser.close()
        except Exception:
            pass
        super(Monitor, self).closeEvent(event)


# --------------------------------------------------------------------------- #
def main():
    ap = argparse.ArgumentParser(description="Dynamic motor signal plotter")
    ap.add_argument("--port", help="serial port, e.g. COM4")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--frame", choices=["v1", "raw", "v2"], default="raw",
                    help="v1 = old 3-channel, raw = sync + N int16 (no LEN/CHK), "
                         "v2 = sync + LEN + N int16 + CHK")
    ap.add_argument("--tiles", type=int, default=4, choices=[1, 2, 4, 6])
    ap.add_argument("--window", type=float, default=20.0, help="seconds of history (default 20)")
    ap.add_argument("--cmd-rate", type=float, default=None,
                    help="command frames per second (default 50, max ~90)")
    ap.add_argument("--rate", type=float, default=100.0,
                    help="nominal frame rate used for the time axis (default 100)")
    ap.add_argument("--theme", choices=["dark", "light"], default="dark",
                    help="plot background: dark (default) or light for reports")
    ap.add_argument("--list", action="store_true")
    args = ap.parse_args()

    global CMD_RATE_HZ
    if args.cmd_rate:
        CMD_RATE_HZ = max(1.0, min(90.0, float(args.cmd_rate)))

    if args.list:
        list_serial_ports()
        return

    channels = V1_CHANNELS if args.frame == "v1" else CHANNELS

    global COLOR_A, COLOR_B, LEGEND_FG
    if args.theme == "light":
        pg.setConfigOption("background", "w")
        pg.setConfigOption("foreground", "k")
        COLOR_A, COLOR_B = "#b8860b", "#1a7f37"
        LEGEND_FG = "#1a1a1a"
    else:
        pg.setConfigOption("background", "k")
        pg.setConfigOption("foreground", "d")
        COLOR_A, COLOR_B = "#f0d040", "#40c060"
        LEGEND_FG = "#e8e8e8"

    for d in (PLOT_DIR, DATA_DIR):
        if not os.path.isdir(d):
            os.makedirs(d)
            print("Created {}".format(d))

    port = args.port or pick_port()
    ser = open_serial(port, args.baud)

    app = QtWidgets.QApplication.instance() or QtWidgets.QApplication(sys.argv)
    win = Monitor(ser, args.frame, channels, args.window, args.tiles, args.rate)
    win.show()
    print("Plotting {} at {}, frame {}.".format(port, args.baud, args.frame))
    if hasattr(app, "exec"):
        app.exec()
    else:
        app.exec_()


if __name__ == "__main__":
    main()
