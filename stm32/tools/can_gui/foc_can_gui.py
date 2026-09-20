#!/usr/bin/env python3
"""FOC CAN control & telemetry GUI (PyQt5 + matplotlib, python-can backend).

Talks to the STM32H755 BLDC board over CAN (see foc_can.py / firmware settings.h).
Run:  python3 foc_can_gui.py [--backend slcan] [--channel /dev/ttyACM1] [--demo]
"""
import argparse
import math
import queue
import sys
import time
from collections import deque

import numpy as np
from PyQt5 import QtCore, QtWidgets
from matplotlib.backends.backend_qt5agg import FigureCanvasQTAgg
from matplotlib.figure import Figure

import foc_can as proto

WINDOW_S = 10.0          # rolling plot window
BUF = int(WINDOW_S * 120) + 200
UI_SAMPLE_S = 1.0 / 50.0
PLOT_REDRAW_MS = 16      # ~60 Hz repaint
AVG_STEPS = 16           # default trailing sample count averaged into each point
AVG_STEPS_MAX = 200
LINE_W = 1.4
YLIM_PAD = 0.12
YLIM_HYST = 0.25
YLIM_EASE = 0.20         # per-frame glide toward new limits
YLIM_EASE_FAST = 0.45    # ... and when the data has already left the view
# mirror of the arm block in src/common/settings.h
ARM_MIN_DEG = -20.0
ARM_MAX_DEG = 20.0
# speeds are motor-shaft RPM: the arm is behind a 1:297 planetary plus a
# second stage of unmeasured ratio, so arm deg/s is not commandable yet
ARM_DEF_RPM = 8000.0
ARM_MAX_RPM = 16000.0
# a zero/absolute command steps the reported position; anything smaller than
# this in one UI tick is real motion, not the step (the arm manages ~1 deg/s
# under power, but the magnet can be spun by hand a lot faster than that)
ENC_RESYNC_MIN_DEG = 15.0
ENC_RESYNC_WINDOW_S = 0.5


# --------------------------------------------------------------------------
# Bus thread: owns the python-can bus, auto-reconnects, decodes telemetry.
# In --demo/'virtual' mode it synthesizes telemetry with no hardware.
# --------------------------------------------------------------------------
class _TickAverager:
    """Mean of every frame decoded during one UI tick.

    The board broadcasts at CAN_TLM_PERIOD_MS (100 Hz) but the UI only wants
    ~50 updates/s. Keeping just the newest frame threw half the samples away
    and aliased their noise into the plot, so instead every frame is folded
    into a running mean. Angles average as unit vectors (359 and 1 -> 0);
    flags, hall state and the like keep their newest value.
    """

    def __init__(self, scalars=(), angles=()):
        self.scalars, self.angles = scalars, angles
        self.reset()

    def reset(self):
        self._sum = {k: 0.0 for k in self.scalars}
        self._sin = {k: 0.0 for k in self.angles}
        self._cos = {k: 0.0 for k in self.angles}
        self._last = None
        self._n = 0

    def add(self, d):
        for k in self.scalars:
            self._sum[k] += d[k]
        for k in self.angles:
            r = math.radians(d[k])
            self._sin[k] += math.sin(r)
            self._cos[k] += math.cos(r)
        self._last = d
        self._n += 1

    def take(self):
        if not self._n:
            return None
        out = dict(self._last)
        for k in self.scalars:
            out[k] = self._sum[k] / self._n
        for k in self.angles:
            out[k] = math.degrees(math.atan2(self._sin[k], self._cos[k])) % 360.0
        self.reset()
        return out


class RxThread(QtCore.QThread):
    link     = QtCore.pyqtSignal(bool, str)
    status   = QtCore.pyqtSignal(dict)
    currents = QtCore.pyqtSignal(dict)
    cal      = QtCore.pyqtSignal(dict)
    encoder  = QtCore.pyqtSignal(dict)
    arm      = QtCore.pyqtSignal(dict)

    def __init__(self, backend, channel, bitrate, reconnect=True):
        super().__init__()
        self.backend, self.channel, self.bitrate = backend, channel, int(bitrate)
        self.reconnect = reconnect
        self._running = True
        self._bus = None
        self._txq = queue.Queue(maxsize=64)
        self._avg = {
            "status":   _TickAverager(("speed_rpm", "iq_ref_a", "iq_a")),
            "currents": _TickAverager(("ia_a", "ib_a", "ic_a"), ("theta_deg",)),
            "encoder":  _TickAverager(("speed_dps", "total_deg")),
        }
        self._arm_latest = None
        self._last_emit = 0.0

    def run(self):
        if self.backend == "demo":
            self._run_demo()
            return
        import can
        while self._running:
            try:
                self._bus = can.Bus(interface=self.backend, channel=self.channel,
                                    bitrate=self.bitrate)
                self.link.emit(True, f"{self.backend}:{self.channel} @ {self.bitrate}")
                while self._running:
                    self._drain_tx(can)
                    msg = self._bus.recv(timeout=0.2)
                    if msg is not None:
                        self._dispatch(msg.arbitration_id, msg.data)
                    self._drain_tx(can)
                    self._flush_latest()
            except Exception as e:                       # noqa: BLE001
                self.link.emit(False, str(e))
            finally:
                self._close_bus()
            if not (self._running and self.reconnect):
                break
            time.sleep(1.0)
        self.link.emit(False, "disconnected")

    def _dispatch(self, can_id, data):
        if can_id == proto.ID_STATUS and len(data) >= 8:
            self._avg["status"].add(proto.dec_status(data))
        elif can_id == proto.ID_CURRENTS and len(data) >= 8:
            self._avg["currents"].add(proto.dec_currents(data))
        elif can_id == proto.ID_CAL_RESULT and len(data) >= 8:
            self.cal.emit(proto.dec_cal_result(data))
        elif can_id == proto.ID_ARM_STATUS and len(data) >= 8:
            # a state enum and a setpoint: keep the newest rather than average
            self._arm_latest = proto.dec_arm_status(data)
        elif can_id == proto.ID_ENCODER and len(data) >= 8:
            d = proto.dec_encoder(data)
            # average turns+angle as one continuous quantity: a circular mean of
            # the angle alone can land on the far side of a wrap from the turn
            # counter and read a whole turn out
            d["total_deg"] = d["turns"] * 360.0 + d["angle_deg"]
            self._avg["encoder"].add(d)

    def _flush_latest(self, force=False):
        now = time.monotonic()
        if not force and now - self._last_emit < UI_SAMPLE_S:
            return
        self._last_emit = now
        for name, signal in (("status", self.status),
                             ("currents", self.currents),
                             ("encoder", self.encoder)):
            value = self._avg[name].take()
            if value is None:
                continue
            if name == "encoder":
                value["angle_deg"] = value["total_deg"] % 360.0
                value["turns"] = int(math.floor(value["total_deg"] / 360.0))
            signal.emit(value)
        if self._arm_latest is not None:
            self.arm.emit(self._arm_latest)
            self._arm_latest = None

    def _run_demo(self):
        self.link.emit(True, "demo (synthetic telemetry)")
        t0 = time.monotonic()
        while self._running:
            t = time.monotonic() - t0
            spd = 300 * math.sin(t * 0.5)
            iq = 0.3 * math.sin(t * 0.5 + 0.3)
            self.status.emit({"enabled": True, "speed_mode": True, "block_mode": False,
                              "fault": False, "arm_pos": True,
                              "hall": int(t * 6) % 6 + 1,
                              "dir": 1 if spd >= 0 else -1, "speed_rpm": int(spd),
                              "iq_ref_a": 0.3, "iq_a": iq})
            ph = t * 4.0
            self.currents.emit({"ia_a": iq * math.cos(ph),
                                "ib_a": iq * math.cos(ph - 2.094),
                                "ic_a": iq * math.cos(ph + 2.094),
                                "theta_deg": (math.degrees(ph)) % 360})
            enc_deg = 90.0 * t
            arm_target = (enc_deg // 90.0) * 90.0 + 45.0
            self.arm.emit({"status": 1, "status_str": "active", "active": True,
                           "enc_ok": True, "reached": False,
                           "target_deg": arm_target, "pos_deg": enc_deg,
                           "error_deg": arm_target - enc_deg,
                           "out_rpm": 8000.0})
            self.encoder.emit({"ok": True, "variant": "A1",
                               "total_deg": enc_deg,
                               "angle_deg": enc_deg % 360.0,
                               "speed_dps": 90.0 + 10.0 * math.sin(t),
                               "turns": int(enc_deg // 360.0),
                               "magnitude": 87})
            time.sleep(UI_SAMPLE_S)
        self.link.emit(False, "disconnected")

    def send(self, can_id, data):
        if self.backend == "demo":
            print(f"[demo] would send id=0x{can_id:03X} data={data.hex()}")
            return
        try:
            self._txq.put_nowait((can_id, bytes(data)))
        except queue.Full:
            print("send dropped: CAN transmit queue is full")

    def _drain_tx(self, can):
        if self._bus is None:
            return
        while self._running:
            try:
                can_id, data = self._txq.get_nowait()
            except queue.Empty:
                return
            msg = can.Message(arbitration_id=can_id, data=data, is_extended_id=False)
            try:
                self._bus.send(msg, timeout=0.05)
            except TypeError:
                self._bus.send(msg)
            except Exception as e:                       # noqa: BLE001
                self.link.emit(False, f"send failed: {e}")
                raise

    def _close_bus(self):
        if self._bus is not None:
            try:
                self._bus.shutdown()
            except Exception:                            # noqa: BLE001
                pass
            self._bus = None
        self._clear_tx()

    def _clear_tx(self):
        while True:
            try:
                self._txq.get_nowait()
            except queue.Empty:
                return

    def stop(self):
        self._running = False
        self.wait(2000)


# --------------------------------------------------------------------------
# Rolling matplotlib panel (speed, Iq, phase currents, encoder angle).
# --------------------------------------------------------------------------
class Plots(FigureCanvasQTAgg):
    def __init__(self):
        fig = Figure(figsize=(5, 6), tight_layout=True)
        super().__init__(fig)
        self.ax_s, self.ax_i, self.ax_p, self.ax_e = fig.subplots(4, 1, sharex=True)
        self.t0 = time.monotonic()
        self.buf = {k: deque(maxlen=BUF) for k in
                    ("t", "spd", "spd_set", "iqr", "iq", "ia", "ib", "ic",
                     "ea", "ea_set")}
        self.avg_steps = AVG_STEPS
        self._vis = 0             # first sample inside the visible x window
        self._t = np.empty(0)     # buf["t"] as an array, refreshed each redraw
        style = dict(lw=LINE_W, antialiased=True,
                     solid_capstyle="round", solid_joinstyle="round")
        self.l_spd,  = self.ax_s.plot([], [], "b-", label="meas", **style)
        self.l_sset, = self.ax_s.plot([], [], "r--", label="set", **style)
        self.l_iqr,  = self.ax_i.plot([], [], "r--", label="Iq ref", **style)
        self.l_iq,   = self.ax_i.plot([], [], "b-", label="Iq", **style)
        self.l_ia,   = self.ax_p.plot([], [], "r-", label="Ia", **style)
        self.l_ib,   = self.ax_p.plot([], [], "g-", label="Ib", **style)
        self.l_ic,   = self.ax_p.plot([], [], "b-", label="Ic", **style)
        self.l_ea,   = self.ax_e.plot([], [], "g-", label="angle", **style)
        self.l_eset, = self.ax_e.plot([], [], "r--", label="target", **style)
        self.ax_s.set_ylabel("RPM");  self.ax_i.set_ylabel("Iq (A)")
        self.ax_p.set_ylabel("Iph (A)")
        self.ax_e.set_ylabel("enc pos (deg)"); self.ax_e.set_xlabel("t (s)")
        for a in (self.ax_s, self.ax_i, self.ax_p, self.ax_e):
            a.grid(True, alpha=0.3); a.legend(loc="upper right", fontsize=8)

    def add_status(self, d, spd_set, ang_set):
        t = time.monotonic() - self.t0
        self.buf["t"].append(t)
        self.buf["spd"].append(float(d["speed_rpm"]))
        self.buf["spd_set"].append(spd_set)
        # NaN where no target is commanded, so the line breaks instead of
        # diving to zero
        self.buf["ea_set"].append(ang_set)
        self.buf["iqr"].append(d["iq_ref_a"])
        self.buf["iq"].append(d["iq_a"])
        # keep the other frames' buffers time-aligned even if they lag a tick
        for k in ("ia", "ib", "ic", "ea"):
            self.buf[k].append(self.buf[k][-1] if self.buf[k] else 0.0)

    def add_currents(self, d):
        if not self.buf["ia"]:
            return
        self.buf["ia"][-1] = d["ia_a"]
        self.buf["ib"][-1] = d["ib_a"]
        self.buf["ic"][-1] = d["ic_a"]

    def add_encoder(self, d):
        # already a continuous position: unbounded, negative below the zero mark
        if self.buf["ea"]:
            self.buf["ea"][-1] = d["angle_deg"]

    def shift_encoder(self, delta):
        # a new zero mark moves the whole trace, so the history stays continuous
        # — the target line is stored relative too and has to move with it
        for k in ("ea", "ea_set"):
            for i, v in enumerate(self.buf[k]):
                self.buf[k][i] = v - delta

    def set_avg_steps(self, steps):
        self.avg_steps = max(1, int(steps))

    def _step_avg(self, vals):
        """Mean of the trailing avg_steps input samples at each point.

        A fixed sample count rather than a fixed time span: the boxcar follows
        the data as it arrives, so every point averages the same number of
        readings whatever rate they came in at. Costs about half the window in
        lag. The leading samples average over however few are available.
        """
        y = np.fromiter(vals, dtype=float, count=len(vals))
        n = self.avg_steps
        if n <= 1 or y.size == 0:
            return y
        # sum relative to y[0] so a long-running unwrapped angle keeps its precision
        base = y[0]
        csum = np.concatenate(([0.0], np.cumsum(y - base)))
        i1 = np.arange(1, y.size + 1)
        i0 = np.maximum(i1 - n, 0)
        return (csum[i1] - csum[i0]) / (i1 - i0) + base

    def _set_stable_ylim(self, ax, *series):
        # only what is on screen: the encoder angle is unbounded, so off-screen
        # history would otherwise squash the visible part of the trace
        # v == v drops the NaN gaps in the target trace
        vals = [v for s in series for v in s[self._vis:] if v == v]
        if not vals:
            return
        lo = min(vals); hi = max(vals)
        span = max(hi - lo, 1.0)
        target = (lo - span * YLIM_PAD, hi + span * YLIM_PAD)
        cur = ax.get_ylim()
        cur_span = max(cur[1] - cur[0], 1e-9)
        inside = target[0] >= cur[0] and target[1] <= cur[1]
        close = abs(target[0] - cur[0]) < cur_span * YLIM_HYST and abs(target[1] - cur[1]) < cur_span * YLIM_HYST
        if inside and close:
            return
        # glide to the new limits instead of snapping; faster once data is off-screen
        ease = YLIM_EASE if inside else YLIM_EASE_FAST
        ax.set_ylim(cur[0] + (target[0] - cur[0]) * ease,
                    cur[1] + (target[1] - cur[1]) * ease)

    def redraw(self):
        t = self.buf["t"]
        if not t:
            return
        self._t = np.fromiter(t, dtype=float, count=len(t))
        self._vis = int(np.searchsorted(self._t, self._t[-1] - WINDOW_S, side="left"))
        # measured traces get the step average; the ref/setpoint steps stay square.
        # every series is snapshotted to an array here: set_data keeps whatever
        # object it is given and only converts it when the deferred draw runs,
        # by which point a live deque has grown past len(self._t)
        snap = lambda k: np.fromiter(self.buf[k], float, len(self.buf[k]))
        sset = snap("spd_set")
        iqr = snap("iqr")
        eset = snap("ea_set")
        spd = self._step_avg(self.buf["spd"])
        iq = self._step_avg(self.buf["iq"])
        ia = self._step_avg(self.buf["ia"])
        ib = self._step_avg(self.buf["ib"])
        ic = self._step_avg(self.buf["ic"])
        ea = self._step_avg(self.buf["ea"])
        self.l_spd.set_data(self._t, spd)
        self.l_sset.set_data(self._t, sset)
        self.l_iqr.set_data(self._t, iqr)
        self.l_iq.set_data(self._t, iq)
        self.l_ia.set_data(self._t, ia)
        self.l_ib.set_data(self._t, ib)
        self.l_ic.set_data(self._t, ic)
        self.l_ea.set_data(self._t, ea)
        self.l_eset.set_data(self._t, eset)
        now = t[-1]
        for a in (self.ax_s, self.ax_i, self.ax_p, self.ax_e):
            a.set_xlim(max(0, now - WINDOW_S), max(WINDOW_S, now))
        self._set_stable_ylim(self.ax_s, spd, sset)
        self._set_stable_ylim(self.ax_i, iqr, iq)
        self._set_stable_ylim(self.ax_p, ia, ib, ic)
        self._set_stable_ylim(self.ax_e, ea, eset)
        self.draw_idle()


# --------------------------------------------------------------------------
# Main window
# --------------------------------------------------------------------------
class MainWindow(QtWidgets.QWidget):
    def __init__(self, backend, channel, bitrate):
        super().__init__()
        self.setWindowTitle("FOC CAN Console")
        self.rx = None
        self.spd_set = 0.0
        self.ang_set = None       # live arm target, deg from the board's zero
        self._enc_total = None    # last continuous encoder position seen
        self._enc_resync = 0.0    # deadline for absorbing a zero/abs step
        root = QtWidgets.QHBoxLayout(self)
        self.plots = Plots()
        left = QtWidgets.QVBoxLayout()
        left.addWidget(self._conn_group(backend, channel, bitrate))
        tabs = QtWidgets.QTabWidget()
        tabs.addTab(self._control_group(), "Control")
        tabs.addTab(self._calibration_group(), "Calibration")
        left.addWidget(tabs)
        left.addWidget(self._encoder_group())
        left.addWidget(self._plot_group())
        left.addWidget(self._telemetry_group())
        left.addStretch(1)
        root.addLayout(left, 0)
        root.addWidget(self.plots, 1)

        self.timer = QtCore.QTimer(self); self.timer.timeout.connect(self.plots.redraw)
        self.timer.start(PLOT_REDRAW_MS)
        self._set_controls_enabled(False)

    # ---- UI groups -------------------------------------------------------
    def _conn_group(self, backend, channel, bitrate):
        g = QtWidgets.QGroupBox("Connection"); f = QtWidgets.QFormLayout(g)
        self.cmb = QtWidgets.QComboBox(); self.cmb.addItems(["slcan", "socketcan", "demo"])
        self.cmb.setCurrentText(backend)
        self.ed_ch = QtWidgets.QLineEdit(channel)
        self.ed_br = QtWidgets.QLineEdit(str(bitrate))
        self.btn_conn = QtWidgets.QPushButton("Connect"); self.btn_conn.clicked.connect(self._toggle_conn)
        self.lbl_link = QtWidgets.QLabel("disconnected"); self.lbl_link.setStyleSheet("color:#a00;")
        f.addRow("backend", self.cmb); f.addRow("channel", self.ed_ch)
        f.addRow("bitrate", self.ed_br); f.addRow(self.btn_conn); f.addRow("status", self.lbl_link)
        return g

    def _control_group(self):
        g = QtWidgets.QWidget(); v = QtWidgets.QVBoxLayout(g)
        self.btn_dis = QtWidgets.QPushButton("DISABLE  (E-STOP)")
        self.btn_dis.setStyleSheet("background:#c0392b;color:white;font-weight:bold;padding:8px;")
        self.btn_dis.clicked.connect(lambda: self._send(proto.enc_cmd(proto.OP_DISABLE)))
        self.btn_en = QtWidgets.QPushButton("ENABLE")
        self.btn_en.clicked.connect(lambda: self._send(proto.enc_cmd(proto.OP_ENABLE)))
        self.btn_clr = QtWidgets.QPushButton("Clear fault")
        self.btn_clr.clicked.connect(lambda: self._send(proto.enc_cmd(proto.OP_CLEAR_FAULT)))
        v.addWidget(self.btn_dis); row = QtWidgets.QHBoxLayout()
        row.addWidget(self.btn_en); row.addWidget(self.btn_clr); v.addLayout(row)

        self.sp_iq = QtWidgets.QDoubleSpinBox(); self.sp_iq.setRange(-1.0, 1.0)
        self.sp_iq.setSingleStep(0.05); self.sp_iq.setDecimals(3); self.sp_iq.setSuffix(" A")
        b_iq = QtWidgets.QPushButton("Set Iq"); b_iq.clicked.connect(self._set_iq)
        r1 = QtWidgets.QHBoxLayout(); r1.addWidget(QtWidgets.QLabel("Iq")); r1.addWidget(self.sp_iq); r1.addWidget(b_iq)
        v.addLayout(r1)

        self.sp_spd = QtWidgets.QDoubleSpinBox(); self.sp_spd.setRange(-10000, 10000)
        self.sp_spd.setSingleStep(50); self.sp_spd.setSuffix(" RPM")
        b_spd = QtWidgets.QPushButton("Set spd"); b_spd.clicked.connect(self._set_spd)
        b_off = QtWidgets.QPushButton("Spd off"); b_off.clicked.connect(self._spd_off)
        r2 = QtWidgets.QHBoxLayout(); r2.addWidget(QtWidgets.QLabel("Spd")); r2.addWidget(self.sp_spd)
        r2.addWidget(b_spd); r2.addWidget(b_off); v.addLayout(r2)

        # Target angle: the arm position PID drives to an encoder angle
        # measured from the board's zero mark, with its speed demand capped
        # at the motor RPM next to it.
        self.sp_ang = QtWidgets.QDoubleSpinBox()
        self.sp_ang.setRange(ARM_MIN_DEG, ARM_MAX_DEG)
        self.sp_ang.setSingleStep(1.0); self.sp_ang.setDecimals(2)
        self.sp_ang.setSuffix(" \u00b0")
        self.sp_ang.setToolTip("Arm angle target, relative to the encoder zero mark")
        self.sp_arpm = QtWidgets.QDoubleSpinBox()
        self.sp_arpm.setRange(0.0, ARM_MAX_RPM)
        self.sp_arpm.setSingleStep(500.0); self.sp_arpm.setDecimals(0)
        self.sp_arpm.setSuffix(" rpm"); self.sp_arpm.setValue(ARM_DEF_RPM)
        self.sp_arpm.setToolTip("Speed cap for the move, raw motor shaft RPM "
                                "(0 = firmware default)")
        b_go = QtWidgets.QPushButton("Go"); b_go.clicked.connect(self._set_arm)
        b_aoff = QtWidgets.QPushButton("Arm off"); b_aoff.clicked.connect(self._arm_off)
        r3 = QtWidgets.QHBoxLayout(); r3.addWidget(QtWidgets.QLabel("Angle"))
        r3.addWidget(self.sp_ang); r3.addWidget(QtWidgets.QLabel("cap"))
        r3.addWidget(self.sp_arpm)
        r3.addWidget(b_go); r3.addWidget(b_aoff); v.addLayout(r3)
        return g

    def _calibration_group(self):
        g = QtWidgets.QWidget(); v = QtWidgets.QVBoxLayout(g)
        note = QtWidgets.QLabel(
            "FOC must be DISABLED and the rotor free to move.\n"
            "Hall cal drives the motor open-loop for ~5 s; telemetry pauses\n"
            "while it runs. The full report prints on the USART3 CLI.")
        note.setWordWrap(True); note.setStyleSheet("color:#555;")
        v.addWidget(note)
        self.btn_cal = QtWidgets.QPushButton("Calibrate ADC offsets  (cal)")
        self.btn_cal.clicked.connect(lambda: self._send(proto.enc_cmd(proto.OP_CAL_ADC)))
        self.btn_hcal = QtWidgets.QPushButton("Calibrate Hall angles  (hcal)")
        self.btn_hcal.clicked.connect(lambda: self._send(proto.enc_cmd(proto.OP_HCAL)))
        v.addWidget(self.btn_cal); v.addWidget(self.btn_hcal)
        self.lbl_cal = QtWidgets.QLabel("no calibration run yet")
        self.lbl_cal.setWordWrap(True)
        v.addWidget(self.lbl_cal); v.addStretch(1)
        return g

    def _encoder_group(self):
        g = QtWidgets.QGroupBox("Encoder"); v = QtWidgets.QVBoxLayout(g)
        self.btn_zero = QtWidgets.QPushButton("Zero here")
        self.btn_zero.setToolTip("Tell the board to call this position 0 deg")
        self.btn_zero.clicked.connect(self._zero_encoder)
        self.btn_abs = QtWidgets.QPushButton("Absolute")
        self.btn_abs.setToolTip("Drop the mark and read the raw encoder position")
        self.btn_abs.clicked.connect(self._abs_encoder)
        row = QtWidgets.QHBoxLayout()
        row.addWidget(self.btn_zero); row.addWidget(self.btn_abs)
        self.lbl_enc_zero = QtWidgets.QLabel("absolute")
        self.lbl_enc_zero.setWordWrap(True)
        v.addLayout(row); v.addWidget(self.lbl_enc_zero)
        return g

    def _zero_encoder(self):
        """Ask the board to call this position 0 — arm targets are relative to it."""
        if self._enc_total is None:
            self.lbl_enc_zero.setText("no encoder frame yet")
            return
        self._enc_resync = time.monotonic() + ENC_RESYNC_WINDOW_S
        self._send(proto.enc_cmd(proto.OP_ENC_ZERO))
        self.lbl_enc_zero.setText(f"zeroed at {self._enc_total:+.2f}° "
                                  f"(board-side)")

    def _abs_encoder(self):
        self._enc_resync = time.monotonic() + ENC_RESYNC_WINDOW_S
        self._send(proto.enc_cmd(proto.OP_ENC_ABS))
        self.lbl_enc_zero.setText("absolute")

    def _plot_group(self):
        g = QtWidgets.QGroupBox("Plot"); f = QtWidgets.QFormLayout(g)
        self.sp_avg = QtWidgets.QSpinBox()
        self.sp_avg.setRange(1, AVG_STEPS_MAX)
        self.sp_avg.setSuffix(" samples"); self.sp_avg.setValue(self.plots.avg_steps)
        self.sp_avg.setToolTip("Trailing samples averaged into each plotted point "
                               "(1 = raw)")
        self.sp_avg.valueChanged.connect(self.plots.set_avg_steps)
        f.addRow("averaging", self.sp_avg)
        return g

    def _telemetry_group(self):
        g = QtWidgets.QGroupBox("Telemetry"); self.tel = QtWidgets.QFormLayout(g)
        self.t_flags = QtWidgets.QLabel("-"); self.t_spd = QtWidgets.QLabel("-")
        self.t_iq = QtWidgets.QLabel("-"); self.t_hall = QtWidgets.QLabel("-")
        self.t_iph = QtWidgets.QLabel("-"); self.t_th = QtWidgets.QLabel("-")
        self.t_enc = QtWidgets.QLabel("-"); self.t_enc_pos = QtWidgets.QLabel("-")
        self.t_arm = QtWidgets.QLabel("-"); self.t_arm_pos = QtWidgets.QLabel("-")
        self.tel.addRow("flags", self.t_flags); self.tel.addRow("speed", self.t_spd)
        self.tel.addRow("Iq ref/meas", self.t_iq); self.tel.addRow("hall/dir", self.t_hall)
        self.tel.addRow("Ia/Ib/Ic", self.t_iph); self.tel.addRow("theta", self.t_th)
        self.tel.addRow("encoder", self.t_enc); self.tel.addRow("enc pos", self.t_enc_pos)
        self.tel.addRow("arm", self.t_arm); self.tel.addRow("arm target", self.t_arm_pos)
        return g

    # ---- connection ------------------------------------------------------
    def _toggle_conn(self):
        if self.rx is not None:
            self.rx.stop(); self.rx = None; self.btn_conn.setText("Connect")
            self._set_controls_enabled(False); return
        self.rx = RxThread(self.cmb.currentText(), self.ed_ch.text(), self.ed_br.text())
        self.rx.link.connect(self._on_link)
        self.rx.status.connect(self._on_status)
        self.rx.currents.connect(self._on_currents)
        self.rx.cal.connect(self._on_cal)
        self.rx.encoder.connect(self._on_encoder)
        self.rx.arm.connect(self._on_arm)
        self.rx.start(); self.btn_conn.setText("Disconnect")

    def _on_link(self, up, msg):
        self.lbl_link.setText(("● " if up else "○ ") + msg)
        self.lbl_link.setStyleSheet("color:#080;" if up else "color:#a00;")
        self._set_controls_enabled(up)

    def _set_controls_enabled(self, on):
        for w in (self.btn_dis, self.btn_en, self.btn_clr, self.sp_iq, self.sp_spd,
                  self.sp_ang, self.sp_arpm, self.btn_zero, self.btn_abs,
                  self.btn_cal, self.btn_hcal):
            w.setEnabled(on)

    # ---- telemetry sinks -------------------------------------------------
    def _on_status(self, d):
        fl = [n for n, b in (("EN", d["enabled"]), ("SPD", d["speed_mode"]),
                             ("BLK", d["block_mode"]), ("ARM", d["arm_pos"]),
                             ("FAULT", d["fault"])) if b]
        self.t_flags.setText(" ".join(fl) or "—")
        self.t_flags.setStyleSheet("color:#c00;font-weight:bold;" if d["fault"] else "")
        self.t_spd.setText(f"{d['speed_rpm']:.0f} RPM")
        self.t_iq.setText(f"{d['iq_ref_a']:+.3f} / {d['iq_a']:+.3f} A")
        self.t_hall.setText(f"{d['hall']} / {d['dir']:+d}")
        ang = float("nan") if self.ang_set is None else self.ang_set
        self.plots.add_status(d, self.spd_set, ang)

    def _on_currents(self, d):
        self.t_iph.setText(f"{d['ia_a']:+.3f} {d['ib_a']:+.3f} {d['ic_a']:+.3f} A")
        self.t_th.setText(f"{d['theta_deg']:.1f}°")
        self.plots.add_currents(d)

    def _on_encoder(self, d):
        ok = d["ok"]
        self.t_enc.setText(f"{'OK' if ok else 'FAIL'} ({d['variant']})  mag {d['magnitude']}")
        self.t_enc.setStyleSheet("" if ok else "color:#c00;font-weight:bold;")
        # continuous position, already relative to the board's zero mark:
        # never wrapped, goes negative below the mark
        total = d["total_deg"]
        if self._enc_resync and self._enc_total is not None:
            # a zero/abs command redefines the origin: slide the history by the
            # same step so the trace stays continuous across it
            jump = total - self._enc_total
            if abs(jump) >= ENC_RESYNC_MIN_DEG:
                self.plots.shift_encoder(-jump)
                self._enc_resync = 0.0
            elif time.monotonic() > self._enc_resync:
                self._enc_resync = 0.0   # step too small to tell from motion
        self._enc_total = total
        self.t_enc_pos.setText(f"{total:+.2f}°  ({total / 360.0:+.2f} turns)  "
                               f"{d['speed_dps']:+.1f}°/s")
        self.plots.add_encoder({**d, "angle_deg": total})

    def _on_arm(self, d):
        st = d["status_str"]
        self.t_arm.setText(f"{st}  out {d['out_rpm']:+.0f} rpm"
                           f"{'' if d['enc_ok'] else '  ENC FAIL'}")
        bad = not d["enc_ok"] or st.endswith("error") or st == "fault"
        self.t_arm.setStyleSheet("color:#c00;font-weight:bold;" if bad else
                                 "color:#080;" if st == "reached" else "")
        self.t_arm_pos.setText(f"{d['target_deg']:+.2f}\u00b0  "
                               f"err {d['error_deg']:+.2f}\u00b0")
        # show the target line while the move is live and after it lands,
        # but not once the loop has gone idle or rejected the command
        self.ang_set = d["target_deg"] if (d["active"] or d["reached"]) else None

    def _on_cal(self, d):
        name = "ADC" if d["type"] == proto.CAL_TYPE_ADC else "Hall"
        res = "OK" if d["ok"] else "FAILED"
        extra = (f"  offsets a/b/c = {d['off_a']}/{d['off_b']}/{d['off_c']}"
                 if d["type"] == proto.CAL_TYPE_ADC else "")
        self.lbl_cal.setText(f"{name} calibration {res}{extra}")
        self.lbl_cal.setStyleSheet("color:#080;" if d["ok"] else "color:#a00;")

    # ---- control senders -------------------------------------------------
    def _send(self, id_data):
        if self.rx is not None:
            self.rx.send(*id_data)

    def _set_iq(self):
        self._send(proto.enc_iq(self.sp_iq.value()))

    def _set_spd(self):
        self.spd_set = self.sp_spd.value()
        self._send(proto.enc_speed(self.spd_set))

    def _spd_off(self):
        self.spd_set = 0.0
        self._send(proto.enc_cmd(proto.OP_SPEED_OFF))

    def _set_arm(self):
        # both sides now measure from the board's zero mark, so the spin box
        # value goes out as-is — and the travel limit means the same thing here
        self._send(proto.enc_arm_pos(self.sp_ang.value(), self.sp_arpm.value()))

    def _arm_off(self):
        self.ang_set = None
        self._send(proto.enc_cmd(proto.OP_ARM_OFF))

    def closeEvent(self, ev):
        if self.rx is not None:
            self.rx.stop()
        ev.accept()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--backend", default="slcan")
    ap.add_argument("--channel", default="/dev/ttyACM1")
    ap.add_argument("--bitrate", default="500000")
    ap.add_argument("--demo", action="store_true", help="synthetic telemetry, no hardware")
    a = ap.parse_args()
    app = QtWidgets.QApplication(sys.argv)
    w = MainWindow("demo" if a.demo else a.backend, a.channel, a.bitrate)
    w.resize(1000, 640); w.show()
    sys.exit(app.exec_())


if __name__ == "__main__":
    main()
