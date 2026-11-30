#!/usr/bin/env python3
"""Flight display template — attitude indicator + altitude tapes + offline map.

Target: Raspberry Pi + 5" capacitive touch display, 800x480 MIPI DSI
(default window size matches; use --fullscreen on the Pi). Layout is tuned
for 800x480: compact top bar, three narrow altitude tapes, small knobs.
Single PySide6 app with two pages:

    [ PFD page ]   attitude indicator (artificial horizon) | altitude tape
    [ MAP page ]   offline MBTiles map with live track

The attitude ball is a QPainter port of your pyglet attitude_indicator.py —
same display conventions (right roll -> horizon up to the right, pitch up ->
horizon drops below the fixed aircraft symbol, upright EFIS ladder numbers),
same quaternion math (NED, ZYX). The map page reuses your MBTiles
TileWorker/MapView nearly unchanged.

ARCHITECTURE / MIGRATION NOTES
------------------------------
* All MCU data flows through ONE funnel:  LineSource -> str lines ->
  TelemetryParser -> instruments/map.  LineSource is the ONLY hardware-
  dependent piece:

      - SimLineSource     : fake telemetry in your exact printf format
                            (no hardware needed; this is the default).
      - SerialLineSource  : reads lines from USB CDC / UART (pyserial).

  Today your MCU prints over USB CDC; when you move to a Pi UART
  (/dev/serial0, /dev/ttyAMA0, ...) NOTHING changes except the port name —
  pyserial opens UART devices exactly the same way. If you later want a
  raw UART reader without pyserial, subclass LineSource and re-implement
  run() — the rest of the app won't notice.

* When you settle on the final printf format, edit ONLY the regex block in
  the "packet regexes" section below. The parser and all widgets stay.

* Encoders: two HW-040 rotary encoders on the Pi GPIO header (BCM pin map
  below) are wired through GpioEncoders -> MainWindow.on_attitude_encoder(),
  on_qnh_encoder(), cycle_trim_mode() and on_qnh_std(). Map zoom is touch
  (Zoom +/- buttons) — no third encoder. On a dev machine without gpiozero
  the app falls back to keyboard automatically:
      PageUp / PageDown      map zoom
      Ctrl+Left / Ctrl+Right attitude trim encoder (selected axis)
      Ctrl+Up / Ctrl+Down    QNH encoder (+-0.2 hPa)
  If the encoders do nothing on the Pi, run with --encoder-debug and watch
  the console + the detent counter in the status strip.

Requires: pip install PySide6 pyserial
"""

import argparse
import math
import os
import re
import sqlite3
import sys
import time
from datetime import datetime

from PySide6.QtWidgets import (
    QApplication, QWidget, QMainWindow, QGraphicsView, QGraphicsScene,
    QVBoxLayout, QHBoxLayout, QPushButton, QLabel,
    QComboBox, QStackedWidget, QSizePolicy, QListWidget, QLineEdit,
)
from PySide6.QtCore import (
    Qt, QThread, Signal, QObject, QMutex, QWaitCondition, QRectF, QPointF,
    QTimer, QElapsedTimer,
)
from PySide6.QtGui import (
    QPixmap, QPainter, QPen, QColor, QBrush, QFont, QWheelEvent,
    QMouseEvent, QPolygonF, QPainterPath, QFontMetrics, QShortcut,
    QKeySequence,
)

try:
    import serial
    import serial.tools.list_ports
    HAVE_SERIAL = True
except ImportError:          # Sim mode still works without pyserial
    HAVE_SERIAL = False

TILE = 256
MAX_CACHE = 600
MAX_TRACK_POINTS = 20000

# Performance tuning — see --fast. The Pi rasterizes QPainter on the CPU;
# antialiasing + 60 Hz full repaints of four instruments is what makes it
# laggy. Defaults: 30 Hz repaint, repaint only while values are changing.
RENDER_FAST = False              # --fast: no antialiasing
REPAINT_MS = 33                  # instrument timer period (30 Hz)

# ---- GPIO pin map (BCM numbering) — two HW-040 rotary encoders ------------
# Wiring (Pi 4 40-pin header):
#   ENC1 TRIM : CLK=GPIO5 (pin 29)  DT=GPIO6 (pin 31)  SW=GPIO13 (pin 33)
#   ENC2 QNH  : CLK=GPIO19 (pin 35) DT=GPIO16 (pin 36) SW=GPIO26 (pin 37)
#   All encoders: '+' -> 3V3 (pin 1 or 17)  NEVER 5V — Pi GPIO is not
#   5V-tolerant.  GND -> any ground pin (9/14/20/25/30/34/39).
#   gpiozero numbers pins by BCM (GPIO number), NOT by physical position.
#   RESERVED: GPIO14/15 (pins 8/10) = UART TXD/RXD for the MCU link.
ENC_TRIM_CLK, ENC_TRIM_DT, ENC_TRIM_SW = 5, 6, 13
ENC_QNH_CLK, ENC_QNH_DT, ENC_QNH_SW = 19, 16, 26


# ===========================================================================
# Quaternion math (inlined from quat_math.py — NED frame, ZYX convention)
# ===========================================================================

def quat_to_mat3(w, x, y, z):
    n = math.sqrt(w * w + x * x + y * y + z * z) or 1.0
    w, x, y, z = w / n, x / n, y / n, z / n
    return [
        [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
        [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
        [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
    ]


def quat_to_rpy_deg(q):
    """(roll, pitch, yaw) deg from (w, x, y, z); matches firmware quat_to_euler()."""
    R = quat_to_mat3(*q)
    roll = math.degrees(math.atan2(R[2][1], R[2][2]))
    pitch = math.degrees(math.asin(max(-1.0, min(1.0, -R[2][0]))))
    yaw = math.degrees(math.atan2(R[1][0], R[0][0]))
    return roll, pitch, yaw


def quat_slerp(q0, q1, t):
    """Shortest-path slerp, t in [0,1]."""
    dot = sum(a * b for a, b in zip(q0, q1))
    if dot < 0.0:
        q1 = tuple(-v for v in q1)
        dot = -dot
    if dot > 0.9995:                       # nearly equal: nlerp
        out = tuple(a + t * (b - a) for a, b in zip(q0, q1))
        n = math.sqrt(sum(v * v for v in out)) or 1.0
        return tuple(v / n for v in out)
    th = math.acos(max(-1.0, min(1.0, dot)))
    s = math.sin(th)
    a = math.sin((1 - t) * th) / s
    b = math.sin(t * th) / s
    return tuple(a * p + b * q for p, q in zip(q0, q1))


def rpy_deg_to_quat(roll_deg, pitch_deg, yaw_deg):
    """NED ZYX euler -> quaternion (used by the simulator)."""
    cr = math.cos(math.radians(roll_deg) / 2)
    sr = math.sin(math.radians(roll_deg) / 2)
    cp = math.cos(math.radians(pitch_deg) / 2)
    sp = math.sin(math.radians(pitch_deg) / 2)
    cy = math.cos(math.radians(yaw_deg) / 2)
    sy = math.sin(math.radians(yaw_deg) / 2)
    return (
        cy * cp * cr + sy * sp * sr,
        cy * cp * sr - sy * sp * cr,
        sy * cp * sr + cy * sp * cr,
        sy * cp * cr - cy * sp * sr,
    )


# ===========================================================================
# Packet regexes — EDIT THIS BLOCK when you finalize the MCU printf format
# ===========================================================================
# Current block (4 lines, closes on the A: line):
#   BARO:   0.183 m | FUSED:   0.139 m  V:  0.034 m/s | aIMU:  0.001  dt:0.0010 | BMP updates/stale/overwrite:124/0/0 | P:101173.4 P0:101175.6 Pa
#   Lat 0.0000000  Lon 0.0000000  hMSL -17000 mm  fix=0  sats=0
#   Q: 1.000  0.015 -0.025  0.011
#   A: 0.048 -0.032  1.001  0.011
NUM = r"[+-]?\d+(?:\.\d+)?"
BARO_RE = re.compile(
    r"BARO\s*:\s*(?P<baro>%s)\s*m\s*\|\s*FUSED\s*:\s*(?P<fused>%s)\s*m\s+"
    r"V\s*:\s*(?P<v>%s)\s*m/s\s*\|\s*aIMU\s*:\s*(?P<aimu>%s)\s+"
    r"dt\s*:\s*(?P<dt>%s)\s*\|\s*BMP\s+updates/stale/overwrite\s*:\s*"
    r"(?P<bmp_upd>\d+)/(?P<bmp_stale>\d+)/(?P<bmp_ovr>\d+)\s*\|\s*"
    r"P\s*:\s*(?P<p>%s)\s+P0\s*:\s*(?P<p0>%s)\s*Pa"
    % (NUM, NUM, NUM, NUM, NUM, NUM, NUM),
    re.IGNORECASE)
LATLON_RE = re.compile(
    r"Lat\s*[:=]?\s*(?P<lat>%s).*?Lon\s*[:=]?\s*(?P<lon>%s).*?"
    r"hMSL\s*[:=]?\s*(?P<hmsl>%s)\s*mm.*?fix\s*=\s*(?P<fix>\d+).*?"
    r"sats\s*=\s*(?P<sats>\d+)" % (NUM, NUM, NUM),
    re.IGNORECASE)
# NOTE: Q/A stay anchored and case-sensitive so "aIMU:" can never match A_RE.
Q_RE = re.compile(r"^\s*Q\s*[:=]?\s*(%s)\s+(%s)\s+(%s)\s+(%s)\s*$" % (NUM, NUM, NUM, NUM))
A_RE = re.compile(r"^\s*A\s*[:=]?\s*(%s)\s+(%s)\s+(%s)(?:\s+(%s))?\s*$" % (NUM, NUM, NUM, NUM))


class TelemetryParser:
    """Accumulates one telemetry block; a complete sample is emitted when the
    'A:' line closes the block. Latest Q / baro / GPS are kept as attributes
    so the instruments can update at line rate, not block rate. Blocks are
    committed regardless of GPS fix — fix=0 just means "don't plot on map"."""

    def __init__(self):
        self.reset()

    def reset(self):
        self.q = None
        self.a = None
        self.gps = None
        self.baro = None      # dict: baro, fused, v, aimu, dt, bmp_*, p, p0

    def feed(self, line):
        """Returns a complete sample dict on block close, else None.
        Dispatches on the first character — at high MCU print rates, running
        four regexes per line is what used to flood the Pi's event loop."""
        line = line.strip()
        if not line:
            return None
        c = line[0]
        if c in "Bb":
            if self._try_baro(line):
                return None
        elif c in "Ll":
            if self._try_gps(line):
                return None
        elif c == "Q":
            if self._try_q(line):
                return None
        elif c == "A":
            r = self._try_a(line)
            if r is not False:
                return r          # None (matched) or the committed sample
        return None

    def _try_baro(self, line):
        m = BARO_RE.search(line)
        if not m:
            return False
        self.baro = {
            "baro": float(m.group("baro")),
            "fused": float(m.group("fused")),
            "v": float(m.group("v")),
            "aimu": float(m.group("aimu")),
            "dt": float(m.group("dt")),
            "bmp_updates": int(m.group("bmp_upd")),
            "bmp_stale": int(m.group("bmp_stale")),
            "bmp_overwrite": int(m.group("bmp_ovr")),
            "p_pa": float(m.group("p")),
            "p0_pa": float(m.group("p0")),
        }
        return True

    def _try_gps(self, line):
        m = LATLON_RE.search(line)
        if not m:
            return False
        self.gps = {
            "lat": float(m.group("lat")),
            "lon": float(m.group("lon")),
            "hmsl_m": float(m.group("hmsl")) / 1000.0,
            "fix": int(m.group("fix")),
            "sats": int(m.group("sats")),
        }
        return True

    def _try_q(self, line):
        m = Q_RE.match(line)
        if not m:
            return False
        self.q = tuple(float(v) for v in m.groups())
        return True

    def _try_a(self, line):
        """False = no match; None = matched, no commit; dict = sample.
        State is NOT reset on commit: the display pump reads 'latest known'
        values, which must persist between blocks (the sample is a copy)."""
        m = A_RE.match(line)
        if not m:
            return False
        self.a = tuple(float(v) for v in m.groups() if v is not None)
        return {                               # A: closes the block -> commit
            "time_pc": datetime.now().strftime("%H:%M:%S.%f")[:-3],
            "q": self.q, "a": self.a,
            "gps": dict(self.gps) if self.gps else None,
            "baro": dict(self.baro) if self.baro else None,
        }


# ===========================================================================
# Data sources — the ONLY hardware-dependent layer
# ===========================================================================

class LineSource(QObject):
    """Abstract line producer. Subclasses emit raw text lines, exactly as the
    MCU prints them. Swap implementations freely; nothing upstream changes."""
    line_received = Signal(str)
    error = Signal(str)

    def start(self):
        raise NotImplementedError

    def stop(self):
        raise NotImplementedError


class SerialLineSource(LineSource):
    """USB CDC today, Pi UART tomorrow — same code, different device path."""

    def __init__(self, port, baudrate=115200):
        super().__init__()
        self.port = port
        self.baudrate = baudrate
        self._thread = None

    def start(self):
        src = self

        class _Reader(QThread):
            def run(self_):
                try:
                    ser = serial.Serial(src.port, src.baudrate, timeout=1)
                    while not self_.isInterruptionRequested():
                        line = ser.readline().decode(errors="ignore").strip()
                        if line:
                            src.line_received.emit(line)
                    ser.close()
                except Exception as exc:
                    src.error.emit(str(exc))

        self._thread = _Reader(self)
        self._thread.start()

    def stop(self):
        if self._thread:
            self._thread.requestInterruption()
            self._thread.wait(3000)
            self._thread = None


class SimLineSource(LineSource):
    """Hardware-free telemetry in the exact printf format above. Slow attitude
    sweep + a small GPS circle near the default map home, baro climbing."""

    def __init__(self, rate_hz=20.0):
        super().__init__()
        self._timer = QTimer(self)
        self._timer.setInterval(int(1000.0 / rate_hz))
        self._timer.timeout.connect(self._tick)
        self._t0 = time.monotonic()
        self._home_lon, self._home_lat = -69.93, 18.48

    def start(self):
        self._timer.start()

    def stop(self):
        self._timer.stop()

    def _tick(self):
        t = time.monotonic() - self._t0
        roll = 28.0 * math.sin(0.45 * t)
        pitch = 12.0 * math.sin(0.30 * t + 1.0)
        yaw = 45.0 * math.sin(0.08 * t)
        w, x, y, z = rpy_deg_to_quat(roll, pitch, yaw)

        ang = 0.05 * t
        lat = self._home_lat + 0.012 * math.sin(ang)
        lon = self._home_lon + 0.012 * math.cos(ang)
        fused = 120.0 + 30.0 * math.sin(0.10 * t)
        v = 30.0 * 0.10 * math.cos(0.10 * t)          # d(fused)/dt
        baro = fused + 0.05 * math.sin(3.0 * t)       # noisy raw baro
        hmsl_mm = int(fused * 1000)
        p = 101325.0 - 12.0 * baro
        n = int(t * 50)

        for line in (
            f"BARO: {baro:7.3f} m | FUSED: {fused:7.3f} m  V: {v:6.3f} m/s | "
            f"aIMU:  0.001  dt:0.0010 | BMP updates/stale/overwrite:{n}/0/0 | "
            f"P:{p:.1f} P0:101325.0 Pa",
            f"Lat {lat:.7f}  Lon {lon:.7f}  hMSL {hmsl_mm} mm  fix=3  sats=9",
            f"Q: {w:.3f} {x:.3f} {y:.3f} {z:.3f}",
            f"A: 0.048 -0.032  1.001  0.011",
        ):
            self.line_received.emit(line)


# ===========================================================================
# Attitude indicator (QPainter port of the pyglet artificial horizon)
# ===========================================================================

# Instrument colours
C_BG = QColor(20, 22, 28)
C_FACEPLATE = QColor(33, 36, 41)
C_BEZEL = QColor(77, 79, 87)
C_SKY = QColor(41, 117, 194)
C_GROUND = QColor(122, 77, 33)
C_WHITE = QColor(240, 240, 240)
C_SCALE = QColor(235, 235, 235)
C_SYMBOL = QColor(255, 214, 26)      # yellow aircraft symbol
C_WARN = QColor(255, 80, 80)

PITCH_LADDER_DEG = (-60, -50, -40, -30, -20, -10, 10, 20, 30, 40, 50, 60)
PITCH_STUB_DEG = (-5, 5)
BANK_TICKS_DEG = (-60, -45, -30, -20, -10, 0, 10, 20, 30, 45, 60)
ATT_TIMEOUT_S = 1.0                  # stale attitude -> warning overlay


def ball_to_screen(cx, cy, roll_deg, pitch_deg, ppd, lx, ly):
    """Ball-local (x right, y up) -> Qt screen coords (y down).
    screen = (cx,cy) + Rot(+roll) @ (lx, ly - pitch*ppd), y flipped for Qt."""
    r = math.radians(roll_deg)
    x = lx
    y = ly - pitch_deg * ppd
    return (cx + x * math.cos(r) - y * math.sin(r),
            cy - (x * math.sin(r) + y * math.cos(r)))


def bank_scale_pos(cx, cy, radius, bank_deg):
    """Bank tick position; 0 deg at 12 o'clock, positive bank to the right."""
    b = math.radians(bank_deg)
    return (cx + radius * math.sin(b), cy - radius * math.cos(b))


class AttitudeIndicator(QWidget):
    """Artificial horizon. Feed quaternions with set_target(); an internal
    60 Hz timer slerp-interpolates the displayed attitude toward the target
    so the ball stays smooth even at low MCU print rates."""

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setMinimumSize(240, 240)
        self.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)

        self._q_disp = (1.0, 0.0, 0.0, 0.0)     # displayed quaternion
        self._q_target = (1.0, 0.0, 0.0, 0.0)
        self._have_data = False
        self._last_rx = QElapsedTimer()
        self._trim_roll = 0.0                    # display offsets (deg)
        self._trim_pitch = 0.0

        # Pre-rendered layers (Pi performance): static faceplate, the whole
        # sky/ground ball, and the ladder numbers are rasterised ONCE and
        # just blitted+rotated per frame — no per-frame vector work.
        self._static_pm = None
        self._ball_pm = None
        self._ball_B = 0.0
        self._label_pms = {}

        self._was_stale = True                 # forces first repaint
        self._timer = QTimer(self)
        self._timer.setInterval(REPAINT_MS)
        self._timer.timeout.connect(self._animate)
        self._timer.start()

    # ---- public API ---------------------------------------------------
    def set_target(self, q):
        """New attitude sample from the parser (w, x, y, z)."""
        self._q_target = q
        if not self._have_data:
            self._q_disp = q                     # snap to first fix
            self._have_data = True
        self._last_rx.start()

    def add_trim(self, deg, axis="roll"):
        """Knob/encoder hook: nudge the selected trim axis (deg)."""
        if axis == "roll":
            self._trim_roll = max(-30.0, min(30.0, self._trim_roll + deg))
        else:
            self._trim_pitch = max(-30.0, min(30.0, self._trim_pitch + deg))
        self.update()

    def set_trim(self, axis, deg):
        """Absolute trim set (on-screen knob reports absolute positions)."""
        deg = max(-30.0, min(30.0, deg))
        if axis == "roll":
            self._trim_roll = deg
        else:
            self._trim_pitch = deg
        self.update()

    def trim(self, axis):
        return self._trim_roll if axis == "roll" else self._trim_pitch

    def attitude_deg(self):
        roll, pitch, yaw = quat_to_rpy_deg(self._q_disp)
        return roll + self._trim_roll, pitch + self._trim_pitch, yaw

    # ---- internals ----------------------------------------------------
    def _animate(self):
        # exponential approach via slerp — smooth without timestamp bookkeeping.
        # Repaint ONLY while the ball is still moving or staleness changed:
        # a settled horizon costs zero CPU (this is the main Pi lag fix).
        q_new = quat_slerp(self._q_disp, self._q_target, 0.22)
        moved = sum(abs(a - b) for a, b in zip(q_new, self._q_disp))
        self._q_disp = q_new
        stale = self._stale()
        if moved > 1e-5 or stale != self._was_stale:
            self._was_stale = stale
            self.update()

    def _stale(self):
        return (not self._have_data) or \
               (self._last_rx.isValid() and self._last_rx.elapsed() > ATT_TIMEOUT_S * 1000)

    # ---- pre-rendered layers (built once per resize) --------------------
    def resizeEvent(self, event):
        self._static_pm = None
        self._ball_pm = None
        self._label_pms = {}
        super().resizeEvent(event)

    def _build_static(self, w, h, cx, cy, R):
        """Everything that never moves: background, bezel, bank scale,
        zero-bank triangle."""
        pm = QPixmap(w, h)
        pm.fill(C_BG)
        p = QPainter(pm)
        p.setRenderHint(QPainter.Antialiasing, not RENDER_FAST)
        p.setPen(Qt.NoPen)
        p.setBrush(C_BEZEL)
        p.drawEllipse(QPointF(cx, cy), R * 1.16, R * 1.16)
        p.setBrush(C_FACEPLATE)
        p.drawEllipse(QPointF(cx, cy), R * 1.02, R * 1.02)
        r_in, r_out = R * 0.97, R * 1.10
        p.setPen(QPen(C_SCALE, 2))
        for b in BANK_TICKS_DEG:
            if b == 0:
                continue
            long = (b % 30 == 0)
            r1 = r_in if long else (r_in + r_out) / 2.0 + R * 0.02
            x1, y1 = bank_scale_pos(cx, cy, r1, b)
            x2, y2 = bank_scale_pos(cx, cy, r_out, b)
            p.drawLine(QPointF(x1, y1), QPointF(x2, y2))
        xt, yt = bank_scale_pos(cx, cy, r_out + R * 0.02, 0.0)
        s = R * 0.045
        p.setPen(Qt.NoPen)
        p.setBrush(C_SCALE)
        p.drawPolygon(QPolygonF([QPointF(xt, yt - s),
                                 QPointF(xt - s * 0.8, yt),
                                 QPointF(xt + s * 0.8, yt)]))
        p.end()
        self._static_pm = pm

    def _build_ball(self, R, ppd):
        """The whole sky/ground ball + horizon + pitch ladder, rasterised
        once in ball-local coordinates (centre = horizon, up = -y)."""
        B = R * 2.2
        side = int(2 * B) + 2
        pm = QPixmap(side, side)
        pm.fill(Qt.transparent)
        p = QPainter(pm)
        p.setRenderHint(QPainter.Antialiasing, not RENDER_FAST)
        c = side / 2.0
        p.setPen(Qt.NoPen)
        p.setBrush(C_SKY)
        p.drawRect(QRectF(0, 0, side, c))
        p.setBrush(C_GROUND)
        p.drawRect(QRectF(0, c, side, c))
        p.setPen(QPen(C_WHITE, 3))
        p.drawLine(QPointF(0, c), QPointF(side, c))
        p.setPen(QPen(C_WHITE, 2))
        for deg in PITCH_LADDER_DEG:
            half = R * (0.38 if deg % 20 == 0 else 0.28)
            y = c - deg * ppd                    # +pitch is up (smaller y)
            p.drawLine(QPointF(c - half, y), QPointF(c + half, y))
        for deg in PITCH_STUB_DEG:
            y = c - deg * ppd
            p.drawLine(QPointF(c - R * 0.13, y), QPointF(c + R * 0.13, y))
        p.end()
        self._ball_pm = pm
        self._ball_B = B

    def _label_pm(self, text, fs):
        key = (text, fs)
        pm = self._label_pms.get(key)
        if pm is None:
            f = QFont("Monospace", fs)
            rect = QFontMetrics(f).boundingRect(text)
            pm = QPixmap(rect.width() + 6, rect.height() + 4)
            pm.fill(Qt.transparent)
            pp = QPainter(pm)
            pp.setRenderHint(QPainter.TextAntialiasing, not RENDER_FAST)
            pp.setFont(f)
            pp.setPen(C_WHITE)
            pp.drawText(pm.rect(), Qt.AlignCenter, text)
            pp.end()
            self._label_pms[key] = pm
        return pm

    def paintEvent(self, _event):
        w, h = self.width(), self.height()
        cx, cy = w / 2.0, h / 2.0
        R = 0.40 * min(w, h)
        ppd = R / 45.0                           # 45 deg pitch spans the radius
        roll, pitch, _yaw = self.attitude_deg()

        if self._static_pm is None:
            self._build_static(w, h, cx, cy, R)
        if self._ball_pm is None:
            self._build_ball(R, ppd)

        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing, not RENDER_FAST)
        if not RENDER_FAST:
            p.setRenderHint(QPainter.SmoothPixmapTransform)

        # --- static layer: one blit ---
        p.drawPixmap(0, 0, self._static_pm)

        # --- ball: one rotated/translated blit, clipped to the face ---
        clip = QPainterPath()
        clip.addEllipse(QPointF(cx, cy), R, R)
        p.setClipPath(clip)
        p.save()
        p.translate(cx, cy)
        p.rotate(-roll)                    # right roll -> right side up
        p.translate(0.0, pitch * ppd)      # pitch up -> horizon drops
        B = self._ball_B
        p.drawPixmap(QPointF(-B, -B), self._ball_pm)
        p.restore()

        # --- ladder numbers: cached blits riding the ball transform ---
        fs = max(9, int(min(w, h) * 0.028))
        for deg in PITCH_LADDER_DEG:
            half = R * (0.38 if deg % 20 == 0 else 0.28)
            pm = self._label_pm(str(abs(deg)), fs)
            for sgn in (-1.0, 1.0):
                lx = (half + R * 0.10) * sgn
                sx, sy = ball_to_screen(cx, cy, roll, pitch, ppd, lx, deg * ppd)
                p.drawPixmap(QPointF(sx - pm.width() / 2, sy - pm.height() / 2), pm)
        p.setClipping(False)

        # --- roll pointer riding the ball (few polygons, cheap) ---
        p.save()
        p.translate(cx, cy)
        p.rotate(roll)                           # Qt y-down: +angle -> right
        r_tip, r_base = R * 0.97, R * 0.82
        pw = R * 0.05
        p.setPen(Qt.NoPen)
        p.setBrush(C_WHITE)
        p.drawPolygon(QPolygonF([QPointF(0.0, -r_tip),
                                 QPointF(-pw, -r_base),
                                 QPointF(pw, -r_base)]))
        p.restore()

        # --- fixed aircraft symbol ---
        p.setBrush(C_SYMBOL)
        w_out, w_in = R * 0.55, R * 0.09
        bh = R * 0.035
        for sgn in (-1.0, 1.0):
            x0, x1 = cx + sgn * w_in, cx + sgn * w_out
            p.drawRect(QRectF(min(x0, x1), cy - bh, abs(x1 - x0), 2 * bh))
        d = R * 0.045
        p.drawRect(QRectF(cx - d, cy - d, 2 * d, 2 * d))

        # --- trim readout (only when non-zero) ---
        if abs(self._trim_roll) > 0.05 or abs(self._trim_pitch) > 0.05:
            p.setPen(C_SYMBOL)
            p.setFont(QFont("Monospace", max(9, int(R * 0.075))))
            p.drawText(QRectF(cx - R, cy + R * 0.78, 2 * R, R * 0.2),
                       Qt.AlignCenter,
                       f"TRIM R {self._trim_roll:+.1f}  P {self._trim_pitch:+.1f}")

        # --- stale-data overlay ---
        if self._stale():
            p.setPen(C_WARN)
            p.setFont(QFont("Monospace", max(10, int(R * 0.11)), QFont.Bold))
            p.drawText(QRectF(cx - R, cy + R * 0.55, 2 * R, R * 0.3),
                       Qt.AlignCenter, "NO ATT DATA")
        p.end()


# ===========================================================================
# Altitude tape (shared widget: FUSED / GPS / BARO instances)
# ===========================================================================

M2FT = 3.28084                         # metres -> feet
FTMIN_PER_MS = 196.8504                # m/s -> ft/min
WINDOW_FT = 1800.0                     # total visible span of the tape
TICK_FT = 50.0                         # minor tick
LABEL_FT = 100.0                       # labelled tick


def pressure_alt_m(p_pa, p0_pa):
    """ISA hypsometric altitude (m) from measured pressure and a QNH setting.
    Verified against the MCU's own baro output (P=101173.4, P0=101175.6
    -> 0.183 m, matches the printed BARO value)."""
    if p_pa <= 0 or p0_pa <= 0:
        return 0.0
    return 44330.769 * (1.0 - (p_pa / p0_pa) ** (1.0 / 5.25588))


class AltitudeIndicator(QWidget):
    """Vertical scrolling altitude tape, displayed in FEET. set_altitude()
    takes metres (stream units); conversion happens at paint time. Title on
    top (FUSED / GPS / BARO), optional subtitle at the bottom (Kollsman
    window: QNH setting on the BARO tape). Display is smoothed."""

    def __init__(self, title="ALT ft", parent=None):
        super().__init__(parent)
        self._title = title
        self._subtitle = ""
        self.setMinimumSize(100, 240)
        self.setSizePolicy(QSizePolicy.Preferred, QSizePolicy.Expanding)
        self._alt_target = 0.0           # metres
        self._alt_disp = 0.0             # metres
        self._vsi_ms = 0.0
        self._have_vsi = False
        self._have_data = False
        self._last_rx = QElapsedTimer()

        self._was_stale = True
        self._timer = QTimer(self)
        self._timer.setInterval(REPAINT_MS)
        self._timer.timeout.connect(self._animate)
        self._timer.start()

    def set_altitude(self, alt_m, source=""):
        self._alt_target = alt_m
        if not self._have_data:
            self._alt_disp = alt_m
            self._have_data = True
        self._last_rx.start()
        # no update() here: _animate repaints only while converging

    def set_vsi(self, v_ms):
        """Vertical speed in m/s (fused estimator output); shown in ft/min."""
        if abs(v_ms - self._vsi_ms) > 0.005:   # ~1 ft/min display quantum
            self._vsi_ms = v_ms
            self.update()                  # vsi text changed: one repaint
        self._have_vsi = True

    def set_subtitle(self, text):
        if text != self._subtitle:
            self._subtitle = text
            self.update()

    def altitude(self):
        return self._alt_disp            # metres

    def _animate(self):
        # repaint only while still converging or staleness changed (Pi lag fix)
        d = 0.25 * (self._alt_target - self._alt_disp)
        self._alt_disp += d
        stale = self._stale()
        if abs(d) > 0.005 or stale != self._was_stale:
            self._was_stale = stale
            self.update()

    def _stale(self):
        return (not self._have_data) or \
               (self._last_rx.isValid() and self._last_rx.elapsed() > ATT_TIMEOUT_S * 1000)

    def paintEvent(self, _event):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing, not RENDER_FAST)
        p.fillRect(self.rect(), C_BG)

        w, h = self.width(), self.height()
        fs = max(9, int(h * 0.026))
        title_h = fs * 1.9
        sub_h = fs * 1.6
        tape_top = title_h + 2
        tape_bot = h - sub_h - 2
        tape_h = max(tape_bot - tape_top, 40)
        cy = (tape_top + tape_bot) / 2.0
        px_per_ft = tape_h / WINDOW_FT
        tape_w = w * 0.42                        # tape strip on the right half

        # --- title ---
        p.setPen(QColor(170, 170, 170))
        p.setFont(QFont("Monospace", fs, QFont.Bold))
        p.drawText(QRectF(0, 0, w, title_h), Qt.AlignCenter, self._title)

        # --- tape background ---
        p.setPen(Qt.NoPen)
        p.setBrush(QColor(30, 32, 38))
        p.drawRect(QRectF(w - tape_w, tape_top, tape_w, tape_h))

        # --- ticks & labels (window centred on displayed altitude) ---
        alt_ft = self._alt_disp * M2FT
        first = math.floor((alt_ft - WINDOW_FT / 2) / TICK_FT) * TICK_FT
        p.setFont(QFont("Monospace", max(8, fs - 2)))
        a = first
        while a <= alt_ft + WINDOW_FT / 2 + TICK_FT:
            y = cy - (a - alt_ft) * px_per_ft     # higher altitude -> up
            if tape_top - 1 < y < tape_bot + 1:
                is_label = (round(a) % round(LABEL_FT) == 0)
                tick = w - tape_w + (0 if is_label else tape_w * 0.3)
                p.setPen(QPen(C_SCALE, 2 if is_label else 1))
                p.drawLine(QPointF(tick, y), QPointF(w - 1, y))
                if is_label:
                    p.setPen(C_SCALE)
                    p.drawText(QRectF(0, y - fs * 0.8, w - tape_w - 5, fs * 1.6),
                               Qt.AlignRight | Qt.AlignVCenter, f"{a:.0f}")
            a += TICK_FT

        # --- centre readout box ---
        box_w, box_h = w * 0.86, fs * 3.0
        bx, by = (w - box_w) / 2.0, cy - box_h / 2.0
        p.setPen(QPen(C_WHITE, 2))
        p.setBrush(QColor(15, 16, 20, 230))
        p.drawRoundedRect(QRectF(bx, by, box_w, box_h), 6, 6)
        p.setPen(C_WARN if self._stale() else C_SYMBOL)
        p.setFont(QFont("Monospace", int(fs * 1.5), QFont.Bold))
        p.drawText(QRectF(bx, by, box_w, box_h), Qt.AlignCenter,
                   f"{alt_ft:6.0f}" if self._have_data else "  ---")
        # centre pointer caret on the right edge (outside the readout box)
        p.setPen(Qt.NoPen)
        p.setBrush(C_SYMBOL)
        p.drawPolygon(QPolygonF([QPointF(w - 1, cy - 7),
                                 QPointF(w - 11, cy),
                                 QPointF(w - 1, cy + 7)]))

        # --- vertical speed under the readout (ft/min) ---
        if self._have_vsi:
            v_fmin = self._vsi_ms * FTMIN_PER_MS
            arrow = "▲" if v_fmin > 10 else ("▼" if v_fmin < -10 else " ")
            p.setPen(C_SCALE if abs(v_fmin) >= 10 else QColor(150, 150, 150))
            p.setFont(QFont("Monospace", fs, QFont.Bold))
            p.drawText(QRectF(bx, by + box_h + 2, box_w, fs * 1.8),
                       Qt.AlignCenter, f"{arrow} {v_fmin:+.0f} ft/min")

        # --- subtitle (Kollsman window on the BARO tape) ---
        if self._subtitle:
            p.setPen(QColor(170, 170, 170))
            p.setFont(QFont("Monospace", max(8, fs - 1)))
            p.drawText(QRectF(0, h - sub_h, w, sub_h), Qt.AlignCenter,
                       self._subtitle)

# ===========================================================================
# Offline MBTiles map (from your MBTILES_LIVE_LOGGER, serial/CSV parts removed)
# ===========================================================================

def lonlat_to_global_px(lon, lat, z):
    n = 2 ** z
    x = (lon + 180.0) / 360.0 * TILE * n
    lat = max(min(lat, 85.05112878), -85.05112878)
    latrad = math.radians(lat)
    y = (1.0 - math.asinh(math.tan(latrad)) / math.pi) / 2.0 * TILE * n
    return x, y


def global_px_to_lonlat(x, y, z):
    n = 2 ** z
    lon = x / (TILE * n) * 360.0 - 180.0
    lat = math.degrees(math.atan(math.sinh(math.pi * (1.0 - 2.0 * y / (TILE * n)))))
    return lon, lat


class TileWorker(QThread):
    # NOTE: emits raw tile BYTES, not QPixmap. QPixmap may only be created on
    # the GUI thread — emitting one from a worker deadlocks/segfaults on some
    # platforms (eglfs / Wayland on the Pi in particular).
    tile_ready = Signal(int, int, int, bytes)
    error = Signal(str)

    MAX_PENDING = 512        # drop stale requests instead of growing forever

    def __init__(self, db_path):
        super().__init__()
        self.db_path = db_path
        self.con = None
        self.pending = []
        self.mutex = QMutex()
        self.cond = QWaitCondition()
        self.running = True

    def request(self, z, x, y):
        self.mutex.lock()
        if len(self.pending) >= self.MAX_PENDING:
            self.pending = self.pending[self.MAX_PENDING // 2:]
        self.pending.append((z, x, y))
        self.cond.wakeOne()
        self.mutex.unlock()

    def run(self):
        try:
            self.con = sqlite3.connect("file:%s?mode=ro" % self.db_path, uri=True)
        except Exception as exc:
            self.error.emit(f"cannot open map db: {exc}")
            return
        while self.running:
            self.mutex.lock()
            while self.running and not self.pending:
                self.cond.wait(self.mutex)
            batch = self.pending[:64]
            self.pending = self.pending[64:]
            self.mutex.unlock()
            for (z, x, y) in batch:
                if not self.running:
                    break
                try:
                    row = self.con.execute(
                        "SELECT tile_data FROM tiles "
                        "WHERE zoom_level=? AND tile_column=? AND tile_row=?",
                        (z, x, 2 ** z - 1 - y)).fetchone()   # MBTiles rows are TMS: flip y
                except Exception as exc:
                    self.error.emit(f"tile query failed: {exc}")
                    continue
                if row:
                    self.tile_ready.emit(z, x, y, bytes(row[0]))
        if self.con:
            self.con.close()

    def stop(self):
        self.mutex.lock()
        self.running = False
        self.cond.wakeAll()
        self.mutex.unlock()
        self.wait(2000)


class MapView(QGraphicsView):
    coords_changed = Signal(float, float)
    tile_error = Signal(str)

    def __init__(self):
        super().__init__()
        self._scene = QGraphicsScene(self)
        self.setScene(self._scene)

        self.worker = None
        self.cache = {}
        self.requested = set()

        self.z = 3
        self.min_zoom = 0
        self.max_zoom = 14
        self.bounds = None

        self.track = []
        self.latest = None

        self.setDragMode(QGraphicsView.ScrollHandDrag)
        self.setMouseTracking(True)
        self.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        self.setVerticalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        self.setBackgroundBrush(QColor(232, 232, 230))
        self._scene.setSceneRect(QRectF(0, 0, TILE << self.z, TILE << self.z))

    def set_source(self, db_path):
        con = sqlite3.connect("file:%s?mode=ro" % db_path, uri=True)
        meta = dict(con.execute("SELECT name, value FROM metadata"))
        con.close()
        self.min_zoom = int(float(meta.get("minzoom", 0)))
        self.max_zoom = int(float(meta.get("maxzoom", 14)))
        if "bounds" in meta:
            w, s, e, n = [float(v) for v in meta["bounds"].split(",")]
            self.bounds = (w, s, e, n)
        if self.worker:
            self.worker.stop()
        self.worker = TileWorker(db_path)
        self.worker.tile_ready.connect(self.on_tile)
        self.worker.error.connect(self.tile_error)
        self.worker.start()
        self.cache.clear()
        self.requested.clear()
        self.go_home()

    def on_tile(self, z, x, y, data):
        # back on the GUI thread — safe to build the QPixmap here
        pm = QPixmap()
        pm.loadFromData(data)
        if pm.isNull():              # e.g. webp tiles without a plugin
            self.tile_error.emit(f"undecodable tile at z{z} (format not supported?)")
            return
        self.cache[(z, x, y)] = pm
        self.viewport().update()

    def go_home(self):
        if self.bounds:
            w, s, e, n = self.bounds
            lon, lat = (w + e) / 2.0, (s + n) / 2.0
            self.z = self._fit_zoom(w, s, e, n)
        else:
            lon, lat = -69.9, 18.5
            self.z = 8
        self._apply_zoom()
        self.centerOn(*lonlat_to_global_px(lon, lat, self.z))
        self.viewport().update()

    def _fit_zoom(self, w, s, e, n):
        vw = max(self.width(), 800)
        vh = max(self.height(), 600)
        zx = math.log2(vw * 0.9 * 360.0 / (max(e - w, 1e-6) * TILE))
        zy = math.log2(vh * 0.9 * 360.0 / (max(n - s, 1e-6) * TILE))
        return max(self.min_zoom, min(self.max_zoom, int(min(zx, zy))))

    def set_zoom(self, z):
        z = max(self.min_zoom, min(self.max_zoom, z))
        if z != self.z:
            self.z = z
            self._apply_zoom()
            self.viewport().update()

    def _apply_zoom(self):
        world = TILE << self.z
        self._scene.setSceneRect(QRectF(0, 0, world, world))

    def wheelEvent(self, event: QWheelEvent):
        delta = event.angleDelta().y()
        if delta == 0:
            return
        old_z = self.z
        anchor = self.mapToScene(event.position().toPoint())
        self.set_zoom(old_z + (1 if delta > 0 else -1))
        if self.z != old_z:
            factor = float(2 ** (self.z - old_z))
            self.centerOn(anchor.x() * factor, anchor.y() * factor)
            self.viewport().update()

    def add_fix(self, lon, lat, follow=True):
        self.track.append((lon, lat))
        if len(self.track) > MAX_TRACK_POINTS:
            del self.track[: len(self.track) - MAX_TRACK_POINTS]
        self.latest = (lon, lat)
        if follow and self.latest:
            self.centerOn(*lonlat_to_global_px(lon, lat, self.z))
        self.viewport().update()

    def clear_track(self):
        self.track = []
        self.latest = None
        self.viewport().update()

    def fit_track(self):
        if len(self.track) < 2:
            return
        lons = [p[0] for p in self.track]
        lats = [p[1] for p in self.track]
        w, e, s, n = min(lons), max(lons), min(lats), max(lats)
        self.z = self._fit_zoom(w, s, e, n)
        self._apply_zoom()
        self.centerOn(*lonlat_to_global_px((w + e) / 2, (s + n) / 2, self.z))
        self.viewport().update()

    def drawBackground(self, painter, rect):
        z = self.z
        n = 2 ** z
        painter.fillRect(rect, QColor(232, 232, 230))
        x0 = max(int(rect.left()) // TILE, 0)
        x1 = min(int(rect.right()) // TILE, n - 1)
        y0 = max(int(rect.top()) // TILE, 0)
        y1 = min(int(rect.bottom()) // TILE, n - 1)
        for tx in range(x0, x1 + 1):
            for ty in range(y0, y1 + 1):
                pm = self.cache.get((z, tx, ty))
                if pm is not None:
                    painter.drawPixmap(tx * TILE, ty * TILE, pm)
                else:
                    painter.fillRect(tx * TILE, ty * TILE, TILE, TILE,
                                     QColor(232, 232, 230))
                    if self.worker and (z, tx, ty) not in self.requested:
                        self.requested.add((z, tx, ty))
                        self.worker.request(z, tx, ty)
        while len(self.cache) > MAX_CACHE:
            self.cache.pop(next(iter(self.cache)))

    def drawForeground(self, painter, rect):
        try:
            self._draw_overlay(painter)
        except Exception:
            pass   # never let a paint override crash Qt

    def _draw_overlay(self, painter):
        if len(self.track) >= 2:
            pen_casing = QPen(QColor(17, 24, 39, 200), 7)
            pen_line = QPen(QColor(0, 166, 255, 245), 4)
            for pen in (pen_casing, pen_line):
                pen.setCapStyle(Qt.RoundCap)
                pen.setJoinStyle(Qt.RoundJoin)
                painter.setPen(pen)
                step = max(1, len(self.track) // 4000)
                pts = self.track[::step]
                if pts[-1] != self.track[-1]:
                    pts.append(self.track[-1])
                poly = QPolygonF([QPointF(*lonlat_to_global_px(lon, lat, self.z))
                                  for lon, lat in pts])
                painter.drawPolyline(poly)
        if self.latest is not None:
            x, y = lonlat_to_global_px(*self.latest, self.z)
            painter.setPen(QPen(QColor(255, 255, 255), 2))
            painter.setBrush(QColor(239, 68, 68))
            painter.drawEllipse(QRectF(x - 7, y - 7, 14, 14))

    def mouseMoveEvent(self, event: QMouseEvent):
        sp = self.mapToScene(event.position().toPoint())
        lon, lat = global_px_to_lonlat(sp.x(), sp.y(), self.z)
        self.coords_changed.emit(lon, lat)
        super().mouseMoveEvent(event)


# ===========================================================================
# Built-in map file picker — replaces QFileDialog entirely
# ===========================================================================

class MapPicker(QWidget):
    """Minimal .mbtiles browser using only QListWidget + os.listdir.

    Both the native macOS panel AND Qt's own QFileDialog froze on the
    user's Mac (modal nested-run-loop deadlocks). This widget touches no
    platform dialog machinery, no QFileSystemModel, and runs as a normal
    non-modal window — there is nothing left that can wedge the event loop.
    Directories show as [name], .mbtiles files as plain names; double-click
    navigates/opens, or type a full path and hit Enter."""

    picked = Signal(str)

    def __init__(self, start_dir=None, parent=None):
        super().__init__(parent)
        self.setWindowTitle("Open MBTiles map")
        self.resize(560, 400)
        self.setAttribute(Qt.WA_DeleteOnClose)

        lay = QVBoxLayout(self)
        row = QHBoxLayout()
        up = QPushButton("Up")
        up.clicked.connect(self._up)
        self.path_edit = QLineEdit()
        self.path_edit.returnPressed.connect(self._goto_typed)
        row.addWidget(up)
        row.addWidget(self.path_edit, 1)
        lay.addLayout(row)

        self.list = QListWidget()
        self.list.itemDoubleClicked.connect(self._activate)
        lay.addWidget(self.list, 1)

        brow = QHBoxLayout()
        brow.addStretch(1)
        open_btn = QPushButton("Open")
        open_btn.clicked.connect(self._open_selected)
        cancel = QPushButton("Cancel")
        cancel.clicked.connect(self.close)
        brow.addWidget(open_btn)
        brow.addWidget(cancel)
        lay.addLayout(brow)

        self._dir = os.path.abspath(start_dir or os.path.expanduser("~"))
        self._refresh()

    def _refresh(self):
        self.path_edit.setText(self._dir)
        self.list.clear()
        try:
            names = os.listdir(self._dir)
        except OSError as exc:
            self.list.addItem(f"<cannot read: {exc}>")
            return
        dirs, files = [], []
        for n in names:
            if n.startswith("."):
                continue
            if os.path.isdir(os.path.join(self._dir, n)):
                dirs.append(n)
            elif n.lower().endswith(".mbtiles"):
                files.append(n)
        for n in sorted(dirs, key=str.lower):
            self.list.addItem(f"[{n}]")
        for n in sorted(files, key=str.lower):
            self.list.addItem(n)

    def _activate(self, item):
        text = item.text()
        if text.startswith("<"):
            return
        if text.startswith("[") and text.endswith("]"):
            self._dir = os.path.join(self._dir, text[1:-1])
            self._refresh()
        else:
            self.picked.emit(os.path.join(self._dir, text))
            self.close()

    def _open_selected(self):
        it = self.list.currentItem()
        if it:
            self._activate(it)

    def _up(self):
        self._dir = os.path.dirname(self._dir) or "/"
        self._refresh()

    def _goto_typed(self):
        t = os.path.expanduser(self.path_edit.text().strip())
        if os.path.isdir(t):
            self._dir = os.path.abspath(t)
            self._refresh()
        elif t.lower().endswith(".mbtiles") and os.path.isfile(t):
            self.picked.emit(t)
            self.close()


# ===========================================================================
# Main window — page switcher + source control + encoder hooks
# ===========================================================================

class GpioEncoders(QObject):
    """Two HW-040 rotary encoders via gpiozero (lgpio backend on Pi OS).

    ENC1 TRIM: rotate = trim the selected axis, push = cycle NONE/ROLL/PITCH.
    ENC2 QNH : rotate = baro setting, push = reset to standard 1013.25 hPa.

    gpiozero callbacks fire on backend threads — Qt widgets may only be
    touched from the GUI thread, so every callback just emits a Qt signal,
    which Qt queues safely onto the GUI thread.

    raw_event(tag) fires on EVERY edge, before any app logic — the status
    strip counts these, so a dead encoder (wiring/backend) is immediately
    distinguishable from an encoder whose action is a no-op (trim in NONE
    mode)."""

    att_step = Signal(int)
    trim_cycle = Signal()
    qnh_step = Signal(int)
    qnh_std = Signal()
    raw_event = Signal(str)

    def __init__(self, parent=None):
        super().__init__(parent)
        from gpiozero import RotaryEncoder, Button, Device
        # If encoders "do nothing", this line is the first thing to check:
        # a None/exotic pin factory means gpiozero found no working backend.
        print(f"[encoders] gpiozero pin factory: {Device.pin_factory}",
              file=sys.stderr)

        self.trim_enc = RotaryEncoder(ENC_TRIM_CLK, ENC_TRIM_DT,
                                      pull_up=True, max_steps=0)
        self.trim_enc.when_rotated_clockwise = \
            lambda: self._fire(self.att_step, +1, "TRIM+")
        self.trim_enc.when_rotated_counter_clockwise = \
            lambda: self._fire(self.att_step, -1, "TRIM-")
        self.trim_btn = Button(ENC_TRIM_SW, pull_up=True, bounce_time=0.05)
        self.trim_btn.when_pressed = \
            lambda: self._fire0(self.trim_cycle, "TRIM_SW")

        self.qnh_enc = RotaryEncoder(ENC_QNH_CLK, ENC_QNH_DT,
                                     pull_up=True, max_steps=0)
        self.qnh_enc.when_rotated_clockwise = \
            lambda: self._fire(self.qnh_step, +1, "QNH+")
        self.qnh_enc.when_rotated_counter_clockwise = \
            lambda: self._fire(self.qnh_step, -1, "QNH-")
        self.qnh_btn = Button(ENC_QNH_SW, pull_up=True, bounce_time=0.05)
        self.qnh_btn.when_pressed = \
            lambda: self._fire0(self.qnh_std, "QNH_SW")

    def _fire(self, sig, val, tag):
        self.raw_event.emit(tag)
        sig.emit(val)

    def _fire0(self, sig, tag):
        self.raw_event.emit(tag)
        sig.emit()

    def close(self):
        for dev in (self.trim_enc, self.trim_btn,
                    self.qnh_enc, self.qnh_btn):
            try:
                dev.close()
            except Exception:
                pass


class MainWindow(QMainWindow):
    def __init__(self, args):
        super().__init__()
        self.args = args
        self.setWindowTitle("Flight Display")
        self.resize(args.width, args.height)
        self.setAcceptDrops(True)                # drop a .mbtiles anywhere

        self.source = None
        self.parser = TelemetryParser()
        self.follow = True
        self._status_div = 0          # throttle text-label updates (Pi lag fix)

        # Display pump: handle_line only PARSES (fast); all widget work runs
        # here at REPAINT_MS. This is what keeps a high-rate MCU stream from
        # flooding the GUI event queue on the Pi (sim felt fine because it
        # emits directly on the GUI thread at only 20 Hz).
        self._latest_sample = None
        self._pending_fix = None      # (lon, lat) not yet plotted
        self._rx_lines = 0
        self._line_rate = 0.0
        self._rx_t0 = QElapsedTimer()
        self._rx_t0.start()
        self._pump = QTimer(self)
        self._pump.setInterval(REPAINT_MS)
        self._pump.timeout.connect(self._display_pump)
        self._pump.start()

        # ---- top bar ---------------------------------------------------
        bar = QHBoxLayout()
        bar.setContentsMargins(6, 4, 6, 4)
        self.btn_pfd = QPushButton("Attitude")
        self.btn_map = QPushButton("GPS Map")
        for b in (self.btn_pfd, self.btn_map):
            b.setCheckable(True)
            b.setMinimumHeight(34)               # touch-friendly
            b.setStyleSheet(
                "QPushButton{font-size:13px;padding:2px 10px;}"
                "QPushButton:checked{background:#2d6cdf;color:white;}")
        self.btn_pfd.setChecked(True)
        self.btn_pfd.clicked.connect(lambda: self._show_page(0))
        self.btn_map.clicked.connect(lambda: self._show_page(1))
        bar.addWidget(self.btn_pfd)
        bar.addWidget(self.btn_map)
        bar.addSpacing(20)

        bar.addWidget(QLabel("Source:"))
        self.src_combo = QComboBox()
        self.src_combo.addItem("Simulated telemetry", "sim")
        if HAVE_SERIAL:
            for p in serial.tools.list_ports.comports():
                self.src_combo.addItem(f"{p.device} — {p.description}", p.device)
        else:
            self.src_combo.addItem("(pyserial not installed)", "none")
        self.src_combo.setMinimumHeight(30)
        bar.addWidget(self.src_combo, 1)

        bar.addWidget(QLabel("Baud:"))
        self.baud_combo = QComboBox()
        self.baud_combo.setEditable(True)
        self.baud_combo.addItems(["9600", "38400", "57600", "115200",
                                  "230400", "460800", "921600"])
        self.baud_combo.setCurrentText(str(args.baud))
        self.baud_combo.setMinimumHeight(30)
        bar.addWidget(self.baud_combo)

        self.btn_connect = QPushButton("Connect")
        self.btn_connect.setMinimumHeight(34)
        self.btn_connect.clicked.connect(self.toggle_connect)
        bar.addWidget(self.btn_connect)

        self.status = QLabel("idle")
        bar.addWidget(self.status)

        # ---- PFD page --------------------------------------------------
        pfd = QWidget()
        pfd_l = QVBoxLayout(pfd)
        pfd_l.setContentsMargins(6, 0, 6, 0)

        inst_row = QHBoxLayout()
        self.attitude = AttitudeIndicator()
        self.alt_ind = AltitudeIndicator("ALT ft FUSED")
        self.alt_gps = AltitudeIndicator("ALT ft GPS")
        self.alt_baro = AltitudeIndicator("ALT ft BARO")
        inst_row.addWidget(self.attitude, 3)
        inst_row.addWidget(self.alt_ind, 1)
        inst_row.addWidget(self.alt_gps, 1)
        inst_row.addWidget(self.alt_baro, 1)
        pfd_l.addLayout(inst_row, 1)

        # ---- encoder status strip (physical HW-040 encoders drive these) --
        # TRIM encoder: rotate = trim selected axis, push = cycle mode.
        # QNH encoder: rotate = baro setting (Kollsman), push = std 1013.25.
        # Map zoom = touch buttons (no third encoder). MODE button stays as
        # a touch fallback + mode indicator; the right-hand label counts raw
        # encoder detents so dead wiring is obvious at a glance.
        ctrl = QHBoxLayout()
        self.trim_mode = "NONE"
        self.trim_modes = ["NONE", "ROLL", "PITCH"]

        self.mode_btn = QPushButton("MODE: NONE")
        self.mode_btn.setMinimumHeight(30)
        self.mode_btn.setStyleSheet(
            "QPushButton{font-size:12px;padding:2px 10px;}")
        self.mode_btn.clicked.connect(self.cycle_trim_mode)
        ctrl.addWidget(self.mode_btn)

        self.trim_label = QLabel("Trim R +0.0  P +0.0")
        self.trim_label.setStyleSheet("font-family:Monospace;font-size:11px;")
        ctrl.addWidget(self.trim_label)
        ctrl.addStretch(1)

        # QNH state (driven by the QNH encoder; label = Kollsman window)
        self.qnh_pa = 101325.0                 # Pa
        self._qnh_touched = False
        self._last_p_pa = None                 # latest streamed pressure

        ctrl.addWidget(QLabel("BARO set:"))
        self.qnh_label = QLabel("QNH 1013.25 hPa")
        self.qnh_label.setStyleSheet(
            "font-family:Monospace;font-size:12px;color:#ffaa3c;")
        ctrl.addWidget(self.qnh_label)
        self.enc_label = QLabel("")
        self.enc_label.setStyleSheet(
            "font-family:Monospace;font-size:10px;color:#888;")
        ctrl.addWidget(self.enc_label)
        pfd_l.addLayout(ctrl)

        # ---- map page --------------------------------------------------
        map_page = QWidget()
        map_l = QVBoxLayout(map_page)
        map_l.setContentsMargins(6, 0, 6, 0)
        mrow = QHBoxLayout()
        for text, fn in (
            ("Open Map...", self.on_open_map),
            ("Zoom +", lambda: self.map.set_zoom(self.map.z + 1)),
            ("Zoom -", lambda: self.map.set_zoom(self.map.z - 1)),
            ("Home", self.map_home),
            ("Fit Track", lambda: self.map.fit_track()),
            ("Clear", lambda: self.map.clear_track()),
        ):
            b = QPushButton(text)
            b.setMinimumHeight(30)
            b.setStyleSheet("font-size:11px;padding:1px 6px;")
            b.clicked.connect(fn)
            mrow.addWidget(b)
        self.follow_btn = QPushButton("Follow: ON")
        self.follow_btn.setMinimumHeight(30)
        self.follow_btn.clicked.connect(self._toggle_follow)
        mrow.addWidget(self.follow_btn)
        mrow.addStretch(1)
        map_l.addLayout(mrow)
        self.map = MapView()
        self.map.coords_changed.connect(self.on_coords)
        self.map.tile_error.connect(lambda m: self.status.setText(f"map: {m}"))
        map_l.addWidget(self.map, 1)
        self.fix_label = QLabel("Latest fix: --")
        map_l.addWidget(self.fix_label)

        # ---- stacked pages ----------------------------------------------
        self.stack = QStackedWidget()
        self.stack.addWidget(pfd)
        self.stack.addWidget(map_page)

        central = QWidget()
        v = QVBoxLayout(central)
        v.setContentsMargins(0, 0, 0, 0)
        v.addLayout(bar)
        v.addWidget(self.stack, 1)
        self.setCentralWidget(central)

        # ---- PFD status strip -------------------------------------------
        self.pfd_status = QLabel("waiting for data")
        self.pfd_status.setStyleSheet("font-family:Monospace;padding:2px 8px;")
        v.addWidget(self.pfd_status)

        # ---- encoder stand-ins (keyboard) -------------------------------
        QShortcut(QKeySequence("PgUp"), self,
                  activated=lambda: self.on_zoom_encoder(+1))
        QShortcut(QKeySequence("PgDown"), self,
                  activated=lambda: self.on_zoom_encoder(-1))
        QShortcut(QKeySequence("Ctrl+Right"), self,
                  activated=lambda: self.on_attitude_encoder(+1))
        QShortcut(QKeySequence("Ctrl+Left"), self,
                  activated=lambda: self.on_attitude_encoder(-1))
        QShortcut(QKeySequence("Ctrl+Up"), self,
                  activated=lambda: self.on_qnh_encoder(+1))
        QShortcut(QKeySequence("Ctrl+Down"), self,
                  activated=lambda: self.on_qnh_encoder(-1))

        # ---- physical encoders (2x HW-040 on GPIO) ---------------------
        self.encoders = None
        self._enc_debug = args.encoder_debug
        self._enc_counts = {"TRIM": 0, "QNH": 0}
        if args.no_encoders:
            self.enc_label.setText("encoders: keyboard")
        else:
            try:
                self.encoders = GpioEncoders(self)
                self.encoders.att_step.connect(self.on_attitude_encoder)
                self.encoders.trim_cycle.connect(self.cycle_trim_mode)
                self.encoders.qnh_step.connect(self.on_qnh_encoder)
                self.encoders.qnh_std.connect(self.on_qnh_std)
                self.encoders.raw_event.connect(self._on_enc_raw)
                self._update_enc_label()
            except Exception as e:
                # no gpiozero / no pin backend / not a Pi -> keyboard.
                # Make the failure LOUD: silent fallback hid this before.
                print(f"[encoders] GPIO unavailable: {type(e).__name__}: {e}",
                      file=sys.stderr)
                print("[encoders] check: venv active? 'pip install gpiozero "
                      "lgpio' done in THAT venv? run with --encoder-debug",
                      file=sys.stderr)
                self.enc_label.setText(f"encoders: OFF ({type(e).__name__})")
                self.enc_label.setToolTip(str(e))

        if args.map:
            self.load_map(args.map)

        if args.sim:
            idx = self.src_combo.findData("sim")
            if idx >= 0:
                self.src_combo.setCurrentIndex(idx)
            self.toggle_connect()

    # ---- pages ---------------------------------------------------------
    def _show_page(self, i):
        self.stack.setCurrentIndex(i)
        self.btn_pfd.setChecked(i == 0)
        self.btn_map.setChecked(i == 1)

    def map_home(self):
        self.map.go_home()

    def _toggle_follow(self):
        self.follow = not self.follow
        self.follow_btn.setText("Follow: ON" if self.follow else "Follow: OFF")

    # ---- ENCODER HOOKS ---------------------------------------------------
    # Physical HW-040 encoders are wired in GpioEncoders (BCM pin map at the
    # top of the file). These methods are the single entry point — GPIO
    # signals and keyboard fallbacks both land here. Step sizes:
    #   trim 0.5 deg/detent | QNH 0.2 hPa/detent | zoom 1 level/detent
    def on_zoom_encoder(self, steps):
        """Zoom-encoder detents -> map zoom (only meaningful on the map page)."""
        if self.stack.currentIndex() == 1:
            self.map.set_zoom(self.map.z + steps)

    def on_attitude_encoder(self, steps):
        """Trim-encoder detents -> trim on the SELECTED axis.
        Does nothing while the mode is NONE (encoder push cycles modes) —
        flash the MODE button so a live encoder in NONE mode is obvious."""
        if self.trim_mode == "NONE":
            self.mode_btn.setText("PUSH ENC TO ARM")
            QTimer.singleShot(800, lambda: self.mode_btn.setText(
                f"MODE: {self.trim_mode}"))
            return
        axis = self.trim_mode.lower()
        self.attitude.add_trim(steps * 0.5, axis)
        self._sync_trim_ui()

    def _on_enc_raw(self, tag):
        """Every physical encoder edge lands here first: live detent counter
        in the status strip + optional console trace (--encoder-debug).
        If you turn an encoder and THIS doesn't move, the problem is
        wiring/backend, not app logic."""
        key = tag.rstrip("+-").split("_")[0]   # TRIM+ / TRIM_SW -> TRIM
        self._enc_counts[key] = self._enc_counts.get(key, 0) + 1
        self._update_enc_label()
        if self._enc_debug:
            print(f"[encoders] {tag}  counts={self._enc_counts}",
                  file=sys.stderr)

    def _update_enc_label(self):
        self.enc_label.setText(
            "enc T:%d Q:%d" % (self._enc_counts.get("TRIM", 0),
                               self._enc_counts.get("QNH", 0)))

    # ---- trim control helpers ------------------------------------------
    def cycle_trim_mode(self):
        """Encoder push-switch / on-screen button: NONE -> ROLL -> PITCH -> NONE."""
        idx = (self.trim_modes.index(self.trim_mode) + 1) % len(self.trim_modes)
        self.trim_mode = self.trim_modes[idx]
        self.mode_btn.setText(f"MODE: {self.trim_mode}")
        self._sync_trim_ui()

    def _sync_trim_ui(self):
        r = self.attitude.trim("roll")
        p = self.attitude.trim("pitch")
        self.trim_label.setText(f"Trim R {r:+.1f}  P {p:+.1f}")

    # ---- QNH helpers ---------------------------------------------------
    def on_qnh_encoder(self, steps):
        """QNH-encoder detents -> +-0.2 hPa per detent."""
        self.qnh_pa = max(95000.0, min(105000.0, self.qnh_pa + steps * 20.0))
        self._qnh_touched = True
        self._update_baro_alt()

    def on_qnh_std(self):
        """QNH encoder push -> standard atmosphere 1013.25 hPa."""
        self.qnh_pa = 101325.0
        self._qnh_touched = True
        self._update_baro_alt()

    def _update_baro_alt(self):
        """Recompute the BARO tape from the latest streamed P with the
        current QNH setting (Kollsman behaviour)."""
        self.qnh_label.setText(f"QNH {self.qnh_pa / 100.0:.2f} hPa")
        self.alt_baro.set_subtitle(f"QNH {self.qnh_pa / 100.0:.2f} hPa")
        if self._last_p_pa is not None:
            h_m = pressure_alt_m(self._last_p_pa, self.qnh_pa)
            self.alt_baro.set_altitude(h_m)

    # ---- source control --------------------------------------------------
    def toggle_connect(self):
        if self.source:
            self.source.stop()
            self.source = None
            self.btn_connect.setText("Connect")
            self.status.setText("disconnected")
            return

        kind = self.src_combo.currentData()
        if kind == "sim":
            self.source = SimLineSource(rate_hz=20.0)
        elif kind and kind != "none":
            if not HAVE_SERIAL:
                self.status.setText("pyserial is not installed")
                return
            try:
                baud = int(self.baud_combo.currentText().strip())
            except ValueError:
                self.status.setText("enter a numeric baud rate")
                return
            self.source = SerialLineSource(kind, baud)
        else:
            return

        self.parser.reset()
        self.source.line_received.connect(self.handle_line)
        self.source.error.connect(self.on_source_error)
        self.source.start()
        self.btn_connect.setText("Disconnect")
        self.status.setText("connected" if kind != "sim" else "simulating")

    # ---- data path ---------------------------------------------------------
    # ---- data path -------------------------------------------------------
    def handle_line(self, line):
        """Serial hot path: parse ONLY. Runs once per queued line from the
        reader thread — must stay cheap so the event queue can never back up.
        All widget updates happen in _display_pump at REPAINT_MS."""
        self._rx_lines += 1
        sample = self.parser.feed(line)
        if sample is not None:
            self._latest_sample = sample
            gps = sample["gps"]
            if gps is not None and gps["fix"] > 0:
                self._pending_fix = (gps["lon"], gps["lat"])

    def _display_pump(self):
        p = self.parser

        # attitude + altitude at pump rate (max ~30 Hz regardless of line rate)
        if p.q:
            self.attitude.set_target(p.q)
        if p.baro is not None:
            b = p.baro
            self.alt_ind.set_altitude(b["fused"])
            self.alt_ind.set_vsi(b["v"])
            self._last_p_pa = b["p_pa"]
            # until the user touches the QNH encoder, follow the MCU's own P0
            if not self._qnh_touched and b["p0_pa"] > 0 \
                    and abs(self.qnh_pa - b["p0_pa"]) > 0.5:
                self.qnh_pa = b["p0_pa"]
            self._update_baro_alt()
        if p.gps is not None:
            self.alt_gps.set_altitude(p.gps["hmsl_m"])

        # live line-rate diagnostic
        el = self._rx_t0.elapsed()
        if el >= 1000:
            self._line_rate = self._rx_lines * 1000.0 / el
            self._rx_lines = 0
            self._rx_t0.start()

        # map track: latest fix only, once per pump
        if self._pending_fix is not None:
            self.map.add_fix(*self._pending_fix, follow=self.follow)
            self._pending_fix = None

        # text labels at ~10 Hz (every 3rd pump) — QLabel.setText relayouts
        self._status_div = (self._status_div + 1) % 3
        if self._status_div != 0:
            return
        sample = self._latest_sample
        if sample is None:
            return
        gps = sample["gps"]
        roll, pitch, yaw = self.attitude.attitude_deg()
        alt_ft = self.alt_ind.altitude() * M2FT
        vsi_txt = (f"VS {self.alt_ind._vsi_ms * FTMIN_PER_MS:+5.0f} ft/min"
                   if self.alt_ind._have_vsi else "")
        if gps is not None:
            self.fix_label.setText(
                "Latest fix: %s | %.7f, %.7f | hMSL %.0f ft | fix=%d sats=%d"
                % (sample["time_pc"], gps["lat"], gps["lon"],
                   gps["hmsl_m"] * M2FT, gps["fix"], gps["sats"]))
            gps_txt = "fix=%d sats=%d" % (gps["fix"], gps["sats"])
        else:
            self.fix_label.setText("Latest fix: -- (no GPS line yet)")
            gps_txt = "no gps"
        self.pfd_status.setText(
            f"Roll {roll:+6.1f}  Pitch {pitch:+6.1f}  Yaw {yaw:+6.1f}  |  "
            f"ALT {alt_ft:6.0f} ft  {vsi_txt}  |  {gps_txt}  |  "
            f"{self._line_rate:.0f} l/s")

    def on_source_error(self, message):
        self.status.setText(f"error: {message}")
        if self.source:
            self.source.stop()
            self.source = None
            self.btn_connect.setText("Connect")

    # ---- map ---------------------------------------------------------------
    def on_open_map(self):
        # Built-in picker (see MapPicker docstring) — QFileDialog is gone
        # from this app; both its modal and non-modal forms froze on macOS.
        start_dir = os.path.expanduser("~/Desktop/QGIS_CROP")
        if not os.path.isdir(start_dir):
            start_dir = os.path.expanduser("~")
        print(f"[map] opening picker at {start_dir}", file=sys.stderr)
        self._picker = MapPicker(start_dir)
        self._picker.picked.connect(self.load_map)
        self._picker.show()

    def load_map(self, path):
        """Single entry point for loading a map: picker, drag&drop, CLI."""
        if not path:
            return
        print(f"[map] loading {path}", file=sys.stderr)
        QApplication.setOverrideCursor(Qt.WaitCursor)   # metadata read may take a moment on SD
        try:
            self.map.set_source(path)
            print(f"[map] loaded ok (z{self.map.z})", file=sys.stderr)
            self.status.setText(f"map: {os.path.basename(path)} (z{self.map.z})")
        except Exception as e:
            # status bar instead of a modal QMessageBox — same nested-loop
            # freeze risk on macOS, and less annoying on a touchscreen
            self.status.setText(f"map open failed: {e}")
            print(f"[map] open failed: {e}", file=sys.stderr)
        finally:
            QApplication.restoreOverrideCursor()

    # ---- drag & drop: drop a .mbtiles anywhere on the window -------------
    def dragEnterEvent(self, event):
        if any(u.toLocalFile().lower().endswith(".mbtiles")
               for u in event.mimeData().urls()):
            event.acceptProposedAction()

    def dropEvent(self, event):
        for u in event.mimeData().urls():
            p = u.toLocalFile()
            if p.lower().endswith(".mbtiles"):
                self._show_page(1)
                self.load_map(p)
                break

    def on_coords(self, lon, lat):
        base = self.fix_label.text()
        if " | cursor:" in base:
            base = base.split(" | cursor:")[0]
        self.fix_label.setText("%s | cursor: %.5f, %.5f | z%d"
                               % (base, lat, lon, self.map.z))

    def closeEvent(self, event):
        if self.source:
            self.source.stop()
            self.source = None
        if self.encoders:
            self.encoders.close()
            self.encoders = None
        if self.map.worker:
            self.map.worker.stop()
        event.accept()


# ===========================================================================
# CLI
# ===========================================================================

def main(argv=None):
    ap = argparse.ArgumentParser(description="Flight display template (Pi 7\")")
    ap.add_argument("--sim", action="store_true",
                    help="connect the simulator at startup (default source anyway)")
    ap.add_argument("--port", help="preselect serial port (USB CDC or UART)")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--map", help="path to .mbtiles to load at startup")
    ap.add_argument("--width", type=int, default=800)
    ap.add_argument("--height", type=int, default=480)
    ap.add_argument("--fullscreen", action="store_true",
                    help="fullscreen (use on the Pi)")
    ap.add_argument("--fast", action="store_true",
                    help="disable antialiasing (use on the Pi if laggy)")
    ap.add_argument("--no-encoders", action="store_true",
                    help="don't touch GPIO even if gpiozero is installed")
    ap.add_argument("--encoder-debug", action="store_true",
                    help="print every physical encoder event to the console")
    ap.add_argument("--demo-seconds", type=float, default=0,
                    help="auto-quit after N seconds (smoke testing)")
    args = ap.parse_args(argv)

    global RENDER_FAST
    RENDER_FAST = args.fast

    app = QApplication(sys.argv)
    win = MainWindow(args)
    if args.port:
        idx = win.src_combo.findData(args.port)
        if idx >= 0:
            win.src_combo.setCurrentIndex(idx)
    if args.fullscreen:
        win.showFullScreen()
    else:
        win.show()
    if args.demo_seconds > 0:
        QTimer.singleShot(int(args.demo_seconds * 1000), app.quit)
    return app.exec()


if __name__ == "__main__":
    sys.exit(main())
