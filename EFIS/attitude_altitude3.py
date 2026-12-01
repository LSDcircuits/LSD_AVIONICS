#!/usr/bin/env python3
"""Compact flight display: attitude + GPS/BARO altitude.

Map and fused-altitude display are removed. The parser still accepts the
existing MCU text stream; only Q, GPS hMSL/fix/sats, and BARO P/P0 are used.
BARO altitude is calculated from pressure using the adjustable QNH setting.

Requires: PySide6. pyserial is needed only for a hardware serial source.
On the Pi, gpiozero + lgpio are needed for the two HW-040 encoders.
"""

import argparse
import math
import re
import sys
import time
import traceback

from PySide6.QtCore import (QElapsedTimer, QObject, QPointF, QRectF, Qt,
                            QThread, QTimer, Signal)
from PySide6.QtGui import (QColor, QFont, QKeySequence, QPainter,
                           QPainterPath, QPen, QPolygonF, QShortcut)
from PySide6.QtWidgets import (QApplication, QComboBox, QHBoxLayout, QLabel,
                               QMainWindow, QPushButton, QSizePolicy,
                               QVBoxLayout, QWidget)

try:
    import serial
    import serial.tools.list_ports
    HAVE_SERIAL = True
except ImportError:
    HAVE_SERIAL = False

RENDER_FAST = False
REPAINT_MS = 33
STALE_MS = 1000
TRIM_PINS = (5, 6, 13)       # BCM: CLK, DT, SW
QNH_PINS = (19, 16, 26)      # BCM: CLK, DT, SW
TRIM_LIMIT_DEG = 180.0
MOUNT_PITCH_TRIM_DEG = -90.0  # IMU is mounted 90° nose-up relative to panel


def quat_to_rpy_deg(q):
    w, x, y, z = q
    n = math.sqrt(w*w + x*x + y*y + z*z) or 1.0
    w, x, y, z = w/n, x/n, y/n, z/n
    r00 = 1 - 2*(y*y + z*z)
    r10 = 2*(x*y + w*z)
    r20 = 2*(x*z - w*y)
    r21 = 2*(y*z + w*x)
    r22 = 1 - 2*(x*x + y*y)
    return (math.degrees(math.atan2(r21, r22)),
            math.degrees(math.asin(max(-1.0, min(1.0, -r20)))),
            math.degrees(math.atan2(r10, r00)))


def quat_slerp(q0, q1, t):
    dot = sum(a*b for a, b in zip(q0, q1))
    if dot < 0:
        q1 = tuple(-v for v in q1)
        dot = -dot
    if dot > 0.9995:
        q = tuple(a + t*(b-a) for a, b in zip(q0, q1))
        n = math.sqrt(sum(v*v for v in q)) or 1.0
        return tuple(v/n for v in q)
    th = math.acos(max(-1.0, min(1.0, dot)))
    s = math.sin(th)
    a, b = math.sin((1-t)*th)/s, math.sin(t*th)/s
    return tuple(a*x + b*y for x, y in zip(q0, q1))


def rpy_deg_to_quat(roll, pitch, yaw):
    cr, sr = (math.cos(math.radians(roll)/2), math.sin(math.radians(roll)/2))
    cp, sp = (math.cos(math.radians(pitch)/2), math.sin(math.radians(pitch)/2))
    cy, sy = (math.cos(math.radians(yaw)/2), math.sin(math.radians(yaw)/2))
    return (cy*cp*cr + sy*sp*sr, cy*cp*sr - sy*sp*cr,
            sy*cp*sr + cy*sp*cr, sy*cp*cr - cy*sp*sr)


NUM = r"[+-]?\d+(?:\.\d+)?"
Q_RE = re.compile(r"^\s*Q\s*[:=]?\s*(%s)\s+(%s)\s+(%s)\s+(%s)\s*$"
                  % (NUM, NUM, NUM, NUM))
GPS_RE = re.compile(r"Lat\s*[:=]?\s*(?P<lat>%s).*?Lon\s*[:=]?\s*(?P<lon>%s).*?"
                    r"hMSL\s*[:=]?\s*(?P<hmsl>%s)\s*mm.*?fix\s*=\s*(?P<fix>\d+).*?"
                    r"sats\s*=\s*(?P<sats>\d+)" % (NUM, NUM, NUM), re.I)
BARO_RE = re.compile(r"\bP\s*:\s*(?P<p>%s)\s+P0\s*:\s*(?P<p0>%s)\s*Pa"
                     % (NUM, NUM), re.I)


class TelemetryParser:
    def __init__(self):
        self.q = None
        self.gps = None
        self.pressure_pa = None
        self.qnh_hint_pa = None

    def feed(self, line):
        line = line.strip()
        if not line:
            return None
        if line[0] == "Q":
            m = Q_RE.match(line)
            if m:
                self.q = tuple(map(float, m.groups()))
                return "attitude"
        elif line[0] in "Ll":
            m = GPS_RE.search(line)
            if m:
                self.gps = {"lat": float(m["lat"]), "lon": float(m["lon"]),
                            "alt_m": float(m["hmsl"])/1000.0,
                            "fix": int(m["fix"]), "sats": int(m["sats"])}
                return "gps"
        elif line[0] in "Bb":
            m = BARO_RE.search(line)
            if m:
                self.pressure_pa = float(m["p"])
                self.qnh_hint_pa = float(m["p0"])
                return "baro"
        return None


class SerialReader(QThread):
    line_received = Signal(str)
    error = Signal(str)

    def __init__(self, port, baud):
        super().__init__()
        self.port, self.baud = port, baud

    def run(self):
        try:
            with serial.Serial(self.port, self.baud, timeout=1) as port:
                while not self.isInterruptionRequested():
                    line = port.readline().decode(errors="ignore").strip()
                    if line:
                        self.line_received.emit(line)
        except Exception as exc:
            self.error.emit(str(exc))

    def stop(self):
        self.requestInterruption()
        self.wait(3000)


class SimSource(QObject):
    line_received = Signal(str)
    error = Signal(str)

    def __init__(self, rate_hz=20):
        super().__init__()
        self.t0 = time.monotonic()
        self.timer = QTimer(self)
        self.timer.setInterval(round(1000/rate_hz))
        self.timer.timeout.connect(self.tick)

    def start(self):
        self.timer.start()

    def stop(self):
        self.timer.stop()

    def tick(self):
        t = time.monotonic() - self.t0
        roll = 28*math.sin(0.45*t)
        pitch = 12*math.sin(0.30*t + 1.0)
        yaw = 45*math.sin(0.08*t)
        q = rpy_deg_to_quat(roll, pitch, yaw)
        baro_m = 120 + 30*math.sin(0.10*t)
        gps_m = baro_m + 8
        p0 = 101325.0
        pressure = p0 * (1 - baro_m/44330.769)**5.25588
        for line in (
            f"BARO: {baro_m:7.3f} m | FUSED: {baro_m:7.3f} m  V: 0.000 m/s | "
            f"aIMU: 0.001 dt:0.0010 | BMP updates/stale/overwrite:{int(t*50)}/0/0 | "
            f"P:{pressure:.1f} P0:{p0:.1f} Pa",
            f"Lat 18.4800000 Lon -69.9300000 hMSL {round(gps_m*1000)} mm fix=3 sats=9",
            f"Q: {q[0]:.3f} {q[1]:.3f} {q[2]:.3f} {q[3]:.3f}",
            "A: 0.048 -0.032 1.001 0.011",
        ):
            self.line_received.emit(line)


BG = QColor(20, 22, 28)
FACE = QColor(33, 36, 41)
BEZEL = QColor(77, 79, 87)
SKY = QColor(41, 117, 194)
GROUND = QColor(122, 77, 33)
WHITE = QColor(240, 240, 240)
YELLOW = QColor(255, 214, 26)
RED = QColor(255, 80, 80)
PITCH_LINES = (-60, -50, -40, -30, -20, -10, -5, 5, 10, 20, 30, 40, 50, 60)
BANK_TICKS = (-60, -45, -30, -20, -10, 0, 10, 20, 30, 45, 60)


def bank_pos(cx, cy, r, deg):
    a = math.radians(deg)
    return cx + r*math.sin(a), cy - r*math.cos(a)


def ball_to_screen(cx, cy, roll, pitch, ppd, x, y_up):
    a = math.radians(roll)
    y = y_up - pitch*ppd
    return cx + x*math.cos(a) - y*math.sin(a), cy - (x*math.sin(a) + y*math.cos(a))


class AttitudeIndicator(QWidget):
    def __init__(self):
        super().__init__()
        self.setMinimumSize(240, 240)
        self.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
        self.q_display = self.q_target = (1.0, 0.0, 0.0, 0.0)
        self.trim_roll = 0.0
        self.trim_pitch = MOUNT_PITCH_TRIM_DEG
        self.have_data = False
        self.last_rx = QElapsedTimer()
        self.was_stale = None
        self.timer = QTimer(self)
        self.timer.setInterval(REPAINT_MS)
        self.timer.timeout.connect(self.animate)
        self.timer.start()

    def set_target(self, q):
        self.q_target = q
        if not self.have_data:
            self.q_display = q
            self.have_data = True
        self.last_rx.restart()

    def add_trim(self, degrees, axis):
        if axis == "roll":
            self.trim_roll = max(-TRIM_LIMIT_DEG,
                                 min(TRIM_LIMIT_DEG, self.trim_roll + degrees))
        else:
            self.trim_pitch = max(-TRIM_LIMIT_DEG,
                                  min(TRIM_LIMIT_DEG, self.trim_pitch + degrees))
        self.update()

    def trim(self, axis):
        return self.trim_roll if axis == "roll" else self.trim_pitch

    def attitude_deg(self):
        r, p, y = quat_to_rpy_deg(self.q_display)
        return r + self.trim_roll, p + self.trim_pitch, y

    def animate(self):
        old = self.q_display
        self.q_display = quat_slerp(self.q_display, self.q_target, 0.22)
        moved = sum(abs(a-b) for a, b in zip(old, self.q_display)) > 1e-5
        stale = self.stale()
        if moved or stale != self.was_stale:
            self.was_stale = stale
            self.update()

    def stale(self):
        return not self.have_data or self.last_rx.elapsed() > STALE_MS

    def paintEvent(self, _event):
        w, h = self.width(), self.height()
        cx, cy = w/2, h/2
        r = 0.40 * min(w, h)
        ppd = r/45
        roll, pitch, _ = self.attitude_deg()
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing, not RENDER_FAST)
        p.fillRect(self.rect(), BG)
        p.setPen(Qt.NoPen)
        p.setBrush(BEZEL)
        p.drawEllipse(QPointF(cx, cy), r*1.16, r*1.16)
        p.setBrush(FACE)
        p.drawEllipse(QPointF(cx, cy), r*1.03, r*1.03)

        clip = QPainterPath()
        clip.addEllipse(QPointF(cx, cy), r, r)
        p.save()
        p.setClipPath(clip)
        p.save()
        p.translate(cx, cy)
        p.rotate(-roll)
        p.translate(0, pitch*ppd)
        ext = r*2.5
        p.setBrush(SKY)
        p.drawRect(QRectF(-ext, -ext, 2*ext, ext))
        p.setBrush(GROUND)
        p.drawRect(QRectF(-ext, 0, 2*ext, ext))
        p.setPen(QPen(WHITE, 3))
        p.drawLine(QPointF(-ext, 0), QPointF(ext, 0))
        p.setPen(QPen(WHITE, 2))
        for deg in PITCH_LINES:
            half = r*(0.13 if abs(deg) == 5 else (0.38 if deg % 20 == 0 else 0.28))
            y = -deg*ppd
            p.drawLine(QPointF(-half, y), QPointF(half, y))
        p.restore()

        fs = max(9, round(min(w, h)*0.028))
        p.setFont(QFont("Monospace", fs))
        p.setPen(WHITE)
        for deg in PITCH_LINES:
            if abs(deg) == 5:
                continue
            half = r*(0.38 if deg % 20 == 0 else 0.28)
            for side in (-1, 1):
                sx, sy = ball_to_screen(cx, cy, roll, pitch, ppd,
                                        side*(half+r*0.10), deg*ppd)
                p.drawText(QRectF(sx-24, sy-fs*0.7, 48, fs*1.4),
                           Qt.AlignCenter, str(abs(deg)))
        p.restore()

        p.setPen(QPen(WHITE, 2))
        for bank in BANK_TICKS:
            if bank == 0:
                continue
            inner = r*0.97 if bank % 30 == 0 else r*1.03
            p.drawLine(QPointF(*bank_pos(cx, cy, inner, bank)),
                       QPointF(*bank_pos(cx, cy, r*1.10, bank)))
        x, y = bank_pos(cx, cy, r*1.12, 0)
        s = r*0.045
        p.setPen(Qt.NoPen)
        p.setBrush(WHITE)
        p.drawPolygon(QPolygonF([QPointF(x, y-s), QPointF(x-s*.8, y),
                                 QPointF(x+s*.8, y)]))

        p.save()
        p.translate(cx, cy)
        p.rotate(roll)
        p.setBrush(WHITE)
        p.drawPolygon(QPolygonF([QPointF(0, -r*.97), QPointF(-r*.05, -r*.82),
                                 QPointF(r*.05, -r*.82)]))
        p.restore()
        p.setBrush(YELLOW)
        for side in (-1, 1):
            x0, x1 = cx+side*r*.09, cx+side*r*.55
            p.drawRect(QRectF(min(x0, x1), cy-r*.035, abs(x1-x0), r*.07))
        d = r*.045
        p.drawRect(QRectF(cx-d, cy-d, 2*d, 2*d))

        if abs(self.trim_roll) > .05 or abs(self.trim_pitch) > .05:
            p.setPen(YELLOW)
            p.setFont(QFont("Monospace", max(9, round(r*.075))))
            p.drawText(QRectF(cx-r, cy+r*.78, 2*r, r*.2), Qt.AlignCenter,
                       f"TRIM R {self.trim_roll:+.1f}  P {self.trim_pitch:+.1f}")
        if self.stale():
            p.setPen(RED)
            p.setFont(QFont("Monospace", max(10, round(r*.11)), QFont.Bold))
            p.drawText(QRectF(cx-r, cy+r*.52, 2*r, r*.28),
                       Qt.AlignCenter, "NO ATT DATA")
        p.end()


M2FT = 3.28084
WINDOW_FT = 1800
TICK_FT = 50
LABEL_FT = 100


def pressure_alt_m(pressure_pa, qnh_pa):
    if pressure_pa <= 0 or qnh_pa <= 0:
        return 0.0
    return 44330.769 * (1 - (pressure_pa/qnh_pa)**(1/5.25588))


class AltitudeIndicator(QWidget):
    def __init__(self, title):
        super().__init__()
        self.title = title
        self.subtitle = ""
        self.target_m = self.display_m = 0.0
        self.have_data = False
        self.last_rx = QElapsedTimer()
        self.was_stale = None
        self.setMinimumSize(110, 240)
        self.setSizePolicy(QSizePolicy.Preferred, QSizePolicy.Expanding)
        self.timer = QTimer(self)
        self.timer.setInterval(REPAINT_MS)
        self.timer.timeout.connect(self.animate)
        self.timer.start()

    def set_altitude_m(self, altitude):
        self.target_m = altitude
        if not self.have_data:
            self.display_m = altitude
            self.have_data = True
        self.last_rx.restart()

    def set_subtitle(self, text):
        if text != self.subtitle:
            self.subtitle = text
            self.update()

    def stale(self):
        return not self.have_data or self.last_rx.elapsed() > STALE_MS

    def animate(self):
        delta = 0.25*(self.target_m - self.display_m)
        self.display_m += delta
        stale = self.stale()
        if abs(delta) > .005 or stale != self.was_stale:
            self.was_stale = stale
            self.update()

    def paintEvent(self, _event):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing, not RENDER_FAST)
        p.fillRect(self.rect(), BG)
        w, h = self.width(), self.height()
        fs = max(9, round(h*.026))
        title_h = fs*2
        sub_h = fs*1.7 if self.subtitle else 4
        top, bottom = title_h+2, h-sub_h-2
        cy = (top+bottom)/2
        px_ft = max(40, bottom-top)/WINDOW_FT
        tape_w = w*.42

        p.setPen(RED if self.stale() else QColor(170, 170, 170))
        p.setFont(QFont("Monospace", fs, QFont.Bold))
        p.drawText(QRectF(0, 0, w, title_h), Qt.AlignCenter, self.title)
        p.setPen(Qt.NoPen)
        p.setBrush(QColor(30, 32, 38))
        p.drawRect(QRectF(w-tape_w, top, tape_w, bottom-top))

        alt_ft = self.display_m*M2FT
        p.setFont(QFont("Monospace", max(8, fs-2)))
        value = math.floor((alt_ft-WINDOW_FT/2)/TICK_FT)*TICK_FT
        while value <= alt_ft + WINDOW_FT/2 + TICK_FT:
            y = cy - (value-alt_ft)*px_ft
            if top-1 < y < bottom+1:
                labelled = int(round(value)) % LABEL_FT == 0
                tick_x = w-tape_w if labelled else w-tape_w*.70
                p.setPen(QPen(WHITE, 2 if labelled else 1))
                p.drawLine(QPointF(tick_x, y), QPointF(w-1, y))
                if labelled:
                    p.drawText(QRectF(2, y-fs*.7, w-tape_w-8, fs*1.4),
                               Qt.AlignRight | Qt.AlignVCenter, f"{value:.0f}")
            value += TICK_FT

        box_w, box_h = w*.88, max(40, fs*3)
        box_x, box_y = (w-box_w)/2, cy-box_h/2
        p.setPen(QPen(WHITE, 2))
        p.setBrush(QColor(15, 16, 20, 230))
        p.drawRoundedRect(QRectF(box_x, box_y, box_w, box_h), 6, 6)
        p.setPen(RED if self.stale() else YELLOW)
        p.setFont(QFont("Monospace", round(fs*1.5), QFont.Bold))
        p.drawText(QRectF(box_x, box_y, box_w, box_h), Qt.AlignCenter,
                   f"{alt_ft:6.0f}" if self.have_data else "  ---")
        p.setPen(Qt.NoPen)
        p.setBrush(YELLOW)
        p.drawPolygon(QPolygonF([QPointF(w-1, cy-7), QPointF(w-11, cy),
                                 QPointF(w-1, cy+7)]))
        if self.subtitle:
            p.setPen(QColor(170, 170, 170))
            p.setFont(QFont("Monospace", max(8, fs-1)))
            p.drawText(QRectF(0, h-sub_h, w, sub_h), Qt.AlignCenter, self.subtitle)
        p.end()


class GpsInfoPanel(QWidget):
    """Compact avionics-style GPS/status column."""

    def __init__(self):
        super().__init__()
        self.setObjectName("GpsInfoPanel")
        self.setMinimumWidth(132)
        self.setMaximumWidth(160)
        self.title = QLabel("GPS")
        self.title.setObjectName("PanelTitle")
        self.lat = QLabel("LAT  --")
        self.lon = QLabel("LON  --")
        self.fix = QLabel("FIX  --")
        self.sats = QLabel("SATS --")
        self.rate = QLabel("RX   --")
        layout = QVBoxLayout(self)
        layout.setContentsMargins(10, 12, 10, 12)
        layout.setSpacing(10)
        layout.addWidget(self.title)
        for label in (self.lat, self.lon, self.fix, self.sats, self.rate):
            label.setObjectName("PanelValue")
            layout.addWidget(label)
        layout.addStretch(1)

    def set_gps(self, gps, line_rate):
        if gps:
            self.lat.setText(f"LAT  {gps['lat']:+.5f}")
            self.lon.setText(f"LON  {gps['lon']:+.5f}")
            self.fix.setText(f"FIX  {gps['fix']}")
            self.sats.setText(f"SATS {gps['sats']}")
            self.fix.setProperty("warning", "true" if gps["fix"] <= 0 else "false")
        else:
            self.lat.setText("LAT  --")
            self.lon.setText("LON  --")
            self.fix.setText("FIX  --")
            self.sats.setText("SATS --")
            self.fix.setProperty("warning", "true")
        self.rate.setText(f"RX   {line_rate:.0f} l/s")
        self.fix.style().unpolish(self.fix)
        self.fix.style().polish(self.fix)


def make_rotary_encoder(clk, dt):
    """Create a RotaryEncoder on both current and legacy gpiozero versions."""
    from gpiozero import RotaryEncoder
    try:
        return RotaryEncoder(clk, dt, pull_up=True, max_steps=0)
    except TypeError:
        print("[encoders] old gpiozero: RotaryEncoder without pull_up",
              file=sys.stderr)
        return RotaryEncoder(clk, dt, max_steps=0)


def run_encoder_test():
    """Standalone hardware test: print every event from both encoders."""
    from gpiozero import Button, DigitalInputDevice
    print("Encoder test: Ctrl+C to exit")
    print("TRIM: CLK=GPIO5 pin29  DT=GPIO6 pin31  SW=GPIO13 pin33")
    print("QNH : CLK=GPIO19 pin35 DT=GPIO16 pin36 SW=GPIO26 pin37")
    print("Idle input levels (1 is expected with pull-ups):")
    for name, pin in (("QNH CLK", QNH_PINS[0]), ("QNH DT", QNH_PINS[1]),
                      ("QNH SW", QNH_PINS[2])):
        probe = DigitalInputDevice(pin, pull_up=True)
        print(f"  {name} GPIO{pin}: {probe.value}")
        probe.close()
    devices = []
    try:
        trim = make_rotary_encoder(*TRIM_PINS[:2])
        qnh = make_rotary_encoder(*QNH_PINS[:2])
        trim_sw = Button(TRIM_PINS[2], pull_up=True, bounce_time=.05)
        qnh_sw = Button(QNH_PINS[2], pull_up=True, bounce_time=.05)
        devices = [trim, qnh, trim_sw, qnh_sw]
        trim.when_rotated_clockwise = lambda: print("TRIM +")
        trim.when_rotated_counter_clockwise = lambda: print("TRIM -")
        trim_sw.when_pressed = lambda: print("TRIM push")
        qnh.when_rotated_clockwise = lambda: print("QNH +")
        qnh.when_rotated_counter_clockwise = lambda: print("QNH -")
        qnh_sw.when_pressed = lambda: print("QNH push")
        while True:
            time.sleep(0.2)
    except KeyboardInterrupt:
        pass
    finally:
        for device in devices:
            try:
                device.close()
            except Exception:
                pass
    return 0


class GpioEncoders(QObject):
    attitude_step = Signal(int)
    trim_cycle = Signal()
    qnh_step = Signal(int)
    qnh_select = Signal()
    raw_event = Signal(str)

    def __init__(self):
        super().__init__()
        from gpiozero import Button, Device
        try:
            from importlib.metadata import version as _pkg_version
            gz_ver = _pkg_version("gpiozero")
        except Exception:
            gz_ver = "unknown"
        try:
            factory = Device.pin_factory
        except Exception as e:
            factory = f"probe failed: {e}"
        print(f"[encoders] gpiozero {gz_ver}, pin factory: {factory}",
              file=sys.stderr)
        print("[encoders] TRIM CLK=GPIO5 pin29 DT=GPIO6 pin31 SW=GPIO13 pin33",
              file=sys.stderr)
        print("[encoders] QNH  CLK=GPIO19 pin35 DT=GPIO16 pin36 SW=GPIO26 pin37",
              file=sys.stderr)

        self.trim_enc = make_rotary_encoder(*TRIM_PINS[:2])
        self.trim_enc.when_rotated_clockwise = lambda: self._emit(self.attitude_step, 1, "TRIM+")
        self.trim_enc.when_rotated_counter_clockwise = lambda: self._emit(self.attitude_step, -1, "TRIM-")
        self.trim_button = Button(TRIM_PINS[2], pull_up=True, bounce_time=.05)
        self.trim_button.when_pressed = lambda: self._emit0(self.trim_cycle, "TRIM_SW")
        self.qnh_enc = make_rotary_encoder(*QNH_PINS[:2])
        self.qnh_enc.when_rotated_clockwise = lambda: self._emit(self.qnh_step, 1, "QNH+")
        self.qnh_enc.when_rotated_counter_clockwise = lambda: self._emit(self.qnh_step, -1, "QNH-")
        self.qnh_button = Button(QNH_PINS[2], pull_up=True, bounce_time=.05)
        self.qnh_button.when_pressed = lambda: self._emit0(self.qnh_select, "QNH_SW")

    def _emit(self, signal, value, tag):
        self.raw_event.emit(tag)
        signal.emit(value)

    def _emit0(self, signal, tag):
        self.raw_event.emit(tag)
        signal.emit()

    def close(self):
        for dev in (self.trim_enc, self.trim_button, self.qnh_enc, self.qnh_button):
            try:
                dev.close()
            except Exception:
                pass


class MainWindow(QMainWindow):
    def __init__(self, args):
        super().__init__()
        self.args = args
        self.setWindowTitle("Flight Display — Attitude + Altitude")
        self.resize(args.width, args.height)
        self.source = None
        self.parser = TelemetryParser()
        self.encoders = None
        self.trim_mode = "NONE"
        self.qnh_pa = 101325.0
        self.qnh_touched = False
        self.qnh_armed = False
        self.new_attitude = self.new_gps = self.new_baro = False
        self.rx_lines = 0
        self.line_rate = 0.0
        self.rx_timer = QElapsedTimer()
        self.rx_timer.start()
        self.status_divider = 0
        self.enc_counts = {"TRIM": 0, "QNH": 0}

        self.source_combo = QComboBox()
        self.source_combo.addItem("Simulated telemetry", "sim")
        if HAVE_SERIAL:
            for port in serial.tools.list_ports.comports():
                self.source_combo.addItem(f"{port.device} — {port.description}", port.device)
        else:
            self.source_combo.addItem("(pyserial not installed)", "none")
        self.baud_combo = QComboBox()
        self.baud_combo.setEditable(True)
        self.baud_combo.addItems(("9600", "38400", "57600", "115200",
                                "230400", "460800", "921600"))
        self.baud_combo.setCurrentText(str(args.baud))
        self.connect_button = QPushButton("Connect")
        self.connect_button.clicked.connect(self.toggle_connect)
        self.source_status = QLabel("idle")

        top = QHBoxLayout()
        top.setContentsMargins(6, 4, 6, 4)
        top.addWidget(QLabel("Source:"))
        top.addWidget(self.source_combo, 1)
        top.addWidget(QLabel("Baud:"))
        top.addWidget(self.baud_combo)
        top.addWidget(self.connect_button)
        top.addWidget(self.source_status)

        self.gps_panel = GpsInfoPanel()
        self.attitude = AttitudeIndicator()
        self.alt_gps = AltitudeIndicator("ALT ft GPS")
        self.alt_baro = AltitudeIndicator("ALT ft BARO")
        instruments = QHBoxLayout()
        instruments.setContentsMargins(6, 0, 6, 0)
        instruments.setSpacing(4)
        instruments.addWidget(self.gps_panel, 0)
        instruments.addWidget(self.attitude, 3)
        instruments.addWidget(self.alt_gps, 1)
        instruments.addWidget(self.alt_baro, 1)

        self.mode_button = QPushButton("MODE: NONE")
        self.mode_button.clicked.connect(self.cycle_trim_mode)
        self.trim_label = QLabel(
            f"Trim R {self.attitude.trim('roll'):+.1f}  "
            f"P {self.attitude.trim('pitch'):+.1f}"
        )
        self.trim_label.setObjectName("TrimReadout")
        self.qnh_label = QLabel("QNH 1013.25 hPa")
        self.qnh_label.setObjectName("QnhReadout")
        self.qnh_select_button = QPushButton("QNH LOCK")
        self.qnh_select_button.setToolTip("Arm/disarm the QNH encoder")
        self.qnh_select_button.clicked.connect(self.toggle_qnh_armed)
        self.qnh_down_button = QPushButton("-")
        self.qnh_down_button.setToolTip("Decrease QNH by 0.20 hPa when armed")
        self.qnh_down_button.clicked.connect(lambda: self.on_qnh_encoder(-1))
        self.qnh_std_button = QPushButton("STD")
        self.qnh_std_button.setToolTip("Set QNH to 1013.25 hPa")
        self.qnh_std_button.clicked.connect(self.on_qnh_standard)
        self.qnh_up_button = QPushButton("+")
        self.qnh_up_button.setToolTip("Increase QNH by 0.20 hPa when armed")
        self.qnh_up_button.clicked.connect(lambda: self.on_qnh_encoder(1))
        for button in (self.qnh_select_button, self.qnh_down_button,
                       self.qnh_std_button, self.qnh_up_button):
            button.setMinimumSize(46, 30)
        self.encoder_label = QLabel("")
        self.encoder_label.setObjectName("EncoderReadout")
        controls = QHBoxLayout()
        controls.setContentsMargins(6, 0, 6, 0)
        controls.addWidget(self.mode_button)
        controls.addWidget(self.trim_label)
        controls.addStretch(1)
        controls.addWidget(QLabel("BARO"))
        controls.addWidget(self.qnh_select_button)
        controls.addWidget(self.qnh_down_button)
        controls.addWidget(self.qnh_label)
        controls.addWidget(self.qnh_up_button)
        controls.addWidget(self.qnh_std_button)
        controls.addWidget(self.encoder_label)

        central = QWidget()
        layout = QVBoxLayout(central)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.addLayout(top)
        layout.addLayout(instruments, 1)
        layout.addLayout(controls)
        self.setCentralWidget(central)
        self.update_qnh_arm_ui()
        self.gps_panel.set_gps(None, 0.0)

        QShortcut(QKeySequence("Ctrl+Right"), self,
                  activated=lambda: self.on_attitude_encoder(1))
        QShortcut(QKeySequence("Ctrl+Left"), self,
                  activated=lambda: self.on_attitude_encoder(-1))
        QShortcut(QKeySequence("Ctrl+Up"), self,
                  activated=lambda: self.on_qnh_encoder(1))
        QShortcut(QKeySequence("Ctrl+Down"), self,
                  activated=lambda: self.on_qnh_encoder(-1))

        if args.no_encoders:
            self.encoder_label.setText("encoders: keyboard")
        else:
            try:
                self.encoders = GpioEncoders()
                self.encoders.attitude_step.connect(self.on_attitude_encoder)
                self.encoders.trim_cycle.connect(self.cycle_trim_mode)
                self.encoders.qnh_step.connect(self.on_qnh_encoder)
                self.encoders.qnh_select.connect(self.toggle_qnh_armed)
                self.encoders.raw_event.connect(self.on_encoder_raw)
                self.update_encoder_label()
            except Exception as exc:
                print(f"[encoders] GPIO unavailable: {type(exc).__name__}: {exc}",
                      file=sys.stderr)
                traceback.print_exc()   # full stack trace -> paste this
                self.encoder_label.setText(f"encoders: OFF ({type(exc).__name__})")
                self.encoder_label.setToolTip(str(exc))

        self.pump = QTimer(self)
        self.pump.setInterval(REPAINT_MS)
        self.pump.timeout.connect(self.display_pump)
        self.pump.start()

    def toggle_connect(self):
        if self.source:
            self.source.stop()
            self.source = None
            self.connect_button.setText("Connect")
            self.source_status.setText("disconnected")
            return
        selected = self.source_combo.currentData()
        if selected == "sim":
            self.source = SimSource()
        elif selected and selected != "none" and HAVE_SERIAL:
            try:
                baud = int(self.baud_combo.currentText().strip())
            except ValueError:
                self.source_status.setText("enter a numeric baud rate")
                return
            self.source = SerialReader(selected, baud)
        else:
            return
        self.parser = TelemetryParser()
        self.new_attitude = self.new_gps = self.new_baro = False
        self.source.line_received.connect(self.handle_line)
        self.source.error.connect(self.on_source_error)
        self.source.start()
        self.connect_button.setText("Disconnect")
        self.source_status.setText("simulating" if selected == "sim" else "connected")

    def on_source_error(self, message):
        self.source_status.setText(f"error: {message}")
        if self.source:
            self.source.stop()
            self.source = None
            self.connect_button.setText("Connect")

    def handle_line(self, line):
        self.rx_lines += 1
        changed = self.parser.feed(line)
        if changed == "attitude":
            self.new_attitude = True
        elif changed == "gps":
            self.new_gps = True
        elif changed == "baro":
            self.new_baro = True

    def display_pump(self):
        if self.new_attitude and self.parser.q:
            self.attitude.set_target(self.parser.q)
            self.new_attitude = False
        if self.new_gps and self.parser.gps:
            self.alt_gps.set_altitude_m(self.parser.gps["alt_m"])
            self.new_gps = False
        if self.new_baro and self.parser.pressure_pa is not None:
            if (not self.qnh_touched and self.parser.qnh_hint_pa and
                    abs(self.qnh_pa - self.parser.qnh_hint_pa) > .5):
                self.qnh_pa = self.parser.qnh_hint_pa
            self.update_baro_altitude()
            self.new_baro = False

        elapsed = self.rx_timer.elapsed()
        if elapsed >= 1000:
            self.line_rate = self.rx_lines*1000/elapsed
            self.rx_lines = 0
            self.rx_timer.restart()
        self.status_divider = (self.status_divider+1) % 6
        if self.status_divider == 0:
            self.update_status()

    def update_status(self):
        self.gps_panel.set_gps(self.parser.gps, self.line_rate)

    def cycle_trim_mode(self):
        modes = ("NONE", "ROLL", "PITCH")
        self.trim_mode = modes[(modes.index(self.trim_mode)+1) % len(modes)]
        self.mode_button.setText(f"MODE: {self.trim_mode}")

    def on_attitude_encoder(self, steps):
        if self.trim_mode == "NONE":
            self.mode_button.setText("PUSH ENC TO ARM")
            QTimer.singleShot(800, lambda: self.mode_button.setText(f"MODE: {self.trim_mode}"))
            return
        self.attitude.add_trim(steps*.5, self.trim_mode.lower())
        self.trim_label.setText(
            f"Trim R {self.attitude.trim('roll'):+.1f}  "
            f"P {self.attitude.trim('pitch'):+.1f}"
        )

    def toggle_qnh_armed(self):
        self.qnh_armed = not self.qnh_armed
        self.update_qnh_arm_ui()

    def update_qnh_arm_ui(self):
        self.qnh_select_button.setText(
            "QNH SEL" if self.qnh_armed else "QNH LOCK"
        )
        armed_text = "true" if self.qnh_armed else "false"
        self.qnh_select_button.setProperty("armed", armed_text)
        self.qnh_label.setProperty("armed", armed_text)
        for widget in (self.qnh_select_button, self.qnh_label):
            widget.style().unpolish(widget)
            widget.style().polish(widget)

    def on_qnh_encoder(self, steps):
        if not self.qnh_armed:
            self.qnh_select_button.setText("LOCKED")
            QTimer.singleShot(700, self.update_qnh_arm_ui)
            return
        self.qnh_pa = max(95000, min(105000, self.qnh_pa + steps*20))
        self.qnh_touched = True
        self.update_baro_altitude()

    def on_qnh_standard(self):
        self.qnh_pa = 101325.0
        self.qnh_touched = True
        self.update_baro_altitude()

    def update_baro_altitude(self):
        qnh_hpa = self.qnh_pa/100
        self.qnh_label.setText(f"QNH {qnh_hpa:.2f} hPa")
        self.alt_baro.set_subtitle(f"QNH {qnh_hpa:.2f} hPa")
        if self.parser.pressure_pa is not None:
            self.alt_baro.set_altitude_m(
                pressure_alt_m(self.parser.pressure_pa, self.qnh_pa)
            )

    def on_encoder_raw(self, tag):
        key = tag.rstrip("+-").split("_")[0]
        self.enc_counts[key] = self.enc_counts.get(key, 0) + 1
        self.update_encoder_label()
        if self.args.encoder_debug:
            print(f"[encoders] {tag} counts={self.enc_counts}", file=sys.stderr)

    def update_encoder_label(self):
        self.encoder_label.setText(
            f"enc T:{self.enc_counts.get('TRIM', 0)} Q:{self.enc_counts.get('QNH', 0)}"
        )

    def closeEvent(self, event):
        if self.source:
            self.source.stop()
        if self.encoders:
            self.encoders.close()
        event.accept()


def apply_dark_theme(app):
    app.setStyleSheet("""
        QWidget {
            background: #080d12;
            color: #d5e2ea;
            font-family: Monospace;
            font-size: 12px;
        }
        QMainWindow, QWidget#GpsInfoPanel {
            background: #080d12;
        }
        QWidget#GpsInfoPanel {
            border: 1px solid #273745;
            border-radius: 4px;
        }
        QLabel {
            background: transparent;
            color: #b8c7d1;
        }
        QLabel#PanelTitle {
            color: #42c8f5;
            font-size: 16px;
            font-weight: bold;
            border-bottom: 1px solid #2b4353;
            padding-bottom: 5px;
        }
        QLabel#PanelValue {
            color: #d5e2ea;
            font-size: 12px;
            padding: 3px 0;
        }
        QLabel#PanelValue[warning="true"] {
            color: #ff5964;
            font-weight: bold;
        }
        QLabel#TrimReadout, QLabel#EncoderReadout {
            color: #91a3ad;
        }
        QLabel#QnhReadout {
            color: #ffbd59;
            font-weight: bold;
            padding: 0 4px;
        }
        QLabel#QnhReadout[armed="true"] {
            color: #50e3a4;
        }
        QPushButton {
            background: #111a22;
            border: 1px solid #354653;
            border-radius: 3px;
            color: #d5e2ea;
            padding: 4px 8px;
        }
        QPushButton:pressed {
            background: #20384a;
            border-color: #42c8f5;
        }
        QPushButton[armed="true"] {
            background: #123528;
            border-color: #50e3a4;
            color: #50e3a4;
            font-weight: bold;
        }
        QComboBox {
            background: #111a22;
            border: 1px solid #354653;
            border-radius: 3px;
            color: #d5e2ea;
            padding: 3px 6px;
        }
        QComboBox QAbstractItemView {
            background: #111a22;
            color: #d5e2ea;
            selection-background-color: #24506a;
        }
        QToolTip {
            background: #111a22;
            border: 1px solid #42c8f5;
            color: #d5e2ea;
        }
    """)


def main(argv=None):
    parser = argparse.ArgumentParser(description="Attitude + GPS/BARO altitude display")
    parser.add_argument("--sim", action="store_true", help="start the simulator")
    parser.add_argument("--port", help="preselect serial port")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--width", type=int, default=800)
    parser.add_argument("--height", type=int, default=480)
    parser.add_argument("--fullscreen", action="store_true")
    parser.add_argument("--fast", action="store_true", help="disable antialiasing")
    parser.add_argument("--no-encoders", action="store_true")
    parser.add_argument("--encoder-debug", action="store_true")
    parser.add_argument("--encoder-test", action="store_true",
                        help="print raw TRIM/QNH GPIO events, then exit on Ctrl+C")
    parser.add_argument("--demo-seconds", type=float, default=0)
    args = parser.parse_args(argv)

    if args.encoder_test:
        return run_encoder_test()

    global RENDER_FAST
    RENDER_FAST = args.fast
    app = QApplication(sys.argv)
    apply_dark_theme(app)
    window = MainWindow(args)
    if args.port:
        index = window.source_combo.findData(args.port)
        if index >= 0:
            window.source_combo.setCurrentIndex(index)
    if args.sim:
        window.toggle_connect()
    if args.fullscreen:
        window.showFullScreen()
    else:
        window.show()
    if args.demo_seconds > 0:
        QTimer.singleShot(round(args.demo_seconds*1000), app.quit)
    return app.exec()


if __name__ == "__main__":
    sys.exit(main())
