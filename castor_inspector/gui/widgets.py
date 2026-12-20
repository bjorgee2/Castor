"""Custom widgets: connection editor, time-series plot, scatter plot, sky plot."""
from __future__ import annotations

import math
import time

from PySide6.QtCore import QPointF, QRectF, Qt, Signal
from PySide6.QtGui import QBrush, QColor, QFont, QPainter, QPainterPath, QPen
from PySide6.QtWidgets import (
    QCheckBox, QComboBox, QDoubleSpinBox, QFileDialog, QFormLayout, QHBoxLayout, QLineEdit, QPushButton,
    QSpinBox, QStackedWidget, QWidget,
)

from ..links import LinkConfig, serial_ports

GREEN, RED, GREY, AMBER, BLUE = "#2e9d47", "#c62828", "#8a8a8a", "#d08a00", "#1f6fb2"
SYS_COLORS = {"G": "#1f6fb2", "R": "#c62828", "E": "#2e9d47", "C": "#d08a00", "J": "#7b3fa0", "S": "#6d6d6d",
              "I": "#00838f"}
SYS_NAMES = {"G": "GPS", "R": "GLONASS", "E": "Galileo", "C": "BeiDou", "J": "QZSS", "S": "SBAS", "I": "NavIC"}
SERIES = ["#1f6fb2", "#d08a00", "#2e9d47", "#c62828", "#7b3fa0", "#00838f"]


def cn0_color(c: float) -> QColor:
    if c <= 0:
        return QColor(GREY)
    if c >= 45:
        return QColor(GREEN)
    if c >= 38:
        return QColor("#8bb33a")
    if c >= 32:
        return QColor(AMBER)
    return QColor(RED)


# ---------------------------------------------------------------------------
class LinkEditor(QWidget):
    """Edit a LinkConfig: NTRIP / TCP / serial / file."""

    browse_requested = Signal()

    KINDS = [("ntrip", "NTRIP caster"), ("tcp", "TCP/IP (raw)"), ("serial", "Serial port"),
             ("file", "File replay")]

    def __init__(self, kinds=("ntrip", "tcp", "serial", "file"), parent=None):
        super().__init__(parent)
        self.kind = QComboBox()
        for k, label in self.KINDS:
            if k in kinds:
                self.kind.addItem(label, k)
        self.stack = QStackedWidget()
        lay = QFormLayout(self)
        lay.setContentsMargins(0, 0, 0, 0)
        lay.addRow("Source", self.kind)
        lay.addRow(self.stack)

        # NTRIP
        w = QWidget()
        f = QFormLayout(w)
        f.setContentsMargins(0, 0, 0, 0)
        self.n_host, self.n_port = QLineEdit(), QSpinBox()
        self.n_port.setRange(1, 65535)
        self.n_port.setValue(2101)
        hp = QHBoxLayout()
        hp.addWidget(self.n_host, 3)
        hp.addWidget(self.n_port, 1)
        f.addRow("Caster / port", hp)
        self.n_mount = QComboBox()
        self.n_mount.setEditable(True)
        self.n_mount.setMinimumWidth(160)
        self.browse = QPushButton("Browse...")
        self.browse.setToolTip("Download the caster's sourcetable and pick a mountpoint")
        self.browse.clicked.connect(self.browse_requested)
        mp = QHBoxLayout()
        mp.addWidget(self.n_mount, 3)
        mp.addWidget(self.browse)
        f.addRow("Mountpoint", mp)
        self.n_user, self.n_pass = QLineEdit(), QLineEdit()
        self.n_pass.setEchoMode(QLineEdit.Password)
        f.addRow("User", self.n_user)
        f.addRow("Password", self.n_pass)
        self.n_ver = QComboBox()
        self.n_ver.addItem("NTRIP 2.0", 2)
        self.n_ver.addItem("NTRIP 1.0", 1)
        f.addRow("Protocol", self.n_ver)
        self.n_gga = QCheckBox("Send GGA (needed for VRS / MAC / iMAX mountpoints)")
        f.addRow(self.n_gga)
        self.n_lat, self.n_lon = QLineEdit(), QLineEdit()
        self.n_lat.setPlaceholderText("latitude (blank: station position)")
        self.n_lon.setPlaceholderText("longitude")
        ll = QHBoxLayout()
        ll.addWidget(self.n_lat)
        ll.addWidget(self.n_lon)
        f.addRow("GGA position", ll)
        self.stack.addWidget(w)
        self._pages = {"ntrip": w}

        # TCP
        w = QWidget()
        f = QFormLayout(w)
        f.setContentsMargins(0, 0, 0, 0)
        self.t_host, self.t_port = QLineEdit(), QSpinBox()
        self.t_port.setRange(1, 65535)
        self.t_port.setValue(5017)
        f.addRow("Host", self.t_host)
        f.addRow("Port", self.t_port)
        self.stack.addWidget(w)
        self._pages["tcp"] = w

        # serial
        w = QWidget()
        f = QFormLayout(w)
        f.setContentsMargins(0, 0, 0, 0)
        self.s_dev = QComboBox()
        self.s_dev.setEditable(True)
        refresh = QPushButton("Refresh")
        refresh.clicked.connect(self.refresh_ports)
        sp = QHBoxLayout()
        sp.addWidget(self.s_dev, 3)
        sp.addWidget(refresh)
        f.addRow("Port", sp)
        self.s_baud = QComboBox()
        for b in (9600, 19200, 38400, 57600, 115200, 230400, 460800, 921600):
            self.s_baud.addItem(str(b), b)
        self.s_baud.setCurrentText("115200")
        f.addRow("Baud", self.s_baud)
        self.stack.addWidget(w)
        self._pages["serial"] = w

        # file
        w = QWidget()
        f = QFormLayout(w)
        f.setContentsMargins(0, 0, 0, 0)
        self.f_path = QLineEdit()
        pick = QPushButton("Open...")
        pick.clicked.connect(self._pick_file)
        fp = QHBoxLayout()
        fp.addWidget(self.f_path, 3)
        fp.addWidget(pick)
        f.addRow("RTCM file", fp)
        self.f_date = QLineEdit()
        self.f_date.setPlaceholderText("YYYY-MM-DD (blank: file date)")
        f.addRow("Recorded on", self.f_date)
        self.f_speed = QComboBox()
        for label, v in (("As fast as possible", 0.0), ("Real time", 1.0), ("10x", 10.0), ("60x", 60.0)):
            self.f_speed.addItem(label, v)
        f.addRow("Replay speed", self.f_speed)
        self.stack.addWidget(w)
        self._pages["file"] = w

        self.kind.currentIndexChanged.connect(self._kind_changed)
        self._kind_changed()
        self.refresh_ports()

    def _kind_changed(self):
        self.stack.setCurrentWidget(self._pages[self.kind.currentData()])

    def refresh_ports(self):
        cur = self.s_dev.currentText()
        self.s_dev.clear()
        for dev, desc in serial_ports():
            self.s_dev.addItem(dev)
            self.s_dev.setItemData(self.s_dev.count() - 1, desc, Qt.ToolTipRole)
        if cur:
            self.s_dev.setCurrentText(cur)

    def _pick_file(self):
        p, _ = QFileDialog.getOpenFileName(self, "RTCM 3 recording", "",
                                           "RTCM 3 (*.rtcm3 *.rtcm *.rtc *.bin *.log);;All files (*)")
        if p:
            self.f_path.setText(p)

    def config(self) -> LinkConfig:
        return LinkConfig(
            kind=self.kind.currentData(), host=(self.n_host.text() if self.kind.currentData() == "ntrip"
                                                else self.t_host.text()).strip(),
            port=self.n_port.value() if self.kind.currentData() == "ntrip" else self.t_port.value(),
            mount=self.n_mount.currentText().strip(), user=self.n_user.text().strip(),
            password=self.n_pass.text(), ntrip_version=self.n_ver.currentData(),
            send_gga=self.n_gga.isChecked(), gga_lat=self.n_lat.text().strip(), gga_lon=self.n_lon.text().strip(),
            device=self.s_dev.currentText().strip(), baud=int(self.s_baud.currentData()),
            path=self.f_path.text().strip(), speed=float(self.f_speed.currentData()), date=self.f_date.text().strip())

    def set_config(self, c: LinkConfig) -> None:
        i = self.kind.findData(c.kind)
        if i >= 0:
            self.kind.setCurrentIndex(i)
        self.n_host.setText(c.host)
        self.t_host.setText(c.host)
        self.n_port.setValue(c.port or 2101)
        self.t_port.setValue(c.port or 5017)
        self.n_mount.setCurrentText(c.mount)
        self.n_user.setText(c.user)
        self.n_pass.setText(c.password)
        self.n_ver.setCurrentIndex(0 if c.ntrip_version == 2 else 1)
        self.n_gga.setChecked(c.send_gga)
        self.n_lat.setText(c.gga_lat)
        self.n_lon.setText(c.gga_lon)
        self.s_dev.setCurrentText(c.device)
        self.s_baud.setCurrentText(str(c.baud))
        self.f_path.setText(c.path)
        self.f_date.setText(c.date)
        i = self.f_speed.findData(c.speed)
        self.f_speed.setCurrentIndex(max(i, 0))


# ---------------------------------------------------------------------------
class _Plot(QWidget):
    def __init__(self, title: str = "", parent=None):
        super().__init__(parent)
        self.title = title
        self.setMinimumSize(260, 180)
        self.margins = (56, 14, 24, 30)       # left, right, top, bottom

    def _frame(self, p: QPainter) -> QRectF:
        p.setRenderHint(QPainter.Antialiasing)
        p.fillRect(self.rect(), self.palette().base())
        l, r, t, b = self.margins
        area = QRectF(l, t, max(10, self.width() - l - r), max(10, self.height() - t - b))
        p.setPen(QPen(self.palette().text().color()))
        f = QFont(self.font())
        f.setBold(True)
        p.setFont(f)
        p.drawText(QRectF(l, 0, area.width(), t), Qt.AlignLeft | Qt.AlignVCenter, self.title)
        p.setFont(self.font())
        return area


def _nice_ticks(lo: float, hi: float, n: int = 5) -> list[float]:
    if hi <= lo:
        hi = lo + 1
    raw = (hi - lo) / n
    mag = 10 ** math.floor(math.log10(raw))
    step = min((s * mag for s in (1, 2, 2.5, 5, 10) if s * mag >= raw), default=mag * 10)
    start = math.ceil(lo / step) * step
    out = []
    v = start
    while v <= hi + 1e-9 and len(out) < 20:
        out.append(round(v, 10))
        v += step
    return out


class TimePlot(_Plot):
    """Lines over time: series = [(label, color, [(t_unix_or_gps, value), ...])]."""

    def __init__(self, title="", unit="", parent=None, ymin=None, ymax=None):
        super().__init__(title, parent)
        self.unit, self.ymin, self.ymax = unit, ymin, ymax
        self.series: list = []

    def set_series(self, series) -> None:
        self.series = series
        self.update()

    def paintEvent(self, _):
        p = QPainter(self)
        area = self._frame(p)
        pts = [pt for _, _, s in self.series for pt in s if pt[1] is not None and not math.isnan(pt[1])]
        grid = QColor(self.palette().mid().color())
        if not pts:
            p.setPen(QColor(GREY))
            p.drawText(area, Qt.AlignCenter, "no data yet")
            return
        x0, x1 = min(t for t, _ in pts), max(t for t, _ in pts)
        if x1 - x0 < 10:
            x1 = x0 + 10
        y0 = self.ymin if self.ymin is not None else min(v for _, v in pts)
        y1 = self.ymax if self.ymax is not None else max(v for _, v in pts)
        if y1 - y0 < 1e-9:
            y0, y1 = y0 - 1, y1 + 1
        pad = (y1 - y0) * 0.05
        if self.ymin is None:
            y0 -= pad
        if self.ymax is None:
            y1 += pad

        def X(t):
            return area.left() + (t - x0) / (x1 - x0) * area.width()

        def Y(v):
            return area.bottom() - (v - y0) / (y1 - y0) * area.height()
        p.setPen(QPen(grid, 1, Qt.DotLine))
        for v in _nice_ticks(y0, y1):
            y = Y(v)
            p.drawLine(QPointF(area.left(), y), QPointF(area.right(), y))
            p.drawText(QRectF(0, y - 8, area.left() - 4, 16), Qt.AlignRight | Qt.AlignVCenter,
                       f"{v:g}{self.unit}")
        span = x1 - x0
        step = next((s for s in (60, 300, 600, 1800, 3600, 7200, 21600, 43200, 86400) if span / s <= 6), 86400)
        t = math.ceil(x0 / step) * step
        while t <= x1:
            x = X(t)
            p.drawLine(QPointF(x, area.top()), QPointF(x, area.bottom()))
            p.drawText(QRectF(x - 40, area.bottom() + 2, 80, 16), Qt.AlignCenter,
                       time.strftime("%H:%M", time.gmtime(t)))
            t += step
        p.setPen(QPen(grid))
        p.drawRect(area)
        lx = area.left() + 6
        for label, color, s in self.series:
            pen = QPen(QColor(color), 1.6)
            p.setPen(pen)
            path = QPainterPath()
            last_t = None
            for tt, v in s:
                if v is None or (isinstance(v, float) and math.isnan(v)):
                    last_t = None
                    continue
                pt = QPointF(X(tt), Y(v))
                if last_t is None or tt - last_t > 120:
                    path.moveTo(pt)
                else:
                    path.lineTo(pt)
                last_t = tt
            p.drawPath(path)
            if label:
                p.drawText(QPointF(lx, area.top() + 14), label)
                lx += p.fontMetrics().horizontalAdvance(label) + 14


class ScatterPlot(_Plot):
    """Horizontal scatter (east/north, metres) with 'groups' = [(label, color, [(e, n), ...])]."""

    def __init__(self, title="", parent=None, min_half_range=0.05):
        super().__init__(title, parent)
        self.groups: list = []
        self.min_half = min_half_range
        self.margins = (14, 14, 24, 14)

    def set_groups(self, groups) -> None:
        self.groups = groups
        self.update()

    def paintEvent(self, _):
        p = QPainter(self)
        area = self._frame(p)
        side = min(area.width(), area.height())
        sq = QRectF(area.center().x() - side / 2, area.center().y() - side / 2, side, side)
        pts = [pt for _, _, g in self.groups for pt in g]
        half = self.min_half
        if pts:
            ext = sorted(max(abs(e), abs(n)) for e, n in pts)
            half = max(half, ext[min(len(ext) - 1, int(0.98 * len(ext)))] * 1.15)
        nice = [v for v in (0.01, 0.02, 0.05, 0.1, 0.2, 0.5, 1, 2, 5, 10, 20, 50, 100, 200, 500, 1000)]
        half = next((v for v in nice if v >= half), half)
        cx, cy = sq.center().x(), sq.center().y()
        k = side / 2 / half
        grid = QColor(self.palette().mid().color())
        p.setPen(QPen(grid, 1, Qt.DotLine))
        for frac in (0.25, 0.5, 0.75, 1.0):
            r = frac * side / 2
            p.drawEllipse(QPointF(cx, cy), r, r)
        p.drawLine(QPointF(sq.left(), cy), QPointF(sq.right(), cy))
        p.drawLine(QPointF(cx, sq.top()), QPointF(cx, sq.bottom()))
        p.setPen(QPen(self.palette().text().color()))
        unit = (f"{half * 100:g} cm" if half < 1 else f"{half:g} m")
        p.drawText(QRectF(sq.left(), sq.top(), sq.width(), 16), Qt.AlignRight, f"outer ring {unit}  ")
        p.drawText(QRectF(cx - 10, sq.top() - 16, 20, 16), Qt.AlignCenter, "N")
        ly = sq.bottom() - 4
        for label, color, g in reversed(self.groups):
            c = QColor(color)
            c.setAlpha(150)
            p.setPen(Qt.NoPen)
            p.setBrush(QBrush(c))
            for e, n in g[-4000:]:
                p.drawEllipse(QPointF(cx + e * k, cy - n * k), 2.2, 2.2)
            if label:
                p.setPen(QPen(QColor(color)))
                p.drawText(QPointF(sq.left() + 4, ly), f"{label} ({len(g)})")
                ly -= 16


class SkyPlot(QWidget):
    """Polar sky view: satellites (az, el, C/N0) and missing-data cells."""

    def __init__(self, parent=None):
        super().__init__(parent)
        self.sats: list = []          # (sid, az_deg, el_deg, cn0, tracked)
        self.missing = None           # [az_bin][el_bin] fraction missing (0..1) or None
        self.setMinimumSize(320, 320)

    def set_data(self, sats, missing=None):
        self.sats, self.missing = sats, missing
        self.update()

    def paintEvent(self, _):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        p.fillRect(self.rect(), self.palette().base())
        side = min(self.width(), self.height()) - 40
        cx, cy, R = self.width() / 2, self.height() / 2, side / 2

        def xy(az, el):
            r = R * (90 - el) / 90
            a = math.radians(az)
            return QPointF(cx + r * math.sin(a), cy - r * math.cos(a))
        if self.missing:
            nb_az = len(self.missing)
            nb_el = len(self.missing[0])
            for a in range(nb_az):
                for e in range(nb_el):
                    frac = self.missing[a][e]
                    if frac is None or frac < 0.3:
                        continue
                    col = QColor(RED)
                    col.setAlpha(int(40 + 120 * min(1.0, frac)))
                    path = QPainterPath()
                    az0, az1 = a * 360 / nb_az, (a + 1) * 360 / nb_az
                    el0, el1 = e * 90 / nb_el, (e + 1) * 90 / nb_el
                    pts = [xy(az0 + (az1 - az0) * i / 6, el0) for i in range(7)] + \
                          [xy(az1 - (az1 - az0) * i / 6, el1) for i in range(7)]
                    path.moveTo(pts[0])
                    for q in pts[1:]:
                        path.lineTo(q)
                    path.closeSubpath()
                    p.fillPath(path, col)
        grid = QColor(self.palette().mid().color())
        p.setPen(QPen(grid, 1))
        for el in (0, 30, 60):
            r = R * (90 - el) / 90
            p.drawEllipse(QPointF(cx, cy), r, r)
        p.setPen(QPen(grid, 1, Qt.DotLine))
        r10 = R * 80 / 90
        p.drawEllipse(QPointF(cx, cy), r10, r10)
        for az in range(0, 360, 30):
            p.drawLine(QPointF(cx, cy), xy(az, 0))
        p.setPen(QPen(self.palette().text().color()))
        for az, lab in ((0, "N"), (90, "E"), (180, "S"), (270, "W")):
            q = xy(az, -8)
            p.drawText(QRectF(q.x() - 10, q.y() - 8, 20, 16), Qt.AlignCenter, lab)
        f = QFont(self.font())
        f.setPointSizeF(max(7.0, f.pointSizeF() - 1))
        p.setFont(f)
        for sid, az, el, cn0, tracked in self.sats:
            if el is None or az is None or el < -5:
                continue
            q = xy(az, max(el, 0))
            fill = cn0_color(cn0) if tracked else QColor(self.palette().base().color())
            p.setBrush(QBrush(fill))
            p.setPen(QPen(QColor(SYS_COLORS.get(sid[0], GREY)), 2.0 if tracked else 1.2,
                          Qt.SolidLine if tracked else Qt.DashLine))
            p.drawEllipse(q, 11, 11)
            p.setPen(QPen(QColor("white") if tracked and cn0 > 0 else self.palette().text().color()))
            p.drawText(QRectF(q.x() - 14, q.y() - 8, 28, 16), Qt.AlignCenter, sid)


class BarChart(QWidget):
    """C/N0 per satellite: bars = [(label, value, color)]."""

    def __init__(self, title="", parent=None, vmax=55.0):
        super().__init__(parent)
        self.title, self.vmax = title, vmax
        self.bars: list = []
        self.setMinimumHeight(160)

    def set_bars(self, bars):
        self.bars = bars
        self.update()

    def paintEvent(self, _):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        p.fillRect(self.rect(), self.palette().base())
        p.setPen(QPen(self.palette().text().color()))
        p.drawText(QRectF(8, 0, self.width(), 20), Qt.AlignLeft | Qt.AlignVCenter, self.title)
        if not self.bars:
            return
        top, bottom, left = 22, self.height() - 34, 34
        h = bottom - top
        grid = QColor(self.palette().mid().color())
        for v in (20, 30, 40, 50):
            y = bottom - v / self.vmax * h
            p.setPen(QPen(grid, 1, Qt.DotLine))
            p.drawLine(QPointF(left, y), QPointF(self.width() - 4, y))
            p.setPen(QPen(self.palette().text().color()))
            p.drawText(QRectF(0, y - 8, left - 4, 16), Qt.AlignRight | Qt.AlignVCenter, str(v))
        n = len(self.bars)
        w = (self.width() - left - 6) / n
        f = QFont(self.font())
        f.setPointSizeF(max(6.5, f.pointSizeF() - 2))
        p.setFont(f)
        for i, (label, v, color) in enumerate(self.bars):
            x = left + i * w
            bh = max(0.0, min(v, self.vmax)) / self.vmax * h
            p.fillRect(QRectF(x + 1, bottom - bh, max(1.0, w - 2), bh), QColor(color))
            p.save()
            p.translate(x + w / 2 + 4, bottom + 4)
            p.rotate(-90)
            p.setPen(QPen(self.palette().text().color()))
            p.drawText(QRectF(-30, -8, 30, 14), Qt.AlignRight | Qt.AlignVCenter, label)
            p.restore()


def make_double(lo, hi, decimals, value=0.0, suffix=""):
    s = QDoubleSpinBox()
    s.setRange(lo, hi)
    s.setDecimals(decimals)
    s.setValue(value)
    if suffix:
        s.setSuffix(suffix)
    return s
