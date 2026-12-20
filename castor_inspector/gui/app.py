"""Castor Inspector - RTK base station observation and troubleshooting tool (Qt / PySide6)."""
from __future__ import annotations

import json
import math
import os
import sys
import time
from pathlib import Path

from PySide6.QtCore import Qt, QTimer
from PySide6.QtGui import QAction, QColor, QFont, QIcon, QPainter, QPixmap
from PySide6.QtWidgets import (
    QAbstractItemView, QApplication, QCheckBox, QComboBox, QDialog, QDialogButtonBox, QFileDialog, QFormLayout,
    QGridLayout, QGroupBox, QHBoxLayout, QHeaderView, QLabel, QLineEdit, QMainWindow, QMessageBox,
    QPlainTextEdit, QPushButton, QScrollArea, QSizePolicy, QSpinBox, QSplitter, QTableWidget, QTableWidgetItem, QTabWidget,
    QTextBrowser, QVBoxLayout, QWidget,
)

from castor.gnss import gtime

from .. import __version__
from ..engine import Engine, RecordConfig
from ..links import LinkConfig
from ..ntrip import fetch_sourcetable
from ..rover import ControlPoint, RoverConfig
from .widgets import (
    AMBER, BLUE, GREEN, GREY, RED, SERIES, SYS_COLORS, SYS_NAMES, BarChart, LinkEditor, ScatterPlot, SkyPlot,
    TimePlot, cn0_color, make_double,
)

LEVEL_COLORS = {"ok": GREEN, "suspect": AMBER, "bad": RED, "pending": GREY,
                "error": RED, "warning": AMBER, "info": BLUE}


def settings_path() -> Path:
    base = os.environ.get("APPDATA") or os.path.join(Path.home(), ".config")
    return Path(base) / "CastorInspector" / "settings.json"


def default_record_dir() -> str:
    return str(Path.home() / "Documents" / "CastorInspector")


def gps_to_unix(t: float) -> float:
    return t + 315964800.0 - gtime.leap_seconds_gps(t)


def fmt(v, spec=".2f", none="-"):
    if v is None or (isinstance(v, float) and math.isnan(v)):
        return none
    return format(v, spec)


def fmt_age(s) -> str:
    if s is None:
        return "-"
    s = int(max(0, s))
    if s < 60:
        return f"{s}s"
    if s < 3600:
        return f"{s // 60}m {s % 60:02d}s"
    return f"{s // 3600}h {s % 3600 // 60:02d}m"


def dot_icon(color: str) -> QIcon:
    pm = QPixmap(14, 14)
    pm.fill(Qt.transparent)
    p = QPainter(pm)
    p.setRenderHint(QPainter.Antialiasing)
    p.setBrush(QColor(color))
    p.setPen(Qt.NoPen)
    p.drawEllipse(1, 1, 12, 12)
    p.end()
    return QIcon(pm)


def table(headers: list[str], stretch_last=True) -> QTableWidget:
    t = QTableWidget(0, len(headers))
    t.setHorizontalHeaderLabels(headers)
    t.verticalHeader().setVisible(False)
    t.setEditTriggers(QAbstractItemView.NoEditTriggers)
    t.setSelectionBehavior(QAbstractItemView.SelectRows)
    t.setAlternatingRowColors(True)
    t.horizontalHeader().setSectionResizeMode(QHeaderView.ResizeToContents)
    if stretch_last:
        t.horizontalHeader().setStretchLastSection(True)
    return t


def fill(t: QTableWidget, rows: list[list], colors: dict | None = None) -> None:
    """rows of cell values; colors: {(row, col): color} or {row: color} for text color."""
    t.setUpdatesEnabled(False)
    t.setRowCount(len(rows))
    for r, row in enumerate(rows):
        for c, v in enumerate(row):
            it = t.item(r, c)
            if it is None:
                it = QTableWidgetItem()
                t.setItem(r, c, it)
            it.setText("" if v is None else str(v))
            col = None
            if colors:
                col = colors.get((r, c)) or colors.get(r)
            it.setForeground(QColor(col) if col else t.palette().text().color())
    t.setUpdatesEnabled(True)


def verdict_label() -> QLabel:
    lab = QLabel()
    lab.setWordWrap(True)
    lab.setTextFormat(Qt.RichText)
    lab.setMinimumHeight(40)
    lab.setSizePolicy(QSizePolicy.Preferred, QSizePolicy.Maximum)
    lab.setStyleSheet("QLabel { padding: 8px; border-radius: 4px; }")
    return lab


def set_verdict(lab: QLabel, level: str, text: str) -> None:
    color = LEVEL_COLORS.get(level, GREY)
    title = {"ok": "OK", "suspect": "SUSPECT", "bad": "PROBLEM", "pending": "WAITING"}.get(level, level.upper())
    lab.setText(f"<b style='color:{color}'>{title}</b> &nbsp; {text}")
    lab.setStyleSheet(f"QLabel {{ padding: 8px; border: 1px solid {color}; border-radius: 4px; }}")


class Card(QGroupBox):
    """A small titled box of 'label: value' lines."""

    def __init__(self, title: str, keys: list[str]):
        super().__init__(title)
        lay = QFormLayout(self)
        self.values = {}
        for k in keys:
            v = QLabel("-")
            v.setTextInteractionFlags(Qt.TextSelectableByMouse)
            lay.addRow(k, v)
            self.values[k] = v

    def set(self, key: str, text: str, color: str | None = None) -> None:
        lab = self.values[key]
        lab.setText(text)
        lab.setStyleSheet(f"color: {color};" if color else "")


# ---------------------------------------------------------------------------
class SourcetableDialog(QDialog):
    def __init__(self, parent, table_data):
        super().__init__(parent)
        self.setWindowTitle("Caster sourcetable")
        self.resize(980, 520)
        lay = QVBoxLayout(self)
        self.filter = QLineEdit()
        self.filter.setPlaceholderText("Filter (mountpoint, place, format, ...)")
        lay.addWidget(self.filter)
        self.t = table(["Mountpoint", "Identifier", "Format", "Messages", "Systems", "Network", "Country",
                        "Lat", "Lon", "GGA", "Network RTK", "Auth", "Generator", "Bitrate"])
        self.t.setSortingEnabled(True)
        lay.addWidget(self.t)
        self.streams = table_data.streams
        rows = []
        for s in self.streams:
            rows.append([s.mount, s.identifier, s.format, s.format_details, s.nav_system, s.network, s.country,
                         fmt(s.lat, ".3f"), fmt(s.lon, ".3f"), "yes" if s.nmea else "no",
                         "yes" if s.solution == 1 else "no", s.auth, s.generator, s.bitrate or ""])
        fill(self.t, rows)
        self.t.horizontalHeader().setSectionResizeMode(3, QHeaderView.Interactive)
        self.t.setColumnWidth(3, 260)
        bb = QDialogButtonBox(QDialogButtonBox.Ok | QDialogButtonBox.Cancel)
        bb.accepted.connect(self.accept)
        bb.rejected.connect(self.reject)
        self.t.doubleClicked.connect(self.accept)
        lay.addWidget(bb)
        self.filter.textChanged.connect(self._filter)

    def _filter(self, text):
        text = text.lower()
        for r in range(self.t.rowCount()):
            hay = " ".join(self.t.item(r, c).text().lower() for c in range(self.t.columnCount()))
            self.t.setRowHidden(r, bool(text) and text not in hay)

    def selected(self):
        r = self.t.currentRow()
        if r < 0:
            return None
        mount = self.t.item(r, 0).text()
        return next((s for s in self.streams if s.mount == mount), None)


# ---------------------------------------------------------------------------
class StreamPanel(QGroupBox):
    """Connection settings for one stream (base or reference)."""

    def __init__(self, window, role: str, title: str, help_text: str, recording: bool):
        super().__init__(title)
        self.window, self.role = window, role
        lay = QVBoxLayout(self)
        hl = QLabel(help_text)
        hl.setWordWrap(True)
        hl.setStyleSheet(f"color: {GREY};")
        lay.addWidget(hl)
        self.editor = LinkEditor()
        self.editor.browse_requested.connect(self.browse)
        lay.addWidget(self.editor)
        self.rec_box = None
        if recording:
            self.rec_box = QGroupBox("Recording")
            f = QFormLayout(self.rec_box)
            self.rec_dir = QLineEdit(default_record_dir())
            pick = QPushButton("...")
            pick.setMaximumWidth(32)
            pick.clicked.connect(self._pick_dir)
            dl = QHBoxLayout()
            dl.addWidget(self.rec_dir)
            dl.addWidget(pick)
            f.addRow("Folder", dl)
            self.rec_rinex = QCheckBox("RINEX 3.04 observation + navigation files")
            self.rec_raw = QCheckBox("Raw RTCM (exactly as received)")
            f.addRow(self.rec_rinex)
            f.addRow(self.rec_raw)
            self.rec_period = QComboBox()
            for label, v in (("15 minutes", "15M"), ("1 hour", "01H"), ("6 hours", "06H"), ("1 day", "01D")):
                self.rec_period.addItem(label, v)
            self.rec_period.setCurrentIndex(1)
            f.addRow("New file every", self.rec_period)
            self.rec_marker = QLineEdit()
            self.rec_marker.setPlaceholderText("4-character station name, e.g. FARM")
            self.rec_marker.setMaxLength(9)
            f.addRow("Marker name", self.rec_marker)
            lay.addWidget(self.rec_box)
        bl = QHBoxLayout()
        self.connect_btn = QPushButton("Connect")
        self.connect_btn.clicked.connect(self.toggle)
        self.status = QLabel("not connected")
        bl.addWidget(self.connect_btn)
        bl.addWidget(self.status, 1)
        lay.addLayout(bl)
        lay.addStretch(1)

    def _pick_dir(self):
        d = QFileDialog.getExistingDirectory(self, "Recording folder", self.rec_dir.text())
        if d:
            self.rec_dir.setText(d)

    def record_config(self) -> RecordConfig | None:
        if self.rec_box is None:
            return None
        return RecordConfig(directory=self.rec_dir.text().strip(), raw=self.rec_raw.isChecked(),
                            rinex=self.rec_rinex.isChecked(), period=self.rec_period.currentData(),
                            marker=self.rec_marker.text().strip().upper())

    def browse(self):
        c = self.editor.config()
        if not c.host:
            QMessageBox.information(self, "Sourcetable", "Enter the caster address first.")
            return
        QApplication.setOverrideCursor(Qt.WaitCursor)
        try:
            st = self.window.engine.call(fetch_sourcetable, c.host, c.port, c.user, c.password, c.ntrip_version,
                                         timeout=25)
        except Exception as e:  # noqa: BLE001
            QApplication.restoreOverrideCursor()
            QMessageBox.warning(self, "Sourcetable", f"Could not get the sourcetable:\n{e}")
            return
        QApplication.restoreOverrideCursor()
        self.editor.n_mount.clear()
        self.editor.n_mount.addItems([s.mount for s in st.streams])
        dlg = SourcetableDialog(self, st)
        if dlg.exec() and dlg.selected():
            s = dlg.selected()
            self.editor.n_mount.setCurrentText(s.mount)
            self.editor.n_gga.setChecked(s.nmea)
            if s.nmea and not self.editor.n_lat.text() and not math.isnan(s.lat):
                self.editor.n_lat.setText(f"{s.lat:.4f}")
                self.editor.n_lon.setText(f"{s.lon:.4f}")

    def toggle(self):
        snap = self.window.last.get("sessions", {}).get(self.role) if self.window.last else None
        running = snap is not None and snap["state"] not in ("stopped", "finished")
        if running:
            self.window.engine.stop_stream(self.role)
        else:
            c = self.editor.config()
            err = self._check(c)
            if err:
                QMessageBox.warning(self, "Connection", err)
                return
            rec = self.record_config()
            if rec and (rec.rinex or rec.raw):
                try:
                    os.makedirs(rec.directory, exist_ok=True)
                except OSError as e:
                    QMessageBox.warning(self, "Recording", f"Cannot use the folder:\n{e}")
                    return
            self.window.engine.start_stream(self.role, c, rec)
            self.window.save_settings()
        QTimer.singleShot(200, self.window.refresh)

    @staticmethod
    def _check(c: LinkConfig) -> str:
        if c.kind == "ntrip" and (not c.host or not c.mount):
            return "Enter the caster address and the mountpoint (use Browse... to list them)."
        if c.kind == "tcp" and not c.host:
            return "Enter the host."
        if c.kind == "serial" and not c.device:
            return "Choose the serial port."
        if c.kind == "file" and not os.path.isfile(c.path):
            return "Choose an existing RTCM file."
        return ""

    def update_state(self, snap):
        if snap is None:
            self.status.setText("not connected")
            self.connect_btn.setText("Connect")
            return
        st = snap["state"]
        running = st not in ("stopped", "finished")
        self.connect_btn.setText("Disconnect" if running else "Connect")
        color = {"connected": GREEN, "error": RED, "reconnecting": AMBER, "connecting": AMBER}.get(st, GREY)
        extra = f" - {snap['error']}" if snap.get("error") else ""
        if snap.get("progress") is not None and st == "connected":
            extra += f" ({snap['progress'] * 100:.0f}%)"
        self.status.setText(f"<span style='color:{color}'>&#9679;</span> {st}{extra}")


# ---------------------------------------------------------------------------
class MainWindow(QMainWindow):
    def __init__(self, engine: Engine):
        super().__init__()
        self.engine = engine
        self.last: dict = {}
        self.setWindowTitle(f"Castor Inspector {__version__}")
        self.resize(1280, 860)
        self.tabs = QTabWidget()
        self.setCentralWidget(self.tabs)
        self.view_role = QComboBox()
        self.view_role.addItem("Base station", "base")
        self.view_role.addItem("Reference station", "reference")
        self._build_toolbar()
        self.tabs.addTab(self._connect_tab(), "Connect")
        self.tabs.addTab(self._health_tab(), "Health")
        self.tabs.addTab(self._signals_tab(), "Signals")
        self.tabs.addTab(self._sky_tab(), "Sky")
        self.tabs.addTab(self._charts_tab(), "Charts")
        self.tabs.addTab(self._survey_tab(), "Base position check")
        self.tabs.addTab(self._rover_tab(), "Rover / A-B test")
        self.tabs.addTab(self._log_tab(), "Log")
        self.load_settings()
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.refresh)
        self.timer.start(1000)
        self.tabs.currentChanged.connect(lambda _: self.refresh())
        self.statusBar().showMessage("Ready")

    # -- layout ----------------------------------------------------------
    def _build_toolbar(self):
        tb = self.addToolBar("main")
        tb.setMovable(False)
        tb.addWidget(QLabel(" Showing: "))
        tb.addWidget(self.view_role)
        self.view_role.currentIndexChanged.connect(lambda _: self.refresh())
        tb.addSeparator()
        a = QAction("Reset statistics", self)
        a.setToolTip("Start the health statistics and the position average again")
        a.triggered.connect(lambda: self.engine.reset_statistics(self.role))
        tb.addAction(a)
        a = QAction("Export report...", self)
        a.triggered.connect(self.export_report)
        tb.addAction(a)
        a = QAction("Open recording folder", self)
        a.triggered.connect(self.open_folder)
        tb.addAction(a)
        tb.addSeparator()
        a = QAction("About", self)
        a.triggered.connect(self.about)
        tb.addAction(a)

    @property
    def role(self) -> str:
        return self.view_role.currentData()

    def _connect_tab(self):
        w = QWidget()
        lay = QHBoxLayout(w)
        self.base_panel = StreamPanel(
            self, "base", "Base station under test",
            "The RTCM 3 stream of the base you want to inspect: from your caster (NTRIP), straight from "
            "the receiver (TCP or serial), or a recorded file.", recording=True)
        self.ref_panel = StreamPanel(
            self, "reference", "Reference station (optional)",
            "A second stream with trusted coordinates (a CORS, or another of your bases) within about "
            "30 km. Used for the centimetre-level check of the base coordinates on the 'Base position "
            "check' tab.", recording=False)
        lay.addWidget(self.base_panel, 1)
        lay.addWidget(self.ref_panel, 1)
        return w

    def _health_tab(self):
        w = QWidget()
        lay = QVBoxLayout(w)
        top = QHBoxLayout()
        self.c_conn = Card("Stream", ["Source", "State", "Data rate", "Connected for", "Frames / CRC errors",
                                      "Latency"])
        self.c_station = Card("Station", ["Station ID", "Position (ARP)", "Ellipsoidal height",
                                          "Antenna", "Receiver", "Firmware"])
        self.c_obs = Card("Observations", ["Epoch interval", "Satellites now", "Systems", "Completeness",
                                           "Missing epochs", "Ephemerides"])
        for c in (self.c_conn, self.c_station, self.c_obs):
            top.addWidget(c, 1)
        lay.addLayout(top)
        split = QSplitter(Qt.Horizontal)
        ib = QGroupBox("Findings")
        il = QVBoxLayout(ib)
        self.issues = QTextBrowser()
        il.addWidget(self.issues)
        split.addWidget(ib)
        mb = QGroupBox("Messages received")
        ml = QVBoxLayout(mb)
        self.msg_table = table(["Type", "Description", "Count", "Interval (s)", "Last seen"])
        ml.addWidget(self.msg_table)
        split.addWidget(mb)
        split.setSizes([520, 640])
        lay.addWidget(split, 1)
        return w

    def _signals_tab(self):
        w = QWidget()
        lay = QVBoxLayout(w)
        bb = QGroupBox("Per signal band (satellites above 10 deg)")
        bl = QVBoxLayout(bb)
        self.band_table = table(["System", "Band", "Signals", "Observations", "Mean C/N0 > 30 deg (dB-Hz)",
                                 "Slips / 1000 obs", "Code multipath RMS (m)"])
        self.band_table.setMaximumHeight(200)
        bl.addWidget(self.band_table)
        lay.addWidget(bb)
        sb = QGroupBox("Per satellite and signal")
        sl = QVBoxLayout(sb)
        self.sig_table = table(["Satellite", "Elevation", "Azimuth", "Signal", "C/N0", "Mean C/N0", "Lock (s)",
                                "Slips", "Half-cycle", "Multipath RMS (m)", "Expected / seen", "Tracked"])
        sl.addWidget(self.sig_table)
        lay.addWidget(sb, 1)
        return w

    def _sky_tab(self):
        w = QWidget()
        lay = QHBoxLayout(w)
        left = QVBoxLayout()
        self.sky = SkyPlot()
        left.addWidget(self.sky, 1)
        note = QLabel("Filled circles: tracked, coloured by C/N0 (green > 45, yellow-green > 38, amber > 32, red "
                      "below). Dashed: above the horizon by ephemeris but not tracked. Red sectors: where "
                      "expected data is missing - obstructions or a masked antenna.")
        note.setWordWrap(True)
        note.setStyleSheet(f"color: {GREY};")
        left.addWidget(note)
        lay.addLayout(left, 3)
        right = QVBoxLayout()
        self.cn0_bars = BarChart("C/N0 of the first signal per satellite (dB-Hz)")
        right.addWidget(self.cn0_bars, 2)
        self.obstr = QTextBrowser()
        right.addWidget(self.obstr, 1)
        lay.addLayout(right, 2)
        return w

    def _charts_tab(self):
        w = QWidget()
        lay = QGridLayout(w)
        self.p_nsat = TimePlot("Satellites tracked")
        self.p_cn0 = TimePlot("Mean C/N0 above 30 deg", " dB")
        self.p_spp_h = TimePlot("Point position minus published (m)", " m")
        self.p_spp_xy = ScatterPlot("Point positions around the published position", min_half_range=1.0)
        lay.addWidget(self.p_nsat, 0, 0)
        lay.addWidget(self.p_cn0, 0, 1)
        lay.addWidget(self.p_spp_h, 1, 0)
        lay.addWidget(self.p_spp_xy, 1, 1)
        return w

    def _survey_tab(self):
        w = QWidget()
        lay = QVBoxLayout(w)
        g1 = QGroupBox("1. Autonomous position average (from the base's own data, any location)")
        l1 = QGridLayout(g1)
        self.spp_verdict = verdict_label()
        l1.addWidget(self.spp_verdict, 0, 0, 1, 2)
        self.spp_card = Card("", ["Averaged over", "Solutions", "East offset", "North offset", "Up offset",
                                  "Horizontal offset", "Scatter (1 sigma E/N/U)", "Uncertainty of the mean",
                                  "Last solution"])
        l1.addWidget(self.spp_card, 1, 0)
        self.spp_scatter = ScatterPlot("Point positions (E/N) around the published position", min_half_range=1.0)
        l1.addWidget(self.spp_scatter, 1, 1)
        l1.setColumnStretch(1, 1)
        lay.addWidget(g1, 3)
        g2 = QGroupBox("2. Carrier-phase check against the reference station (centimetres)")
        l2 = QGridLayout(g2)
        self.bl_verdict = verdict_label()
        l2.addWidget(self.bl_verdict, 0, 0, 1, 2)
        self.bl_card = Card("", ["Baseline length", "Common satellites", "Fixed ambiguities", "East", "North",
                                 "Up", "Sigma", "Epochs"])
        l2.addWidget(self.bl_card, 1, 0)
        self.bl_plot = TimePlot("Estimated coordinate error of the base (cm)", " cm")
        l2.addWidget(self.bl_plot, 1, 1)
        l2.setColumnStretch(1, 1)
        lay.addWidget(g2, 2)
        note = QLabel("Notes: no antenna phase-centre model is applied (a few cm vertically). The published "
                      "coordinates may be in another datum than the broadcast orbits (WGS84/ITRF); NAD83 and "
                      "ITRF differ by 1-2 m in North America. A rover fixed to this base inherits any base "
                      "coordinate error one-to-one.")
        note.setWordWrap(True)
        note.setStyleSheet(f"color: {GREY};")
        lay.addWidget(note)
        return w

    def _rover_tab(self):
        outer = QWidget()
        ol = QHBoxLayout(outer)
        # settings column
        sc = QScrollArea()
        sc.setWidgetResizable(True)
        sw = QWidget()
        sl = QVBoxLayout(sw)
        g = QGroupBox("NovAtel rover (SMART7 / OEM7)")
        gl = QVBoxLayout(g)
        self.rv_link = LinkEditor(kinds=("serial", "tcp"))
        gl.addWidget(self.rv_link)
        f = QFormLayout()
        self.rv_port = QComboBox()
        self.rv_port.setEditable(True)
        self.rv_port.addItems(["THISPORT", "COM1", "COM2", "COM3", "USB1", "USB2", "ICOM1"])
        self.rv_port.setToolTip("The receiver's own name for the port this computer is plugged into")
        f.addRow("Receiver port", self.rv_port)
        self.rv_configure = QCheckBox("Set up logging on the receiver (not saved; no SAVECONFIG)")
        self.rv_configure.setChecked(True)
        f.addRow(self.rv_configure)
        self.rv_rate = QComboBox()
        for lab, v in (("1 Hz", 1.0), ("2 Hz", 2.0), ("5 Hz", 5.0)):
            self.rv_rate.addItem(lab, v)
        f.addRow("Position rate", self.rv_rate)
        gl.addLayout(f)
        sl.addWidget(g)
        ga = QGroupBox("Corrections A (e.g. the MAC network mountpoint)")
        al = QVBoxLayout(ga)
        self.rv_a_label = QLineEdit("MAC")
        al.addWidget(self.rv_a_label)
        self.rv_a = LinkEditor(kinds=("ntrip", "tcp"))
        self.rv_a.n_gga.setChecked(True)
        self.rv_a.browse_requested.connect(lambda: self._browse_for(self.rv_a))
        al.addWidget(self.rv_a)
        sl.addWidget(ga)
        gb = QGroupBox("Corrections B (optional, e.g. a single-base mountpoint)")
        gb.setCheckable(True)
        gb.setChecked(False)
        self.rv_b_box = gb
        bl = QVBoxLayout(gb)
        self.rv_b_label = QLineEdit("Single base")
        bl.addWidget(self.rv_b_label)
        self.rv_b = LinkEditor(kinds=("ntrip", "tcp"))
        self.rv_b.n_gga.setChecked(True)
        self.rv_b.browse_requested.connect(lambda: self._browse_for(self.rv_b))
        bl.addWidget(self.rv_b)
        f2 = QFormLayout()
        self.rv_switch = QSpinBox()
        self.rv_switch.setRange(1, 240)
        self.rv_switch.setValue(15)
        self.rv_switch.setSuffix(" min")
        f2.addRow("Switch A/B every", self.rv_switch)
        bl.addLayout(f2)
        sl.addWidget(gb)
        gc = QGroupBox("Control point (known position of the rover antenna, optional)")
        gc.setCheckable(True)
        gc.setChecked(False)
        self.rv_ctrl_box = gc
        cl = QFormLayout(gc)
        self.rv_lat = make_double(-90, 90, 9)
        self.rv_lon = make_double(-180, 180, 9)
        self.rv_h = make_double(-500, 9000, 3, suffix=" m")
        cl.addRow("Latitude", self.rv_lat)
        cl.addRow("Longitude", self.rv_lon)
        cl.addRow("Ellipsoidal height", self.rv_h)
        use = QPushButton("Use current rover position")
        use.clicked.connect(self._use_rover_position)
        cl.addRow(use)
        sl.addWidget(gc)
        fl = QFormLayout()
        self.rv_csv = QLineEdit(str(Path(default_record_dir()) / "rover_positions.csv"))
        fl.addRow("Log positions to", self.rv_csv)
        sl.addLayout(fl)
        bl2 = QHBoxLayout()
        self.rv_start = QPushButton("Start rover session")
        self.rv_start.clicked.connect(self.toggle_rover)
        bl2.addWidget(self.rv_start)
        sl.addLayout(bl2)
        sl.addStretch(1)
        sc.setWidget(sw)
        sc.setMinimumWidth(420)
        ol.addWidget(sc, 0)
        # results column
        rc = QVBoxLayout()
        top = QHBoxLayout()
        self.rv_card = Card("Rover", ["State", "Receiver", "Solution", "Position", "Sigma (lat/lon/hgt)",
                                      "Differential age", "Base station / distance", "Satellites",
                                      "Corrections", "Receiver status"])
        top.addWidget(self.rv_card, 1)
        self.rv_scatter = ScatterPlot("Fixed positions (E/N) per correction source")
        top.addWidget(self.rv_scatter, 1)
        rc.addLayout(top, 3)
        self.rv_verdict = verdict_label()
        rc.addWidget(self.rv_verdict)
        self.rv_table = table(["Source", "Time used", "Fix rate", "Median time to fix", "Segments without fix",
                               "Mean E/N/U (cm)", "Scatter E/N/U (cm)", "95% horiz / vert (cm)",
                               "Diff. age (s)", "Base IDs", "Network msgs"])
        self.rv_table.setMaximumHeight(130)
        rc.addWidget(self.rv_table)
        self.rv_plot = TimePlot("Rover position minus reference: horizontal (cm)", " cm")
        rc.addWidget(self.rv_plot, 2)
        cmd = QHBoxLayout()
        self.rv_cmd = QLineEdit()
        self.rv_cmd.setPlaceholderText("Send a command to the receiver, e.g. LOG RANGEA ONCE  (use with care)")
        send = QPushButton("Send")
        send.clicked.connect(self._send_rover_cmd)
        self.rv_cmd.returnPressed.connect(self._send_rover_cmd)
        cmd.addWidget(self.rv_cmd, 1)
        cmd.addWidget(send)
        rc.addLayout(cmd)
        ol.addLayout(rc, 1)
        return outer

    def _log_tab(self):
        w = QWidget()
        lay = QVBoxLayout(w)
        self.log_view = QPlainTextEdit()
        self.log_view.setReadOnly(True)
        self.log_view.setFont(QFont("Consolas" if sys.platform == "win32" else "Monospace", 9))
        lay.addWidget(self.log_view)
        self._log_count = 0
        return w

    # -- actions -----------------------------------------------------------
    def _browse_for(self, editor: LinkEditor):
        c = editor.config()
        if not c.host:
            QMessageBox.information(self, "Sourcetable", "Enter the caster address first.")
            return
        QApplication.setOverrideCursor(Qt.WaitCursor)
        try:
            st = self.engine.call(fetch_sourcetable, c.host, c.port, c.user, c.password, c.ntrip_version,
                                  timeout=25)
        except Exception as e:  # noqa: BLE001
            QApplication.restoreOverrideCursor()
            QMessageBox.warning(self, "Sourcetable", f"Could not get the sourcetable:\n{e}")
            return
        QApplication.restoreOverrideCursor()
        dlg = SourcetableDialog(self, st)
        if dlg.exec() and dlg.selected():
            s = dlg.selected()
            editor.n_mount.setCurrentText(s.mount)
            editor.n_gga.setChecked(s.nmea or editor.n_gga.isChecked())

    def _use_rover_position(self):
        r = (self.last or {}).get("rover") or {}
        p = r.get("position")
        if not p or p.get("quality") not in ("fixed",):
            QMessageBox.information(self, "Control point", "The rover has no fixed RTK position yet.")
            return
        self.rv_lat.setValue(p["lat"])
        self.rv_lon.setValue(p["lon"])
        self.rv_h.setValue(p["h"])

    def toggle_rover(self):
        r = (self.last or {}).get("rover")
        if r and r["state"] not in ("stopped",):
            self.engine.stop_rover()
            QTimer.singleShot(200, self.refresh)
            return
        link = self.rv_link.config()
        if link.kind == "serial" and not link.device:
            QMessageBox.warning(self, "Rover", "Choose the rover's serial port.")
            return
        if link.kind == "tcp" and not link.host:
            QMessageBox.warning(self, "Rover", "Enter the rover's address.")
            return
        sources = []
        a = self.rv_a.config()
        if a.host:
            sources.append((self.rv_a_label.text().strip() or "A", a))
        if self.rv_b_box.isChecked():
            b = self.rv_b.config()
            if b.host:
                sources.append((self.rv_b_label.text().strip() or "B", b))
        if len(sources) == 2 and sources[0][0] == sources[1][0]:
            sources[1] = (sources[1][0] + " (B)", sources[1][1])
        ctrl = None
        if self.rv_ctrl_box.isChecked():
            ctrl = ControlPoint(self.rv_lat.value(), self.rv_lon.value(), self.rv_h.value())
        cfg = RoverConfig(rover=link, rx_port=self.rv_port.currentText().strip() or "THISPORT",
                          configure=self.rv_configure.isChecked(), rate=self.rv_rate.currentData(),
                          sources=sources, switch_every=self.rv_switch.value() * 60.0, control=ctrl,
                          csv_path=self.rv_csv.text().strip())
        self.engine.start_rover(cfg)
        self.save_settings()
        QTimer.singleShot(300, self.refresh)

    def _send_rover_cmd(self):
        cmd = self.rv_cmd.text().strip()
        if not cmd:
            return
        risky = cmd.upper().split()[0] in ("FRESET", "RESET", "SAVECONFIG", "FIX", "RTKSOURCE", "RTKNETWORK",
                                           "UNLOGALL", "INTERFACEMODE", "SERIALCONFIG", "COM")
        if risky and QMessageBox.question(
                self, "Receiver command",
                f"'{cmd}' changes how the receiver works (and may cut this connection). Send it?") \
                != QMessageBox.Yes:
            return
        self.engine.rover_command(cmd)
        self.rv_cmd.clear()

    def open_folder(self):
        d = self.base_panel.rec_dir.text().strip() or default_record_dir()
        os.makedirs(d, exist_ok=True)
        from PySide6.QtCore import QUrl
        from PySide6.QtGui import QDesktopServices
        QDesktopServices.openUrl(QUrl.fromLocalFile(d))

    def about(self):
        QMessageBox.about(self, "Castor Inspector",
                          f"<b>Castor Inspector {__version__}</b><br>RTK base station observation, health and "
                          "survey checks, RINEX recording, NovAtel rover and MAC vs single-base testing.<br><br>"
                          "Part of the Castor NTRIP caster project.")

    def export_report(self):
        if not self.last:
            return
        p, _ = QFileDialog.getSaveFileName(self, "Save report", str(Path(default_record_dir()) / "report.html"),
                                           "HTML (*.html)")
        if not p:
            return
        Path(p).write_text(build_report(self.last), encoding="utf-8")
        self.statusBar().showMessage(f"Report saved: {p}", 8000)

    # -- settings ------------------------------------------------------------
    def save_settings(self):
        d = {"base": self.base_panel.editor.config().to_dict(), "reference": self.ref_panel.editor.config().to_dict(),
             "record": self.base_panel.record_config().__dict__,
             "rover": {"link": self.rv_link.config().to_dict(), "port": self.rv_port.currentText(),
                       "configure": self.rv_configure.isChecked(), "a": self.rv_a.config().to_dict(),
                       "a_label": self.rv_a_label.text(), "b": self.rv_b.config().to_dict(),
                       "b_label": self.rv_b_label.text(), "b_on": self.rv_b_box.isChecked(),
                       "switch": self.rv_switch.value(), "ctrl_on": self.rv_ctrl_box.isChecked(),
                       "ctrl": [self.rv_lat.value(), self.rv_lon.value(), self.rv_h.value()],
                       "csv": self.rv_csv.text()}}
        for k in ("base", "reference"):
            d[k]["password"] = ""          # never stored in clear text
        d["rover"]["a"]["password"] = d["rover"]["b"]["password"] = ""
        try:
            path = settings_path()
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_text(json.dumps(d, indent=1))
        except OSError:
            pass

    def load_settings(self):
        try:
            d = json.loads(settings_path().read_text())
        except (OSError, ValueError):
            return
        try:
            self.base_panel.editor.set_config(LinkConfig.from_dict(d.get("base")))
            self.ref_panel.editor.set_config(LinkConfig.from_dict(d.get("reference")))
            rec = d.get("record") or {}
            self.base_panel.rec_dir.setText(rec.get("directory") or default_record_dir())
            self.base_panel.rec_rinex.setChecked(bool(rec.get("rinex")))
            self.base_panel.rec_raw.setChecked(bool(rec.get("raw")))
            i = self.base_panel.rec_period.findData(rec.get("period", "01H"))
            self.base_panel.rec_period.setCurrentIndex(max(i, 0))
            self.base_panel.rec_marker.setText(rec.get("marker", ""))
            r = d.get("rover") or {}
            if r:
                self.rv_link.set_config(LinkConfig.from_dict(r.get("link")))
                self.rv_port.setCurrentText(r.get("port", "THISPORT"))
                self.rv_configure.setChecked(r.get("configure", True))
                self.rv_a.set_config(LinkConfig.from_dict(r.get("a")))
                self.rv_a_label.setText(r.get("a_label", "MAC"))
                self.rv_b.set_config(LinkConfig.from_dict(r.get("b")))
                self.rv_b_label.setText(r.get("b_label", "Single base"))
                self.rv_b_box.setChecked(r.get("b_on", False))
                self.rv_switch.setValue(int(r.get("switch", 15)))
                self.rv_ctrl_box.setChecked(r.get("ctrl_on", False))
                lat, lon, h = r.get("ctrl", [0, 0, 0])
                self.rv_lat.setValue(lat)
                self.rv_lon.setValue(lon)
                self.rv_h.setValue(h)
                self.rv_csv.setText(r.get("csv", self.rv_csv.text()))
        except Exception:  # noqa: BLE001 - a broken settings file must not stop the program
            pass

    def closeEvent(self, ev):
        self.save_settings()
        self.timer.stop()
        self.engine.shutdown()
        super().closeEvent(ev)

    # -- refresh -------------------------------------------------------------
    def refresh(self):
        try:
            self.last = self.engine.snapshot()
        except Exception as e:  # noqa: BLE001
            self.statusBar().showMessage(f"engine not responding: {e}")
            return
        snap = self.last
        sessions = snap["sessions"]
        self.base_panel.update_state(sessions.get("base"))
        self.ref_panel.update_state(sessions.get("reference"))
        s = sessions.get(self.role)
        tab = self.tabs.tabText(self.tabs.currentIndex())
        if tab == "Health":
            self._refresh_health(s, snap)
        elif tab == "Signals":
            self._refresh_signals(s)
        elif tab == "Sky":
            self._refresh_sky(s)
        elif tab == "Charts":
            self._refresh_charts(s)
        elif tab == "Base position check":
            self._refresh_survey(s, snap)
        elif tab == "Rover / A-B test":
            self._refresh_rover(snap.get("rover"))
        elif tab == "Log":
            self._refresh_log(snap)
        b = sessions.get("base")
        msg = "Base: " + (f"{b['state']}, {b['epoch_sats']} satellites, {b['kbps']:.1f} kbit/s" if b else "-")
        r = snap.get("rover")
        if r:
            p = r.get("position")
            msg += "   Rover: " + (f"{p['type']}" if p else r["state"])
        self.statusBar().showMessage(msg)

    def _refresh_health(self, s, snap):
        if s is None:
            self.issues.setHtml("<p>Not connected. Set up the stream on the <b>Connect</b> tab.</p>")
            fill(self.msg_table, [])
            return
        q = s["quality"]
        c = self.c_conn
        c.set("Source", s["source"])
        c.set("State", s["state"] + (f" - {s['error']}" if s["error"] else ""),
              {"connected": GREEN, "error": RED}.get(s["state"], AMBER))
        c.set("Data rate", f"{s['kbps']:.1f} kbit/s, {s['bytes'] / 1024:.0f} KB total")
        c.set("Connected for", fmt_age(s["connected_for"]))
        c.set("Frames / CRC errors", f"{s['frames']} / {s['crc_errors']}"
              + (f" ({s['junk']} junk bytes)" if s["junk"] else ""), RED if s["crc_errors"] else None)
        lat = q.get("latency")
        c.set("Latency", "-" if lat is None else f"{lat:.2f} s", AMBER if lat and lat > 2 else None)
        st = s["station"]
        d = s["descriptor"]
        c = self.c_station
        if st:
            c.set("Station ID", str(st["id"]))
            c.set("Position (ARP)", f"{st['lat']:.8f}, {st['lon']:.8f}")
            c.set("Ellipsoidal height", f"{st['h']:.3f} m" + (f" (antenna height {st['antenna_height']:.3f} m)"
                                                               if st["antenna_height"] else ""))
        else:
            c.set("Station ID", "no 1005/1006 received", AMBER)
            c.set("Position (ARP)", "-")
            c.set("Ellipsoidal height", "-")
        c.set("Antenna", (d.get("antenna") or "-") + (f"  s/n {d['antenna_serial']}" if d.get("antenna_serial") else ""))
        c.set("Receiver", (d.get("receiver") or "-") + (f"  s/n {d['receiver_serial']}" if d.get("receiver_serial") else ""))
        c.set("Firmware", d.get("firmware") or "-")
        c = self.c_obs
        iv = q.get("interval")
        c.set("Epoch interval", "-" if iv is None else f"{iv:g} s")
        now = q.get("sats_now") or {}
        c.set("Satellites now", str(sum(now.values())))
        c.set("Systems", ", ".join(f"{SYS_NAMES.get(k, k)} {v}" for k, v in
                                   sorted(now.items(), key=lambda kv: "GRECJSI".find(kv[0]))) or "-")
        comp = q.get("completeness")
        c.set("Completeness", "-" if comp is None else f"{comp * 100:.1f}%",
              None if comp is None or comp > 0.9 else (AMBER if comp > 0.75 else RED))
        c.set("Missing epochs", f"{q['missing_epochs']} (longest gap {q['max_gap']:.0f} s)")
        c.set("Ephemerides", ", ".join(f"{SYS_NAMES.get(k, k)} {v}" for k, v in snap["nav"].items()) or
              "none yet (broadcast 1019/1020/104x needed for elevations and position checks)",
              None if snap["nav"] else AMBER)
        html = []
        for i in s["issues"]:
            col = LEVEL_COLORS.get(i["severity"], GREY)
            html.append(f"<p><b style='color:{col}'>{i['severity'].upper()}</b> <b>{i['title']}</b><br>"
                        f"{i['detail']}</p>")
        sv = s["spp"]["verdict"]
        if sv["level"] in ("suspect", "bad"):
            html.insert(0, f"<p><b style='color:{LEVEL_COLORS[sv['level']]}'>POSITION</b> {sv['text']}</p>")
        if not html:
            html = [f"<p style='color:{GREEN}'><b>No problems found</b> in {q['epochs']} epochs.</p>"]
        self.issues.setHtml("".join(html))
        rows, colors = [], {}
        for k, m in enumerate(s["messages"]):
            rows.append([m["type"], m["name"], m["count"], fmt(m["interval"], ".1f"), fmt_age(m["age"])])
            if m["age"] is not None and m["interval"] and m["age"] > 3 * m["interval"] + 5:
                colors[k] = AMBER
        fill(self.msg_table, rows, colors)

    def _refresh_signals(self, s):
        if s is None:
            fill(self.band_table, [])
            fill(self.sig_table, [])
            return
        rows, colors = [], {}
        for k, (key, b) in enumerate(sorted(s["quality"]["bands"].items(), key=lambda kv: ("GRECJSI".find(kv[0][0]), kv[0]))):
            rows.append([SYS_NAMES.get(key[0], key[0]), key[1], ", ".join(b["codes"]), b["obs"],
                         fmt(b["cn0_high"], ".1f"), fmt(b["slips_per_1000"], ".1f"), fmt(b["mp_rms"], ".2f")])
            if b["cn0_high"] is not None and b["cn0_high"] < 40:
                colors[(k, 4)] = AMBER if b["cn0_high"] >= 35 else RED
            if b["slips_per_1000"] is not None and b["slips_per_1000"] > 5:
                colors[(k, 5)] = AMBER if b["slips_per_1000"] <= 20 else RED
            if b["mp_rms"] is not None and b["mp_rms"] > 0.5:
                colors[(k, 6)] = AMBER if b["mp_rms"] <= 1.0 else RED
        fill(self.band_table, rows, colors)
        rows, colors = [], {}
        for sat in s["sats"]:
            for sig in sat["signals"]:
                k = len(rows)
                rows.append([sat["sid"], fmt(sat["el"], ".0f"), fmt(sat["az"], ".0f"), sig["code"],
                             fmt(sig["cnr"], ".1f") if sig["current"] else "-", fmt(sig["cnr_mean"], ".1f"),
                             fmt(sig["lock_s"], ".0f") if sig["current"] else "-", sig["slips"], sig["half"] or "",
                             fmt(sig["mp_rms"], ".2f"), f"{sat['expected']} / {sat['seen']}" if sat["expected"] else "",
                             "yes" if sig["current"] else "no"])
                if sig["current"]:
                    colors[(k, 4)] = cn0_color(sig["cnr"]).name()
                else:
                    colors[k] = GREY
                if sig["slips"] > 3:
                    colors[(k, 7)] = AMBER
            if not sat["signals"] and sat["expected"]:
                rows.append([sat["sid"], fmt(sat["el"], ".0f"), fmt(sat["az"], ".0f"), "-", "-", "-", "-", "", "",
                             "", f"{sat['expected']} / {sat['seen']}", "not tracked"])
                colors[len(rows) - 1] = RED
        fill(self.sig_table, rows, colors)

    def _refresh_sky(self, s):
        if s is None:
            self.sky.set_data([])
            self.cn0_bars.set_bars([])
            return
        sats = []
        bars = []
        for sat in s["sats"]:
            cur = [g for g in sat["signals"] if g["current"]]
            cn0 = cur[0]["cnr"] if cur else 0.0
            if sat["el"] is not None and (sat["tracked"] or sat["el"] > 0):
                sats.append((sat["sid"], sat["az"], sat["el"], cn0, sat["tracked"]))
            if cur:
                bars.append((sat["sid"], cn0, cn0_color(cn0).name()))
        exp, seen = s["sky_expected"], s["sky_seen"]
        missing = [[(1 - min(1.0, seen[a][e] / exp[a][e])) if exp[a][e] >= 30 else None
                    for e in range(len(exp[0]))] for a in range(len(exp))]
        self.sky.set_data(sats, missing)
        self.cn0_bars.set_bars(bars)
        obs = s["obstructions"]
        if obs:
            self.obstr.setHtml("<b>Sky sectors with missing data</b><br>" + "<br>".join(
                f"azimuth {a}-{a + 30} deg, elevation {e}-{e + 10} deg: {f * 100:.0f}% received" for a, e, f in obs))
        else:
            self.obstr.setHtml("<b>Sky sectors with missing data</b><br>none found"
                               if any(any(v >= 30 for v in row) for row in exp)
                               else "Sky coverage needs ephemerides and a few minutes of data.")

    def _refresh_charts(self, s):
        if s is None:
            for p in (self.p_nsat, self.p_cn0, self.p_spp_h):
                p.set_series([])
            self.p_spp_xy.set_groups([])
            return
        ns = s["nsat_series"]
        syss = sorted({k for _, d in ns for k in d}, key="GRECJSI".find)
        series = [("total", "#444444", [(gps_to_unix(t), sum(d.values())) for t, d in ns])]
        series += [(SYS_NAMES.get(k, k), SYS_COLORS.get(k, GREY), [(gps_to_unix(t), d.get(k, 0)) for t, d in ns])
                   for k in syss]
        self.p_nsat.set_series(series)
        self.p_cn0.set_series([("", BLUE, [(gps_to_unix(t), v) for t, v in s["cn0_series"]])])
        sp = s["spp"]["series"]
        self.p_spp_h.set_series([("East", SERIES[0], [(gps_to_unix(t), e) for t, e, n, u in sp]),
                                 ("North", SERIES[1], [(gps_to_unix(t), n) for t, e, n, u in sp]),
                                 ("Up", SERIES[2], [(gps_to_unix(t), u) for t, e, n, u in sp])])
        self.p_spp_xy.set_groups([("point positions", BLUE, [(e, n) for _, e, n, _ in sp])])

    def _refresh_survey(self, s, snap):
        if s is None:
            set_verdict(self.spp_verdict, "pending", "Connect the base stream first.")
        else:
            sp = s["spp"]
            set_verdict(self.spp_verdict, sp["verdict"]["level"], sp["verdict"]["text"])
            st = sp["stats"]
            c = self.spp_card
            if st:
                c.set("Averaged over", f"{st['span'] / 3600:.2f} h")
                c.set("Solutions", str(st["n"]))
                c.set("East offset", f"{st['east']:+.2f} m")
                c.set("North offset", f"{st['north']:+.2f} m")
                c.set("Up offset", f"{st['up']:+.2f} m")
                c.set("Horizontal offset", f"{st['horizontal']:.2f} m")
                c.set("Scatter (1 sigma E/N/U)", " / ".join(f"{v:.2f}" for v in st["std"]) + " m")
                c.set("Uncertainty of the mean", " / ".join(f"{v:.2f}" for v in st["sigma_mean"]) + " m")
            last = sp["last"]
            if last:
                c.set("Last solution", f"{last['llh'][0]:.7f}, {last['llh'][1]:.7f}, {last['llh'][2]:.1f} m  "
                                       f"({last['nsat']} sats, PDOP {last['pdop']:.1f}"
                                       + (", single frequency" if not last["iono_free"] else "") + ")")
            self.spp_scatter.set_groups([("point positions", BLUE, [(e, n) for _, e, n, _ in sp["series"]])])
        bl = snap["baseline"]
        ref = snap["sessions"].get("reference")
        if ref is None:
            set_verdict(self.bl_verdict, "pending", "Connect a reference station on the Connect tab to check the "
                                                    "base coordinates to centimetres (GPS L1/L2).")
        else:
            set_verdict(self.bl_verdict, bl["verdict"]["level"], bl["verdict"]["text"])
        r = bl["result"]
        c = self.bl_card
        if r:
            c.set("Baseline length", f"{r['baseline_km']:.2f} km",
                  AMBER if r["baseline_km"] and r["baseline_km"] > 30 else None)
            c.set("Common satellites", str(r["sats"]))
            c.set("Fixed ambiguities", str(r["fixed"]))
            c.set("East", f"{r['east'] * 100:+.1f} cm")
            c.set("North", f"{r['north'] * 100:+.1f} cm")
            c.set("Up", f"{r['up'] * 100:+.1f} cm")
            c.set("Sigma", f"{r['sigma'] * 100:.1f} cm")
            c.set("Epochs", str(r["epochs"]))
        h = bl["history"]
        self.bl_plot.set_series([("East", SERIES[0], [(gps_to_unix(t), e * 100) for t, e, n, u, _ in h]),
                                 ("North", SERIES[1], [(gps_to_unix(t), n * 100) for t, e, n, u, _ in h]),
                                 ("Up", SERIES[2], [(gps_to_unix(t), u * 100) for t, e, n, u, _ in h])])

    def _refresh_rover(self, r):
        running = r is not None and r["state"] != "stopped"
        self.rv_start.setText("Stop rover session" if running else "Start rover session")
        if r is None:
            set_verdict(self.rv_verdict, "pending", "Connect the NovAtel rover and at least one correction source.")
            return
        c = self.rv_card
        c.set("State", r["state"] + (f" - {r['error']}" if r["error"] else ""),
              GREEN if r["state"] == "connected" else AMBER)
        v = r["version"]
        if v:
            c.set("Receiver", f"{v.get('model', '')} s/n {v.get('enclosure_psn') or v.get('psn', '')} "
                              f"firmware {v.get('firmware', '')}")
        p = r["position"]
        if p:
            col = {"fixed": GREEN, "float": AMBER}.get(p["quality"], RED)
            c.set("Solution", f"{p['type']} - {p['desc']}", col)
            c.set("Position", f"{p['lat']:.9f}, {p['lon']:.9f}, {p['h']:.3f} m (ellipsoid, {p['datum']})")
            c.set("Sigma (lat/lon/hgt)", " / ".join(f"{x * 100:.1f}" for x in p["sig"]) + " cm")
            c.set("Differential age", f"{p['diff_age']:.1f} s", AMBER if p["diff_age"] > 5 else None)
            c.set("Base station / distance", f"{p['station']}" + (f" / {r['base_km']:.1f} km" if r["base_km"] else ""))
            c.set("Satellites", f"{p['used']} used of {p['tracked']} tracked")
        cor = r["corrections"]
        nxt = cor.get("next_switch")
        c.set("Corrections", f"{cor['state'] or '-'}, {cor['bytes'] / 1024:.0f} KB"
              + (f", switch in {fmt_age(nxt)}" if nxt is not None else ""))
        rx = r["rxstatus"] or {}
        flags = (rx.get("errors") or []) + (rx.get("warnings") or [])
        c.set("Receiver status", "; ".join(flags[:4]) if flags else ("no errors or warnings" if rx else "-"),
              (RED if rx.get("errors") else AMBER) if flags else None)
        comp = r["comparison"]
        rows = []
        for sr in comp["sources"]:
            rows.append([sr["label"], fmt_age(sr["seconds"]), fmt((sr["fix_rate"] or 0) * 100, ".0f") + "%"
                         if sr["fix_rate"] is not None else "-", fmt(sr["ttff_median"], ".0f", "-") + " s"
                         if sr["ttff_median"] is not None else "-", sr["no_fix_segments"],
                         " / ".join(fmt(sr.get(k, None) and sr[k] * 100, "+.1f") for k in ("mean_e", "mean_n", "mean_u"))
                         if "mean_e" in sr else "-",
                         " / ".join(fmt(sr[k] * 100, ".1f") for k in ("std_e", "std_n", "std_u")) if "std_e" in sr else "-",
                         f"{sr['h95'] * 100:.1f} / {sr['v95'] * 100:.1f}" if "h95" in sr else "-",
                         fmt(sr["diff_age"], ".1f"), ", ".join(sr["stations"]),
                         ", ".join(str(m) for m in sr["network_messages"]) or "none"])
        fill(self.rv_table, rows)
        if comp["verdict"]:
            set_verdict(self.rv_verdict, "ok", comp["verdict"])
        else:
            set_verdict(self.rv_verdict, "pending",
                        "Collecting fixed solutions from each source (30 or more each are needed for the "
                        f"comparison; reference: {comp['reference']}).")
        groups = {}
        series = {}
        prev = None
        for t, src, q, e, n, u in r["history"]:
            src = src or "settling"
            if q == "fixed" and not math.isnan(e):
                groups.setdefault(src, []).append((e, n))
            if prev is not None and prev != src:
                series.setdefault(prev, []).append((t, None))      # break the line between segments
            prev = src
            series.setdefault(src, []).append((t, math.hypot(e, n) * 100 if not math.isnan(e) else None))
        labels = [s["label"] for s in comp["sources"]]
        self.rv_scatter.set_groups([(k, SERIES[i % len(SERIES)], groups.get(k, [])) for i, k in enumerate(labels)])
        self.rv_plot.set_series([(k, SERIES[i % len(SERIES)], series.get(k, [])) for i, k in enumerate(labels)])

    def _refresh_log(self, snap):
        logs = snap["logs"]
        new = logs[-(len(logs) - min(self._log_count, len(logs))):] if len(logs) > self._log_count else []
        if len(logs) < self._log_count:
            self.log_view.clear()
            new = logs
        for t, level, text in new:
            self.log_view.appendPlainText(f"{time.strftime('%H:%M:%S', time.localtime(t))}  {level:7s} {text}")
        self._log_count = len(logs)


# ---------------------------------------------------------------------------
def build_report(snap: dict) -> str:
    """A self-contained HTML report of the current state."""
    from html import escape
    out = ["<html><head><meta charset='utf-8'><title>Castor Inspector report</title><style>"
           "body{font-family:Segoe UI,Arial,sans-serif;margin:24px;} table{border-collapse:collapse;margin:8px 0}"
           "td,th{border:1px solid #ccc;padding:3px 8px;text-align:left} h2{margin-top:28px}</style></head><body>",
           f"<h1>Castor Inspector report</h1><p>{time.strftime('%Y-%m-%d %H:%M:%S UTC', time.gmtime())}</p>"]
    for role, s in snap["sessions"].items():
        out.append(f"<h2>{escape(role.title())}: {escape(s['source'])}</h2>")
        st = s["station"]
        if st:
            out.append(f"<p>Station {st['id']}: {st['lat']:.8f}, {st['lon']:.8f}, {st['h']:.3f} m (ARP, ellipsoid)</p>")
        d = s["descriptor"]
        if d:
            out.append("<p>" + escape(", ".join(f"{k}: {v}" for k, v in d.items())) + "</p>")
        q = s["quality"]
        out.append(f"<p>{q['epochs']} epochs, interval {q['interval']} s, completeness "
                   f"{fmt(q['completeness'] and q['completeness'] * 100, '.1f')}%, missing epochs "
                   f"{q['missing_epochs']}</p>")
        out.append("<h3>Findings</h3><ul>" + "".join(
            f"<li><b>{escape(i['severity'])}</b>: {escape(i['title'])} - {escape(i['detail'])}</li>"
            for i in s["issues"]) + "</ul>" if s["issues"] else "<p>No problems found.</p>")
        out.append("<h3>Signals</h3><table><tr><th>Band</th><th>Signals</th><th>Obs</th><th>C/N0 &gt;30&deg;</th>"
                   "<th>Slips/1000</th><th>MP RMS (m)</th></tr>")
        for k, b in sorted(s["quality"]["bands"].items()):
            out.append(f"<tr><td>{k}</td><td>{', '.join(b['codes'])}</td><td>{b['obs']}</td>"
                       f"<td>{fmt(b['cn0_high'], '.1f')}</td><td>{fmt(b['slips_per_1000'], '.1f')}</td>"
                       f"<td>{fmt(b['mp_rms'], '.2f')}</td></tr>")
        out.append("</table><h3>Messages</h3><table><tr><th>Type</th><th>Name</th><th>Count</th><th>Interval</th></tr>")
        for m in s["messages"]:
            out.append(f"<tr><td>{m['type']}</td><td>{escape(m['name'])}</td><td>{m['count']}</td>"
                       f"<td>{fmt(m['interval'], '.1f')}</td></tr>")
        out.append("</table>")
        v = s["spp"]["verdict"]
        out.append(f"<h3>Position check</h3><p><b>{v['level'].upper()}</b> {escape(v['text'])}</p>")
    b = snap["baseline"]
    if b["result"]:
        out.append(f"<h2>Baseline check</h2><p><b>{b['verdict']['level'].upper()}</b> {escape(b['verdict']['text'])}</p>")
    r = snap.get("rover")
    if r:
        out.append("<h2>Rover comparison</h2>")
        out.append(f"<p>{escape(r['comparison']['verdict'] or 'Not enough data yet.')}</p><table><tr><th>Source</th>"
                   "<th>Fix rate</th><th>Median TTFF (s)</th><th>Mean E/N/U (cm)</th><th>95% H/V (cm)</th></tr>")
        for sr in r["comparison"]["sources"]:
            out.append(f"<tr><td>{escape(sr['label'])}</td><td>{fmt(sr['fix_rate'] and sr['fix_rate'] * 100, '.0f')}%</td>"
                       f"<td>{fmt(sr['ttff_median'], '.0f')}</td><td>"
                       + (" / ".join(f"{sr[k] * 100:+.1f}" for k in ("mean_e", "mean_n", "mean_u")) if "mean_e" in sr else "-")
                       + "</td><td>" + (f"{sr['h95'] * 100:.1f} / {sr['v95'] * 100:.1f}" if "h95" in sr else "-")
                       + "</td></tr>")
        out.append("</table>")
    out.append("</body></html>")
    return "\n".join(out)


def main(argv=None) -> int:
    app = QApplication.instance() or QApplication(sys.argv if argv is None else argv)
    app.setApplicationName("Castor Inspector")
    app.setOrganizationName("Castor")
    icon = Path(__file__).with_name("icon.svg")
    if icon.exists():
        app.setWindowIcon(QIcon(str(icon)))
    if sys.platform == "win32":
        app.setStyle("Fusion")
    engine = Engine()
    win = MainWindow(engine)
    win.show()
    return app.exec()


if __name__ == "__main__":
    sys.exit(main())
