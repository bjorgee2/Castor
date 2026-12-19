"""Castor desktop GUI (Qt / PySide6)."""
from __future__ import annotations

import copy
import logging
import socket
import sys
import time
from pathlib import Path

from PySide6.QtCore import QObject, Qt, QTimer, Signal
from PySide6.QtGui import QAction, QColor, QFont, QIcon, QPainter, QPixmap
from PySide6.QtWidgets import (
    QAbstractItemView, QApplication, QFileDialog, QHBoxLayout, QHeaderView, QLabel, QMainWindow,
    QMessageBox, QPlainTextEdit, QPushButton, QSizePolicy, QTableWidget, QTableWidgetItem,
    QTabWidget, QToolBar, QVBoxLayout, QWidget,
)

from .. import __version__
from .. import config as C
from ..rtcm3 import describe
from ..service import CasterService
from .dialogs import MountDialog, OutputDialog, SettingsDialog, UserDialog

GREEN, RED, GREY, AMBER = "#2e9d47", "#c62828", "#8a8a8a", "#d08a00"


def fmt_bytes(n: float) -> str:
    for unit in ("B", "KB", "MB", "GB"):
        if n < 1024:
            return f"{n:.0f} {unit}" if unit == "B" else f"{n:.1f} {unit}"
        n /= 1024
    return f"{n:.1f} TB"


def fmt_age(seconds: float) -> str:
    seconds = int(max(0, seconds))
    if seconds < 60:
        return f"{seconds}s"
    if seconds < 3600:
        return f"{seconds // 60}m {seconds % 60:02d}s"
    return f"{seconds // 3600}h {seconds % 3600 // 60:02d}m"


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


def app_icon() -> QIcon:
    path = Path(__file__).resolve().parent.parent.parent / "packaging" / "castor.svg"
    return QIcon(str(path)) if path.exists() else dot_icon(GREEN)


def local_addresses() -> list[str]:
    addrs = set()
    try:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.connect(("10.255.255.255", 1))
        addrs.add(s.getsockname()[0])
        s.close()
    except OSError:
        pass
    return sorted(addrs) or ["127.0.0.1"]


class LogBridge(QObject, logging.Handler):
    line = Signal(str)

    def __init__(self):
        QObject.__init__(self)
        logging.Handler.__init__(self)
        self.setFormatter(logging.Formatter("%(asctime)s  %(levelname)-7s %(message)s", "%H:%M:%S"))

    def emit(self, record):  # noqa: D401 (logging API)
        try:
            self.line.emit(self.format(record))
        except RuntimeError:
            pass


def make_table(headers: list[str]) -> QTableWidget:
    t = QTableWidget(0, len(headers))
    t.setHorizontalHeaderLabels(headers)
    t.setSelectionBehavior(QAbstractItemView.SelectRows)
    t.setSelectionMode(QAbstractItemView.SingleSelection)
    t.setEditTriggers(QAbstractItemView.NoEditTriggers)
    t.verticalHeader().setVisible(False)
    t.setAlternatingRowColors(True)
    h = t.horizontalHeader()
    h.setSectionResizeMode(QHeaderView.ResizeToContents)
    h.setStretchLastSection(True)
    return t


def set_row(table: QTableWidget, row: int, values: list, icon: QIcon | None = None, key=None) -> None:
    for col, val in enumerate(values):
        item = table.item(row, col)
        if item is None:
            item = QTableWidgetItem()
            table.setItem(row, col, item)
        item.setText("" if val is None else str(val))
        if col == 0:
            item.setData(Qt.UserRole, key)
            if icon is not None:
                item.setIcon(icon)


class MainWindow(QMainWindow):
    def __init__(self, cfg_path: str):
        super().__init__()
        self.cfg_path = cfg_path
        self.cfg = C.Config.load(cfg_path)
        self.service = CasterService()
        self.snapshot: dict | None = None
        self.setWindowTitle(f"Castor NTRIP Caster {__version__}")
        self.setWindowIcon(app_icon())
        self.resize(1180, 720)

        self.icons = {c: dot_icon(c) for c in (GREEN, RED, GREY, AMBER)}
        self._build_toolbar()
        self.tabs = QTabWidget()
        self.setCentralWidget(self.tabs)
        self.tabs.addTab(self._mounts_tab(), "Mountpoints")
        self.tabs.addTab(self._rovers_tab(), "Rovers")
        self.tabs.addTab(self._mac_tab(), "MAC network")
        self.tabs.addTab(self._users_tab(), "Users")
        self.tabs.addTab(self._outputs_tab(), "Outputs / John Deere")
        self.tabs.addTab(self._log_tab(), "Log")
        self.statusBar().showMessage("Stopped")

        self.log_bridge = LogBridge()
        self.log_bridge.line.connect(self._append_log)
        logging.getLogger("castor").addHandler(self.log_bridge)
        logging.getLogger("castor").setLevel(logging.INFO)

        self.refresh_config_tables()
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.poll)
        self.timer.start(1000)

        if any(m.enabled for m in self.cfg.mounts):
            QTimer.singleShot(200, self.start_caster)

    # ------------------------------------------------------------------ UI
    def _build_toolbar(self) -> None:
        tb = QToolBar("Main")
        tb.setMovable(False)
        tb.setToolButtonStyle(Qt.ToolButtonTextBesideIcon)
        self.addToolBar(tb)
        self.start_btn = QPushButton("  Start caster  ")
        self.start_btn.setMinimumHeight(34)
        f = self.start_btn.font(); f.setBold(True); self.start_btn.setFont(f)
        self.start_btn.clicked.connect(self.toggle_caster)
        tb.addWidget(self.start_btn)
        tb.addSeparator()
        self.state_label = QLabel()
        self.state_label.setTextInteractionFlags(Qt.TextSelectableByMouse)
        self.state_label.setContentsMargins(10, 0, 10, 0)
        tb.addWidget(self.state_label)
        spacer = QWidget(); spacer.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Preferred)
        tb.addWidget(spacer)
        for text, slot in (("Settings…", self.edit_settings), ("Import…", self.import_config),
                           ("Export…", self.export_config)):
            act = QAction(text, self)
            act.triggered.connect(slot)
            tb.addAction(act)
        self._update_state_label()

    def _buttons(self, *specs) -> QHBoxLayout:
        row = QHBoxLayout()
        for text, slot in specs:
            if text is None:
                row.addStretch(1)
                continue
            b = QPushButton(text)
            b.clicked.connect(slot)
            row.addWidget(b)
        return row

    def _mounts_tab(self) -> QWidget:
        w = QWidget(); v = QVBoxLayout(w)
        self.mount_table = make_table(["Mountpoint", "Type", "Status", "Source / members", "Station",
                                       "Position", "Data rate", "Rovers", "Messages"])
        self.mount_table.doubleClicked.connect(lambda: self.edit_mount())
        v.addWidget(self.mount_table)
        v.addLayout(self._buttons(("Add single base…", lambda: self.edit_mount(new=C.SINGLE)),
                                  ("Add network (iMAX / MAC / VRS)…", lambda: self.edit_mount(new=C.IMAX)),
                                  ("Edit…", self.edit_mount), ("Remove", self.remove_mount), (None, None),
                                  ("Copy connection info", self.copy_conn_info)))
        return w

    def _mac_tab(self) -> QWidget:
        w = QWidget(); v = QVBoxLayout(w)
        lbl = QLabel("Baselines processed by the built-in MAC engine.  A baseline delivers corrections "
                     "once at least 4 satellites have fixed ambiguities (this usually takes a few minutes "
                     "after start-up).  ΔZTD is the relative zenith troposphere delay; a coordinate "
                     "warning means the base coordinates disagree with the GNSS data.")
        lbl.setWordWrap(True)
        v.addWidget(lbl)
        self.mac_table = make_table(["Network", "Baseline", "Length", "Satellites", "WL fixed",
                                     "Fixed", "RMS", "ΔZTD", "Coordinate check", "Resets", "Updated"])
        v.addWidget(self.mac_table)
        return w

    def _rovers_tab(self) -> QWidget:
        w = QWidget(); v = QVBoxLayout(w)
        self.rover_table = make_table(["Rover", "User", "Mountpoint", "Status", "Serving base", "Distance",
                                       "Position (GGA)", "Fix", "Sent", "Connected", "Client"])
        v.addWidget(self.rover_table)
        v.addLayout(self._buttons((None, None), ("Disconnect rover", self.kick_rover)))
        return w

    def _users_tab(self) -> QWidget:
        w = QWidget(); v = QVBoxLayout(w)
        self.user_table = make_table(["User", "Enabled", "Mountpoints", "Max connections", "Online now"])
        self.user_table.doubleClicked.connect(lambda: self.edit_user())
        v.addWidget(self.user_table)
        v.addLayout(self._buttons(("Add user…", lambda: self.edit_user(new=True)), ("Edit…", self.edit_user),
                                  ("Remove", self.remove_user), (None, None)))
        return w

    def _outputs_tab(self) -> QWidget:
        w = QWidget(); v = QVBoxLayout(w)
        info = QLabel(
            "Outputs actively send corrections from a base to equipment that is not an NTRIP rover: "
            "a radio modem on a serial port, a TCP/serial bridge, or another caster.  "
            "<b>John Deere:</b> StarFire receivers with 3rd-party RTK can also connect directly as rovers – "
            "give their mountpoint the “John Deere StarFire” message profile.")
        info.setWordWrap(True)
        v.addWidget(info)
        self.output_table = make_table(["Output", "From", "Send to", "Profile", "Format", "Status", "Sent", "Note"])
        self.output_table.doubleClicked.connect(lambda: self.edit_output())
        v.addWidget(self.output_table)
        v.addLayout(self._buttons(("Add John Deere output…", lambda: self.edit_output(new=True, deere=True)),
                                  ("Add output…", lambda: self.edit_output(new=True)),
                                  ("Edit…", self.edit_output), ("Remove", self.remove_output), (None, None)))
        return w

    def _log_tab(self) -> QWidget:
        w = QWidget(); v = QVBoxLayout(w)
        self.log_view = QPlainTextEdit()
        self.log_view.setReadOnly(True)
        self.log_view.setMaximumBlockCount(5000)
        self.log_view.setFont(QFont("Monospace", 9))
        v.addWidget(self.log_view)
        v.addLayout(self._buttons((None, None), ("Clear", self.log_view.clear)))
        return w

    def _append_log(self, line: str) -> None:
        self.log_view.appendPlainText(line)

    # ------------------------------------------------------------ caster
    def toggle_caster(self) -> None:
        if self.service.running:
            self.service.stop()
            logging.getLogger("castor").info("Caster stopped by user")
        else:
            self.start_caster()
        self._update_state_label()

    def start_caster(self) -> None:
        problems = self.cfg.validate()
        if problems:
            QMessageBox.warning(self, "Configuration problems",
                                "Fix these first:\n\n• " + "\n• ".join(problems))
            return
        try:
            self.service.start(self.cfg)
        except OSError as exc:
            QMessageBox.critical(self, "Cannot start",
                                 f"Could not listen on port {self.cfg.port}:\n{exc}\n\n"
                                 "Is another caster running?  Change the port under Settings.")
        except Exception as exc:
            QMessageBox.critical(self, "Cannot start", str(exc))
        self._update_state_label()

    def _update_state_label(self) -> None:
        if self.service.running:
            self.start_btn.setText("  Stop caster  ")
            self.start_btn.setStyleSheet(f"QPushButton {{ color: {RED}; }}")
            addrs = ", ".join(f"{a}:{self.cfg.port}" for a in local_addresses())
            self.state_label.setText(f"<b style='color:{GREEN}'>● Running</b> &nbsp; rovers and bases "
                                     f"connect to <b>{addrs}</b>")
        else:
            self.start_btn.setText("  Start caster  ")
            self.start_btn.setStyleSheet(f"QPushButton {{ color: {GREEN}; }}")
            self.state_label.setText(f"<b style='color:{GREY}'>● Stopped</b>")

    def save_and_apply(self) -> None:
        self.cfg.save(self.cfg_path)
        problems = self.cfg.validate()
        if self.service.running:
            if problems:
                self.statusBar().showMessage("Saved – not applied: " + "; ".join(problems), 10000)
            else:
                try:
                    self.service.apply(self.cfg)
                    self.statusBar().showMessage("Saved and applied", 4000)
                except Exception as exc:
                    QMessageBox.critical(self, "Could not apply", str(exc))
        self.refresh_config_tables()
        self._update_state_label()

    def poll(self) -> None:
        self.snapshot = self.service.snapshot() if self.service.running else None
        self.refresh_live()

    # ------------------------------------------------------------ tables
    def refresh_config_tables(self) -> None:
        self.refresh_live()
        t = self.user_table
        t.setRowCount(len(self.cfg.users))
        online = {}
        for c in (self.snapshot or {}).get("clients", []):
            online[c["user"]] = online.get(c["user"], 0) + 1
        for r, u in enumerate(self.cfg.users):
            set_row(t, r, [u.username, "yes" if u.enabled else "no",
                           "all" if "*" in u.mounts else ", ".join(u.mounts),
                           u.max_connections or "unlimited", online.get(u.username, 0)],
                    self.icons[GREEN if u.enabled else GREY], u.username)

    def selected_key(self, table: QTableWidget):
        rows = table.selectionModel().selectedRows()
        if not rows:
            return None
        item = table.item(rows[0].row(), 0)
        return item.data(Qt.UserRole) if item else None

    def refresh_live(self) -> None:
        snap = self.snapshot or {}
        streams = {s["name"]: s for s in snap.get("streams", [])}
        nets = {n["name"]: n for n in snap.get("networks", [])}
        clients = snap.get("clients", [])
        per_mount: dict[str, int] = {}
        per_base: dict[str, int] = {}
        for c in clients:
            per_mount[c["mount"]] = per_mount.get(c["mount"], 0) + 1
            if c["base"]:
                per_base[c["base"]] = per_base.get(c["base"], 0) + 1

        # mountpoints
        t = self.mount_table
        t.setRowCount(len(self.cfg.mounts))
        running = self.service.running
        for r, m in enumerate(self.cfg.mounts):
            kind = C.KIND_LABELS[m.kind]
            tip = ""
            if not m.enabled:
                vals = [m.name, kind, "disabled", "", "", "", "", "", ""]
                set_row(t, r, vals, self.icons[GREY], m.name)
                continue
            if m.is_network:
                n = nets.get(m.name, {})
                members = ", ".join(m.members)
                engine = f" + engine {m.engine_host}" if m.engine_host else (
                    " + built-in MAC engine" if m.kind == C.MAC else
                    " (nearest-base mode – no engine)" if m.kind == C.VRS else "")
                online = n.get("online", 0)
                status = f"{online}/{len(m.members)} bases online" if running else "stopped"
                color = (GREEN if online == len(m.members) else AMBER if online else RED) if running else GREY
                if m.engine_host and running:
                    color = GREEN
                vals = [m.name, kind, status, members + engine, "", "", "", per_mount.get(m.name, 0), ""]
            else:
                s = streams.get(m.name, {})
                src = C.SOURCE_LABELS[m.source].split(" (")[0]
                if m.source in (C.SRC_NTRIP, C.SRC_TCP):
                    src = f"{m.host}:{m.port}" + (f"/{m.remote_mount}" if m.source == C.SRC_NTRIP else "")
                elif m.source == C.SRC_SERIAL:
                    src = f"{m.serial_port} @ {m.baudrate}"
                if s.get("online"):
                    age = time.time() - (s.get("last_data") or 0)
                    status = "online" if age < 10 else f"online, no data {fmt_age(age)}"
                    color = GREEN if age < 10 else AMBER
                    src = s.get("source", src) + (f"  [{s['agent']}]" if s.get("agent") else "")
                else:
                    status = "waiting for base" if running else "stopped"
                    color = RED if running else GREY
                pos = f"{s['lat']:.6f}, {s['lon']:.6f}" if s.get("lat") is not None else (
                    f"{m.latitude:.6f}, {m.longitude:.6f}" if (m.latitude or m.longitude) else "")
                msgs = s.get("messages", {})
                conv = s.get("converted", {})
                msg_txt = " ".join(f"{k}" for k in msgs if k)
                if conv:
                    msg_txt += "  + " + " ".join(f"{k}*" for k in conv)
                rovers = per_mount.get(m.name, 0) + per_base.get(m.name, 0)
                vals = [m.name, kind, status, src, s.get("station_id") or "", pos,
                        f"{s.get('rate_bps', 0):.0f} bit/s" if s.get("online") else "", rovers, msg_txt]
                tip = "\n".join(f"{k} {describe(k)}: {v}" for k, v in msgs.items())
                if conv:
                    tip += "\n\n* converted from MSM by Castor:\n" + "\n".join(
                        f"{k} {describe(k)}: {v}" for k, v in conv.items())
                if s.get("glonass_no_channel"):
                    tip += ("\n\nGLONASS satellites left out of 1012 until their channel number is known "
                            "(base needs MSM5/7 or 1020): " + ", ".join(f"R{x:02d}" for x in s["glonass_no_channel"]))
            set_row(t, r, vals, self.icons[color], m.name)
            t.item(r, 8).setToolTip(tip)

        # rovers
        t = self.rover_table
        t.setRowCount(len(clients))
        now = time.time()
        for r, c in enumerate(sorted(clients, key=lambda c: c["connected_at"])):
            pos = f"{c['lat']:.6f}, {c['lon']:.6f}" if c["lat"] is not None else "–"
            fixq = {0: "none", 1: "GPS", 2: "DGPS", 4: "RTK fixed", 5: "RTK float"}.get(c["fix_quality"], c["fix_quality"])
            dist = f"{c['distance_km']:.1f} km" if c["distance_km"] is not None else ""
            color = GREEN if c["bytes_out"] else AMBER
            set_row(t, r, [c["peer"], c["user"], c["mount"], c["status"], c["base"], dist, pos,
                           fixq if c["fix_quality"] is not None else "", fmt_bytes(c["bytes_out"]),
                           fmt_age(now - c["connected_at"]), c["agent"]], self.icons[color], c["id"])

        # MAC baselines
        rows = [(n["name"], b) for n in snap.get("networks", []) for b in n.get("baselines", [])]
        t = self.mac_table
        t.setRowCount(len(rows))
        for r, (net, b) in enumerate(rows):
            fixed = b["nl_fixed"] >= 4 and b["age"] is not None and b["age"] < 15
            color = GREEN if fixed else AMBER if b["sats"] else RED
            if b.get("coord_warning"):
                color = AMBER
                check = f"⚠ {b['offset_mm']:.0f} ± {b['offset_sigma_mm']:.0f} mm"
            else:
                check = f"ok ({b['offset_mm']:.0f} ± {b['offset_sigma_mm']:.0f} mm)"
            set_row(t, r, [net, f"{b['a']} – {b['b']}", f"{b['km']:.1f} km", b["sats"], b["wl_fixed"],
                           b["nl_fixed"], f"{b['rms_mm']:.1f} mm" if b["nl_fixed"] else "",
                           f"{b['dztd_mm']:+.0f} mm", check, b["resets"],
                           fmt_age(b["age"]) if b["age"] is not None else "–"],
                    self.icons[color], (net, b["a"], b["b"]))

        # outputs
        outs = {o["name"]: o for o in snap.get("outputs", [])}
        t = self.output_table
        t.setRowCount(len(self.cfg.outputs))
        for r, o in enumerate(self.cfg.outputs):
            s = outs.get(o.name, {})
            target = {C.OUT_SERIAL: f"serial {o.serial_port} @ {o.baudrate}",
                      C.OUT_TCP_CLIENT: f"tcp {o.host}:{o.port}",
                      C.OUT_TCP_SERVER: f"listen {o.host or '0.0.0.0'}:{o.port}",
                      C.OUT_NTRIP_PUSH: f"ntrip {o.host}:{o.port}/{o.remote_mount}"}[o.kind]
            status = s.get("status", "stopped" if o.enabled else "disabled")
            color = GREY if not s else (RED if status.startswith("error") else GREEN)
            set_row(t, r, [o.name, o.mount, target, C.PROFILES[o.profile][0],
                           "external converter" if o.encoder == C.ENC_EXTERNAL else "RTCM 3",
                           status, fmt_bytes(s.get("bytes_out", 0)), o.note], self.icons[color], o.name)

        nb = sum(1 for s in streams.values() if s["online"])
        if running:
            self.statusBar().showMessage(f"{nb} base(s) online · {len(clients)} rover(s) connected · "
                                         f"{snap.get('total_connections', 0)} connections since start")

    # ------------------------------------------------------------ actions
    def edit_mount(self, new: str | None = None) -> None:
        cur = None
        if not new:
            key = self.selected_key(self.mount_table)
            cur = self.cfg.mount(key) if key else None
            if cur is None:
                return
        else:
            cur = None
        dlg = MountDialog(self, self.cfg, cur)
        if new and not cur:
            dlg.kind.setCurrentIndex(dlg.kind.findData(new))
        if dlg.exec():
            m = dlg.result_mount
            if cur:
                self._rename_refs(cur.name, m.name)
                self.cfg.mounts[self.cfg.mounts.index(cur)] = m
            else:
                self.cfg.mounts.append(m)
            self.save_and_apply()
            if not self.service.running and not self.cfg.validate():
                self.start_caster()

    def _rename_refs(self, old: str, new: str) -> None:
        if old == new:
            return
        for m in self.cfg.mounts:
            m.members = [new if x == old else x for x in m.members]
        for u in self.cfg.users:
            u.mounts = [new if x == old else x for x in u.mounts]
        for o in self.cfg.outputs:
            if o.mount == old:
                o.mount = new

    def remove_mount(self) -> None:
        key = self.selected_key(self.mount_table)
        m = self.cfg.mount(key) if key else None
        if not m:
            return
        if QMessageBox.question(self, "Remove", f"Remove mountpoint {m.name}?") != QMessageBox.Yes:
            return
        self.cfg.mounts.remove(m)
        for x in self.cfg.mounts:
            if m.name in x.members:
                x.members.remove(m.name)
        self.cfg.outputs = [o for o in self.cfg.outputs if o.mount != m.name]
        self.save_and_apply()

    def copy_conn_info(self) -> None:
        key = self.selected_key(self.mount_table)
        m = self.cfg.mount(key) if key else None
        if not m:
            return
        addr = local_addresses()[0]
        if m.is_network or m.source != C.SRC_PUSH:
            text = (f"Rover settings for {m.name}\n  Host: {addr}\n  Port: {self.cfg.port}\n"
                    f"  Mountpoint: {m.name}\n  User/password: your rover account\n"
                    + ("  Send NMEA GGA: YES (required)\n" if m.is_network else ""))
        else:
            text = (f"Base station (NTRIP server) settings for {m.name}\n  Caster host: {addr}\n"
                    f"  Port: {self.cfg.port}\n  Mountpoint: {m.name}\n  Password: (the source password)\n"
                    f"  Protocol: NTRIP 1 (SOURCE) or NTRIP 2 (POST{', user ' + m.source_user if m.source_user else ''})\n\n"
                    f"Rover settings: host {addr}, port {self.cfg.port}, mountpoint {m.name}")
        QApplication.clipboard().setText(text)
        QMessageBox.information(self, "Copied to clipboard", text)

    def edit_user(self, new: bool = False) -> None:
        cur = None
        if not new:
            key = self.selected_key(self.user_table)
            cur = self.cfg.user(key) if key else None
            if not cur:
                return
        dlg = UserDialog(self, self.cfg, cur)
        if dlg.exec():
            if cur:
                self.cfg.users[self.cfg.users.index(cur)] = dlg.result_user
            else:
                self.cfg.users.append(dlg.result_user)
            self.save_and_apply()

    def remove_user(self) -> None:
        key = self.selected_key(self.user_table)
        u = self.cfg.user(key) if key else None
        if u and QMessageBox.question(self, "Remove", f"Remove user {u.username}?") == QMessageBox.Yes:
            self.cfg.users.remove(u)
            self.save_and_apply()

    def edit_output(self, new: bool = False, deere: bool = False) -> None:
        cur = None
        if not new:
            key = self.selected_key(self.output_table)
            cur = next((o for o in self.cfg.outputs if o.name == key), None)
            if not cur:
                return
        if not any(not m.is_network for m in self.cfg.mounts):
            QMessageBox.information(self, "No base yet", "Add a single-base mountpoint first.")
            return
        dlg = OutputDialog(self, self.cfg, cur, deere=deere)
        if dlg.exec():
            if cur:
                self.cfg.outputs[self.cfg.outputs.index(cur)] = dlg.result_output
            else:
                self.cfg.outputs.append(dlg.result_output)
            self.save_and_apply()

    def remove_output(self) -> None:
        key = self.selected_key(self.output_table)
        o = next((o for o in self.cfg.outputs if o.name == key), None)
        if o and QMessageBox.question(self, "Remove", f"Remove output {o.name}?") == QMessageBox.Yes:
            self.cfg.outputs.remove(o)
            self.save_and_apply()

    def kick_rover(self) -> None:
        cid = self.selected_key(self.rover_table)
        if cid is not None:
            self.service.kick(cid)

    def edit_settings(self) -> None:
        new = copy.deepcopy(self.cfg)
        if SettingsDialog(self, new).exec():
            self.cfg = new
            self.save_and_apply()

    def import_config(self) -> None:
        path, _ = QFileDialog.getOpenFileName(self, "Import configuration", "", "JSON (*.json)")
        if not path:
            return
        try:
            self.cfg = C.Config.load(path)
        except Exception as exc:
            QMessageBox.critical(self, "Import failed", str(exc))
            return
        self.save_and_apply()

    def export_config(self) -> None:
        path, _ = QFileDialog.getSaveFileName(self, "Export configuration", "castor-config.json", "JSON (*.json)")
        if path:
            self.cfg.save(path)

    def closeEvent(self, event) -> None:
        if self.service.running and self.snapshot and self.snapshot.get("clients"):
            if QMessageBox.question(self, "Quit", "Rovers are connected.  Stop the caster and quit?") != QMessageBox.Yes:
                event.ignore()
                return
        logging.getLogger("castor").removeHandler(self.log_bridge)
        self.timer.stop()
        self.service.shutdown()
        event.accept()


def run_gui(cfg_path: str) -> int:
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)-7s %(message)s")
    app = QApplication.instance() or QApplication(sys.argv)
    app.setApplicationName("Castor")
    app.setDesktopFileName("castor")
    win = MainWindow(cfg_path)
    win.show()
    return app.exec()
