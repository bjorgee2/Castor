"""The inspector's processing engine.

Runs an asyncio loop in a background thread.  Streams ("base" - the station
being inspected, "reference" - an optional second station with trusted
coordinates) are read, framed, decoded and analysed there; the GUI only calls
:meth:`Engine.snapshot` (a plain dict) and the command methods, which are all
thread-safe.
"""
from __future__ import annotations

import asyncio
import collections
import math
import os
import threading
import time
from dataclasses import dataclass, field

from castor import rtcm3
from castor.geo import ecef_to_llh, make_gga
from castor.gnss import gtime, msm, nav
from castor.gnss.geometry import enu_matrix
from castor.gnss.rinex3 import RinexHeader

from .links import Link, LinkConfig, make_link
from .quality import ELEV_MASK, QualityMonitor
from .recorders import RawRecorder, RinexRecorder
from .survey import BaselineCheck, SppSurvey

NAV_TYPES = (1019, 1020, 1042, 1044, 1045, 1046)
GEOM_EVERY = 10.0          # seconds between satellite geometry updates


def file_start_guess(cfg: LinkConfig) -> float:
    """Approximate GPS time of a recording: the date given by the user, else the file's
    modification time (RTCM observations only carry the time of week / day)."""
    import datetime as _dt
    if cfg.date:
        try:
            d = _dt.datetime.strptime(cfg.date.strip()[:10], "%Y-%m-%d") + _dt.timedelta(hours=12)
            return gtime.utc_to_gps(d)
        except ValueError:
            pass
    try:
        return gtime.utc_to_gps(_dt.datetime.utcfromtimestamp(os.path.getmtime(cfg.path)))
    except OSError:
        return gtime.now_gps()


def decode_descriptor(frame: bytes) -> dict | None:
    """1007 / 1008 / 1033 antenna and receiver descriptors."""
    p = rtcm3.payload_of(frame)
    mt = rtcm3.getbitu(p, 0, 12)
    pos = 24

    def text():
        nonlocal pos
        n = rtcm3.getbitu(p, pos, 8)
        pos += 8
        s = bytes(rtcm3.getbitu(p, pos + 8 * k, 8) for k in range(n)).decode("latin-1", "replace")
        pos += 8 * n
        return s.strip()
    try:
        out = {"station_id": rtcm3.getbitu(p, 12, 12), "antenna": text()}
        out["setup_id"] = rtcm3.getbitu(p, pos, 8)
        pos += 8
        if mt in (1008, 1033):
            out["antenna_serial"] = text()
        if mt == 1033:
            out["receiver"] = text()
            out["firmware"] = text()
            out["receiver_serial"] = text()
        return out
    except Exception:
        return None


def azel(sat_xyz, rx_xyz, enu) -> tuple[float, float]:
    d = [sat_xyz[k] - rx_xyz[k] for k in range(3)]
    r = math.sqrt(sum(v * v for v in d))
    e = sum(enu[0][k] * d[k] for k in range(3))
    n = sum(enu[1][k] * d[k] for k in range(3))
    u = sum(enu[2][k] * d[k] for k in range(3))
    return math.asin(max(-1.0, min(1.0, u / r))), math.atan2(e, n) % (2 * math.pi)


@dataclass
class RecordConfig:
    directory: str = ""
    raw: bool = False
    rinex: bool = False
    period: str = "01H"
    marker: str = ""
    country: str = "XXX"


@dataclass
class MsgStat:
    count: int = 0
    last_wall: float = 0.0
    intervals: collections.deque = field(default_factory=lambda: collections.deque(maxlen=20))
    bytes: int = 0

    def rate(self) -> float | None:
        if not self.intervals:
            return None
        s = sorted(self.intervals)
        return s[len(s) // 2]


class StreamSession:
    def __init__(self, engine: "Engine", role: str, cfg: LinkConfig, record: RecordConfig | None = None):
        self.engine, self.role, self.cfg = engine, role, cfg
        self.record = record or RecordConfig()
        self.link: Link | None = None
        self.state = "stopped"
        self.error = ""
        self.connected_since: float | None = None
        self.reconnects = 0
        self.bytes = 0
        self.framer = rtcm3.Framer()
        self.msgs: dict[int, MsgStat] = {}
        self.station: rtcm3.StationInfo | None = None
        self.descriptor: dict = {}
        self.asm = msm.EpochAssembler(self._approx_time)
        self.quality = QualityMonitor()
        self.spp = SppSurvey()
        self.last_epoch: msm.ObsEpoch | None = None
        self.geom: dict[str, tuple[float, float]] = {}
        self.geom_t: float | None = None
        self.raw_rec: RawRecorder | None = None
        self.rinex_rec: RinexRecorder | None = None
        self.task: asyncio.Task | None = None
        self.stopping = False
        self.recent: collections.OrderedDict[float, msm.ObsEpoch] = collections.OrderedDict()
        self.finished = False
        self.bitrate = collections.deque(maxlen=30)   # (wall, bytes)

    # -- helpers -------------------------------------------------------
    def _approx_time(self) -> float:
        if self.cfg.kind != "file":
            return gtime.now_gps()
        if self.asm.last_t:
            return self.asm.last_t
        return file_start_guess(self.cfg)

    @property
    def position(self):
        """Published antenna position (1005/1006 ARP), else the averaged SPP position."""
        if self.station is not None and any((self.station.x, self.station.y, self.station.z)):
            return (self.station.x, self.station.y, self.station.z)
        return self.spp.mean_xyz

    def log(self, text: str, level: str = "info") -> None:
        self.engine.log(f"[{self.role}] {text}", level)

    # -- main loop -----------------------------------------------------
    async def run(self) -> None:
        delay = 2.0
        while not self.stopping:
            self.state = "connecting"
            self.link = make_link(self.cfg)
            try:
                await self.link.open(self._gga())
            except Exception as e:  # noqa: BLE001 - report every failure to the user
                self.state, self.error = "error", str(e) or e.__class__.__name__
                self.log(f"connect failed: {self.error}", "error")
                self.link.close()
                if self.cfg.kind == "file":
                    return
                await asyncio.sleep(delay)
                delay = min(delay * 2, 60.0)
                self.reconnects += 1
                continue
            self.state, self.error = "connected", ""
            self.connected_since = time.time()
            delay = 2.0
            self.log(f"connected: {self.cfg.describe()}")
            self._open_recorders()
            gga_task = asyncio.create_task(self._gga_loop()) if self.cfg.send_gga else None
            try:
                while not self.stopping:
                    data = await asyncio.wait_for(self.link.read(), 60.0 if self.cfg.kind != "file" else None)
                    if not data:
                        break
                    await self._on_data(data)
            except asyncio.TimeoutError:
                self.error = "no data for 60 s"
                self.log(self.error, "warning")
            except asyncio.CancelledError:
                raise
            except Exception as e:  # noqa: BLE001
                self.error = str(e) or e.__class__.__name__
                self.log(f"stream error: {self.error}", "error")
            finally:
                if gga_task:
                    gga_task.cancel()
                self.link.close()
            for ep in self.asm.flush():
                self._on_epoch(ep)
            if self.cfg.kind == "file":
                self.state = "finished"
                self.finished = True
                self.log("end of file")
                self._close_recorders()
                return
            if self.stopping:
                break
            self.state = "reconnecting"
            self.log("disconnected; reconnecting", "warning")
            self.reconnects += 1
            await asyncio.sleep(delay)
        self._close_recorders()
        self.state = "stopped"

    def _gga(self) -> str | None:
        c = self.cfg
        lat = lon = None
        h = 0.0
        if getattr(c, "gga_lat", None) not in (None, "") and getattr(c, "gga_lon", None) not in (None, ""):
            lat, lon, h = float(c.gga_lat), float(c.gga_lon), float(getattr(c, "gga_height", 0) or 0)
        else:
            pos = self.position or self.engine.default_position()
            if pos:
                lat, lon, h = ecef_to_llh(*pos)
        if lat is None:
            return None
        utc = time.strftime("%H%M%S.00", time.gmtime())
        return make_gga(lat, lon, h, utc)

    async def _gga_loop(self) -> None:
        while True:
            await asyncio.sleep(max(1.0, self.cfg.gga_interval))
            g = self._gga()
            if g and self.link is not None:
                try:
                    await self.link.send_gga(g)
                except Exception:
                    return

    async def _on_data(self, data: bytes) -> None:
        now = time.time()
        self.bytes += len(data)
        self.bitrate.append((now, self.bytes))
        if self.raw_rec:
            self.raw_rec.write(data)
        for fr in self.framer.feed(data):
            mt = rtcm3.message_type(fr)
            st = self.msgs.get(mt)
            if st is None:
                st = self.msgs[mt] = MsgStat()
            if st.last_wall:
                st.intervals.append(now - st.last_wall)
            st.count += 1
            st.bytes += len(fr)
            st.last_wall = now
            self._on_frame(mt, fr)
            for ep in self.asm.feed(fr):
                self._on_epoch(ep)
                if self.link is not None and self.link.paced and self.last_epoch is not None:
                    await asyncio.sleep(max(0.0, self.quality.interval or 1.0) / self.cfg.speed)

    def _on_frame(self, mt: int, fr: bytes) -> None:
        if mt in (1005, 1006):
            info = rtcm3.decode_1005_1006(fr)
            if info is not None:
                if self.station is None or (info.x, info.y, info.z) != (self.station.x, self.station.y, self.station.z):
                    lat, lon, h = ecef_to_llh(info.x, info.y, info.z)
                    self.log(f"station {info.station_id} ARP {lat:.8f} {lon:.8f} {h:.3f} m")
                self.station = info
                self.spp.set_reference((info.x, info.y, info.z))
                if self.rinex_rec:
                    self.rinex_rec.set_position((info.x, info.y, info.z), info.height)
                self.engine.coordinates_changed()
        elif mt in (1007, 1008, 1033):
            d = decode_descriptor(fr)
            if d:
                self.descriptor.update({k: v for k, v in d.items() if v not in ("", None)})
                if self.rinex_rec:
                    h = self.rinex_rec.header
                    h.antenna_type = self.descriptor.get("antenna", h.antenna_type)
                    h.antenna_number = self.descriptor.get("antenna_serial", h.antenna_number)
                    h.receiver_type = self.descriptor.get("receiver", h.receiver_type)
                    h.receiver_version = self.descriptor.get("firmware", h.receiver_version)
                    h.receiver_number = self.descriptor.get("receiver_serial", h.receiver_number)
        elif mt in NAV_TYPES:
            approx = self.asm.last_t or self._approx_time()
            try:
                eph = nav.decode(fr, approx)
            except Exception:
                eph = None
            if eph is not None:
                if isinstance(eph, nav.GloEph):
                    self.asm.set_fcn(eph.prn, eph.fcn)
                if self.engine.nav.add(eph):
                    self.engine.nav_added(eph)

    def _on_epoch(self, ep: msm.ObsEpoch) -> None:
        live = self.cfg.kind != "file"
        pos = self.position
        expected = None
        if pos and (self.geom_t is None or abs(ep.t - self.geom_t) >= GEOM_EVERY):
            self.geom, expected = self.engine.geometry(pos, ep.t)
            self.geom_t = ep.t
        geom = {sid: self.geom[sid] for sid in ep.sats if sid in self.geom}
        self.quality.add(ep, geom, expected, gtime.now_gps() if live else None)
        if self.rinex_rec:
            try:
                block = self.rinex_rec.block
                self.rinex_rec.add_epoch(ep)
                if self.rinex_rec.block != block:      # new file: start its nav file with what we have
                    leap = gtime.leap_seconds_gps(ep.t)
                    for eph in self.engine.nav.all():
                        if abs(eph.toe - ep.t) <= nav.MAXDTOE.get(eph.sys, 7200.0):
                            self.rinex_rec.add_nav(eph, leap)
            except Exception as e:  # noqa: BLE001
                self.log(f"RINEX writing failed: {e}", "error")
                self.rinex_rec = None
        try:
            self.spp.add(ep, self.engine.nav)
        except Exception as e:  # noqa: BLE001
            self.log(f"position computation failed: {e}", "warning")
        self.last_epoch = ep
        self.recent[round(ep.t, 2)] = ep
        while len(self.recent) > 60:
            self.recent.popitem(last=False)
        self.engine.epoch_done(self, ep)

    # -- recording -----------------------------------------------------
    def _open_recorders(self) -> None:
        r = self.record
        if not r.directory or (not r.raw and not r.rinex):
            return
        name = r.marker or self.cfg.mount or self.role
        try:
            if r.raw and self.raw_rec is None:
                self.raw_rec = RawRecorder(r.directory, name)
            if r.rinex and self.rinex_rec is None:
                hdr = RinexHeader(marker=(r.marker or name)[:60], program="Castor Inspector")
                self.rinex_rec = RinexRecorder(r.directory, (r.marker or name), r.period, hdr, r.country)
                if self.station:
                    self.rinex_rec.set_position((self.station.x, self.station.y, self.station.z),
                                                self.station.height)
        except OSError as e:
            self.log(f"cannot record to {r.directory}: {e}", "error")

    def _close_recorders(self) -> None:
        if self.raw_rec:
            self.raw_rec.close()
            self.raw_rec = None
        if self.rinex_rec:
            self.rinex_rec.close()
            for p in self.rinex_rec.files[-2:]:
                self.log(f"wrote {os.path.basename(p)}")
            self.rinex_rec = None

    def set_recording(self, record: RecordConfig) -> None:
        self._close_recorders()
        self.record = record
        if self.state == "connected":
            self._open_recorders()

    # -- reporting -----------------------------------------------------
    def kbps(self) -> float:
        if len(self.bitrate) < 2:
            return 0.0
        (t0, b0), (t1, b1) = self.bitrate[0], self.bitrate[-1]
        return 8 * (b1 - b0) / max(t1 - t0, 1e-3) / 1000

    def snapshot(self) -> dict:
        now = time.time()
        msgs = []
        for mt in sorted(self.msgs):
            s = self.msgs[mt]
            msgs.append({"type": mt, "name": rtcm3.describe(mt) or _extra_name(mt), "count": s.count,
                         "interval": s.rate(), "age": now - s.last_wall if s.last_wall else None,
                         "bytes": s.bytes})
        st = self.station
        pos = None
        if st is not None:
            lat, lon, h = ecef_to_llh(st.x, st.y, st.z)
            pos = {"id": st.station_id, "xyz": (st.x, st.y, st.z), "lat": lat, "lon": lon, "h": h,
                   "antenna_height": st.height}
        q = self.quality
        ep = self.last_epoch
        return {
            "role": self.role, "source": self.cfg.describe(), "kind": self.cfg.kind, "state": self.state,
            "error": self.error, "bytes": self.bytes, "kbps": self.kbps(), "reconnects": self.reconnects,
            "frames": self.framer.frames, "crc_errors": self.framer.crc_errors, "junk": self.framer.junk_bytes,
            "connected_for": now - self.connected_since if self.connected_since and self.state == "connected" else None,
            "messages": msgs, "station": pos, "descriptor": dict(self.descriptor),
            "progress": getattr(self.link, "progress", None) if self.cfg.kind == "file" else None,
            "epoch_t": ep.t if ep else None, "epoch_sats": len(ep.sats) if ep else 0,
            "systems": sorted(ep.systems(), key="GRECJSI".find) if ep else [],
            "quality": q.summary(), "issues": [i.__dict__ for i in q.issues()], "sats": q.sat_rows(),
            "cn0_series": list(q.cn0_series)[-3600:], "nsat_series": list(q.n_sats)[-3600:],
            "sky_expected": [row[:] for row in q.sky_expected], "sky_seen": [row[:] for row in q.sky_seen],
            "obstructions": q.obstruction_sectors(),
            "spp": self._spp_snapshot(),
            "recording": {"raw": self.raw_rec.path if self.raw_rec else None,
                          "rinex_epochs": self.rinex_rec.epochs if self.rinex_rec else 0,
                          "rinex_files": list(self.rinex_rec.files) if self.rinex_rec else []},
        }

    def _spp_snapshot(self) -> dict:
        s = self.spp
        last = s.last
        v = s.verdict()
        return {"last": None if last is None else {"xyz": last.xyz, "nsat": last.nsat, "pdop": last.pdop,
                                                   "rms": last.rms, "iono_free": last.iono_free,
                                                   "llh": ecef_to_llh(*last.xyz)},
                "stats": s.stats(), "verdict": {"level": v.level, "text": v.text},
                "series": [(t, e, n, u) for t, e, n, u, _ in s.sols[-5000:]]}


def _extra_name(mt: int) -> str:
    names = {1013: "System parameters", 1029: "Unicode text", 1230: "GLONASS code-phase biases",
             4072: "u-blox proprietary", 4094: "Trimble proprietary", 4095: "Ashtech proprietary"}
    if mt in names:
        return names[mt]
    sysname = {107: "GPS", 108: "GLONASS", 109: "Galileo", 110: "SBAS", 111: "QZSS", 112: "BeiDou", 113: "NavIC"}
    if mt // 10 in sysname:
        return f"{sysname[mt // 10]} MSM{mt % 10}"
    if 4001 <= mt <= 4095:
        return "Proprietary"
    return ""


class Engine:
    def __init__(self):
        self.loop = asyncio.new_event_loop()
        self.thread = threading.Thread(target=self._run, name="inspector-engine", daemon=True)
        self.nav = nav.NavStore()
        self.sessions: dict[str, StreamSession] = {}
        self.logs: collections.deque = collections.deque(maxlen=2000)
        self.baseline = BaselineCheck(coord_sigma=2.0)
        self._sats_cache: tuple[int, list] = (-1, [])
        self.rover = None              # set by the rover module
        self.listeners: list = []      # callables(session, epoch) run in the engine thread
        self.thread.start()

    def _run(self) -> None:
        asyncio.set_event_loop(self.loop)
        self.loop.run_forever()

    def call(self, fn, *args, timeout: float = 5.0):
        """Run ``fn(*args)`` in the engine thread and return its result."""
        async def wrap():
            r = fn(*args)
            if asyncio.iscoroutine(r):
                r = await r
            return r
        return asyncio.run_coroutine_threadsafe(wrap(), self.loop).result(timeout)

    def log(self, text: str, level: str = "info") -> None:
        self.logs.append((time.time(), level, text))

    # -- streams -------------------------------------------------------
    def start_stream(self, role: str, cfg: LinkConfig, record: RecordConfig | None = None) -> None:
        def go():
            old = self.sessions.get(role)
            if old is not None:
                self._stop(old)
            s = StreamSession(self, role, cfg, record)
            self.sessions[role] = s
            if role == "reference" or role == "base":
                self.baseline = BaselineCheck(coord_sigma=2.0)
            s.task = self.loop.create_task(s.run())
        self.call(go)

    def _stop(self, s: StreamSession) -> None:
        s.stopping = True
        if s.link is not None:
            s.link.close()
        if s.task is not None:
            s.task.cancel()
        s._close_recorders()
        s.state = "stopped"

    def stop_stream(self, role: str) -> None:
        def go():
            s = self.sessions.get(role)
            if s is not None:
                self._stop(s)
        self.call(go)

    def set_recording(self, role: str, record: RecordConfig) -> None:
        def go():
            s = self.sessions.get(role)
            if s is not None:
                s.set_recording(record)
        self.call(go)

    def reset_statistics(self, role: str) -> None:
        def go():
            s = self.sessions.get(role)
            if s is not None:
                s.quality = QualityMonitor()
                s.spp = SppSurvey()
                if s.station:
                    s.spp.set_reference((s.station.x, s.station.y, s.station.z))
        self.call(go)

    # -- rover -----------------------------------------------------------
    def start_rover(self, cfg) -> None:
        from .rover import RoverSession

        def go():
            if self.rover is not None:
                self.rover.stop()
            self.rover = RoverSession(self, cfg)
            self.rover.start()
        self.call(go)

    def stop_rover(self) -> None:
        def go():
            if self.rover is not None:
                self.rover.stop()
        self.call(go)

    def rover_command(self, cmd: str) -> None:
        if self.rover is not None:
            self.call(self.rover.send_command, cmd)

    def shutdown(self) -> None:
        try:
            self.call(lambda: [self._stop(s) for s in self.sessions.values()], timeout=3)
            if self.rover is not None:
                self.call(self.rover.stop, timeout=3)
        except Exception:
            pass
        self.loop.call_soon_threadsafe(self.loop.stop)

    # -- shared state --------------------------------------------------
    def default_position(self):
        for role in ("base", "reference"):
            s = self.sessions.get(role)
            if s is not None and s.position:
                return s.position
        return None

    def nav_added(self, eph) -> None:
        for s in self.sessions.values():
            if s.rinex_rec is not None:
                try:
                    s.rinex_rec.add_nav(eph, gtime.leap_seconds_gps(s.asm.last_t or gtime.now_gps()))
                except Exception as e:  # noqa: BLE001
                    s.log(f"RINEX nav writing failed: {e}", "warning")

    def coordinates_changed(self) -> None:
        b, r = self.sessions.get("base"), self.sessions.get("reference")
        if b and r and b.station and r.station:
            self.baseline.set_coordinates((r.station.x, r.station.y, r.station.z),
                                          (b.station.x, b.station.y, b.station.z))

    def geometry(self, rx_xyz, t: float):
        """(el, az) of every satellite with an ephemeris, and those above the mask."""
        if self._sats_cache[0] != self.nav.updates:
            self._sats_cache = (self.nav.updates, sorted({(e.sys, e.prn) for e in self.nav.all()}))
        lat, lon, _ = ecef_to_llh(*rx_xyz)
        enu = enu_matrix(lat, lon)
        out = {}
        for sys, prn in self._sats_cache[1]:
            try:
                r = self.nav.satpos(sys, prn, t)
            except Exception:
                r = None
            if r is None:
                continue
            out[f"{sys}{prn:02d}"] = azel(r[:3], rx_xyz, enu)
        expected = {k: v for k, v in out.items() if v[0] >= ELEV_MASK}
        return out, expected

    def epoch_done(self, s: StreamSession, ep: msm.ObsEpoch) -> None:
        other = self.sessions.get("reference" if s.role == "base" else "base")
        if other is not None and s.role in ("base", "reference"):
            twin = other.recent.get(round(ep.t, 2))
            if twin is not None and self.baseline.ref_xyz is not None:
                ref_ep, base_ep = (twin, ep) if s.role == "base" else (ep, twin)
                try:
                    self.baseline.add(ref_ep, base_ep, self.nav)
                except Exception as e:  # noqa: BLE001
                    self.log(f"baseline check failed: {e}", "warning")
        for fn in self.listeners:
            try:
                fn(s, ep)
            except Exception as e:  # noqa: BLE001
                self.log(f"listener failed: {e}", "warning")

    def snapshot(self) -> dict:
        def build():
            v = self.baseline.verdict()
            return {
                "sessions": {k: s.snapshot() for k, s in self.sessions.items()},
                "nav": self.nav.systems(),
                "baseline": {"result": self.baseline.result(), "verdict": {"level": v.level, "text": v.text},
                             "history": [(t, e, n, u, sg) for t, e, n, u, sg, _ in self.baseline.history[-5000:]]},
                "rover": self.rover.snapshot() if self.rover is not None else None,
                "logs": list(self.logs)[-500:],
            }
        return self.call(build)
