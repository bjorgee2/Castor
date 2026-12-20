"""Rover session: a NovAtel OEM7 receiver (e.g. SMART7) fed with corrections from NTRIP.

The inspector reads the rover's logs (BESTPOS, RTKPOS, BESTSATS, RXSTATUS,
REFSTATION, GGA...), relays RTCM corrections from one or several NTRIP
mountpoints to it, and - with two or more correction sources - alternates
between them on a schedule (A/B test), e.g. the caster's MAC network
mountpoint against a single-base mountpoint.  Each solution is tagged with the
source in use; statistics per source show availability, fix rate, time to fix
after each switch, and the accuracy against a control point (or, without one,
the agreement between sources).
"""
from __future__ import annotations

import asyncio
import collections
import csv
import math
import os
import statistics
import time
from dataclasses import dataclass, field

from castor import rtcm3
from castor.geo import ecef_to_llh, llh_to_ecef

from . import novatel as nv
from .links import LinkConfig, make_link
from .survey import enu_offset

SETTLE = 3.0                     # seconds after a switch before solutions count for the new source
NETWORK_MSGS = {1014: "MAC network aux info", 1015: "MAC iono differences", 1016: "MAC geometric differences",
                1017: "MAC combined differences", 1030: "GPS network RTK residuals",
                1031: "GLONASS network RTK residuals", 1034: "GPS FKP", 1035: "GLONASS FKP"}


@dataclass
class ControlPoint:
    lat: float
    lon: float
    h: float                     # ellipsoidal height (m), same datum as the corrections

    @property
    def xyz(self):
        return llh_to_ecef(self.lat, self.lon, self.h)


@dataclass
class RoverConfig:
    rover: LinkConfig = field(default_factory=lambda: LinkConfig(kind="serial", baud=115200))
    rx_port: str = "THISPORT"            # receiver port name the link is plugged into (COM1, COM2, ...)
    configure: bool = True               # send the LOG commands (nothing is saved on the receiver)
    rate: float = 1.0
    sources: list[tuple[str, LinkConfig]] = field(default_factory=list)   # (label, correction link)
    switch_every: float = 900.0          # A/B: seconds per source before switching
    control: ControlPoint | None = None
    csv_path: str = ""
    settle: float = SETTLE               # seconds after a switch before solutions count


@dataclass
class Segment:
    source: str
    start: float
    first_fix: float | None = None
    end: float | None = None


class SourceStats:
    def __init__(self, label: str):
        self.label = label
        self.n = 0
        self.by_quality: collections.Counter = collections.Counter()
        self.fixed: list[tuple[float, float, float]] = []      # ENU vs control (or vs first fix)
        self.fixed_llh: list[tuple[float, float, float]] = []
        self.diff_age: list[float] = []
        self.sig_h: list[float] = []
        self.ttff: list[float] = []
        self.no_fix_segments = 0
        self.seconds = 0.0
        self.bytes = 0
        self.stations: set[str] = set()
        self.messages: collections.Counter = collections.Counter()
        self.stream_ids: set[str] = set()     # station ids seen in this source's RTCM

    def add(self, pos: nv.BestPos, enu) -> None:
        self.n += 1
        q = "fixed" if is_full_fix(pos) else nv.quality_of(pos.pos_type)
        self.by_quality[q] += 1
        if pos.valid and not math.isnan(pos.diff_age) and pos.diff_age > 0:
            self.diff_age.append(pos.diff_age)
        if pos.stn_id and q not in ("single", "none", "other"):
            self.stations.add(pos.stn_id.strip('"'))
        if q == "fixed":
            self.fixed_llh.append((pos.lat, pos.lon, pos.ellipsoidal_height))
            self.sig_h.append(pos.sig_horizontal)
            if enu is not None:
                self.fixed.append(enu)

    def summary(self, ref_enu=None) -> dict:
        out = {"label": self.label, "solutions": self.n, "seconds": self.seconds,
               "fix_rate": self.by_quality["fixed"] / self.n if self.n else None,
               "quality": dict(self.by_quality),
               "ttff_median": statistics.median(self.ttff) if self.ttff else None,
               "ttff_max": max(self.ttff) if self.ttff else None, "switches": len(self.ttff),
               "no_fix_segments": self.no_fix_segments,
               "diff_age": statistics.median(self.diff_age) if self.diff_age else None,
               "sig_h": statistics.median(self.sig_h) if self.sig_h else None,
               "stations": sorted(self.stations), "messages": dict(self.messages),
               "network_messages": sorted(m for m in self.messages if m in NETWORK_MSGS),
               "kbps": 8 * self.bytes / self.seconds / 1000 if self.seconds else None}
        pts = self.fixed
        if pts:
            ref = ref_enu or (0.0, 0.0, 0.0)
            e = [p[0] - ref[0] for p in pts]
            n = [p[1] - ref[1] for p in pts]
            u = [p[2] - ref[2] for p in pts]
            hz = sorted(math.hypot(a, b) for a, b in zip(e, n))
            vz = sorted(abs(v) for v in u)
            k95 = min(len(hz) - 1, int(math.ceil(0.95 * len(hz))) - 1)
            out.update({
                "mean_e": statistics.fmean(e), "mean_n": statistics.fmean(n), "mean_u": statistics.fmean(u),
                "std_e": statistics.pstdev(e), "std_n": statistics.pstdev(n), "std_u": statistics.pstdev(u),
                "h95": hz[k95], "v95": vz[k95], "h_rms": math.sqrt(statistics.fmean([x * x for x in hz])),
                "n_fixed": len(pts)})
        return out


def is_full_fix(pos: nv.BestPos) -> bool:
    return pos.valid and nv.quality_of(pos.pos_type) == "fixed" and pos.pos_type != "WIDE_INT"


class RoverSession:
    MIN_COMPARE = 30                     # fixed solutions per source before comparing
    def __init__(self, engine, cfg: RoverConfig):
        self.engine, self.cfg = engine, cfg
        self.link = None
        self.state = "stopped"
        self.error = ""
        self.parser = nv.NovatelStream()
        self.version: dict = {}
        self.rxstatus: dict = {}
        self.refstation: dict = {}
        self.sats: list[dict] = []
        self.last_pos: nv.BestPos | None = None
        self.last_rtk: nv.BestPos | None = None
        self.last_gga: str | None = None
        self.dop: dict = {}
        self.responses: collections.deque = collections.deque(maxlen=200)
        self.history: collections.deque = collections.deque(maxlen=20000)   # (t, source, quality, e, n, u)
        self.stats: dict[str, SourceStats] = {lbl: SourceStats(lbl) for lbl, _ in cfg.sources}
        self.segments: list[Segment] = []
        self.active: int | None = None
        self.corr_link = None
        self.corr_state = ""
        self.corr_framer = rtcm3.Framer()
        self.corr_bytes = 0
        self.tasks: list[asyncio.Task] = []
        self.origin = cfg.control.xyz if cfg.control else None
        self.csv_f = None
        self.csv_w = None
        self.stopping = False
        self.unlogged: list[str] = []

    # -- lifecycle -----------------------------------------------------
    def start(self) -> None:
        loop = asyncio.get_running_loop()
        self.tasks.append(loop.create_task(self._rover_loop()))
        if self.cfg.sources:
            self.tasks.append(loop.create_task(self._corrections_loop()))
        if self.cfg.csv_path:
            os.makedirs(os.path.dirname(os.path.abspath(self.cfg.csv_path)), exist_ok=True)
            self.csv_f = open(self.cfg.csv_path, "a", newline="")
            self.csv_w = csv.writer(self.csv_f)
            if self.csv_f.tell() == 0:
                self.csv_w.writerow(["utc", "source", "log", "pos_type", "quality", "lat", "lon", "ell_height",
                                     "sig_lat", "sig_lon", "sig_hgt", "diff_age", "station", "sats_used",
                                     "east", "north", "up"])

    def stop(self) -> None:
        self.stopping = True
        for t in self.tasks:
            t.cancel()
        for ln in (self.link, self.corr_link):
            if ln is not None:
                ln.close()
        if self.segments and self.segments[-1].end is None:
            self._end_segment(time.time())
        if self.csv_f:
            self.csv_f.close()
            self.csv_f = None
        self.state = "stopped"

    def log(self, text: str, level: str = "info") -> None:
        self.engine.log(f"[rover] {text}", level)

    # -- rover link ----------------------------------------------------
    async def _rover_loop(self) -> None:
        while not self.stopping:
            self.state = "connecting"
            self.link = make_link(self.cfg.rover)
            try:
                await self.link.open()
            except Exception as e:  # noqa: BLE001
                self.state, self.error = "error", str(e) or e.__class__.__name__
                self.log(f"cannot open the rover link: {self.error}", "error")
                await asyncio.sleep(5)
                continue
            self.state, self.error = "connected", ""
            self.log(f"rover connected: {self.cfg.rover.describe()}")
            try:
                await self._configure()
                while not self.stopping:
                    data = await asyncio.wait_for(self.link.read(), 30)
                    if not data:
                        break
                    for item in self.parser.feed(data):
                        self._on_item(item)
            except asyncio.TimeoutError:
                self.error = "no data from the rover for 30 s (wrong port or baud rate?)"
                self.log(self.error, "warning")
            except asyncio.CancelledError:
                raise
            except Exception as e:  # noqa: BLE001
                self.error = str(e)
                self.log(f"rover link error: {e}", "error")
            finally:
                self.link.close()
            if not self.stopping:
                self.state = "reconnecting"
                await asyncio.sleep(3)

    async def _configure(self) -> None:
        cmds = nv.query_commands(self.cfg.rx_port)
        if self.cfg.configure:
            cmds += nv.setup_commands(self.cfg.rx_port, self.cfg.rate, gga=True,
                                      accept_rtcm=bool(self.cfg.sources))
        for c in cmds:
            await self.link.write(nv.command_bytes(c))
            await asyncio.sleep(0.15)

    async def send_command(self, cmd: str) -> None:
        if self.link is not None and self.state == "connected":
            await self.link.write(nv.command_bytes(cmd))
            self.log(f"sent: {cmd}")

    def _on_item(self, item) -> None:
        if isinstance(item, nv.AsciiLog):
            if not item.crc_ok:
                return
            r = nv.parse(item)
            name = item.base_name
            if isinstance(r, nv.BestPos):
                if name == "BESTPOS":
                    self._on_bestpos(r)
                elif name == "RTKPOS":
                    self.last_rtk = r
            elif name == "VERSION":
                self.version = r or {}
            elif name == "RXSTATUS":
                self.rxstatus = r or {}
            elif name == "REFSTATION":
                self.refstation = r or {}
            elif name in ("BESTSATS",):
                self.sats = r or []
            elif name in ("PSRDOP", "RTKDOP", "PSRDOP2", "RTKDOP2"):
                self.dop[name] = r
            else:
                self.responses.append((time.time(), item.raw[:200]))
        elif isinstance(item, nv.NmeaSentence):
            if item[3:6] == "GGA" and item.checksum_ok:
                self.last_gga = str(item)
        elif isinstance(item, nv.Response):
            self.responses.append((time.time(), str(item)[:200]))
            if not item.ok:
                self.log(f"receiver replied: {str(item).strip()}", "warning")

    def _on_bestpos(self, pos: nv.BestPos) -> None:
        now = time.time()
        self.last_pos = pos
        if pos.valid and self.origin is None and is_full_fix(pos):
            self.origin = llh_to_ecef(pos.lat, pos.lon, pos.ellipsoidal_height)   # first fix as origin
        enu = None
        if pos.valid and self.origin is not None:
            enu = enu_offset(llh_to_ecef(pos.lat, pos.lon, pos.ellipsoidal_height), self.origin)
        label = None
        seg = self.segments[-1] if self.segments else None
        if seg is not None and seg.end is None and now - seg.start >= self.cfg.settle \
                and self._from_segment(pos, seg, now):
            label = seg.source
            st = self.stats[label]
            st.add(pos, enu)
            if seg.first_fix is None and is_full_fix(pos):
                seg.first_fix = now
                st.ttff.append(now - seg.start)
        q = "fixed" if is_full_fix(pos) else nv.quality_of(pos.pos_type)
        self.history.append((now, label or "", q) + (tuple(enu) if enu else (math.nan,) * 3))
        if self.csv_w:
            self.csv_w.writerow([time.strftime("%Y-%m-%d %H:%M:%S", time.gmtime(now)), label or "", pos.kind,
                                 pos.pos_type, q, f"{pos.lat:.10f}", f"{pos.lon:.10f}",
                                 f"{pos.ellipsoidal_height:.4f}", pos.sig_lat, pos.sig_lon, pos.sig_hgt,
                                 pos.diff_age, pos.stn_id, pos.n_used] +
                                ([f"{v:.4f}" for v in enu] if enu else ["", "", ""]))

    def _from_segment(self, pos: nv.BestPos, seg: Segment, now: float) -> bool:
        """Is this solution based on the current source's corrections?  After a switch the
        receiver can keep using the previous base for a while; an RTK solution counts once its
        base station id is one this source sends (or 30 s after the switch, in case the
        receiver reports ids differently)."""
        if nv.quality_of(pos.pos_type) in ("single", "none", "other") or now - seg.start > 30:
            return True
        ids = self.stats[seg.source].stream_ids
        stn = (pos.stn_id or "").strip('"')
        return not ids or stn in ids

    # -- corrections ---------------------------------------------------
    async def _corrections_loop(self) -> None:
        idx = 0
        while not self.stopping:
            label, cfg = self.cfg.sources[idx % len(self.cfg.sources)]
            self.active = idx % len(self.cfg.sources)
            seg = Segment(label, time.time())
            if self.segments and self.segments[-1].end is None:
                self._end_segment(seg.start)
            self.segments.append(seg)
            self.log(f"corrections from {label}: {cfg.describe()}")
            run = asyncio.create_task(self._relay(label, cfg))
            self.tasks.append(run)
            if len(self.cfg.sources) > 1:
                await asyncio.sleep(self.cfg.switch_every)
                run.cancel()
                try:
                    await run
                except (asyncio.CancelledError, Exception):
                    pass
                idx += 1
                self.tasks.remove(run)
            else:
                await run
                await asyncio.sleep(5)

    def _end_segment(self, t: float) -> None:
        seg = self.segments[-1]
        seg.end = t
        st = self.stats.get(seg.source)
        if st is not None:
            st.seconds += t - seg.start
            if seg.first_fix is None and t - seg.start > 60:
                st.no_fix_segments += 1

    async def _relay(self, label: str, cfg: LinkConfig) -> None:
        st = self.stats[label]
        while not self.stopping:
            self.corr_state = f"{label}: connecting"
            link = make_link(cfg)
            self.corr_link = link
            try:
                await link.open(self._gga())
                self.corr_state = f"{label}: connected"
                gga_task = asyncio.create_task(self._gga_loop(link))
                try:
                    while True:
                        data = await asyncio.wait_for(link.read(), 60)
                        if not data:
                            break
                        st.bytes += len(data)
                        self.corr_bytes += len(data)
                        for fr in self.corr_framer.feed(data):
                            mt = rtcm3.message_type(fr)
                            st.messages[mt] += 1
                            if mt in (1005, 1006) or 1001 <= mt <= 1012 or 1071 <= mt <= 1137:
                                sid = rtcm3.station_id_of(fr)
                                if sid is not None:
                                    st.stream_ids.add(str(sid))
                        if self.link is not None and self.state == "connected":
                            await self.link.write(data)
                finally:
                    gga_task.cancel()
                    link.close()
            except asyncio.CancelledError:
                link.close()
                raise
            except Exception as e:  # noqa: BLE001
                self.corr_state = f"{label}: {e}"
                self.log(f"corrections {label}: {e}", "warning")
            await asyncio.sleep(3)

    def _gga(self) -> str | None:
        if self.last_gga:
            return self.last_gga
        p = self.last_pos
        if p is not None and p.valid:
            from castor.geo import make_gga
            return make_gga(p.lat, p.lon, p.hgt)
        if self.cfg.control:
            from castor.geo import make_gga
            return make_gga(self.cfg.control.lat, self.cfg.control.lon, self.cfg.control.h)
        return None

    async def _gga_loop(self, link) -> None:
        while True:
            await asyncio.sleep(5)
            g = self._gga()
            if g:
                try:
                    await link.send_gga(g)
                except Exception:
                    return

    # -- reporting -----------------------------------------------------
    def comparison(self) -> dict:
        """Per-source statistics.  Without a control point all sources are referred to the
        mean of every fixed solution, so the numbers show how the sources disagree."""
        ref = None
        if self.cfg.control is None:
            allp = [p for s in self.stats.values() for p in s.fixed]
            if allp:
                ref = tuple(statistics.fmean(p[k] for p in allp) for k in range(3))
        rows = [s.summary(ref) for s in self.stats.values()]
        verdict = ""
        ok = [r for r in rows if r.get("n_fixed", 0) >= self.MIN_COMPARE]
        if len(ok) >= 2:
            a, b = ok[0], ok[1]
            dh = math.hypot(a["mean_e"] - b["mean_e"], a["mean_n"] - b["mean_n"])
            du = a["mean_u"] - b["mean_u"]
            better = min(ok, key=lambda r: r["h95"])
            verdict = (f"{a['label']} and {b['label']} differ by {dh * 100:.1f} cm horizontally and "
                       f"{du * 100:+.1f} cm vertically on average. 95% horizontal: "
                       + ", ".join(f"{r['label']} {r['h95'] * 100:.1f} cm" for r in ok)
                       + "; fix rate: " + ", ".join(f"{r['label']} {r['fix_rate'] * 100:.0f}%" for r in ok)
                       + f". Tighter: {better['label']}.")
            if self.cfg.control is None:
                verdict += " (No control point: accuracy is relative to the average of all fixed solutions.)"
        return {"sources": rows, "verdict": verdict,
                "reference": "control point" if self.cfg.control else "mean of fixed solutions"}

    def snapshot(self) -> dict:
        p = self.last_pos
        pos = None
        if p is not None:
            pos = {"kind": p.kind, "status": p.sol_status, "type": p.pos_type, "desc": p.pos_description,
                   "quality": "fixed" if is_full_fix(p) else nv.quality_of(p.pos_type),
                   "lat": p.lat, "lon": p.lon, "h": p.ellipsoidal_height, "msl": p.hgt,
                   "sig": (p.sig_lat, p.sig_lon, p.sig_hgt), "diff_age": p.diff_age, "sol_age": p.sol_age,
                   "station": p.stn_id, "tracked": p.n_tracked, "used": p.n_used, "datum": p.datum,
                   "signals": p.signals, "ext": p.ext}
        base_dist = None
        if p is not None and p.valid and self.refstation.get("valid") and not math.isnan(self.refstation.get("x", math.nan)):
            rx = llh_to_ecef(p.lat, p.lon, p.ellipsoidal_height)
            base_dist = math.dist(rx, (self.refstation["x"], self.refstation["y"], self.refstation["z"])) / 1000
        seg = self.segments[-1] if self.segments else None
        return {
            "state": self.state, "error": self.error, "link": self.cfg.rover.describe(),
            "version": self.version, "rxstatus": self.rxstatus, "refstation": self.refstation,
            "base_km": base_dist, "position": pos, "sats": list(self.sats), "dop": dict(self.dop),
            "corrections": {"state": self.corr_state, "bytes": self.corr_bytes,
                            "source": seg.source if seg else None,
                            "since": time.time() - seg.start if seg else None,
                            "next_switch": (self.cfg.switch_every - (time.time() - seg.start))
                            if seg and len(self.cfg.sources) > 1 else None},
            "comparison": self.comparison(),
            "history": list(self.history)[-7200:],
            "responses": list(self.responses)[-50:],
            "gga": self.last_gga,
            "control": None if self.cfg.control is None else self.cfg.control.__dict__,
            "llh_origin": ecef_to_llh(*self.origin) if self.origin else None,
        }
