"""Glue between the caster's streams and the built-in MAC engine."""
from __future__ import annotations

import logging
import time
from typing import TYPE_CHECKING

from . import config as C
from . import rtcm3
from .geo import distance_km
from .gnss.mac import BaselineResult, MacEngine, encode_1014, encode_1017
from .streams import Stream, Subscriber

if TYPE_CHECKING:
    from .server import Caster, ClientSession

log = logging.getLogger("castor")


class _Feeder(Subscriber):
    mode = "frames"

    def __init__(self, net: "MacNetwork", only_eph: bool = False):
        self.net = net
        self.only_eph = only_eph

    def deliver(self, stream: Stream, raw: bytes, frames: list[bytes]) -> None:
        for f in frames:
            if self.only_eph and rtcm3.message_type(f) != 1019:
                continue
            self.net.engine.feed_frame(stream.name, f)


class MacNetwork:
    """Runs a :class:`MacEngine` over a network mountpoint's member streams and
    hands RTCM 1014/1017 messages to the rovers it serves."""

    def __init__(self, cfg: C.Mount, caster: "Caster"):
        self.cfg = cfg
        self.caster = caster
        self.engine = MacEngine(max_baseline_km=cfg.max_baseline_km or 100.0,
                                coord_sigma=max(cfg.coord_sigma_m, 0.005))
        self.engine.listeners.append(self._on_result)
        self.sessions: set["ClientSession"] = set()
        self._attached: dict[str, tuple[Stream, _Feeder]] = {}
        self.sent_frames = 0

    def attach(self) -> None:
        """(Re)subscribe to the current stream objects of the member mounts."""
        wanted = {name: False for name in self.cfg.members}
        if self.cfg.eph_source and self.cfg.eph_source not in wanted:
            wanted[self.cfg.eph_source] = True
        for name, only_eph in wanted.items():
            st = self.caster.streams.get(name)
            cur = self._attached.get(name)
            if cur and cur[0] is st:
                continue
            if cur:
                cur[0].unsubscribe(cur[1])
            if st is not None:
                feeder = _Feeder(self, only_eph)
                st.subscribe(feeder)
                self._attached[name] = (st, feeder)
            else:
                self._attached.pop(name, None)

    def close(self) -> None:
        for st, feeder in self._attached.values():
            st.unsubscribe(feeder)
        self._attached.clear()
        self.sessions.clear()
        self.engine.listeners.clear()

    # ------------------------------------------------------------------
    def choose_aux(self, master: str, lat: float, lon: float) -> list[str]:
        """Nearest stations to the rover (excluding the master) whose baseline to
        the master currently has fixed ambiguities."""
        cands = []
        now = time.time()
        for name, rec in self.engine.stations.items():
            if name == master or name not in self.cfg.members or rec.station is None:
                continue
            res = self.engine.result(master, name)
            if res is None or len(res.sats) < 4 or now - res.created > 15:
                continue
            cands.append((distance_km(lat, lon, rec.station.lat, rec.station.lon), name))
        cands.sort()
        return [n for _, n in cands[:max(1, self.cfg.aux_count)]]

    def frames_for(self, master: str, aux_list: list[str], aux: str, res: BaselineResult) -> bytes:
        eng = self.engine
        m, a = eng.stations.get(master), eng.stations.get(aux)
        if not m or not a or m.station_id is None or a.station_id is None:
            return b""
        if m.station_id == a.station_id:
            log.warning("[%s] stations %s and %s share station ID %d - MAC needs unique IDs",
                        self.cfg.name, master, aux, m.station_id)
            return b""
        net, sub = self.cfg.network_id, self.cfg.subnetwork_id
        out = encode_1014(net, sub, len(aux_list), m.station_id, a.station_id,
                          m.station.xyz, eng.aux_position(master, aux))
        for f in encode_1017(net, sub, m.station_id, a.station_id, res):
            out += f
        return out

    def _on_result(self, res: BaselineResult) -> None:
        if len(res.sats) < 2:
            return
        for s in list(self.sessions):
            master = s.base.name if s.base else None
            if master not in (res.master, res.aux):
                continue
            aux = res.aux if master == res.master else res.master
            if aux not in s.aux:
                continue
            oriented = res if master == res.master else res.reversed()
            data = self.frames_for(master, s.aux, aux, oriented)
            if data:
                s.push_mac(data)
                self.sent_frames += 1

    def snapshot(self) -> list[dict]:
        out = self.engine.snapshot()
        for b in out:
            b["coord_warning"] = (b["offset_mm"] > 30 and b["offset_mm"] > 3 * b["offset_sigma_mm"])
        return out
