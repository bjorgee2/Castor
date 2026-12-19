"""Built-in network RTK engine for the Master-Auxiliary Concept (MAC).

Method (after Euler, Keenan, Zebhauser & Wübbena, "Study of a simplified
approach in utilizing information from permanent reference station arrays",
ION GPS 2001, which RTCM 3 messages 1014-1017 transport):

For every pair of reference stations (a baseline) the integer carrier-phase
ambiguities are resolved using the stations' *known* coordinates, so that the
observations of both stations are brought to a common integer ambiguity level:

1. Widelane: the between-station single-differenced Melbourne-Wübbena
   combination is averaged per satellite arc; double differences of the means
   are rounded to integers (receiver biases cancel).
2. Narrowlane: with widelanes fixed, a Kalman filter estimates the float L1
   ambiguities from double-differenced ionosphere-free carrier phase minus the
   known geometry, together with the relative zenith tropospheric delay.  DD
   ambiguities are fixed when their formal precision and closeness to an
   integer allow it, and monitored afterwards.
3. With L1 and L2 levelled, the single-differenced (auxiliary minus master)
   carrier-phase *corrections* (computed range minus observed phase) are split
   into a dispersive (ionospheric, scaled to L1) and a non-dispersive
   (geometric: troposphere, orbit) part.  Terms common to all satellites
   (receiver clocks, common ambiguity level) cancel in a rover's double
   differences and are removed so values stay small.

Only GPS L1/L2 is processed: RTCM defines MAC correction differences for GPS
(1015-1017) and GLONASS (1037-1039) only, and GLONASS inter-frequency biases
make its between-receiver ambiguity resolution unreliable.
"""
from __future__ import annotations

import logging
import math
import statistics
import time
from dataclasses import dataclass, field

import numpy as np

from .. import rtcm3
from ..geo import ecef_to_llh
from .consts import F1, F2, GAMMA, K_WL_IF, LAM1, LAM2, LAM_NL, LAM_WL
from .eph import EphStore, decode_1019
from .geometry import SatGeom, Station, mapping, tropo
from .lambda_ils import lambda_ils
from .obs import Epoch, ObsDecoder

log = logging.getLogger("castor.mac")

# A carrier-phase "correction" is computed range minus observed phase; correction
# differences are auxiliary minus master (RTCM 10403, network RTK messages).
CORRECTION_SIGN = 1.0

AMB_FIXED_L1L2 = 1   # DF074: correct integer ambiguity level for L1 and L2
AMB_FIXED_WL = 2     # DF074: correct integer level for the L1-L2 widelane only
AMB_UNCERTAIN = 3    # DF074: uncertain integer ambiguity level


@dataclass
class SatCorr:
    iono: float          # dispersive correction difference on L1 (m)
    geo: float           # non-dispersive correction difference (m)
    iode: int
    flag: int
    nonsync: int


@dataclass
class BaselineResult:
    tow: float
    master: str
    aux: str
    sats: dict[int, SatCorr]
    created: float = field(default_factory=time.time)

    def reversed(self) -> "BaselineResult":
        return BaselineResult(self.tow, self.aux, self.master,
                              {p: SatCorr(-c.iono, -c.geo, c.iode, c.flag, c.nonsync)
                               for p, c in self.sats.items()}, self.created)


class _Sat:
    __slots__ = ("wl_n", "wl_mean", "wl_m2", "wl_int", "nl_int", "last_tow", "last_gf",
                 "nonsync", "bad", "first_tow", "epochs")

    def __init__(self, tow: float):
        self.wl_n = 0
        self.wl_mean = 0.0
        self.wl_m2 = 0.0
        self.wl_int: int | None = None
        self.nl_int: int | None = None
        self.last_tow = tow
        self.last_gf: float | None = None
        self.nonsync = 0
        self.bad = 0
        self.first_tow = tow
        self.epochs = 0

    def wl_add(self, x: float) -> None:
        self.wl_n += 1
        d = x - self.wl_mean
        self.wl_mean += d / self.wl_n
        self.wl_m2 += d * (x - self.wl_mean)

    @property
    def wl_var_mean(self) -> float:
        if self.wl_n < 2:
            return 1.0
        var = max(self.wl_m2 / (self.wl_n - 1), 0.02)
        return var / self.wl_n


class Baseline:
    """Ambiguity resolution and correction differences for one station pair."""

    MIN_EL = math.radians(10.0)
    FIX_EL = math.radians(12.0)
    SIG_PHASE = 0.003          # undifferenced L1/L2 phase noise (m)
    Q_TROP = (0.02 ** 2) / 3600.0   # relative zenith delay random walk (m^2/s)
    RATIO = 3.0                     # LAMBDA ratio test threshold
    MIN_SUCCESS = 0.999             # bootstrapped success rate required to fix
    MAX_POS_SIGMA = 0.09            # 3-D position sigma (m) required before fixing

    NX = 4  # relative zenith delay + 3 relative position errors of station b

    def __init__(self, a: str, b: str, coord_sigma: float = 0.05):
        self.a, self.b = a, b
        self.coord_sigma = coord_sigma
        self.sats: dict[int, _Sat] = {}
        self.idx: dict[int, int] = {}
        self._init_filter()
        self.last_tow: float | None = None
        self.coords: tuple | None = None
        self.stats = {"sats": 0, "wl_fixed": 0, "nl_fixed": 0, "rms": 0.0, "dztd": 0.0, "tow": 0.0,
                      "offset": [0.0, 0.0, 0.0], "offset_sigma": coord_sigma}
        self.resets = 0
        self._using_offset = False

    # --- Kalman filter bookkeeping ------------------------------------------
    def _init_filter(self) -> None:
        self.x = np.zeros(self.NX)
        self.P = np.diag([0.3 ** 2] + [self.coord_sigma ** 2] * 3)
        self.idx = {}

    @property
    def offset(self) -> np.ndarray:
        """Estimated error of station b's coordinates relative to a (ECEF, m)."""
        return self.x[1:4]

    @property
    def applied_offset(self) -> np.ndarray:
        """The coordinate correction actually used: only once it is significant,
        so that noise in the estimate never leaks into good coordinates."""
        off = self.offset
        n = float(np.linalg.norm(off))
        if n > 0.02 and n > 3.0 * self.offset_sigma:
            return off
        return np.zeros(3)

    @property
    def offset_sigma(self) -> float:
        return float(math.sqrt(max(np.trace(self.P[1:4, 1:4]), 0.0)))

    def _add_state(self, prn: int, value: float, var: float = 100.0) -> None:
        n = len(self.x)
        self.x = np.append(self.x, value)
        P = np.zeros((n + 1, n + 1))
        P[:n, :n] = self.P
        P[n, n] = var
        self.P = P
        self.idx[prn] = n

    def _remove_state(self, prn: int) -> None:
        i = self.idx.pop(prn, None)
        if i is None:
            return
        keep = [k for k in range(len(self.x)) if k != i]
        self.x = self.x[keep]
        self.P = self.P[np.ix_(keep, keep)]
        self.idx = {p: (k if k < i else k - 1) for p, k in self.idx.items()}

    def _update(self, H: np.ndarray, z: np.ndarray, R: np.ndarray) -> None:
        S = H @ self.P @ H.T + R
        K = self.P @ H.T @ np.linalg.inv(S)
        self.x = self.x + K @ (z - H @ self.x)
        I_KH = np.eye(len(self.x)) - K @ H
        self.P = I_KH @ self.P @ I_KH.T + K @ R @ K.T

    def reset(self, why: str = "") -> None:
        for s in self.sats.values():
            s.nonsync = (s.nonsync + 1) % 8
            s.wl_int = s.nl_int = None
            s.wl_n, s.wl_mean, s.wl_m2 = 0, 0.0, 0.0
            s.bad = 0
        self._init_filter()
        self.resets += 1
        if why:
            log.info("baseline %s-%s reset: %s", self.a, self.b, why)

    def _slip(self, prn: int) -> None:
        s = self.sats[prn]
        s.nonsync = (s.nonsync + 1) % 8
        s.wl_n, s.wl_mean, s.wl_m2 = 0, 0.0, 0.0
        s.wl_int = s.nl_int = None
        s.last_gf = None
        s.bad = 0
        s.epochs = 0
        self._remove_state(prn)

    # --- main step -------------------------------------------------------------
    def process(self, tow: float, sta_a: Station, ep_a: Epoch, g_a: dict[int, SatGeom],
                sta_b: Station, ep_b: Epoch, g_b: dict[int, SatGeom]) -> BaselineResult:
        coords = (sta_a.xyz, sta_b.xyz)
        if self.coords is not None and coords != self.coords:
            self.reset("station coordinates changed")
        self.coords = coords
        dt = 1.0 if self.last_tow is None else (tow - self.last_tow) % 604800
        if dt > 300:
            self.reset("data gap")
        self.last_tow = tow
        self.P[0, 0] += self.Q_TROP * dt

        # -- single differences b - a ------------------------------------------
        obs = {}
        for prn in set(ep_a.sats) & set(ep_b.sats) & set(g_a) & set(g_b):
            oa, ob = ep_a.sats[prn], ep_b.sats[prn]
            ga, gb = g_a[prn], g_b[prn]
            if not (oa.dual and ob.dual) or oa.code1 != ob.code1 or oa.code2 != ob.code2:
                continue
            if ga.iode != gb.iode or min(ga.el, gb.el) < self.MIN_EL:
                continue
            dL1 = (ob.L1 - oa.L1) * LAM1
            dL2 = (ob.L2 - oa.L2) * LAM2
            dP1, dP2 = ob.P1 - oa.P1, ob.P2 - oa.P2
            drho = gb.rho - ga.rho
            dT = tropo(sta_b.lat, sta_b.h, gb.el) - tropo(sta_a.lat, sta_a.h, ga.el)
            dx = [gb.pos[k] - sta_b.xyz[k] for k in range(3)]
            nrm = math.sqrt(sum(v * v for v in dx))
            los = np.array([v / nrm for v in dx])
            mw = ((F1 * dL1 - F2 * dL2) / (F1 - F2) - (F1 * dP1 + F2 * dP2) / (F1 + F2)) / LAM_WL
            gf = dL1 - dL2
            obs[prn] = dict(dL1=dL1, dL2=dL2, drho=drho, dT=dT, mw=mw, gf=gf, el=min(ga.el, gb.el),
                            mf=mapping(gb.el), slip=oa.slip or ob.slip, iode=ga.iode, los=los)

        # -- bookkeeping, cycle slips, widelane statistics ------------------------
        for prn in list(self.sats):
            if prn not in obs and (tow - self.sats[prn].last_tow) % 604800 > 120:
                self._remove_state(prn)
                del self.sats[prn]
        for prn, o in obs.items():
            s = self.sats.get(prn)
            if s is None:
                s = self.sats[prn] = _Sat(tow)
            else:
                gap = (tow - s.last_tow) % 604800
                slip = o["slip"] or gap > 120
                if not slip and s.last_gf is not None and abs(o["gf"] - s.last_gf) > 0.05 + 0.001 * gap:
                    slip = True
                if not slip and s.wl_n >= 10:
                    sd = math.sqrt(s.wl_var_mean * s.wl_n)
                    if abs(o["mw"] - s.wl_mean) > max(3.0, 5 * sd):
                        slip = True
                if slip:
                    self._slip(prn)
            s.last_tow = tow
            s.last_gf = o["gf"]
            s.epochs += 1
            s.wl_add(o["mw"])
            # a fixed widelane must stay consistent with its running mean
            if s.wl_int is not None:
                ref = self._wl_ref(exclude=prn)
                if ref is not None:
                    rs = self.sats[ref]
                    if abs((s.wl_mean - rs.wl_mean) - (s.wl_int - rs.wl_int)) > 0.35:
                        log.info("%s-%s G%02d widelane fix rejected", self.a, self.b, prn)
                        self._slip(prn)

        if not any(s.wl_int is not None for s in self.sats.values()) and \
                any(s.nl_int is not None for s in self.sats.values()):
            self.reset("lost widelane datum")
        self._fix_widelanes(obs)
        self._narrowlane(obs, dt)
        return self._corrections(tow, obs)

    def _wl_ref(self, exclude: int | None = None) -> int | None:
        cands = [(s.wl_var_mean, p) for p, s in self.sats.items() if s.wl_int is not None and p != exclude]
        return min(cands)[1] if cands else None

    def _fix_widelanes(self, obs) -> None:
        fixed = [p for p in obs if self.sats[p].wl_int is not None]
        if not fixed:
            cands = [(self.sats[p].wl_var_mean, p) for p in obs
                     if self.sats[p].wl_n >= 5 and obs[p]["el"] >= self.FIX_EL]
            if not cands:
                return
            var, p = min(cands)
            if var > 0.02:
                return
            self.sats[p].wl_int = round(self.sats[p].wl_mean)
            fixed = [p]
        for p in obs:
            s = self.sats[p]
            if s.wl_int is not None or s.wl_n < 5 or obs[p]["el"] < self.FIX_EL:
                continue
            best = None
            for f in fixed:
                fs = self.sats[f]
                var = s.wl_var_mean + fs.wl_var_mean
                if best is None or var < best[0]:
                    best = (var, f)
            var, f = best
            dd = s.wl_mean - self.sats[f].wl_mean
            if math.sqrt(var) < 0.12 and abs(dd - round(dd)) < 0.25:
                s.wl_int = self.sats[f].wl_int + round(dd)
                fixed.append(p)

    def _narrowlane(self, obs, dt: float) -> None:
        use = {p: o for p, o in obs.items() if self.sats[p].wl_int is not None}
        for p in list(self.idx):
            if p not in use:
                self._remove_state(p)
        if len(use) < 2:
            return
        y = {}
        for p, o in use.items():
            dIF = (GAMMA * o["dL1"] - o["dL2"]) / (GAMMA - 1.0)
            y[p] = dIF - o["drho"] - o["dT"] - K_WL_IF * self.sats[p].wl_int
        # initialise new states relative to the current (clock-absorbing) level
        if self.idx:
            lvl = statistics.median(y[p] - LAM_NL * self.x[self.idx[p]] - use[p]["mf"] * self.x[0]
                                    + use[p]["los"] @ self.x[1:4] for p in self.idx if p in y)
        else:
            lvl = y[next(iter(y))]
        for p in use:
            if p not in self.idx:
                self._add_state(p, (y[p] - lvl) / LAM_NL, 100.0)
        ref = max(use, key=lambda p: (self.sats[p].nl_int is not None, use[p]["el"]))
        others = [p for p in use if p != ref]
        n = len(self.x)
        H = np.zeros((len(others), n))
        z = np.zeros(len(others))
        var = {p: self.SIG_PHASE ** 2 * 8.9 * (1.0 + 1.0 / math.sin(use[p]["el"]) ** 2) for p in use}
        R = np.full((len(others), len(others)), var[ref])
        for k, p in enumerate(others):
            H[k, 0] = use[p]["mf"] - use[ref]["mf"]
            H[k, 1:4] = -(use[p]["los"] - use[ref]["los"])
            H[k, self.idx[p]] = LAM_NL
            H[k, self.idx[ref]] = -LAM_NL
            z[k] = y[p] - y[ref]
            R[k, k] += var[p]
        self._update(H, z, R)

        # residual monitoring of fixed satellites
        fixed = [p for p in use if self.sats[p].nl_int is not None]
        if len(fixed) >= 2:
            fr = max(fixed, key=lambda p: use[p]["el"])
            res = {}
            for p in fixed:
                if p == fr:
                    continue
                r = (y[p] - y[fr]) - (use[p]["mf"] - use[fr]["mf"]) * self.x[0] \
                    + (use[p]["los"] - use[fr]["los"]) @ self.x[1:4] - LAM_NL * (self.sats[p].nl_int - self.sats[fr].nl_int)
                res[p] = r
            if res:
                self.stats["rms"] = math.sqrt(sum(r * r for r in res.values()) / len(res))
            for p, r in res.items():
                s = self.sats[p]
                s.bad = s.bad + 1 if abs(r) > 0.04 else 0
                if s.bad >= 3:
                    log.info("%s-%s G%02d narrowlane fix rejected (residual %.3f m)", self.a, self.b, p, r)
                    self._slip(p)
            fixed = [p for p in fixed if self.sats[p].nl_int is not None]

        # fix new narrowlane ambiguities: LAMBDA with ratio test, partial fixing.
        # Never fix while the stations' relative position is still uncertain:
        # coordinate errors map into wrong integers.
        if self.offset_sigma > self.MAX_POS_SIGMA:
            return
        cands = [p for p in use if self.sats[p].nl_int is None
                 and use[p]["el"] >= self.FIX_EL and self._old_enough(p)]
        if fixed:
            ref = max(fixed, key=lambda p: use[p]["el"])
        else:
            if len(cands) < 2:
                return
            ref = max(cands, key=lambda p: use[p]["el"])
            cands.remove(ref)
        cands.sort(key=lambda p: -use[p]["el"])
        while cands:
            A = np.zeros((len(cands), len(self.x)))
            for k, p in enumerate(cands):
                A[k, self.idx[p]] = 1.0
                A[k, self.idx[ref]] = -1.0
            a = A @ self.x
            Q = A @ self.P @ A.T
            try:
                sols, dists, ps = lambda_ils(a, Q)
            except np.linalg.LinAlgError:
                return
            ok = len(sols) == 2 and ps >= self.MIN_SUCCESS and np.max(np.abs(sols[0] - a)) < 0.35 \
                and (dists[1] >= self.RATIO * dists[0])
            if ok:
                if not fixed:
                    self.sats[ref].nl_int = round(self.x[self.idx[ref]])
                for p, v in zip(cands, sols[0]):
                    self.sats[p].nl_int = self.sats[ref].nl_int + int(v)
                self._constrain([ref] + cands + [p for p in fixed if p != ref])
                return
            if len(cands) <= (1 if fixed else 2):
                return
            cands.pop()  # partial fixing: drop the lowest satellite and retry

    def _old_enough(self, p: int) -> bool:
        s = self.sats[p]
        return s.epochs >= 5 and (s.last_tow - s.first_tow) % 604800 >= 20

    def _constrain(self, fixed: list[int]) -> None:
        """Tie the filter to the fixed integers (pseudo-observations)."""
        ref = fixed[0]
        rows = [p for p in fixed[1:] if p in self.idx]
        if not rows or ref not in self.idx:
            return
        H = np.zeros((len(rows), len(self.x)))
        z = np.zeros(len(rows))
        for k, p in enumerate(rows):
            H[k, self.idx[p]] = 1.0
            H[k, self.idx[ref]] = -1.0
            z[k] = self.sats[p].nl_int - self.sats[ref].nl_int
        self._update(H, z, np.eye(len(rows)) * 1e-6)

    def _corrections(self, tow: float, obs) -> BaselineResult:
        out: dict[int, SatCorr] = {}
        applied = self.applied_offset
        using = bool(np.any(applied))
        if using != self._using_offset:
            self._using_offset = using  # geometry jumps: tell rovers to resync
            for sat in self.sats.values():
                sat.nonsync = (sat.nonsync + 1) % 8
            if using:
                log.warning("%s-%s: coordinates of %s appear to be off by %.0f mm; using the estimate",
                            self.a, self.b, self.b, float(np.linalg.norm(applied)) * 1000)
        geo, iono = {}, {}
        for p, o in obs.items():
            s = self.sats[p]
            if s.nl_int is None or s.wl_int is None:
                continue
            n1 = s.nl_int
            n2 = s.nl_int - s.wl_int
            l1 = o["dL1"] - LAM1 * n1
            l2 = o["dL2"] - LAM2 * n2
            iono[p] = (l1 - l2) / (GAMMA - 1.0)                 # +I on L1
            drho = o["drho"] - o["los"] @ applied   # range to the adjusted position of b
            geo[p] = drho - (GAMMA * l1 - l2) / (GAMMA - 1.0)  # computed - observed
        if len(geo) >= 2:
            gc = statistics.median(geo.values())
            ic = statistics.median(iono.values())
            for p in geo:
                s = self.sats[p]
                out[p] = SatCorr(CORRECTION_SIGN * (iono[p] - ic), CORRECTION_SIGN * (geo[p] - gc),
                                 obs[p]["iode"], AMB_FIXED_L1L2, s.nonsync)
        self.stats = dict(self.stats, sats=len(obs),
                          wl_fixed=sum(1 for p in obs if self.sats[p].wl_int is not None),
                          nl_fixed=len(out), dztd=float(self.x[0]), tow=tow,
                          offset=[float(v) for v in self.offset], offset_sigma=self.offset_sigma)
        return BaselineResult(tow, self.a, self.b, out)


# ---------------------------------------------------------------------------
class _StationRec:
    def __init__(self, name: str):
        self.name = name
        self.decoder = ObsDecoder()
        self.station: Station | None = None
        self.station_id: int | None = None
        self.epochs: dict[float, tuple[Epoch, dict, float]] = {}
        self.last_epoch = 0.0


class MacEngine:
    """Runs baselines between all stations of a network and publishes results."""

    def __init__(self, max_baseline_km: float = 100.0, coord_sigma: float = 0.05):
        self.max_baseline_km = max_baseline_km
        self.coord_sigma = coord_sigma
        self.ephs = EphStore()
        self.stations: dict[str, _StationRec] = {}
        self.baselines: dict[tuple[str, str], Baseline] = {}
        self.latest: dict[tuple[str, str], BaselineResult] = {}
        self.listeners: list = []

    # --- input -----------------------------------------------------------------
    def set_coordinates(self, name: str, xyz: tuple[float, float, float]) -> None:
        rec = self.stations.setdefault(name, _StationRec(name))
        if rec.station is None or any(abs(a - b) > 1e-4 for a, b in zip(rec.station.xyz, xyz)):
            rec.station = Station(*xyz)

    def feed_frame(self, name: str, frame: bytes) -> None:
        mt = rtcm3.message_type(frame)
        if mt == 1019:
            e = decode_1019(frame)
            if e:
                self.ephs.add(e)
            return
        if mt in (1005, 1006):
            info = rtcm3.decode_1005_1006(frame)
            if info and (info.x or info.y or info.z):
                self.set_coordinates(name, (info.x, info.y, info.z))
            return
        rec = self.stations.setdefault(name, _StationRec(name))
        for ep in rec.decoder.feed(frame):
            self.add_epoch(name, ep)

    def add_epoch(self, name: str, ep: Epoch) -> list[BaselineResult]:
        rec = self.stations.setdefault(name, _StationRec(name))
        rec.station_id = ep.station_id
        if rec.station is None or not len(self.ephs):
            return []
        geom, dtr = rec.station.geometry(ep, self.ephs, min_el=math.radians(5))
        key = round(ep.tow, 1)
        rec.epochs[key] = (ep, geom, dtr)
        rec.last_epoch = time.time()
        while len(rec.epochs) > 30:
            rec.epochs.pop(next(iter(rec.epochs)))
        results = []
        for other in self.stations.values():
            if other is rec or other.station is None or key not in other.epochs:
                continue
            if self.distance_km(rec.name, other.name) > self.max_baseline_km:
                continue
            a, b = sorted((rec.name, other.name))
            bl = self.baselines.get((a, b))
            if bl is None:
                bl = self.baselines[(a, b)] = Baseline(a, b, self.coord_sigma)
            ea, ga, _ = self.stations[a].epochs[key]
            eb, gb, _ = self.stations[b].epochs[key]
            try:
                res = bl.process(ep.tow, self.stations[a].station, ea, ga, self.stations[b].station, eb, gb)
            except np.linalg.LinAlgError:
                bl.reset("numerical problem")
                continue
            self.latest[(a, b)] = res
            results.append(res)
            for cb in list(self.listeners):
                try:
                    cb(res)
                except Exception:
                    log.exception("MAC listener failed")
        return results

    # --- queries -----------------------------------------------------------------
    def distance_km(self, a: str, b: str) -> float:
        sa, sb = self.stations[a].station, self.stations[b].station
        return math.dist(sa.xyz, sb.xyz) / 1000.0

    def result(self, master: str, aux: str) -> BaselineResult | None:
        a, b = sorted((master, aux))
        res = self.latest.get((a, b))
        if res is None:
            return None
        return res if a == master else res.reversed()

    def aux_position(self, master: str, aux: str) -> tuple[float, float, float]:
        """Auxiliary position consistent with the master, using the baseline's estimate."""
        a, b = sorted((master, aux))
        bl = self.baselines.get((a, b))
        xyz = np.array(self.stations[aux].station.xyz)
        if bl is not None:
            xyz = xyz + (bl.applied_offset if aux == b else -bl.applied_offset)
        return tuple(float(v) for v in xyz)

    def snapshot(self) -> list[dict]:
        out = []
        for (a, b), bl in self.baselines.items():
            st = bl.stats
            age = time.time() - self.latest[(a, b)].created if (a, b) in self.latest else None
            out.append({"a": a, "b": b, "km": self.distance_km(a, b), "sats": st["sats"],
                        "wl_fixed": st["wl_fixed"], "nl_fixed": st["nl_fixed"],
                        "rms_mm": st["rms"] * 1000, "dztd_mm": st["dztd"] * 1000, "age": age,
                        "resets": bl.resets,
                        "offset_mm": float(np.linalg.norm(bl.offset)) * 1000,
                        "offset_sigma_mm": bl.offset_sigma * 1000})
        return out


# ---------------------------------------------------------------------------
# RTCM 1014 / 1017 encoding
# ---------------------------------------------------------------------------
def encode_1014(network_id: int, subnetwork_id: int, n_aux: int, master_id: int, aux_id: int,
                master_xyz, aux_xyz) -> bytes:
    lat_m, lon_m, h_m = ecef_to_llh(*master_xyz)
    lat_a, lon_a, h_a = ecef_to_llh(*aux_xyz)
    dlon = (lon_a - lon_m + 180.0) % 360.0 - 180.0
    w = rtcm3.BitWriter()
    w.u(1014, 12).u(network_id & 0xFF, 8).u(subnetwork_id & 0xF, 4).u(n_aux & 0x1F, 5)
    w.u(master_id & 0xFFF, 12).u(aux_id & 0xFFF, 12)
    w.s(round((lat_a - lat_m) / 25e-6), 20)
    w.s(round(dlon / 25e-6), 21)
    w.s(round((h_a - h_m) * 1000.0), 23)
    return rtcm3.frame(w.to_bytes())


def encode_1017(network_id: int, subnetwork_id: int, master_id: int, aux_id: int,
                res: BaselineResult) -> list[bytes]:
    """GPS combined geometric + ionospheric correction differences (<=15 sats/msg)."""
    sats = sorted(res.sats.items())
    sats = [(p, c) for p, c in sats if abs(c.iono) < 32.0 and abs(c.geo) < 32.0]
    chunks = [sats[i:i + 15] for i in range(0, len(sats), 15)] or [[]]
    frames = []
    for k, chunk in enumerate(chunks):
        w = rtcm3.BitWriter()
        w.u(1017, 12).u(network_id & 0xFF, 8).u(subnetwork_id & 0xF, 4)
        w.u(round(res.tow * 10) % 6048000, 23).u(int(k < len(chunks) - 1), 1)
        w.u(master_id & 0xFFF, 12).u(aux_id & 0xFFF, 12).u(len(chunk), 4)
        for prn, c in chunk:
            w.u(prn % 64, 6).u(c.flag, 2).u(c.nonsync & 7, 3)
            w.s(round(c.geo / 0.0005), 17).u(c.iode & 0xFF, 8)
            w.s(round(c.iono / 0.0005), 17)
        frames.append(rtcm3.frame(w.to_bytes()))
    return frames


def decode_1017(frame: bytes) -> dict:
    """Decoder for tests and diagnostics."""
    p = rtcm3.payload_of(frame)
    g = rtcm3.getbitu
    out = {"type": g(p, 0, 12), "network": g(p, 12, 8), "subnetwork": g(p, 20, 4),
           "tow": g(p, 24, 23) * 0.1, "multi": g(p, 47, 1), "master": g(p, 48, 12),
           "aux": g(p, 60, 12), "sats": {}}
    n = g(p, 72, 4)
    i = 76
    for _ in range(n):
        prn = g(p, i, 6); i += 6
        flag = g(p, i, 2); i += 2
        ns = g(p, i, 3); i += 3
        geo = rtcm3.getbits(p, i, 17) * 0.0005; i += 17
        iode = g(p, i, 8); i += 8
        iono = rtcm3.getbits(p, i, 17) * 0.0005; i += 17
        out["sats"][prn] = SatCorr(iono, geo, iode, flag, ns)
    return out
