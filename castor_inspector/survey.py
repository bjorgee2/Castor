"""Checks of a base station's published coordinates.

Two independent checks, from the stream alone:

1. **Autonomous position (SPP)** - every epoch is positioned from the code
   observations and broadcast ephemerides (ionosphere-free where two
   frequencies are available, Saastamoinen troposphere, weighted least
   squares with one receiver clock per system, a simple residual test).
   Averaged over hours this is good to roughly 0.5-1 m horizontally and
   1-2 m vertically, enough to catch a base set up on the wrong point, a
   wrong antenna height, a typo in the coordinates or a datum mix-up.

2. **Baseline to a reference station** - with a second stream of a station
   whose coordinates are trusted (a CORS or another base), the carrier-phase
   baseline engine of the MAC network (:class:`castor.gnss.mac.Baseline`)
   estimates the error of the base's coordinates to centimetres.  GPS L1/L2.

Neither applies antenna phase centre models, so expect a few centimetres of
vertical disagreement from that alone; and the published coordinates may be in
a different datum (e.g. NAD83 vs ITRF/WGS84 differ by 1-2 m in North America),
which the SPP check reports as an offset.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np

from castor.geo import ecef_to_llh
from castor.gnss import nav
from castor.gnss.geometry import enu_matrix, tropo
from castor.gnss.msm import ObsEpoch
from castor.gnss.signals import PRIMARY_BANDS, best_code, freq

CLIGHT = 299792458.0
OMGE = 7.2921151467e-5
SPP_SYSTEMS = "GRECJ"
SYS_ERR = {"G": 1.0, "R": 1.5, "E": 1.0, "C": 1.2, "J": 1.0}
MASK = math.radians(10.0)


@dataclass
class SppSolution:
    t: float
    xyz: tuple[float, float, float]
    clocks: dict[str, float]          # receiver clock per system (m)
    nsat: int
    sats: list[str]
    pdop: float
    rms: float                        # post-fit residual RMS (m)
    iono_free: bool                   # most satellites used the ionosphere-free combination
    excluded: list[str] = field(default_factory=list)


def _sat_obs(sid: str, sigs: dict, store: nav.NavStore, fcn_hint: dict[int, int]):
    """Code observation to use for a satellite: (P (m), noise factor, group delay term (m), iono_free)."""
    sys, prn = sid[0], int(sid[1:])
    b1, b2 = PRIMARY_BANDS[sys]
    c1, c2 = best_code(sys, b1, sigs), best_code(sys, b2, sigs)
    fcn = None
    if sys == "R":
        fcn = store.fcn(prn)
        if fcn is None:
            fcn = fcn_hint.get(prn)
        if fcn is None:
            return None
    p1 = sigs[c1].P if c1 else math.nan
    p2 = sigs[c2].P if c2 else math.nan
    if not math.isnan(p1) and not math.isnan(p2):
        f1, f2 = freq(sys, c1, fcn), freq(sys, c2, fcn)
        if not f1 or not f2:
            return None
        g = f1 * f1 / (f1 * f1 - f2 * f2)
        return ("IF", p1, p2, g, c1, c2)
    if not math.isnan(p1):
        return ("SF", p1, math.nan, 0.0, c1, None)
    return None


def _group_delay(sys: str, eph, kind: str, c1: str) -> float:
    """Broadcast group delay to add to the modelled range (m)."""
    if sys == "R" or not hasattr(eph, "tgd"):
        return 0.0
    tgd = eph.tgd
    if sys == "C":
        # BeiDou clocks refer to B3I; B1I is late by TGD1
        if kind == "SF":
            return CLIGHT * tgd[0] if c1.startswith("2") else 0.0
        return 0.0          # handled in the combination
    if kind == "SF":
        return CLIGHT * tgd[0]
    return 0.0


def spp(ep: ObsEpoch, store: nav.NavStore, x0=None, mask: float = MASK,
        systems: str = SPP_SYSTEMS, max_exclude: int = 2) -> SppSolution | None:
    """Single point position of one epoch (returns None when there are too few satellites)."""
    cand = {}
    for sid, sigs in ep.sats.items():
        if sid[0] not in systems:
            continue
        o = _sat_obs(sid, sigs, store, ep.fcn)
        if o is not None:
            cand[sid] = o
    excluded: list[str] = []
    for _ in range(max_exclude + 1):
        sol, resid = _solve(ep.t, cand, store, x0, mask)
        if sol is None:
            return None
        worst = max(resid, key=lambda k: abs(resid[k])) if resid else None
        # residual test: 4.5 sigma of a well-behaved code observation, or 30 m outright
        if worst is None or (abs(resid[worst]) < 30.0 and sol.rms < 10.0):
            sol.excluded = excluded
            return sol
        excluded.append(worst)
        cand.pop(worst)
        x0 = sol.xyz
    return None


def _solve(t: float, cand: dict, store: nav.NavStore, x0, mask: float):
    x = np.array(x0 if x0 is not None else (0.0, 0.0, 0.0), dtype=float)
    syss = sorted({sid[0] for sid in cand})
    sat_info = {}
    for sid, (kind, p1, p2, g, c1, c2) in cand.items():
        sys, prn = sid[0], int(sid[1:])
        P = p1
        eph0 = store.get(sys, prn, t - P / CLIGHT)
        if eph0 is None:
            continue
        if kind == "IF":
            if sys == "C":
                p1c = p1 - CLIGHT * eph0.tgd[0] if c1.startswith("2") else p1
                P = g * p1c + (1 - g) * p2
            else:
                P = g * p1 + (1 - g) * p2
        tx = t - P / CLIGHT
        try:
            for _ in range(2):
                xs, ys, zs, dts = nav.satpos(eph0, tx)
                tx = t - P / CLIGHT - dts
            xs, ys, zs, dts = nav.satpos(eph0, tx)
        except Exception:
            continue
        sat_info[sid] = (P, (xs, ys, zs), dts, eph0, kind, c1)
    clk = {s: 0.0 for s in syss}
    resid: dict[str, float] = {}
    used: list[str] = []
    first = x0 is None
    for it in range(10):
        rows, vs, ws, used = [], [], [], []
        lat, lon, h = ecef_to_llh(*x) if np.linalg.norm(x) > 6.0e6 else (0.0, 0.0, 0.0)
        enu = enu_matrix(lat, lon)
        apply_mask = np.linalg.norm(x) > 6.0e6 and not (first and it < 2)
        for sid, (P, pos, dts, eph, kind, c1) in sat_info.items():
            dx0 = np.array(pos) - x
            r0 = np.linalg.norm(dx0)
            rot = OMGE * r0 / CLIGHT
            ps = np.array([pos[0] * math.cos(rot) + pos[1] * math.sin(rot),
                           -pos[0] * math.sin(rot) + pos[1] * math.cos(rot), pos[2]])
            d = ps - x
            r = float(np.linalg.norm(d))
            los = d / r
            up = sum(enu[2][k] * d[k] for k in range(3)) / r
            el = math.asin(max(-1.0, min(1.0, up)))
            if apply_mask and el < mask:
                continue
            trop = tropo(lat, h, el) if apply_mask else 0.0
            gd = _group_delay(sid[0], eph, kind, c1)
            model = r + clk[sid[0]] - CLIGHT * dts + trop + gd
            sin_el = max(math.sin(el), 0.1) if apply_mask else 1.0
            var = SYS_ERR.get(sid[0], 1.0) ** 2 * (0.3 ** 2 + 0.3 ** 2 / sin_el ** 2)
            var *= 9.0 if kind == "IF" else 1.0
            if kind == "SF":
                var += 5.0 ** 2           # no ionosphere model
            var += nav.ura_variance(eph) + (0.3 / (sin_el + 0.1)) ** 2
            row = [-los[0], -los[1], -los[2]] + [1.0 if s == sid[0] else 0.0 for s in syss]
            rows.append(row)
            vs.append(P - model)
            ws.append(1.0 / var)
            used.append(sid)
        if len(used) < 4:
            return None, {}
        # a system with no satellites left: drop its clock column
        A = np.array(rows)
        keep = [k for k in range(A.shape[1]) if k < 3 or np.any(A[:, k])]
        A = A[:, keep]
        if len(used) < A.shape[1] + 1:
            return None, {}
        W = np.diag(ws)
        v = np.array(vs)
        N = A.T @ W @ A
        try:
            Q = np.linalg.inv(N)
        except np.linalg.LinAlgError:
            return None, {}
        dxs = Q @ A.T @ W @ v
        x = x + dxs[:3]
        ksys = [syss[k - 3] for k in keep[3:]]
        for j, s in enumerate(ksys):
            clk[s] += dxs[3 + j]
        if np.linalg.norm(dxs[:3]) < 1e-4 and apply_mask:
            break
    else:
        if np.linalg.norm(dxs[:3]) > 1.0:
            return None, {}
    # post-fit residuals
    post = v - A @ dxs
    resid = dict(zip(used, post.tolist()))
    rms = float(math.sqrt(np.mean(post ** 2)))
    try:
        pdop = float(math.sqrt(np.trace(np.linalg.inv(A.T @ A)[:3, :3])))
    except np.linalg.LinAlgError:
        pdop = 0.0
    nif = sum(1 for s in used if sat_info[s][4] == "IF")
    return SppSolution(t, tuple(x.tolist()), dict(clk), len(used), used, pdop, rms,
                       nif >= len(used) / 2), resid


# ---------------------------------------------------------------------------
def enu_offset(xyz, ref_xyz) -> tuple[float, float, float]:
    lat, lon, _ = ecef_to_llh(*ref_xyz)
    m = enu_matrix(lat, lon)
    d = [xyz[k] - ref_xyz[k] for k in range(3)]
    return tuple(sum(m[i][k] * d[k] for k in range(3)) for i in range(3))


@dataclass
class Verdict:
    level: str          # "ok", "suspect", "bad", "pending"
    text: str


class SppSurvey:
    """Long-term average of SPP solutions compared with the published position."""

    MIN_SPAN = 600.0                 # seconds of data before a verdict
    CORR_TIME = 300.0                # SPP errors are correlated over minutes

    def __init__(self, decimate: float = 5.0):
        self.decimate = decimate
        self.ref: tuple | None = None
        self.sols: list[tuple[float, float, float, float, int]] = []   # t, e, n, u, nsat
        self.xyz_sum = np.zeros(3)
        self.n = 0
        self.last_t: float | None = None
        self.last: SppSolution | None = None
        self.first_t: float | None = None
        self.failed = 0

    def set_reference(self, xyz) -> None:
        if xyz is None:
            return
        xyz = tuple(xyz)
        if self.ref is not None and max(abs(a - b) for a, b in zip(xyz, self.ref)) > 0.001:
            self.reset()
        self.ref = xyz

    def reset(self) -> None:
        self.sols.clear()
        self.xyz_sum[:] = 0
        self.n = 0
        self.first_t = None

    def add(self, ep: ObsEpoch, store: nav.NavStore) -> SppSolution | None:
        if self.last_t is not None and ep.t - self.last_t < self.decimate - 1e-6:
            return None
        x0 = self.last.xyz if self.last is not None else self.ref
        sol = spp(ep, store, x0)
        if sol is None:
            self.failed += 1
            return None
        if self.last is not None and np.linalg.norm(np.array(sol.xyz) - np.array(self.last.xyz)) > 1000:
            sol = spp(ep, store, None)       # restart from scratch after a jump
            if sol is None:
                return None
        self.last_t = ep.t
        self.last = sol
        if self.first_t is None:
            self.first_t = ep.t
        self.xyz_sum += np.array(sol.xyz)
        self.n += 1
        if self.ref is not None:
            e, n, u = enu_offset(sol.xyz, self.ref)
            self.sols.append((ep.t, e, n, u, sol.nsat))
        return sol

    @property
    def mean_xyz(self):
        return tuple((self.xyz_sum / self.n).tolist()) if self.n else None

    def stats(self) -> dict | None:
        if not self.sols:
            return None
        a = np.array([s[1:4] for s in self.sols])
        mean = a.mean(axis=0)
        std = a.std(axis=0)
        span = self.sols[-1][0] - self.sols[0][0]
        n_eff = max(1.0, span / self.CORR_TIME)
        sig = std / math.sqrt(n_eff)
        horiz = np.hypot(a[:, 0], a[:, 1])
        return {"n": len(self.sols), "span": span,
                "east": float(mean[0]), "north": float(mean[1]), "up": float(mean[2]),
                "horizontal": float(math.hypot(mean[0], mean[1])),
                "std": tuple(float(v) for v in std), "sigma_mean": tuple(float(v) for v in sig),
                "h95": float(np.percentile(horiz, 95)),
                "mean_xyz": self.mean_xyz}

    def verdict(self) -> Verdict:
        st = self.stats()
        if self.ref is None:
            return Verdict("pending", "No published base position yet (waiting for message 1005/1006).")
        if st is None or st["span"] < self.MIN_SPAN:
            got = 0 if st is None else st["span"]
            return Verdict("pending", f"Collecting: {got / 60:.0f} of {self.MIN_SPAN / 60:.0f} minutes needed "
                                      "(hours are better).")
        h, u = st["horizontal"], st["up"]
        sh = math.hypot(*st["sigma_mean"][:2])
        su = st["sigma_mean"][2]
        tol_h, tol_u = max(1.5, 3 * sh), max(3.0, 3 * su)
        where = (f"The averaged autonomous position is {h:.2f} m horizontally "
                 f"({_bearing(st['east'], st['north'])}) and {u:+.2f} m vertically from the published position "
                 f"after {st['span'] / 3600:.1f} h.")
        if h <= tol_h and abs(u) <= tol_u:
            return Verdict("ok", where + " That is within what point positioning can resolve: no gross "
                                         "error in the base coordinates. A carrier-phase check against a "
                                         "reference station is needed to verify them to centimetres.")
        level = "bad" if h > 5 or abs(u) > 10 else "suspect"
        hint = []
        if 1.0 < h < 2.5 and abs(u) < 3:
            hint.append("an offset of 1-2 m is typical of a datum difference (e.g. NAD83 vs WGS84/ITRF)")
        if h < tol_h and abs(u) > tol_u:
            hint.append("a vertical-only error usually means a wrong antenna height or a height "
                        "given above the geoid instead of the ellipsoid")
        if h > 30:
            hint.append("tens of metres or more: the coordinates belong to another point, "
                        "were typed wrong, or the base did its own autonomous 'here' setup")
        rover = (f" A rover fixed on this base inherits the same error: about {h:.2f} m horizontally "
                 f"and {abs(u):.2f} m vertically.")
        return Verdict(level, where + rover + (" Possibly " + "; ".join(hint) + "." if hint else ""))


def _bearing(e: float, n: float) -> str:
    if math.hypot(e, n) < 1e-3:
        return "no direction"
    az = math.degrees(math.atan2(e, n)) % 360
    names = ["N", "NE", "E", "SE", "S", "SW", "W", "NW"]
    return f"toward {names[int((az + 22.5) // 45) % 8]}, azimuth {az:.0f} deg"


# ---------------------------------------------------------------------------
# carrier-phase check against a reference station
# ---------------------------------------------------------------------------
def to_legacy_eph(e: nav.KepEph):
    """castor.gnss.nav.KepEph (GPS) -> castor.gnss.eph.Eph used by the MAC engine."""
    from castor.gnss.eph import Eph
    return Eph(prn=e.prn, week=e.week % 1024, toe=e.toe_sow, toc=e.toc % 604800, iode=e.iode,
               iodc=e.iodc, sva=max(e.sva, 0), health=e.health, af0=e.af0, af1=e.af1, af2=e.af2,
               crs=e.crs, deltan=e.deltan, m0=e.m0, cuc=e.cuc, e=e.e, cus=e.cus, sqrta=e.sqrta,
               cic=e.cic, omg0=e.omg0, cis=e.cis, i0=e.i0, crc=e.crc, omg=e.omg, omgd=e.omgd,
               idot=e.idot, tgd=e.tgd[0])


def to_legacy_epoch(ep: ObsEpoch, codes: dict[int, tuple[str, str]] | None = None):
    """GPS part of an ObsEpoch -> castor.gnss.obs.Epoch (L1/L2 with the given codes per PRN)."""
    from castor.gnss.obs import Epoch, SatObs
    out = Epoch(ep.station_id, ep.t % 604800)
    for sid, sigs in ep.sats.items():
        if sid[0] != "G":
            continue
        prn = int(sid[1:])
        if codes is not None:
            if prn not in codes:
                continue
            c1, c2 = codes[prn]
        else:
            c1, c2 = best_code("G", "1", sigs), best_code("G", "2", sigs)
        if not c1 or not c2 or c1 not in sigs or c2 not in sigs:
            continue
        s1, s2 = sigs[c1], sigs[c2]
        out.sats[prn] = SatObs(P1=s1.P, L1=s1.L, P2=s2.P, L2=s2.L, code1=c1, code2=c2,
                               lock1=s1.lock_ms, lock2=s2.lock_ms, snr1=s1.cnr)
    return out


def common_codes(a: ObsEpoch, b: ObsEpoch) -> dict[int, tuple[str, str]]:
    """Per GPS satellite, an L1 and an L2 signal tracked by both stations (same codes are
    required for between-receiver differences without inter-signal biases)."""
    out = {}
    for sid in set(a.sats) & set(b.sats):
        if sid[0] != "G":
            continue
        sa, sb = a.sats[sid], b.sats[sid]
        both = set(sa) & set(sb)
        c1, c2 = best_code("G", "1", both), best_code("G", "2", both)
        if c1 and c2:
            out[int(sid[1:])] = (c1, c2)
    return out


class BaselineCheck:
    """Carrier-phase check of a base (b) against a reference station (a) with trusted coordinates."""

    def __init__(self, coord_sigma: float = 1.0):
        from castor.gnss.mac import Baseline
        self.bl = Baseline("REF", "BASE", coord_sigma=coord_sigma)
        self.coord_sigma = coord_sigma
        self.ref_xyz = self.base_xyz = None
        self.pending: dict[float, ObsEpoch] = {}
        self.history: list[tuple[float, float, float, float, float, int]] = []
        self.epochs = 0
        self.legacy_ephs = None

    def set_coordinates(self, ref_xyz, base_xyz) -> None:
        from castor.gnss.geometry import Station
        if ref_xyz is None or base_xyz is None:
            return
        if (self.ref_xyz, self.base_xyz) != (tuple(ref_xyz), tuple(base_xyz)):
            self.ref_xyz, self.base_xyz = tuple(ref_xyz), tuple(base_xyz)
            self.sta_a, self.sta_b = Station(*ref_xyz), Station(*base_xyz)
            self.history.clear()

    @property
    def baseline_km(self) -> float | None:
        if self.ref_xyz is None:
            return None
        return math.dist(self.ref_xyz, self.base_xyz) / 1000.0

    def _ephs(self, store: nav.NavStore):
        from castor.gnss.eph import EphStore
        if self.legacy_ephs is None or self._eph_updates != store.updates:
            es = EphStore()
            for e in store.all():
                if isinstance(e, nav.KepEph) and e.sys == "G":
                    es.add(to_legacy_eph(e))
            self.legacy_ephs, self._eph_updates = es, store.updates
        return self.legacy_ephs

    def add(self, ref_ep: ObsEpoch, base_ep: ObsEpoch, store: nav.NavStore) -> dict | None:
        """Process a pair of epochs at the same time."""
        if self.ref_xyz is None:
            return None
        ephs = self._ephs(store)
        codes = common_codes(ref_ep, base_ep)
        ea, eb = to_legacy_epoch(ref_ep, codes), to_legacy_epoch(base_ep, codes)
        ga, _ = self.sta_a.geometry(ea, ephs)
        gb, _ = self.sta_b.geometry(eb, ephs)
        self.bl.process(ea.tow, self.sta_a, ea, ga, self.sta_b, eb, gb)
        self.epochs += 1
        off = self.bl.offset
        e, n, u = (float(sum(self.sta_b.enu[i][k] * off[k] for k in range(3))) for i in range(3))
        st = dict(self.bl.stats)
        self.history.append((ref_ep.t, e, n, u, self.bl.offset_sigma, st.get("nl_fixed", 0)))
        return self.result()

    def result(self) -> dict | None:
        if not self.history:
            return None
        t, e, n, u, sig, nfix = self.history[-1]
        return {"east": e, "north": n, "up": u, "horizontal": math.hypot(e, n), "sigma": sig,
                "fixed": nfix, "sats": self.bl.stats.get("sats", 0), "baseline_km": self.baseline_km,
                "epochs": self.epochs}

    def verdict(self) -> Verdict:
        r = self.result()
        if r is None:
            return Verdict("pending", "Waiting for common epochs of the base and the reference station.")
        if r["fixed"] < 4 or r["sigma"] > 0.05:
            return Verdict("pending", f"Converging: {r['fixed']} satellites with fixed ambiguities, "
                                      f"position sigma {r['sigma'] * 100:.0f} cm.")
        d3 = math.sqrt(r["horizontal"] ** 2 + r["up"] ** 2)
        txt = (f"Over a {r['baseline_km']:.1f} km baseline the base coordinates are off by "
               f"{r['horizontal'] * 100:.1f} cm horizontally and {abs(r['up']) * 100:.1f} cm vertically: the antenna "
               f"is at E {r['east'] * 100:+.1f}, N {r['north'] * 100:+.1f}, U {r['up'] * 100:+.1f} cm from the "
               f"published position (sigma {r['sigma'] * 100:.1f} cm, no antenna phase-centre model).")
        if d3 < max(0.03, 3 * r["sigma"]):
            return Verdict("ok", txt + " Consistent with the reference.")
        if r["horizontal"] < 0.05 and abs(r["up"]) < 0.10:
            return Verdict("suspect", txt + " Small offset: check the antenna height/ARP and the datum and "
                                            "epoch of both coordinate sets.")
        return Verdict("bad", txt + " Rovers on this base will be shifted by the same amount.")
