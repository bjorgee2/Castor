"""Signal quality and station health analysis of a base station's observations.

Everything is incremental: feed one :class:`~castor.gnss.msm.ObsEpoch` at a time
(with satellite elevations/azimuths when ephemerides are available) and ask for
a summary at any moment.

Metrics follow the usual practice of GNSS station monitoring (e.g. UNAVCO teqc):

* C/N0 per signal, and its average per band above 30 deg elevation;
* cycle slips from the receiver's lock time (restarts / decreases), half-cycle
  flags, and jumps of the geometry-free phase combination;
* code multipath MP1/MP2 (code minus a carrier combination that removes
  geometry and ionosphere, with the mean of each continuous arc removed);
* data completeness against the satellites that should be visible above the
  elevation mask, with an azimuth/elevation map of what is missing (obstructions);
* epoch interval regularity and data gaps, observation latency for live streams.
"""
from __future__ import annotations

import math
import statistics
from collections import deque
from dataclasses import dataclass, field

from castor.gnss.msm import ObsEpoch
from castor.gnss.signals import PRIMARY_BANDS, best_code, freq

ELEV_MASK = math.radians(10.0)
HIGH_EL = math.radians(30.0)
SKY_AZ_BINS, SKY_EL_BINS = 12, 9          # 30 deg x 10 deg cells

# thresholds for the issues list (value, severity)
CN0_WARN, CN0_ERR = 40.0, 35.0            # mean L1-band C/N0 above 30 deg (dB-Hz)
SLIP_WARN, SLIP_ERR = 5.0, 20.0           # slips per 1000 observations above the mask
MP_WARN, MP_ERR = 0.5, 1.0                # MP RMS (m)
COMPLETE_WARN, COMPLETE_ERR = 0.90, 0.75


@dataclass
class SigStats:
    n: int = 0
    n_masked: int = 0            # observations above the elevation mask
    cnr_sum: float = 0.0
    cnr_last: float = 0.0
    lock_ms: int = 0
    slips: int = 0
    slips_masked: int = 0
    half: int = 0
    last_t: float | None = None
    # current multipath arc (running sums) and finished arcs
    mp_n: int = 0
    mp_s: float = 0.0
    mp_ss: float = 0.0
    mp_done_n: int = 0
    mp_done_ss: float = 0.0       # sum of squared deviations from arc means
    mp_last: float = math.nan     # last de-meaned value

    @property
    def cnr_mean(self) -> float:
        return self.cnr_sum / self.n if self.n else 0.0

    def mp_rms(self) -> float | None:
        n = self.mp_done_n
        ss = self.mp_done_ss
        if self.mp_n >= 10:
            n += self.mp_n
            ss += self.mp_ss - self.mp_s ** 2 / self.mp_n
        return math.sqrt(max(ss, 0.0) / n) if n >= 10 else None

    def mp_close_arc(self) -> None:
        if self.mp_n >= 10:
            self.mp_done_n += self.mp_n
            self.mp_done_ss += self.mp_ss - self.mp_s ** 2 / self.mp_n
        self.mp_n, self.mp_s, self.mp_ss = 0, 0.0, 0.0


@dataclass
class SatState:
    sid: str
    el: float | None = None
    az: float | None = None
    last_t: float | None = None
    gf_last: float | None = None
    signals: dict[str, SigStats] = field(default_factory=dict)
    epochs: int = 0
    expected: int = 0                    # epochs it was expected above the mask
    seen_masked: int = 0                 # ... and actually observed


@dataclass
class Issue:
    severity: str        # "error", "warning", "info"
    title: str
    detail: str = ""


class QualityMonitor:
    def __init__(self, history: int = 7200):
        self.sats: dict[str, SatState] = {}
        self.epochs = 0
        self.first_t: float | None = None
        self.last_t: float | None = None
        self.steps: deque[float] = deque(maxlen=600)
        self.missing_epochs = 0
        self.max_gap = 0.0
        # time series (t, value) for charts
        self.n_sats: deque[tuple[float, dict]] = deque(maxlen=history)
        self.cn0_series: deque[tuple[float, float]] = deque(maxlen=history)
        self.latency: deque[float] = deque(maxlen=600)
        # sky maps: expected-but-missing and observed counts per (az, el) cell
        self.sky_expected = [[0] * SKY_EL_BINS for _ in range(SKY_AZ_BINS)]
        self.sky_seen = [[0] * SKY_EL_BINS for _ in range(SKY_AZ_BINS)]
        self.sky_cn0 = [[0.0] * SKY_EL_BINS for _ in range(SKY_AZ_BINS)]
        # C/N0 by elevation (10 deg bins) per system+band: [sum, n]
        self.cn0_el: dict[str, list[list[float]]] = {}

    # ------------------------------------------------------------------
    def add(self, ep: ObsEpoch, geom: dict[str, tuple[float, float]] | None = None,
            expected: dict[str, tuple[float, float]] | None = None, arrival_gps: float | None = None) -> None:
        """Process one epoch.

        ``geom``: sat id -> (elevation, azimuth) in radians for observed satellites.
        ``expected``: sat id -> (el, az) of every satellite that should be above the mask.
        ``arrival_gps``: when the epoch's last message arrived (GPS seconds), for latency.
        """
        geom = geom or {}
        t = ep.t
        if self.last_t is not None:
            dt = t - self.last_t
            if dt <= 0:
                return
            self.steps.append(round(dt, 3))
            nominal = self.interval or dt
            if dt > 1.5 * nominal:
                self.missing_epochs += int(round(dt / nominal)) - 1
                self.max_gap = max(self.max_gap, dt)
        else:
            self.first_t = t
        self.last_t = t
        self.epochs += 1
        if arrival_gps is not None:
            self.latency.append(arrival_gps - t)

        per_sys: dict[str, int] = {}
        cn0_hi = []
        for sid, sigs in ep.sats.items():
            st = self.sats.get(sid)
            if st is None:
                st = self.sats[sid] = SatState(sid)
            gap = st.last_t is None or (t - st.last_t) > 3 * (self.interval or 1.0) + 1
            st.last_t = t
            st.epochs += 1
            if sid in geom:
                st.el, st.az = geom[sid]
            above = st.el is None or st.el >= ELEV_MASK
            per_sys[sid[0]] = per_sys.get(sid[0], 0) + 1
            gf_slip = self._gf_check(st, sigs, gap)
            for code, s in sigs.items():
                ss = st.signals.get(code)
                if ss is None:
                    ss = st.signals[code] = SigStats()
                slip = False
                if ss.last_t is not None:
                    if s.lock_ms < ss.lock_ms or (t - ss.last_t) > 3 * (self.interval or 1.0) + 1:
                        slip = True
                    if not math.isnan(s.L) and gf_slip and code[0] in PRIMARY_BANDS.get(sid[0], ()):
                        slip = True
                if slip:
                    ss.slips += 1
                    if above:
                        ss.slips_masked += 1
                    ss.mp_close_arc()
                ss.n += 1
                if above:
                    ss.n_masked += 1
                ss.lock_ms = s.lock_ms
                ss.last_t = t
                ss.cnr_last = s.cnr
                ss.cnr_sum += s.cnr
                if s.half:
                    ss.half += 1
                if s.cnr and st.el is not None:
                    key = sid[0] + code[0]
                    bins = self.cn0_el.setdefault(key, [[0.0, 0] for _ in range(9)])
                    b = min(8, max(0, int(math.degrees(st.el) // 10)))
                    bins[b][0] += s.cnr
                    bins[b][1] += 1
            self._multipath(sid, st, sigs)
            # L1-band C/N0 at high elevation, for the station-level series
            c1 = best_code(sid[0], PRIMARY_BANDS.get(sid[0], ("1",))[0], sigs)
            if c1 and st.el is not None and st.el >= HIGH_EL and sigs[c1].cnr:
                cn0_hi.append(sigs[c1].cnr)
            if st.el is not None and st.az is not None:
                a, e = self._cell(st.az, st.el)
                self.sky_seen[a][e] += 1
                c1 = c1 or next(iter(sigs))
                self.sky_cn0[a][e] += sigs[c1].cnr
        self.n_sats.append((t, per_sys))
        if cn0_hi:
            self.cn0_series.append((t, statistics.fmean(cn0_hi)))
        if expected:
            for sid, (el, az) in expected.items():
                if el < ELEV_MASK:
                    continue
                st = self.sats.get(sid)
                if st is None:
                    st = self.sats[sid] = SatState(sid, el, az)
                st.el, st.az = el, az
                st.expected += 1
                a, e = self._cell(az, el)
                self.sky_expected[a][e] += 1
                if sid in ep.sats:
                    st.seen_masked += 1

    @staticmethod
    def _cell(az: float, el: float) -> tuple[int, int]:
        a = int((math.degrees(az) % 360) // (360 / SKY_AZ_BINS)) % SKY_AZ_BINS
        e = min(SKY_EL_BINS - 1, max(0, int(math.degrees(el) // 10)))
        return a, e

    def _pair(self, sid: str, sigs) -> tuple[str, str] | None:
        b1, b2 = PRIMARY_BANDS.get(sid[0], ("1", "2"))
        c1, c2 = best_code(sid[0], b1, sigs), best_code(sid[0], b2, sigs)
        if c1 and c2:
            return c1, c2
        return None

    def _gf_check(self, st: SatState, sigs, gap: bool) -> bool:
        pair = self._pair(st.sid, sigs)
        if pair is None:
            st.gf_last = None
            return False
        s1, s2 = sigs[pair[0]], sigs[pair[1]]
        if math.isnan(s1.Lm) or math.isnan(s2.Lm):
            st.gf_last = None
            return False
        gf = s1.Lm - s2.Lm
        # threshold well above phase noise (larger at low elevation)
        limit = 0.10 if st.el is None or st.el > math.radians(20) else 0.20
        jump = st.gf_last is not None and not gap and abs(gf - st.gf_last) > limit
        st.gf_last = gf
        return jump

    def _multipath(self, sid: str, st: SatState, sigs) -> None:
        pair = self._pair(sid, sigs)
        if pair is None:
            return
        fcn = None
        if sid[0] == "R":
            # GLONASS: wavelengths come from L/Lm, frequencies from the ratio
            s1 = sigs[pair[0]]
            if math.isnan(s1.L):
                return
        f1 = freq(sid[0], pair[0], fcn) if sid[0] != "R" else sigs[pair[0]].L / sigs[pair[0]].Lm
        f2 = freq(sid[0], pair[1], fcn) if sid[0] != "R" else (
            sigs[pair[1]].L / sigs[pair[1]].Lm if not math.isnan(sigs[pair[1]].L) else None)
        if not f1 or not f2:
            return
        a = (f1 / f2) ** 2
        for code, other, k in ((pair[0], pair[1], 1), (pair[1], pair[0], 2)):
            s, o = sigs[code], sigs[other]
            if any(math.isnan(v) for v in (s.P, s.Lm, o.Lm)):
                continue
            L1m, L2m = (s.Lm, o.Lm) if k == 1 else (o.Lm, s.Lm)
            if k == 1:
                mp = s.P - (1 + 2 / (a - 1)) * L1m + (2 / (a - 1)) * L2m
            else:
                mp = s.P - (2 * a / (a - 1)) * L1m + (2 * a / (a - 1) - 1) * L2m
            ss = st.signals[code]
            if st.el is not None and st.el < ELEV_MASK:
                continue
            if ss.mp_n and abs(mp - ss.mp_s / ss.mp_n) > 50:     # phase jump: new arc
                ss.mp_close_arc()
            ss.mp_n += 1
            ss.mp_s += mp
            ss.mp_ss += mp * mp
            ss.mp_last = mp - ss.mp_s / ss.mp_n

    # ------------------------------------------------------------------
    @property
    def interval(self) -> float | None:
        if not self.steps:
            return None
        return statistics.median(self.steps)

    def band_summary(self) -> dict[str, dict]:
        """Per system+band: mean C/N0 above 30 deg, slips per 1000 obs, MP RMS."""
        out: dict[str, dict] = {}
        for st in self.sats.values():
            for code, ss in st.signals.items():
                key = st.sid[0] + code[0]
                d = out.setdefault(key, {"n": 0, "slips": 0, "mp_n": 0, "mp_ss": 0.0, "cn0": [0.0, 0],
                                         "codes": set()})
                d["codes"].add(code)
                d["n"] += ss.n_masked
                d["slips"] += ss.slips_masked
                r = ss.mp_rms()
                if r is not None:
                    d["mp_n"] += ss.n_masked
                    d["mp_ss"] += r * r * ss.n_masked
        for key, bins in self.cn0_el.items():
            d = out.setdefault(key, {"n": 0, "slips": 0, "mp_n": 0, "mp_ss": 0.0, "cn0": [0.0, 0],
                                     "codes": set()})
            for b in bins[3:]:
                d["cn0"][0] += b[0]
                d["cn0"][1] += b[1]
        res = {}
        for key, d in out.items():
            res[key] = {
                "codes": sorted(d["codes"]),
                "obs": d["n"],
                "slips_per_1000": 1000.0 * d["slips"] / d["n"] if d["n"] else None,
                "mp_rms": math.sqrt(d["mp_ss"] / d["mp_n"]) if d["mp_n"] else None,
                "cn0_high": d["cn0"][0] / d["cn0"][1] if d["cn0"][1] else None,
            }
        return res

    def completeness(self) -> float | None:
        exp = sum(s.expected for s in self.sats.values())
        seen = sum(s.seen_masked for s in self.sats.values())
        return seen / exp if exp else None

    def obstruction_sectors(self, min_expected: int = 30) -> list[tuple[int, int, float]]:
        """Sky cells (az_deg, el_deg, fraction observed) where data is mostly missing."""
        out = []
        for a in range(SKY_AZ_BINS):
            for e in range(SKY_EL_BINS):
                n = self.sky_expected[a][e]
                if n >= min_expected:
                    frac = min(1.0, self.sky_seen[a][e] / n)
                    if frac < 0.7:
                        out.append((a * 360 // SKY_AZ_BINS, e * 10, frac))
        return out

    def issues(self) -> list[Issue]:
        out: list[Issue] = []
        if not self.epochs:
            return [Issue("info", "No observations yet")]
        bands = self.band_summary()
        for key, b in sorted(bands.items()):
            sys, band = key[0], key[1]
            name = f"{sys} band {band} ({', '.join(b['codes'])})"
            first_band = band == PRIMARY_BANDS.get(sys, ("1",))[0]
            cn0 = b["cn0_high"]
            if cn0 is not None and first_band:
                if cn0 < CN0_ERR:
                    out.append(Issue("error", f"Very weak signals: {name}",
                                     f"mean C/N0 above 30 deg is {cn0:.1f} dB-Hz (expect > 44). "
                                     "Check the antenna, cable, connectors, splitter and antenna power."))
                elif cn0 < CN0_WARN:
                    out.append(Issue("warning", f"Weak signals: {name}",
                                     f"mean C/N0 above 30 deg is {cn0:.1f} dB-Hz (expect > 44)."))
            spk = b["slips_per_1000"]
            if spk is not None and b["obs"] > 500:
                if spk > SLIP_ERR:
                    out.append(Issue("error", f"Many cycle slips: {name}",
                                     f"{spk:.1f} slips per 1000 observations above 10 deg. "
                                     "Typical causes: obstructions, interference, multipath, cable faults."))
                elif spk > SLIP_WARN:
                    out.append(Issue("warning", f"Cycle slips: {name}",
                                     f"{spk:.1f} slips per 1000 observations above 10 deg."))
            mp = b["mp_rms"]
            if mp is not None:
                lim = MP_WARN * (1.3 if not first_band else 1.0)
                if mp > 2 * lim:
                    out.append(Issue("error", f"Strong multipath: {name}",
                                     f"code multipath RMS {mp:.2f} m. Reflective surfaces near the antenna?"))
                elif mp > lim:
                    out.append(Issue("warning", f"Multipath: {name}", f"code multipath RMS {mp:.2f} m."))
        comp = self.completeness()
        if comp is not None:
            sectors = self.obstruction_sectors()
            where = ""
            if sectors:
                azs = sorted({a for a, _, _ in sectors})
                where = " Missing mostly at azimuth " + ", ".join(f"{a}-{a + 30} deg" for a in azs[:6]) + "."
            if comp < COMPLETE_ERR:
                out.append(Issue("error", "Many expected satellites not tracked",
                                 f"{comp * 100:.0f}% of the observations expected above 10 deg were received."
                                 + where))
            elif comp < COMPLETE_WARN:
                out.append(Issue("warning", "Some expected satellites not tracked",
                                 f"{comp * 100:.0f}% of the expected observations above 10 deg." + where))
        if self.epochs > 20 and self.missing_epochs > 0.01 * self.epochs:
            out.append(Issue("warning", "Gaps in the data",
                             f"{self.missing_epochs} missing epochs, longest gap {self.max_gap:.0f} s."))
        if self.latency:
            lat = statistics.median(self.latency)
            if lat > 2.0:
                out.append(Issue("warning", "High latency",
                                 f"observations arrive {lat:.1f} s after their epoch time (median). "
                                 "RTK rovers degrade with old corrections; check the network path."))
        if self.n_sats:
            total = sum(self.n_sats[-1][1].values())
            if total < 8:
                out.append(Issue("warning", "Few satellites", f"only {total} satellites in the last epoch."))
        half = sum(ss.half for st in self.sats.values() for ss in st.signals.values())
        if half and self.epochs > 60:
            out.append(Issue("info", "Half-cycle ambiguity flags",
                             f"{half} observations flagged with unresolved half-cycle ambiguity."))
        return out

    def sat_rows(self) -> list[dict]:
        rows = []
        for sid in sorted(self.sats, key=lambda s: ("GRECJSI".find(s[0]), s)):
            st = self.sats[sid]
            sigs = []
            for code, ss in sorted(st.signals.items()):
                sigs.append({"code": code, "cnr": ss.cnr_last, "cnr_mean": ss.cnr_mean,
                             "lock_s": ss.lock_ms / 1000.0, "slips": ss.slips, "n": ss.n,
                             "mp_rms": ss.mp_rms(), "half": ss.half,
                             "current": ss.last_t is not None and ss.last_t == self.last_t})
            rows.append({"sid": sid, "el": math.degrees(st.el) if st.el is not None else None,
                         "az": math.degrees(st.az) % 360 if st.az is not None else None,
                         "tracked": st.last_t == self.last_t, "expected": st.expected,
                         "seen": st.seen_masked, "signals": sigs})
        return rows

    def summary(self) -> dict:
        return {
            "epochs": self.epochs, "first": self.first_t, "last": self.last_t,
            "interval": self.interval, "missing_epochs": self.missing_epochs, "max_gap": self.max_gap,
            "completeness": self.completeness(), "bands": self.band_summary(),
            "latency": statistics.median(self.latency) if self.latency else None,
            "sats_now": dict(self.n_sats[-1][1]) if self.n_sats else {},
        }
