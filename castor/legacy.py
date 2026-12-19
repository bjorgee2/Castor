"""Convert RTCM 3 MSM observations to the legacy messages 1004 (GPS) and 1012 (GLONASS).

Older receivers (for example NavCom/John Deere Sapphire SF-3040/SF-3050 and
many receivers built before about 2014) only understand the legacy RTK
observation messages; modern bases often send only MSM (1074-1077,
1084-1087, ...).  :class:`LegacyConverter` reads a base's frames and returns
equivalent 1004/1012 frames for each complete epoch.

Details that matter for a rover:

* Field layouts follow RTCM 10403.x (DF009-DF020 for 1004, DF038-DF050 for
  1012).  The phase-range fields are relative to the *quantised* L1
  pseudorange, exactly as a decoder reconstructs it.
* The legacy phase-range field only spans +/-262 m around the pseudorange,
  while MSM phase may be anywhere within ~1 km of it.  Each signal's phase is
  therefore shifted by a whole number of cycles, chosen when tracking starts
  and kept constant while the base keeps lock, so the rover sees a continuous
  carrier phase.  If code-carrier divergence ever pushes it out of range the
  shift is re-chosen and the lock time restarts (the rover sees a slip).
* Lock time indicators are converted to DF013/DF043 (never longer than the
  base's own lock time, and restarted on any slip).
* GLONASS needs each satellite's frequency channel number (DF040).  It is
  taken from MSM5/MSM7 extended satellite information or from GLONASS
  ephemerides (1020).  Satellites whose channel is not yet known are left out.
"""
from __future__ import annotations

import math
import time
from collections import Counter
from dataclasses import dataclass, field

from . import rtcm3

CLIGHT = 299792458.0
RANGE_MS = CLIGHT * 1e-3
GPS_MOD = 299792.458          # DF011 / DF014 modulus (1 light-ms)
GLO_MOD = 599584.916          # DF041 / DF044 modulus (2 light-ms)
GPS_LAM = (CLIGHT / 1575.42e6, CLIGHT / 1227.60e6)
PPR_MAX = 262.0               # +/- range of the 20-bit phase-range fields (m)

# MSM signal IDs (RTCM 10403.3 tables 3.5-91 / 3.5-96)
GPS_SIG = {2: "1C", 3: "1P", 4: "1W", 8: "2C", 9: "2P", 10: "2W", 15: "2S", 16: "2L", 17: "2X"}
GLO_SIG = {2: "1C", 3: "1P", 8: "2C", 9: "2P"}
# preferred signal per band, with the legacy code indicator it maps to
GPS_L1 = (("1C", 0), ("1W", 1), ("1P", 1))
GPS_L2 = (("2W", 3), ("2P", 1), ("2L", 0), ("2X", 0), ("2S", 0), ("2C", 0))
GLO_L1 = (("1C", 0), ("1P", 1))
GLO_L2 = (("2P", 1), ("2C", 0))

MSM_GPS = {1074, 1075, 1076, 1077}
MSM_GLO = {1084, 1085, 1086, 1087}
NATIVE_GPS = {1001, 1002, 1003, 1004}
NATIVE_GLO = {1009, 1010, 1011, 1012}
MSM_OTHER = {b + n for b in (1070, 1080, 1090, 1100, 1110, 1120, 1130) for n in range(1, 8)} - MSM_GPS - MSM_GLO
NATIVE_HOLD_S = 30.0          # a base counts as sending legacy messages itself for this long


def glo_lam(fcn: int) -> tuple[float, float]:
    return CLIGHT / (1602e6 + fcn * 0.5625e6), CLIGHT / (1246e6 + fcn * 0.4375e6)


def lock_indicator(lock_ms: float) -> int:
    """Lock time (ms) -> DF013/DF043 indicator (the largest whose minimum lock time it meets)."""
    t = int(max(0, lock_ms) // 1000)
    if t < 24:
        return t
    if t < 72:
        return (t + 24) // 2
    if t < 168:
        return (t + 120) // 4
    if t < 360:
        return (t + 408) // 8
    if t < 744:
        return (t + 1176) // 16
    if t < 937:
        return (t + 3096) // 32
    return 127


def _msm4_lock_ms(ind: int) -> int:
    return 0 if ind == 0 else 2 ** (ind + 4)


def _msm_ext_lock_ms(ind: int) -> int:
    if ind < 64:
        return ind
    for k in range(1, 21):
        lo = 32 * (k + 1)
        if ind < lo + 32:
            return (2 ** k) * ind - (2 ** k) * lo + (2 ** (k + 5))
    return 67108864


# --------------------------------------------------------------------------
@dataclass
class Cell:
    P: float          # pseudorange (m), nan if invalid
    L: float          # phase range (m), nan if invalid
    lock_ms: int
    cnr: float        # dB-Hz, 0 if unknown


@dataclass
class MsmEpoch:
    msg: int
    station: int
    epoch: int                            # raw 30-bit epoch time field
    multi: bool
    smooth: tuple[int, int]               # (indicator, interval)
    sats: dict[int, dict[int, Cell]] = field(default_factory=dict)
    ext: dict[int, int] = field(default_factory=dict)   # extended satellite info (MSM5/7)


def decode_msm(frame: bytes) -> MsmEpoch | None:
    """Decode an MSM4/5/6/7 frame of any constellation into per-signal cells."""
    mt = rtcm3.message_type(frame)
    kind = mt % 10
    if kind not in (4, 5, 6, 7):
        return None
    p = rtcm3.payload_of(frame)
    nbits = len(p) * 8
    pos = 12

    def u(n):
        nonlocal pos
        v = rtcm3.getbitu(p, pos, n)
        pos += n
        return v

    def s(n):
        nonlocal pos
        v = rtcm3.getbits(p, pos, n)
        pos += n
        return v
    sta, epoch, multi = u(12), u(30), u(1)
    u(3 + 7 + 2 + 2)
    smooth = (u(1), u(3))
    sat_ids = [i + 1 for i in range(64) if u(1)]
    sig_ids = [i + 1 for i in range(32) if u(1)]
    if len(sat_ids) * len(sig_ids) > 64:
        return None
    cells = [(sv, sg) for sv in sat_ids for sg in sig_ids if u(1)]
    n, nc = len(sat_ids), len(cells)
    need = n * (18 if kind in (4, 6) else 36) + nc * {4: 48, 5: 63, 6: 65, 7: 80}[kind]
    if pos + need > nbits:
        return None
    rough_int = [u(8) for _ in range(n)]
    ext = [u(4) for _ in range(n)] if kind in (5, 7) else [None] * n
    rough_mod = [u(10) * 2.0 ** -10 for _ in range(n)]
    if kind in (5, 7):
        for _ in range(n):
            s(14)                                     # rough phase-range rate
    if kind in (4, 5):
        pr = [s(15) for _ in range(nc)]
        cp = [s(22) for _ in range(nc)]
        lk = [_msm4_lock_ms(u(4)) for _ in range(nc)]
        pr_bad, cp_bad, pr_sc, cp_sc = -16384, -2097152, 2.0 ** -24, 2.0 ** -29
    else:
        pr = [s(20) for _ in range(nc)]
        cp = [s(24) for _ in range(nc)]
        lk = [_msm_ext_lock_ms(u(10)) for _ in range(nc)]
        pr_bad, cp_bad, pr_sc, cp_sc = -524288, -8388608, 2.0 ** -29, 2.0 ** -31
    for _ in range(nc):
        u(1)                                          # half-cycle ambiguity indicator
    cnr = [u(6) * 1.0 for _ in range(nc)] if kind in (4, 5) else [u(10) * 0.0625 for _ in range(nc)]
    ep = MsmEpoch(mt, sta, epoch, bool(multi), smooth)
    rough = {}
    for i, sv in enumerate(sat_ids):
        if rough_int[i] != 255:
            rough[sv] = rough_int[i] + rough_mod[i]
        if ext[i] is not None:
            ep.ext[sv] = ext[i]
    for c, (sv, sg) in enumerate(cells):
        if sv not in rough:
            continue
        r = rough[sv]
        P = (r + pr[c] * pr_sc) * RANGE_MS if pr[c] != pr_bad else math.nan
        L = (r + cp[c] * cp_sc) * RANGE_MS if cp[c] != cp_bad else math.nan
        ep.sats.setdefault(sv, {})[sg] = Cell(P, L, lk[c], cnr[c])
    return ep


# --------------------------------------------------------------------------
@dataclass
class _Track:
    k: int            # whole cycles removed from the phase
    lock_in: int      # base's lock time at the previous epoch (ms)
    t: int            # time of the previous epoch (ms, system time scale)
    age: int          # continuous time with this k (ms)


class LegacyConverter:
    """Stateful MSM -> 1004/1012 converter for one base station.

    :meth:`feed` takes each frame of the base's stream in order and returns
    ``(before, after)``: legacy frames to send just before and just after it.
    With ``auto`` a constellation is not converted while the base itself sends
    legacy observation messages for it.
    """

    def __init__(self, auto: bool = True):
        self.auto = auto
        self.pending: dict[str, MsmEpoch] = {}
        self.fcn: dict[int, int] = {}                 # GLONASS slot -> frequency channel
        self.native: dict[str, float] = {"gps": -1e18, "glo": -1e18}
        self.tracks: dict[tuple, _Track] = {}
        self.counts: Counter[int] = Counter()
        self.skipped_no_fcn: set[int] = set()

    # ------------------------------------------------------------------
    def feed(self, frame: bytes, now: float | None = None) -> tuple[list[bytes], list[bytes]]:
        now = time.monotonic() if now is None else now
        mt = rtcm3.message_type(frame)
        before: list[bytes] = []
        after: list[bytes] = []
        if mt in MSM_GPS or mt in MSM_GLO:
            ep = decode_msm(frame)
            if ep is None:
                return before, after
            sys_ = "gps" if mt in MSM_GPS else "glo"
            prev = self.pending.get(sys_)
            if prev is not None and (prev.epoch != ep.epoch or prev.station != ep.station):
                before += self.flush(now)
            if sys_ == "glo":
                for sv, x in ep.ext.items():
                    if 0 <= x <= 13:
                        self.fcn[sv] = x - 7
            cur = self.pending.get(sys_)
            if cur is None:
                self.pending[sys_] = ep
            else:
                for sv, sigs in ep.sats.items():
                    cur.sats.setdefault(sv, {}).update(sigs)
                cur.multi = ep.multi
            if not ep.multi:
                after += self.flush(now)
            return before, after
        if mt == 1020:
            p = rtcm3.payload_of(frame)
            if len(p) >= 3:
                slot, f = rtcm3.getbitu(p, 12, 6), rtcm3.getbitu(p, 18, 5)
                if 1 <= slot <= 24 and f <= 13:
                    self.fcn[slot] = f - 7
            return before, after
        if mt in NATIVE_GPS or mt in NATIVE_GLO or mt in MSM_OTHER:
            if mt in NATIVE_GPS:
                self.native["gps"] = now
            elif mt in NATIVE_GLO:
                self.native["glo"] = now
            p = rtcm3.payload_of(frame)
            more = rtcm3.getbitu(p, 51 if mt in NATIVE_GLO else 54, 1) if len(p) >= 7 else 0
            if not more and self.pending:
                after += self.flush(now)
        return before, after

    def flush(self, now: float | None = None) -> list[bytes]:
        """Emit the legacy messages for the pending epoch."""
        now = time.monotonic() if now is None else now
        out = []
        gps, glo = self.pending.pop("gps", None), self.pending.pop("glo", None)
        if gps and not (self.auto and now - self.native["gps"] < NATIVE_HOLD_S):
            f = self._encode_1004(gps)
            if f:
                out.append(f)
        if glo and not (self.auto and now - self.native["glo"] < NATIVE_HOLD_S):
            f = self._encode_1012(glo)
            if f:
                out.append(f)
        if len(out) == 2:   # 1004 is followed by a 1012 of the same epoch
            out[0] = _set_sync(out[0], 54)
        for f in out:
            self.counts[rtcm3.message_type(f)] += 1
        return out

    # ------------------------------------------------------------------
    def _phase(self, key: tuple, L: float, P1q: float, lam: float, lock_ms: int,
               t_ms: int, period_ms: int) -> tuple[float, int] | None:
        """Phase-range minus pseudorange (m) with a stable whole-cycle shift, and lock time."""
        if math.isnan(L):
            self.tracks.pop(key, None)
            return None
        tr = self.tracks.get(key)
        slip = tr is None
        dt = 0
        if tr is not None:
            dt = (t_ms - tr.t) % period_ms
            if lock_ms < tr.lock_in or dt > 60000:
                slip = True
        if slip:
            tr = _Track(k=round((L - P1q) / lam), lock_in=lock_ms, t=t_ms, age=lock_ms)
            self.tracks[key] = tr
        else:
            tr.age += dt
            tr.lock_in, tr.t = lock_ms, t_ms
        ppr = L - tr.k * lam - P1q
        if abs(ppr) > PPR_MAX:
            tr.k = round((L - P1q) / lam)
            tr.age = 0
            ppr = L - tr.k * lam - P1q
        return ppr, min(lock_ms, tr.age)

    def _sat_fields(self, sysname: str, sv: int, cells: dict[str, Cell], l1pref, l2pref,
                    lams: tuple[float, float], mod: float, t_ms: int, period_ms: int):
        c1 = next(((code, ind) for code, ind in l1pref if code in cells and not math.isnan(cells[code].P)), None)
        if c1 is None:
            return None
        o1 = cells[c1[0]]
        amb = int(o1.P // mod)
        pr1 = round((o1.P - amb * mod) / 0.02)
        if pr1 >= round(mod / 0.02):
            amb, pr1 = amb + 1, 0
        P1q = amb * mod + pr1 * 0.02
        f = {"code1": c1[1], "pr1": pr1, "amb": amb, "cnr1": _cnr(o1.cnr)}
        ph = self._phase((sysname, sv, 1), o1.L, P1q, lams[0], o1.lock_ms, t_ms, period_ms)
        f["ppr1"], f["lock1"] = (round(ph[0] / 0.0005), lock_indicator(ph[1])) if ph else (-524288, 0)
        c2 = next(((code, ind) for code, ind in l2pref if code in cells), None)
        f["code2"], f["pr21"], f["ppr2"], f["lock2"], f["cnr2"] = 0, -8192, -524288, 0, 0
        if c2 is not None:
            o2 = cells[c2[0]]
            f["code2"], f["cnr2"] = c2[1], _cnr(o2.cnr)
            if not math.isnan(o2.P) and abs(o2.P - P1q) < 163.8:
                f["pr21"] = round((o2.P - P1q) / 0.02)
            ph = self._phase((sysname, sv, 2), o2.L, P1q, lams[1], o2.lock_ms, t_ms, period_ms)
            if ph:
                f["ppr2"], f["lock2"] = round(ph[0] / 0.0005), lock_indicator(ph[1])
        else:
            self.tracks.pop((sysname, sv, 2), None)
        return f

    def _encode_1004(self, ep: MsmEpoch) -> bytes | None:
        t_ms = ep.epoch % 604800000
        rows = []
        for sv in sorted(ep.sats):
            if not 1 <= sv <= 63:
                continue
            cells = {GPS_SIG[g]: c for g, c in ep.sats[sv].items() if g in GPS_SIG}
            f = self._sat_fields("gps", sv, cells, GPS_L1, GPS_L2, GPS_LAM, GPS_MOD, t_ms, 604800000)
            if f:
                rows.append((sv, f))
        rows = rows[:31]
        if not rows:
            return None
        w = rtcm3.BitWriter()
        w.u(1004, 12).u(ep.station, 12).u(t_ms, 30).u(0, 1).u(len(rows), 5)
        w.u(ep.smooth[0], 1).u(ep.smooth[1], 3)
        for sv, f in rows:
            w.u(sv, 6).u(f["code1"], 1).u(f["pr1"], 24).s(f["ppr1"], 20).u(f["lock1"], 7)
            w.u(f["amb"], 8).u(f["cnr1"], 8).u(f["code2"], 2).s(f["pr21"], 14).s(f["ppr2"], 20)
            w.u(f["lock2"], 7).u(f["cnr2"], 8)
        return rtcm3.frame(w.to_bytes())

    def _encode_1012(self, ep: MsmEpoch) -> bytes | None:
        tod = ep.epoch & ((1 << 27) - 1)
        rows = []
        for sv in sorted(ep.sats):
            if not 1 <= sv <= 24:
                continue
            if sv not in self.fcn:
                self.skipped_no_fcn.add(sv)
                continue
            self.skipped_no_fcn.discard(sv)
            fcn = self.fcn[sv]
            cells = {GLO_SIG[g]: c for g, c in ep.sats[sv].items() if g in GLO_SIG}
            f = self._sat_fields("glo", sv, cells, GLO_L1, GLO_L2, glo_lam(fcn), GLO_MOD, tod, 86400000)
            if f:
                rows.append((sv, fcn, f))
        rows = rows[:31]
        if not rows:
            return None
        w = rtcm3.BitWriter()
        w.u(1012, 12).u(ep.station, 12).u(tod, 27).u(0, 1).u(len(rows), 5)
        w.u(ep.smooth[0], 1).u(ep.smooth[1], 3)
        for sv, fcn, f in rows:
            w.u(sv, 6).u(f["code1"], 1).u(fcn + 7, 5).u(f["pr1"], 25).s(f["ppr1"], 20)
            w.u(f["lock1"], 7).u(min(f["amb"], 127), 7).u(f["cnr1"], 8).u(f["code2"], 2)
            w.s(f["pr21"], 14).s(f["ppr2"], 20).u(f["lock2"], 7).u(f["cnr2"], 8)
        return rtcm3.frame(w.to_bytes())

    def snapshot(self) -> dict:
        return {"converted": dict(self.counts), "glonass_waiting_for_channel": sorted(self.skipped_no_fcn)}


def _cnr(db: float) -> int:
    return max(0, min(255, round(db / 0.25))) if db else 0


def _set_sync(frame: bytes, bit: int) -> bytes:
    p = bytearray(rtcm3.payload_of(frame))
    p[bit // 8] |= 0x80 >> (bit % 8)
    return rtcm3.frame(bytes(p))
