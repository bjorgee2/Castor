"""Multi-GNSS observation decoding: RTCM 3 MSM4-7 (all systems) and legacy 1002/1004/1010/1012.

Produces :class:`ObsEpoch` objects - one per receiver epoch, merged across
constellations using the 'multiple message' bit - with every signal's
pseudorange (m), carrier phase (cycles), Doppler (Hz), C/N0, lock time and
half-cycle flag.  Times are GPS seconds (see :mod:`castor.gnss.gtime`).
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

from .. import rtcm3
from . import gtime
from .signals import CLIGHT, MSM_SIGNALS, MSM_SYSTEM, wavelength

RANGE_MS = CLIGHT * 1e-3
NAN = math.nan

LEGACY_GPS = {1001, 1002, 1003, 1004}
LEGACY_GLO = {1009, 1010, 1011, 1012}
OBS_TYPES = LEGACY_GPS | LEGACY_GLO | {b * 10 + k for b in MSM_SYSTEM for k in range(1, 8)}


@dataclass(slots=True)
class Sig:
    P: float = NAN          # pseudorange (m)
    L: float = NAN          # carrier phase (cycles); nan if unknown (e.g. GLONASS without channel number)
    D: float = NAN          # Doppler (Hz)
    cnr: float = 0.0        # C/N0 (dB-Hz), 0 = not given
    lock_ms: int = 0        # minimum continuous lock time reported by the receiver (ms)
    half: bool = False      # half-cycle ambiguity unresolved
    Lm: float = NAN         # carrier phase as a range (m)


@dataclass
class ObsEpoch:
    t: float                                   # GPS seconds
    station_id: int
    sats: dict[str, dict[str, Sig]] = field(default_factory=dict)   # "G05" -> {"1C": Sig}
    messages: set = field(default_factory=set)
    fcn: dict[int, int] = field(default_factory=dict)                # GLONASS slot -> channel

    def systems(self) -> set[str]:
        return {s[0] for s in self.sats}


# --------------------------------------------------------------------------
def _lock_msm4(ind: int) -> int:
    return 0 if ind == 0 else 2 ** (ind + 4)


def _lock_msm_ext(ind: int) -> int:
    if ind < 64:
        return ind
    for k in range(1, 21):
        lo = 32 * (k + 1)
        if ind < lo + 32:
            return (2 ** k) * ind - (2 ** k) * lo + (2 ** (k + 5))
    return 67108864


def _lock_legacy(ind: int) -> int:
    if ind < 24:
        t = ind
    elif ind < 48:
        t = 2 * ind - 24
    elif ind < 72:
        t = 4 * ind - 120
    elif ind < 96:
        t = 8 * ind - 408
    elif ind < 120:
        t = 16 * ind - 1176
    elif ind < 127:
        t = 32 * ind - 3096
    else:
        t = 937
    return t * 1000


class _Bits:
    __slots__ = ("p", "pos")

    def __init__(self, p: bytes, pos: int):
        self.p, self.pos = p, pos

    def u(self, n: int) -> int:
        v = rtcm3.getbitu(self.p, self.pos, n)
        self.pos += n
        return v

    def s(self, n: int) -> int:
        v = rtcm3.getbits(self.p, self.pos, n)
        self.pos += n
        return v


@dataclass
class Decoded:
    msg: int
    sys: str
    station_id: int
    t: float                 # GPS seconds
    more: bool               # more observation messages follow for this epoch
    sats: dict[str, dict[str, Sig]]
    fcn: dict[int, int]


def _msm_time(sys: str, field_: int, approx: float) -> float:
    if sys == "R":
        tod = (field_ & ((1 << 27) - 1)) * 0.001
        return gtime.resolve_glo_tod(tod, approx)
    if sys == "C":
        return gtime.resolve_bdt_tow(field_ * 0.001, approx)
    return gtime.resolve_tow(field_ * 0.001, approx)


def decode_msm(frame: bytes, approx: float, fcn: dict[int, int] | None = None) -> Decoded | None:
    """Decode MSM4/5/6/7 of any system.  ``fcn`` supplies known GLONASS channels (from 1020)."""
    mt = rtcm3.message_type(frame)
    sys = MSM_SYSTEM.get(mt // 10)
    kind = mt % 10
    if sys is None or kind not in (4, 5, 6, 7):
        return None
    p = rtcm3.payload_of(frame)
    b = _Bits(p, 12)
    sta, tfield, more = b.u(12), b.u(30), b.u(1)
    b.u(3 + 7 + 2 + 2 + 1 + 3)
    sat_ids = [i + 1 for i in range(64) if b.u(1)]
    sig_ids = [i + 1 for i in range(32) if b.u(1)]
    if len(sat_ids) * len(sig_ids) > 64:
        return None
    cells = [(sv, sg) for sv in sat_ids for sg in sig_ids if b.u(1)]
    n, nc = len(sat_ids), len(cells)
    need = n * (18 if kind in (4, 6) else 36) + nc * {4: 48, 5: 63, 6: 65, 7: 80}[kind]
    if b.pos + need > len(p) * 8:
        return None
    rint = [b.u(8) for _ in range(n)]
    ext = [b.u(4) for _ in range(n)] if kind in (5, 7) else [None] * n
    rmod = [b.u(10) * 2.0 ** -10 for _ in range(n)]
    rrate = [b.s(14) for _ in range(n)] if kind in (5, 7) else [None] * n
    if kind in (4, 5):
        pr = [b.s(15) for _ in range(nc)]
        cp = [b.s(22) for _ in range(nc)]
        lk = [_lock_msm4(b.u(4)) for _ in range(nc)]
        pr_bad, cp_bad, pr_sc, cp_sc = -16384, -2097152, 2.0 ** -24, 2.0 ** -29
    else:
        pr = [b.s(20) for _ in range(nc)]
        cp = [b.s(24) for _ in range(nc)]
        lk = [_lock_msm_ext(b.u(10)) for _ in range(nc)]
        pr_bad, cp_bad, pr_sc, cp_sc = -524288, -8388608, 2.0 ** -29, 2.0 ** -31
    half = [b.u(1) for _ in range(nc)]
    cnr = [b.u(6) * 1.0 for _ in range(nc)] if kind in (4, 5) else [b.u(10) * 0.0625 for _ in range(nc)]
    frate = [b.s(15) for _ in range(nc)] if kind in (5, 7) else [None] * nc

    fcns = dict(fcn or {})
    rough, rr = {}, {}
    for i, sv in enumerate(sat_ids):
        if rint[i] != 255:
            rough[sv] = (rint[i] + rmod[i]) * RANGE_MS
        if rrate[i] is not None and rrate[i] != -8192:
            rr[sv] = float(rrate[i])
        if sys == "R" and ext[i] is not None and ext[i] <= 13:
            fcns[sv] = ext[i] - 7
    names = MSM_SIGNALS[sys]
    sats: dict[str, dict[str, Sig]] = {}
    for c, (sv, sg) in enumerate(cells):
        code = names.get(sg)
        if code is None or sv not in rough:
            continue
        r = rough[sv]
        s = Sig(cnr=cnr[c], lock_ms=lk[c], half=bool(half[c]))
        if pr[c] != pr_bad:
            s.P = r + pr[c] * pr_sc * RANGE_MS
        lam = wavelength(sys, code, fcns.get(sv))
        if cp[c] != cp_bad:
            s.Lm = r + cp[c] * cp_sc * RANGE_MS
            if lam:
                s.L = s.Lm / lam
        if lam and sv in rr and frate[c] is not None and frate[c] != -16384:
            s.D = -(rr[sv] + frate[c] * 0.0001) / lam
        prn = sv + (119 if sys == "S" else 0)
        sats.setdefault(f"{sys}{prn:02d}" if sys != "S" else f"S{prn - 100:02d}", {})[code] = s
    return Decoded(mt, sys, sta, _msm_time(sys, tfield, approx), bool(more), sats,
                   {k: v for k, v in fcns.items()} if sys == "R" else {})


def decode_legacy(frame: bytes, approx: float, fcn: dict[int, int] | None = None) -> Decoded | None:
    """Decode 1002/1004 (GPS) and 1010/1012 (GLONASS); 1001/1003/1009/1011 lack the
    integer-millisecond ambiguity and are reported without pseudoranges."""
    mt = rtcm3.message_type(frame)
    p = rtcm3.payload_of(frame)
    b = _Bits(p, 12)
    sta = b.u(12)
    glo = mt in LEGACY_GLO
    tfield = b.u(27 if glo else 30)
    more = b.u(1)
    nsat = b.u(5)
    b.u(4)
    full = mt in (1002, 1004, 1010, 1012)
    dual = mt in (1003, 1004, 1011, 1012)
    sats: dict[str, dict[str, Sig]] = {}
    fcns = dict(fcn or {})
    for _ in range(nsat):
        prn = b.u(6)
        c1 = b.u(1)
        ch = b.u(5) - 7 if glo else None
        pr1 = b.u(25 if glo else 24)
        ppr1 = b.s(20)
        lk1 = b.u(7)
        amb = b.u(7 if glo else 8) if full else 0
        cn1 = b.u(8) if full else 0
        c2 = pr21 = ppr2 = lk2 = cn2 = None
        if dual:
            c2, pr21, ppr2, lk2 = b.u(2), b.s(14), b.s(20), b.u(7)
            cn2 = b.u(8) if full else 0
        if b.pos > len(p) * 8:
            return None
        if glo:
            if -7 <= ch <= 6:
                fcns[prn] = ch
            mod, sysl = 599584.916, "R"
            code1 = "1P" if c1 else "1C"
            code2 = {0: "2C", 1: "2P"}.get(c2, "2C")
        else:
            mod, sysl = 299792.458, "G"
            code1 = "1W" if c1 else "1C"
            code2 = {0: "2X", 1: "2P", 2: "2D", 3: "2W"}.get(c2, "2X")
        if prn == 0:
            continue
        ssys = sysl
        if not glo and prn >= 40:          # 1002/1004 carry SBAS as PRN 40..58 (= 120..138)
            ssys = "S"
            sid = f"S{prn + 80 - 100:02d}"
        else:
            sid = f"{sysl}{prn:02d}"
        P1 = pr1 * 0.02 + amb * mod if full else NAN
        s1 = Sig(cnr=cn1 * 0.25, lock_ms=_lock_legacy(lk1))
        if pr1 != (1 << (25 if glo else 24)) - 1 and pr1 != 0x80000:
            s1.P = P1
            if ppr1 != -524288 and full:
                s1.Lm = P1 + ppr1 * 0.0005
        sats[sid] = {code1: s1}
        if dual and ssys != "S":          # SBAS broadcasts L1 only
            s2 = Sig(cnr=cn2 * 0.25, lock_ms=_lock_legacy(lk2))
            if full and pr21 != -8192:
                s2.P = P1 + pr21 * 0.02
            if full and ppr2 != -524288:
                s2.Lm = P1 + ppr2 * 0.0005
            sats[sid][code2] = s2
        for code, s in sats[sid].items():
            lam = wavelength(ssys, code, fcns.get(prn) if glo else None)
            if lam and not math.isnan(s.Lm):
                s.L = s.Lm / lam
    t = gtime.resolve_glo_tod(tfield * 0.001, approx) if glo else gtime.resolve_tow(tfield * 0.001, approx)
    return Decoded(mt, "R" if glo else "G", sta, t, bool(more), sats, fcns if glo else {})


def decode_obs(frame: bytes, approx: float, fcn: dict[int, int] | None = None) -> Decoded | None:
    mt = rtcm3.message_type(frame)
    try:
        if mt in LEGACY_GPS or mt in LEGACY_GLO:
            return decode_legacy(frame, approx, fcn)
        if mt // 10 in MSM_SYSTEM:
            return decode_msm(frame, approx, fcn)
    except (IndexError, ValueError):
        return None
    return None


class EpochAssembler:
    """Merges the observation messages of one station into complete epochs.

    ``approx`` is a callable returning the approximate current GPS time (used to
    resolve week / day ambiguities).  GLONASS channel numbers learnt from MSM5/7
    or registered with :meth:`set_fcn` (e.g. from 1020 ephemerides) are applied
    to later GLONASS phase observations.
    """

    def __init__(self, approx):
        self.approx = approx
        self.pending: ObsEpoch | None = None
        self.fcn: dict[int, int] = {}
        self.last_t: float | None = None
        # Some early receivers stamped BeiDou MSM in GPS time instead of BDT;
        # detected when a BeiDou message is exactly 14 s off the rest of its epoch.
        self.bds_in_gpst = False

    def set_fcn(self, slot: int, fcn: int) -> None:
        self.fcn[slot] = fcn

    def feed(self, frame: bytes) -> list[ObsEpoch]:
        mt = rtcm3.message_type(frame)
        if mt not in OBS_TYPES:
            return []
        approx = self.last_t if self.last_t is not None else self.approx()
        d = decode_obs(frame, approx, self.fcn)
        if d is None:
            return []
        self.fcn.update(d.fcn)
        if d.sys == "C":
            if self.bds_in_gpst:
                d.t -= 14.0
            elif self.pending is not None and abs(self.pending.t - (d.t - 14.0)) < 0.0005:
                self.bds_in_gpst = True
                d.t -= 14.0
        if self.last_t is not None and abs(d.t - self.last_t) > 3600:
            d = decode_obs(frame, self.approx(), self.fcn) or d   # big jump: trust the clock
        self.last_t = d.t
        out = []
        if self.pending is not None and (abs(self.pending.t - d.t) > 0.0005
                                         or self.pending.station_id != d.station_id):
            out.append(self.pending)
            self.pending = None
        if self.pending is None:
            self.pending = ObsEpoch(round(d.t * 1000) / 1000, d.station_id)
        ep = self.pending
        ep.messages.add(d.msg)
        for sid, sigs in d.sats.items():
            ep.sats.setdefault(sid, {}).update(sigs)
        ep.fcn.update(d.fcn)
        if not d.more:
            out.append(ep)
            self.pending = None
        return out

    def flush(self) -> list[ObsEpoch]:
        ep, self.pending = self.pending, None
        return [ep] if ep else []
