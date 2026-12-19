"""GPS observation decoding (RTCM 1004 and MSM4-7) and MSM7 encoding."""
from __future__ import annotations

import math
from dataclasses import dataclass, field

from .. import rtcm3
from .consts import LAM1, LAM2, RANGE_MS

# MSM signal IDs for GPS (RTCM 10403.3 table 3.5-91)
GPS_SIGNALS = {2: "1C", 3: "1P", 4: "1W", 8: "2C", 9: "2P", 10: "2W", 15: "2S", 16: "2L",
               17: "2X", 22: "5I", 23: "5Q", 24: "5X", 30: "1S", 31: "1L", 32: "1X"}
SIGNAL_IDS = {v: k for k, v in GPS_SIGNALS.items()}
L1_PRIORITY = ("1C", "1W", "1P", "1X", "1L", "1S")
L2_PRIORITY = ("2W", "2P", "2L", "2X", "2S", "2C")
MSM_GPS = (1074, 1075, 1076, 1077)
MSM_ALL = {b + n for b in (1070, 1080, 1090, 1100, 1110, 1120, 1130) for n in range(1, 8)}
OBS_MESSAGES = {1001, 1002, 1003, 1004, 1009, 1010, 1011, 1012} | MSM_ALL


@dataclass
class SatObs:
    """One satellite's dual-frequency observation.  Ranges in metres, phase in cycles."""
    P1: float = math.nan
    L1: float = math.nan
    P2: float = math.nan
    L2: float = math.nan
    code1: str = ""
    code2: str = ""
    lock1: int = 0          # lock time in ms (monotonic while tracking)
    lock2: int = 0
    slip: bool = False      # set by the decoder when a loss of lock is detected
    snr1: float = 0.0

    @property
    def dual(self) -> bool:
        return not any(math.isnan(v) for v in (self.P1, self.L1, self.P2, self.L2))


@dataclass
class Epoch:
    station_id: int
    tow: float                       # GPS time of week, seconds
    sats: dict[int, SatObs] = field(default_factory=dict)


# --------------------------------------------------------------------------
# lock time indicators
# --------------------------------------------------------------------------
def lock_1004_ms(ind: int) -> int:
    """DF013 lock time indicator -> minimum lock time (ms)."""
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


def lock_msm4_ms(ind: int) -> int:
    return 0 if ind == 0 else 2 ** (ind + 4)


def lock_msm_ext_ms(ind: int) -> int:
    """DF407 extended lock time indicator -> minimum lock time (ms)."""
    if ind < 64:
        return ind
    for k in range(1, 21):
        lo = 32 * (k + 1)  # indicator range start: 64, 96, 128, ...
        if ind < lo + 32:
            return (2 ** k) * ind - (2 ** k) * lo + (2 ** (k + 5))
    return 67108864


def msm_ext_indicator(lock_ms: int) -> int:
    """Inverse of :func:`lock_msm_ext_ms` (lock time in ms -> DF407)."""
    if lock_ms < 64:
        return max(0, lock_ms)
    for k in range(1, 21):
        if lock_ms < 2 ** (k + 6):
            return (lock_ms + (2 ** k) * 32 * (k + 1) - 2 ** (k + 5)) // (2 ** k)
    return 704


# --------------------------------------------------------------------------
# decoding
# --------------------------------------------------------------------------
class _Bits:
    def __init__(self, buf: bytes, pos: int = 0):
        self.buf, self.pos = buf, pos

    def u(self, n: int) -> int:
        v = rtcm3.getbitu(self.buf, self.pos, n)
        self.pos += n
        return v

    def s(self, n: int) -> int:
        v = rtcm3.getbits(self.buf, self.pos, n)
        self.pos += n
        return v


def _decode_1004(p: bytes) -> tuple[int, float, bool, dict[int, SatObs]]:
    b = _Bits(p, 12)
    sta = b.u(12)
    tow = b.u(30) * 0.001
    sync = b.u(1)
    nsat = b.u(5)
    b.u(4)
    sats = {}
    for _ in range(nsat):
        if b.pos + 125 > len(p) * 8:
            break
        prn = b.u(6)
        code1 = b.u(1)
        pr1 = b.u(24)
        ppr1 = b.s(20)
        lock1 = b.u(7)
        amb = b.u(8)
        cnr1 = b.u(8)
        code2 = b.u(2)
        pr21 = b.s(14)
        ppr2 = b.s(20)
        lock2 = b.u(7)
        b.u(8)
        if prn == 0 or prn > 32:
            continue
        o = SatObs(code1="1W" if code1 else "1C",
                   code2={0: "2X", 1: "2P", 2: "2D", 3: "2W"}[code2])
        P1 = pr1 * 0.02 + amb * 299792.458
        if pr1 != 0x80000:
            o.P1 = P1
            if ppr1 != -524288:
                o.L1 = (P1 + ppr1 * 0.0005) / LAM1
            if pr21 != -8192:
                o.P2 = P1 + pr21 * 0.02
            if ppr2 != -524288:
                o.L2 = (P1 + ppr2 * 0.0005) / LAM2
        o.lock1, o.lock2 = lock_1004_ms(lock1), lock_1004_ms(lock2)
        o.snr1 = cnr1 * 0.25
        sats[prn] = o
    return sta, tow, bool(sync), sats


def _decode_msm(p: bytes, mt: int) -> tuple[int, float, bool, dict[int, SatObs]]:
    kind = mt % 10  # 4..7
    b = _Bits(p, 12)
    sta = b.u(12)
    tow = b.u(30) * 0.001
    sync = b.u(1)
    b.u(3 + 7 + 2 + 2 + 1 + 3)
    sats_idx = [i + 1 for i in range(64) if b.u(1)]
    sigs_idx = [i + 1 for i in range(32) if b.u(1)]
    ncell_bits = len(sats_idx) * len(sigs_idx)
    if ncell_bits > 64:
        return sta, tow, bool(sync), {}
    cells = [(s, g) for s in sats_idx for g in sigs_idx if b.u(1)]
    n = len(sats_idx)
    rough_ms = [b.u(8) for _ in range(n)]
    if kind in (5, 7):
        for _ in range(n):
            b.u(4)
    rough_mod = [b.u(10) * 2.0 ** -10 for _ in range(n)]
    if kind in (5, 7):
        for _ in range(n):
            b.s(14)
    nc = len(cells)
    if kind in (4, 5):
        pr = [b.s(15) for _ in range(nc)]
        cp = [b.s(22) for _ in range(nc)]
        lock = [b.u(4) for _ in range(nc)]
        pr_inv, cp_inv, pr_sc, cp_sc = -16384, -2097152, 2.0 ** -24, 2.0 ** -29
    else:
        pr = [b.s(20) for _ in range(nc)]
        cp = [b.s(24) for _ in range(nc)]
        lock = [b.u(10) for _ in range(nc)]
        pr_inv, cp_inv, pr_sc, cp_sc = -524288, -8388608, 2.0 ** -29, 2.0 ** -31
    half = [b.u(1) for _ in range(nc)]
    if kind in (4, 5):
        cnr = [b.u(6) * 1.0 for _ in range(nc)]
    else:
        cnr = [b.u(10) * 0.0625 for _ in range(nc)]
    del half
    rough = {}
    for k, s in enumerate(sats_idx):
        if rough_ms[k] != 255:
            rough[s] = rough_ms[k] + rough_mod[k]
    per_sat: dict[int, dict[str, tuple]] = {}
    for c, (s, g) in enumerate(cells):
        sig = GPS_SIGNALS.get(g)
        if sig is None or s not in rough:
            continue
        r = rough[s]
        P = (r + pr[c] * pr_sc) * RANGE_MS if pr[c] != pr_inv else math.nan
        lam = LAM1 if sig[0] == "1" else (LAM2 if sig[0] == "2" else 0)
        L = (r + cp[c] * cp_sc) * RANGE_MS / lam if (cp[c] != cp_inv and lam) else math.nan
        lk = lock_msm4_ms(lock[c]) if kind in (4, 5) else lock_msm_ext_ms(lock[c])
        per_sat.setdefault(s, {})[sig] = (P, L, lk, cnr[c])
    sats = {}
    for s, sigs in per_sat.items():
        o = SatObs()
        for prio, band in ((L1_PRIORITY, 1), (L2_PRIORITY, 2)):
            for code in prio:
                if code in sigs:
                    P, L, lk, snr = sigs[code]
                    if band == 1:
                        o.P1, o.L1, o.code1, o.lock1, o.snr1 = P, L, code, lk, snr
                    else:
                        o.P2, o.L2, o.code2, o.lock2 = P, L, code, lk
                    break
        sats[s] = o
    return sta, tow, bool(sync), sats


class ObsDecoder:
    """Turns a station's RTCM frame stream into complete GPS epochs.

    Also tracks lock times between epochs and flags cycle slips.
    """

    def __init__(self, gap_s: float = 60.0):
        self.pending: Epoch | None = None
        self.last: dict[int, tuple[float, int, int]] = {}  # prn -> (tow, lock1, lock2)
        self.gap_s = gap_s
        self.station_id: int | None = None
        self.msm_tow: float | None = None   # last GPS MSM epoch: 1004s are then ignored

    def feed(self, frame: bytes) -> list[Epoch]:
        mt = rtcm3.message_type(frame)
        if mt not in OBS_MESSAGES:
            return []
        out = []
        p = rtcm3.payload_of(frame)
        if mt in MSM_GPS:
            self.msm_tow = rtcm3.getbitu(p, 24, 30) * 0.001
        use_1004 = mt == 1004 and (self.msm_tow is None or abs(
            (rtcm3.getbitu(p, 24, 30) * 0.001 - self.msm_tow + 302400) % 604800 - 302400) > 30)
        if use_1004 or mt in MSM_GPS:
            sta, tow, sync, sats = _decode_1004(p) if mt == 1004 else _decode_msm(p, mt)
            self.station_id = sta
            if self.pending is not None and abs(self.pending.tow - tow) > 1e-6:
                out.append(self._finish())
            if self.pending is None:
                self.pending = Epoch(sta, tow)
            self.pending.sats.update(sats)
            if not sync:
                out.append(self._finish())
        else:  # other systems / legacy messages: only their 'more follow' bit matters
            sync = rtcm3.getbitu(p, 51 if 1009 <= mt <= 1012 else 54, 1)
            if self.pending is not None and not sync:
                out.append(self._finish())
        return [e for e in out if e is not None]

    def _finish(self) -> Epoch | None:
        ep, self.pending = self.pending, None
        if ep is None:
            return None
        for prn, o in ep.sats.items():
            prev = self.last.get(prn)
            if prev is not None:
                ptow, pl1, pl2 = prev
                dt = (ep.tow - ptow) % 604800
                if dt > self.gap_s or o.lock1 < pl1 or o.lock2 < pl2 or \
                        (o.lock1 < dt * 1000 - 1000 and o.lock1 < 937000) or \
                        (o.lock2 < dt * 1000 - 1000 and o.lock2 < 937000):
                    o.slip = True
            else:
                o.slip = True
            self.last[prn] = (ep.tow, o.lock1, o.lock2)
        return ep


# --------------------------------------------------------------------------
# encoding (used by the simulator / RINEX replay and for tests)
# --------------------------------------------------------------------------
def encode_msm7(ep: Epoch, sync: bool = False) -> bytes:
    """GPS MSM7 frame from an epoch (signals per sat: code1/code2)."""
    sats = sorted(p for p, o in ep.sats.items() if not math.isnan(o.P1))
    sigs = sorted({SIGNAL_IDS[c] for p in sats for c in (ep.sats[p].code1 or "1C", ep.sats[p].code2 or "2W")})
    cells = []
    for p in sats:
        o = ep.sats[p]
        have = {SIGNAL_IDS[o.code1 or "1C"]: (o.P1, o.L1, LAM1, o.lock1, o.snr1)}
        if not math.isnan(o.P2):
            have[SIGNAL_IDS[o.code2 or "2W"]] = (o.P2, o.L2, LAM2, o.lock2, o.snr1 - 3)
        for g in sigs:
            cells.append((p, g, have.get(g)))
    while len(sats) * len(sigs) > 64:  # cell mask limit: drop satellites
        sats = sats[:-1]
        cells = [c for c in cells if c[0] in sats]
    w = rtcm3.BitWriter()
    w.u(1077, 12).u(ep.station_id, 12).u(round(ep.tow * 1000) % 604800000, 30)
    w.u(int(sync), 1).u(0, 3).u(0, 7).u(0, 2).u(0, 2).u(0, 1).u(0, 3)
    for i in range(1, 65):
        w.u(int(i in sats), 1)
    for i in range(1, 33):
        w.u(int(i in sigs), 1)
    for p in sats:
        for g in sigs:
            w.u(int(next(c for c in cells if c[0] == p and c[1] == g)[2] is not None), 1)
    rough = {}
    for p in sats:
        ms = ep.sats[p].P1 / RANGE_MS
        r_int = int(ms)
        r_mod = round((ms - r_int) * 1024)
        if r_mod == 1024:
            r_int, r_mod = r_int + 1, 0
        rough[p] = (r_int, r_mod)
    for p in sats:
        w.u(rough[p][0], 8)
    for p in sats:
        w.u(0, 4)
    for p in sats:
        w.u(rough[p][1], 10)
    for p in sats:
        w.s(-8192, 14)
    present = [c for c in cells if c[2] is not None]

    def rough_ms(p):
        return rough[p][0] + rough[p][1] / 1024.0
    for p, g, d in present:
        w.s(round((d[0] / RANGE_MS - rough_ms(p)) / 2.0 ** -29), 20)
    for p, g, d in present:
        if math.isnan(d[1]):
            w.s(-8388608, 24)
        else:
            w.s(round((d[1] * d[2] / RANGE_MS - rough_ms(p)) / 2.0 ** -31), 24)
    for p, g, d in present:
        w.u(min(1023, msm_ext_indicator(int(d[3]))), 10)
    for p, g, d in present:
        w.u(0, 1)
    for p, g, d in present:
        w.u(max(0, min(1023, round((d[4] or 45) / 0.0625))), 10)
    for p, g, d in present:
        w.s(-16384, 15)
    return rtcm3.frame(w.to_bytes())

