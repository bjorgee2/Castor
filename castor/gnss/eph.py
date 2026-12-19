"""GPS broadcast ephemeris: RTCM 1019 codec and satellite position/clock."""
from __future__ import annotations

import math
from dataclasses import dataclass

from .. import rtcm3
from .consts import CLIGHT, MU, OMGE, PI, WEEK

P2 = {n: 2.0 ** -n for n in (5, 19, 29, 31, 33, 43, 55)}


@dataclass
class Eph:
    prn: int
    week: int = 0
    toe: float = 0.0
    toc: float = 0.0
    iode: int = 0
    iodc: int = 0
    sva: int = 0
    health: int = 0
    af0: float = 0.0
    af1: float = 0.0
    af2: float = 0.0
    crs: float = 0.0
    deltan: float = 0.0
    m0: float = 0.0
    cuc: float = 0.0
    e: float = 0.0
    cus: float = 0.0
    sqrta: float = 5153.6
    cic: float = 0.0
    omg0: float = 0.0
    cis: float = 0.0
    i0: float = 0.0
    crc: float = 0.0
    omg: float = 0.0
    omgd: float = 0.0
    idot: float = 0.0
    tgd: float = 0.0


def tdiff(t: float, ref: float) -> float:
    """Difference of two times of week, wrapped into +-half a week."""
    d = t - ref
    if d > WEEK / 2:
        d -= WEEK
    elif d < -WEEK / 2:
        d += WEEK
    return d


def decode_1019(frame: bytes) -> Eph | None:
    p = rtcm3.payload_of(frame)
    if rtcm3.getbitu(p, 0, 12) != 1019 or len(p) < 61:
        return None
    i = 12

    def u(n):
        nonlocal i
        v = rtcm3.getbitu(p, i, n)
        i += n
        return v

    def s(n):
        nonlocal i
        v = rtcm3.getbits(p, i, n)
        i += n
        return v

    e = Eph(prn=u(6))
    e.week = u(10)
    e.sva = u(4)
    u(2)  # code on L2
    e.idot = s(14) * P2[43] * PI
    e.iode = u(8)
    e.toc = u(16) * 16.0
    e.af2 = s(8) * P2[55]
    e.af1 = s(16) * P2[43]
    e.af0 = s(22) * P2[31]
    e.iodc = u(10)
    e.crs = s(16) * P2[5]
    e.deltan = s(16) * P2[43] * PI
    e.m0 = s(32) * P2[31] * PI
    e.cuc = s(16) * P2[29]
    e.e = u(32) * P2[33]
    e.cus = s(16) * P2[29]
    e.sqrta = u(32) * P2[19]
    e.toe = u(16) * 16.0
    e.cic = s(16) * P2[29]
    e.omg0 = s(32) * P2[31] * PI
    e.cis = s(16) * P2[29]
    e.i0 = s(32) * P2[31] * PI
    e.crc = s(16) * P2[5]
    e.omg = s(32) * P2[31] * PI
    e.omgd = s(24) * P2[43] * PI
    e.tgd = s(8) * P2[31]
    e.health = u(6)
    if e.prn == 0:
        e.prn = 32
    return e


def encode_1019(e: Eph) -> bytes:
    w = rtcm3.BitWriter()
    w.u(1019, 12).u(e.prn % 32, 6).u(e.week % 1024, 10).u(e.sva, 4).u(0, 2)
    w.s(round(e.idot / PI / P2[43]), 14).u(e.iode, 8).u(round(e.toc / 16), 16)
    w.s(round(e.af2 / P2[55]), 8).s(round(e.af1 / P2[43]), 16).s(round(e.af0 / P2[31]), 22)
    w.u(e.iodc, 10).s(round(e.crs / P2[5]), 16).s(round(e.deltan / PI / P2[43]), 16)
    w.s(round(e.m0 / PI / P2[31]), 32).s(round(e.cuc / P2[29]), 16).u(round(e.e / P2[33]), 32)
    w.s(round(e.cus / P2[29]), 16).u(round(e.sqrta / P2[19]), 32).u(round(e.toe / 16), 16)
    w.s(round(e.cic / P2[29]), 16).s(round(e.omg0 / PI / P2[31]), 32).s(round(e.cis / P2[29]), 16)
    w.s(round(e.i0 / PI / P2[31]), 32).s(round(e.crc / P2[5]), 16).s(round(e.omg / PI / P2[31]), 32)
    w.s(round(e.omgd / PI / P2[43]), 24).s(round(e.tgd / P2[31]), 8).u(e.health, 6).u(0, 1).u(0, 1)
    return rtcm3.frame(w.to_bytes())


def satpos(e: Eph, t: float) -> tuple[float, float, float, float]:
    """ECEF position (m) and clock bias (s) of the satellite at GPS time of week t."""
    tk = tdiff(t, e.toe)
    a = e.sqrta ** 2
    n = math.sqrt(MU / a ** 3) + e.deltan
    m = e.m0 + n * tk
    ek = m
    for _ in range(30):
        prev = ek
        ek = ek - (ek - e.e * math.sin(ek) - m) / (1.0 - e.e * math.cos(ek))
        if abs(ek - prev) < 1e-14:
            break
    sin_e, cos_e = math.sin(ek), math.cos(ek)
    u = math.atan2(math.sqrt(1.0 - e.e ** 2) * sin_e, cos_e - e.e) + e.omg
    r = a * (1.0 - e.e * cos_e)
    i = e.i0 + e.idot * tk
    s2u, c2u = math.sin(2 * u), math.cos(2 * u)
    u += e.cus * s2u + e.cuc * c2u
    r += e.crs * s2u + e.crc * c2u
    i += e.cis * s2u + e.cic * c2u
    x, y = r * math.cos(u), r * math.sin(u)
    cosi = math.cos(i)
    o = e.omg0 + (e.omgd - OMGE) * tk - OMGE * e.toe
    sin_o, cos_o = math.sin(o), math.cos(o)
    X = x * cos_o - y * cosi * sin_o
    Y = x * sin_o + y * cosi * cos_o
    Z = y * math.sin(i)
    tc = tdiff(t, e.toc)
    dts = e.af0 + e.af1 * tc + e.af2 * tc * tc
    dts -= 2.0 * math.sqrt(MU * a) * e.e * sin_e / CLIGHT ** 2
    return X, Y, Z, dts


class EphStore:
    """Latest ephemerides per satellite, selected by validity at a time of week."""

    def __init__(self):
        self.by_prn: dict[int, list[Eph]] = {}
        self.updates = 0

    def add(self, e: Eph) -> bool:
        if e.health != 0 or e.sqrta < 4000:
            return False
        lst = self.by_prn.setdefault(e.prn, [])
        for old in lst:
            if old.iode == e.iode and abs(tdiff(old.toe, e.toe)) < 1:
                return False
        lst.append(e)
        lst.sort(key=lambda x: x.toe)
        del lst[:-16]
        self.updates += 1
        return True

    def get(self, prn: int, t: float) -> Eph | None:
        best, best_dt = None, 7201.0
        for e in self.by_prn.get(prn, ()):
            dt = abs(tdiff(t, e.toe))
            if dt <= best_dt:
                best, best_dt = e, dt
        return best

    def __len__(self) -> int:
        return len(self.by_prn)
