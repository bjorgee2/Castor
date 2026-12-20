"""Multi-GNSS broadcast navigation data.

* RTCM 3 ephemeris messages: 1019 (GPS), 1020 (GLONASS), 1042 (BeiDou),
  1044 (QZSS), 1045 (Galileo F/NAV) and 1046 (Galileo I/NAV) - decode/encode.
* Satellite position and clock from broadcast ephemerides (Kepler orbits for
  GPS/Galileo/BeiDou/QZSS, Runge-Kutta orbit integration for GLONASS).
* An ephemeris store that selects the right ephemeris for a time.
* RINEX 3.04 navigation file output.

Bit layouts, constants and algorithms follow RTKLIB (rtcm3.c, rtcm3e.c,
ephemeris.c, rinex.c; BSD-2, T. Takasu).  All times are GPS seconds (see
:mod:`castor.gnss.gtime`).
"""
from __future__ import annotations

import datetime as _dt
import math
from dataclasses import dataclass

from .. import rtcm3
from . import gtime
from .gtime import BDS_WEEK0, BDT_OFFSET, GST_WEEK0, WEEK

# --------------------------------------------------------------------------
# constants (RTKLIB ephemeris.c / rtklib.h)
# --------------------------------------------------------------------------
CLIGHT = 299792458.0
SC2RAD = 3.1415926535898          # semi-circle to radian (IS-GPS)
MU_GPS = 3.9860050e14
MU_GAL = 3.986004418e14
MU_CMP = 3.986004418e14
OMGE_GPS = 7.2921151467e-5
OMGE_GAL = 7.2921151467e-5
OMGE_CMP = 7.292115e-5
RE_GLO = 6378136.0
MU_GLO = 3.9860044e14
J2_GLO = 1.0826257e-3
OMGE_GLO = 7.292115e-5
SIN_5 = -0.0871557427476582       # sin(-5 deg)
COS_5 = 0.9961946980917456        # cos(-5 deg)
TSTEP = 60.0                      # GLONASS integration step (s)
ERREPH_GLO = 5.0                  # GLONASS ephemeris error (m)
RTOL_KEPLER = 1e-14
MAX_ITER_KEPLER = 30

# maximum |t - toe| for an ephemeris to be used (RTKLIB 2.4.3 MAXDTOE*)
MAXDTOE = {"G": 7200.0, "J": 7200.0, "E": 14400.0, "C": 21600.0, "R": 1800.0}

# GPS/QZSS/BeiDou URA index -> metres (IS-GPS-200 20.3.3.3.1.1)
URA_EPH = (2.4, 3.4, 4.85, 6.85, 9.65, 13.65, 24.0, 48.0, 96.0, 192.0, 384.0,
           768.0, 1536.0, 3072.0, 6144.0)
STD_GAL_NAPA = 500.0              # Galileo SISA "no accuracy predicted" (m)

# Galileo RINEX "data sources" (RINEX 3.04 A8)
GAL_SRC_INAV = 1 | 4 | 512        # I/NAV E1-B + E5b, clock for E5b,E1
GAL_SRC_FNAV = 2 | 256            # F/NAV E5a, clock for E5a,E1

_P2 = {n: 2.0 ** -n for n in range(0, 70)}


# --------------------------------------------------------------------------
# data classes
# --------------------------------------------------------------------------
@dataclass
class KepEph:
    """Keplerian broadcast ephemeris (GPS 'G', Galileo 'E', BeiDou 'C', QZSS 'J')."""
    sys: str
    prn: int
    toe: float                      # GPS seconds
    toc: float                      # GPS seconds
    week: int                       # week to go with toe as RINEX writes it (GPS / GAL=GST+1024 / BDT)
    toe_sow: float                  # toe seconds of week in the system's own scale
    iode: int
    iodc: int
    sqrta: float
    e: float
    i0: float
    omg0: float
    omg: float
    m0: float
    deltan: float
    omgd: float
    idot: float
    crc: float
    crs: float
    cuc: float
    cus: float
    cic: float
    cis: float
    af0: float
    af1: float
    af2: float
    tgd: tuple                      # GPS/QZS (TGD, 0); GAL (BGD E5a/E1, BGD E5b/E1); BDS (TGD1, TGD2)
    health: int
    ura: float                      # URA / SISA in metres (-1: Galileo NAPA)
    msg: int
    code: int = 0                   # GPS/QZS: codes on L2; GAL: RINEX data sources
    fit: float = 0.0                # GPS: fit interval (h) as RTKLIB (0 flag -> 4 h); QZS: 2 h / 0
    flags: int = 0                  # GPS: L2 P data flag
    sva: int = -1                   # raw URA/SISA index as broadcast (-1: derive from ura)
    ttr: float = 0.0                # time the message was received (GPS s), 0 if unknown


@dataclass
class GloEph:
    """GLONASS broadcast ephemeris."""
    sys: str
    prn: int                        # slot 1..24
    fcn: int                        # frequency channel -7..+6
    toe: float                      # GPS seconds of tb
    tof: float                      # GPS seconds of frame time tk
    pos: tuple                      # PZ-90 ECEF (m)
    vel: tuple                      # m/s
    acc: tuple                      # m/s^2
    taun: float
    gamn: float
    dtaun: float
    health: int                     # Bn (MSB)
    age: int                        # En (days)
    iode: int                       # tb index (tb / 15 min)
    msg: int = 1020


# --------------------------------------------------------------------------
# URA / SISA helpers
# --------------------------------------------------------------------------
def ura_value(index: int) -> float:
    """GPS/QZSS/BeiDou URA index -> metres (index 15 / unknown -> 6144 m)."""
    return URA_EPH[index] if 0 <= index < 15 else 6144.0


def ura_index(value: float) -> int:
    for i, v in enumerate(URA_EPH):
        if v >= value:
            return i
    return 15


def sisa_value(index: int) -> float:
    """Galileo SISA index -> metres (-1 for NAPA / spare)."""
    if index <= 49:
        return index * 0.01
    if index <= 74:
        return 0.5 + (index - 50) * 0.02
    if index <= 99:
        return 1.0 + (index - 75) * 0.04
    if index <= 125:
        return 2.0 + (index - 100) * 0.16
    return -1.0


def sisa_index(value: float) -> int:
    if value < 0.0:
        return 255
    if value <= 0.49:
        return int(round(value / 0.01))
    if value <= 0.98:
        return int(round((value - 0.5) / 0.02)) + 50
    if value <= 1.96:
        return int(round((value - 1.0) / 0.04)) + 75
    if value <= 6.0:
        return int(round((value - 2.0) / 0.16)) + 100
    return 255


def _sva(eph: KepEph) -> int:
    if eph.sva >= 0:
        return eph.sva
    return sisa_index(eph.ura) if eph.sys == "E" else ura_index(eph.ura)


def ura_variance(eph) -> float:
    """Ephemeris error variance (m^2), as RTKLIB var_uraeph / ERREPH_GLO."""
    if isinstance(eph, GloEph):
        return ERREPH_GLO ** 2
    idx = _sva(eph)
    if eph.sys == "E":
        v = sisa_value(idx)
        return (v if v >= 0.0 else STD_GAL_NAPA) ** 2
    return ura_value(idx) ** 2


# --------------------------------------------------------------------------
# bit reader / writer helpers
# --------------------------------------------------------------------------
class _Reader:
    def __init__(self, payload: bytes, pos: int = 12):
        self.p = payload
        self.i = pos

    def u(self, n: int) -> int:
        v = rtcm3.getbitu(self.p, self.i, n)
        self.i += n
        return v

    def s(self, n: int) -> int:
        v = rtcm3.getbits(self.p, self.i, n)
        self.i += n
        return v

    def g(self, n: int) -> int:
        """Sign-magnitude integer (GLONASS)."""
        mag = rtcm3.getbitu(self.p, self.i + 1, n - 1)
        neg = rtcm3.getbitu(self.p, self.i, 1)
        self.i += n
        return -mag if neg else mag


def _setg(w: rtcm3.BitWriter, v: int, n: int) -> None:
    w.u(1 if v < 0 else 0, 1)
    w.u(min(abs(v), (1 << (n - 1)) - 1), n - 1)


def _r(x: float) -> int:
    return int(math.floor(x + 0.5))


_MSG_BITS = {1019: 488, 1020: 360, 1042: 511, 1044: 485, 1045: 496, 1046: 504}


# --------------------------------------------------------------------------
# time resolution
# --------------------------------------------------------------------------
def _gps_like_times(week_gps: int, toes: float, toc_s: float, approx: float,
                    scale_offset: float = 0.0) -> tuple[int, float, float]:
    """(week, toe, toc) in GPS seconds; ``scale_offset`` = GPS - system time (BDS 14 s).

    ``week_gps`` is the full week in the GPS numbering; like RTKLIB the week is
    moved by one if toe is more than half a week away from ``approx``.
    """
    toe = week_gps * WEEK + toes + scale_offset
    if toe - approx < -WEEK / 2:
        week_gps += 1
    elif toe - approx >= WEEK / 2:
        week_gps -= 1
    toe = week_gps * WEEK + toes + scale_offset
    toc = gtime.nearest(toc_s + scale_offset, WEEK, toe)
    return week_gps, toe, toc


# --------------------------------------------------------------------------
# RTCM decoders
# --------------------------------------------------------------------------
def decode(frame: bytes, approx: float):
    """Decode an RTCM 3 ephemeris frame -> KepEph / GloEph, or None.

    ``approx`` is an approximate GPS time (seconds) used to resolve week and
    day ambiguities; it is also stored as the reception time (``ttr``) of
    Kepler ephemerides.
    """
    p = rtcm3.payload_of(frame)
    if len(p) < 2:
        return None
    mt = rtcm3.getbitu(p, 0, 12)
    nbits = _MSG_BITS.get(mt)
    if nbits is None or len(p) * 8 < nbits:
        return None
    try:
        if mt == 1020:
            return _decode_1020(p, approx)
        return _decode_kepler(mt, p, approx)
    except (ValueError, OverflowError):
        return None


def _decode_kepler(mt: int, p: bytes, approx: float) -> KepEph | None:
    r = _Reader(p)
    d: dict = {"code": 0, "fit": 0.0, "flags": 0, "tgd2": 0.0, "iodc": 0}
    if mt in (1019, 1044):
        if mt == 1019:
            sys = "G"
            prn = r.u(6)
            week = r.u(10)
            sva = r.u(4)
            d["code"] = r.u(2)
            d["idot"] = r.s(14) * _P2[43] * SC2RAD
            d["iode"] = r.u(8)
            toc = r.u(16) * 16.0
            d["af2"] = r.s(8) * _P2[55]
            d["af1"] = r.s(16) * _P2[43]
            d["af0"] = r.s(22) * _P2[31]
            d["iodc"] = r.u(10)
        else:
            sys = "J"
            prn = r.u(4)
            toc = r.u(16) * 16.0
            d["af2"] = r.s(8) * _P2[55]
            d["af1"] = r.s(16) * _P2[43]
            d["af0"] = r.s(22) * _P2[31]
            d["iode"] = r.u(8)
        d["crs"] = r.s(16) * _P2[5]
        d["deltan"] = r.s(16) * _P2[43] * SC2RAD
        d["m0"] = r.s(32) * _P2[31] * SC2RAD
        d["cuc"] = r.s(16) * _P2[29]
        d["e"] = r.u(32) * _P2[33]
        d["cus"] = r.s(16) * _P2[29]
        d["sqrta"] = r.u(32) * _P2[19]
        toes = r.u(16) * 16.0
        d["cic"] = r.s(16) * _P2[29]
        d["omg0"] = r.s(32) * _P2[31] * SC2RAD
        d["cis"] = r.s(16) * _P2[29]
        d["i0"] = r.s(32) * _P2[31] * SC2RAD
        d["crc"] = r.s(16) * _P2[5]
        d["omg"] = r.s(32) * _P2[31] * SC2RAD
        d["omgd"] = r.s(24) * _P2[43] * SC2RAD
        if mt == 1019:
            d["tgd1"] = r.s(8) * _P2[31]
            d["health"] = r.u(6)
            d["flags"] = r.u(1)
            d["fit"] = 0.0 if r.u(1) else 4.0
            if prn == 0:
                prn = 32
            if prn > 32:            # SBAS (prn >= 40) and invalid ids
                return None
        else:
            d["idot"] = r.s(14) * _P2[43] * SC2RAD
            d["code"] = r.u(2)
            week = r.u(10)
            sva = r.u(4)
            d["health"] = r.u(6)
            d["tgd1"] = r.s(8) * _P2[31]
            d["iodc"] = r.u(10)
            d["fit"] = 0.0 if r.u(1) else 2.0
            if prn == 0:
                return None
        wk = gtime.resolve_week(week, 10, approx)
        wk, toe, toc_abs = _gps_like_times(wk, toes, toc, approx)
        ura = ura_value(sva)
        week_out = wk
    elif mt in (1045, 1046):
        sys = "E"
        prn = r.u(6)
        week = r.u(12)
        d["iode"] = r.u(10)
        sva = r.u(8)
        d["idot"] = r.s(14) * _P2[43] * SC2RAD
        toc = r.u(14) * 60.0
        d["af2"] = r.s(6) * _P2[59]
        d["af1"] = r.s(21) * _P2[46]
        d["af0"] = r.s(31) * _P2[34]
        d["crs"] = r.s(16) * _P2[5]
        d["deltan"] = r.s(16) * _P2[43] * SC2RAD
        d["m0"] = r.s(32) * _P2[31] * SC2RAD
        d["cuc"] = r.s(16) * _P2[29]
        d["e"] = r.u(32) * _P2[33]
        d["cus"] = r.s(16) * _P2[29]
        d["sqrta"] = r.u(32) * _P2[19]
        toes = r.u(14) * 60.0
        d["cic"] = r.s(16) * _P2[29]
        d["omg0"] = r.s(32) * _P2[31] * SC2RAD
        d["cis"] = r.s(16) * _P2[29]
        d["i0"] = r.s(32) * _P2[31] * SC2RAD
        d["crc"] = r.s(16) * _P2[5]
        d["omg"] = r.s(32) * _P2[31] * SC2RAD
        d["omgd"] = r.s(24) * _P2[43] * SC2RAD
        d["tgd1"] = r.s(10) * _P2[32]               # BGD E5a/E1
        if mt == 1045:
            hs, dvs = r.u(2), r.u(1)
            d["health"] = (hs << 4) | (dvs << 3)
            d["code"] = GAL_SRC_FNAV
        else:
            d["tgd2"] = r.s(10) * _P2[32]           # BGD E5b/E1
            e5b_hs, e5b_dvs, e1_hs, e1_dvs = r.u(2), r.u(1), r.u(2), r.u(1)
            d["health"] = (e5b_hs << 7) | (e5b_dvs << 6) | (e1_hs << 1) | e1_dvs
            d["code"] = GAL_SRC_INAV
        if prn == 0 or prn > 36:
            return None
        wk = gtime.resolve_week(week, 12, approx, GST_WEEK0)
        wk, toe, toc_abs = _gps_like_times(wk, toes, toc, approx)
        ura = sisa_value(sva)
        week_out = wk                               # GAL week as RINEX: GST week + 1024
    elif mt == 1042:
        sys = "C"
        prn = r.u(6)
        week = r.u(13)
        sva = r.u(4)
        d["idot"] = r.s(14) * _P2[43] * SC2RAD
        d["iode"] = r.u(5)                          # AODE
        toc = r.u(17) * 8.0
        d["af2"] = r.s(11) * _P2[66]
        d["af1"] = r.s(22) * _P2[50]
        d["af0"] = r.s(24) * _P2[33]
        d["iodc"] = r.u(5)                          # AODC
        d["crs"] = r.s(18) * _P2[6]
        d["deltan"] = r.s(16) * _P2[43] * SC2RAD
        d["m0"] = r.s(32) * _P2[31] * SC2RAD
        d["cuc"] = r.s(18) * _P2[31]
        d["e"] = r.u(32) * _P2[33]
        d["cus"] = r.s(18) * _P2[31]
        d["sqrta"] = r.u(32) * _P2[19]
        toes = r.u(17) * 8.0
        d["cic"] = r.s(18) * _P2[31]
        d["omg0"] = r.s(32) * _P2[31] * SC2RAD
        d["cis"] = r.s(18) * _P2[31]
        d["i0"] = r.s(32) * _P2[31] * SC2RAD
        d["crc"] = r.s(18) * _P2[6]
        d["omg"] = r.s(32) * _P2[31] * SC2RAD
        d["omgd"] = r.s(24) * _P2[43] * SC2RAD
        d["tgd1"] = r.s(10) * 1e-10
        d["tgd2"] = r.s(10) * 1e-10
        d["health"] = r.u(1)
        if prn == 0:
            return None
        wk = gtime.resolve_week(week, 13, approx, BDS_WEEK0)   # GPS-scale week
        wk, toe, toc_abs = _gps_like_times(wk, toes, toc, approx, BDT_OFFSET)
        ura = ura_value(sva)
        week_out = wk - BDS_WEEK0                   # BDT week
    else:
        return None
    return KepEph(
        sys=sys, prn=prn, toe=toe, toc=toc_abs, week=week_out, toe_sow=toes,
        iode=d["iode"], iodc=d["iodc"], sqrta=d["sqrta"], e=d["e"], i0=d["i0"],
        omg0=d["omg0"], omg=d["omg"], m0=d["m0"], deltan=d["deltan"], omgd=d["omgd"],
        idot=d["idot"], crc=d["crc"], crs=d["crs"], cuc=d["cuc"], cus=d["cus"],
        cic=d["cic"], cis=d["cis"], af0=d["af0"], af1=d["af1"], af2=d["af2"],
        tgd=(d["tgd1"], d["tgd2"]), health=d["health"], ura=ura, msg=mt,
        code=d["code"], fit=d["fit"], flags=d["flags"], sva=sva, ttr=approx)


def _decode_1020(p: bytes, approx: float) -> GloEph | None:
    r = _Reader(p)
    prn = r.u(6)
    fcn = r.u(5) - 7
    r.u(1)                       # almanac health
    r.u(1)                       # almanac health availability
    r.u(2)                       # P1
    tk_h, tk_m, tk_s = r.u(5), r.u(6), r.u(1) * 30.0
    bn = r.u(1)
    r.u(1)                       # P2
    tb = r.u(7)
    vel, pos, acc = [0.0] * 3, [0.0] * 3, [0.0] * 3
    for k in range(3):
        vel[k] = r.g(24) * _P2[20] * 1e3
        pos[k] = r.g(27) * _P2[11] * 1e3
        acc[k] = r.g(5) * _P2[30] * 1e3
    r.u(1)                       # P3
    gamn = r.g(11) * _P2[40]
    r.u(2)                       # P
    r.u(1)                       # ln (third string)
    taun = r.g(22) * _P2[30]
    dtaun = r.g(5) * _P2[30]
    age = r.u(5)                 # En
    if prn < 1 or prn > 24 or fcn > 13 or tk_h > 23 or tk_m > 59 or tb > 96:
        return None
    tof = gtime.resolve_glo_tod(tk_h * 3600.0 + tk_m * 60.0 + tk_s, approx)
    toe = gtime.resolve_glo_tod(tb * 900.0, approx)
    return GloEph(sys="R", prn=prn, fcn=fcn, toe=toe, tof=tof, pos=tuple(pos),
                  vel=tuple(vel), acc=tuple(acc), taun=taun, gamn=gamn, dtaun=dtaun,
                  health=bn, age=age, iode=tb & 0x7F)


# --------------------------------------------------------------------------
# RTCM encoders
# --------------------------------------------------------------------------
def _sow(t: float) -> float:
    return t - math.floor(t / WEEK) * WEEK


def encode(eph) -> bytes:
    """Encode a KepEph / GloEph as the RTCM 3 message it came from (``eph.msg``)."""
    if isinstance(eph, GloEph):
        return _encode_1020(eph)
    return _encode_kepler(eph)


def _encode_kepler(e: KepEph) -> bytes:
    mt = e.msg or {"G": 1019, "J": 1044, "E": 1046, "C": 1042}[e.sys]
    w = rtcm3.BitWriter()
    sva = _sva(e)
    sqrta = _r(e.sqrta / _P2[19])
    ecc = _r(e.e / _P2[33])

    def sc(v, n):
        return _r(v / SC2RAD / _P2[n])

    if mt in (1019, 1044):
        toe = _r(e.toe_sow / 16.0)
        toc = _r(_sow(e.toc) / 16.0)
        if mt == 1019:
            w.u(1019, 12).u(e.prn % 32, 6).u(e.week % 1024, 10).u(sva, 4).u(e.code, 2)
            w.s(sc(e.idot, 43), 14).u(e.iode, 8).u(toc, 16)
            w.s(_r(e.af2 / _P2[55]), 8).s(_r(e.af1 / _P2[43]), 16).s(_r(e.af0 / _P2[31]), 22)
            w.u(e.iodc, 10)
        else:
            w.u(1044, 12).u(e.prn, 4).u(toc, 16)
            w.s(_r(e.af2 / _P2[55]), 8).s(_r(e.af1 / _P2[43]), 16).s(_r(e.af0 / _P2[31]), 22)
            w.u(e.iode, 8)
        w.s(_r(e.crs / _P2[5]), 16).s(sc(e.deltan, 43), 16).s(sc(e.m0, 31), 32)
        w.s(_r(e.cuc / _P2[29]), 16).u(ecc, 32).s(_r(e.cus / _P2[29]), 16)
        w.u(sqrta, 32).u(toe, 16).s(_r(e.cic / _P2[29]), 16).s(sc(e.omg0, 31), 32)
        w.s(_r(e.cis / _P2[29]), 16).s(sc(e.i0, 31), 32).s(_r(e.crc / _P2[5]), 16)
        w.s(sc(e.omg, 31), 32).s(sc(e.omgd, 43), 24)
        if mt == 1019:
            w.s(_r(e.tgd[0] / _P2[31]), 8).u(e.health, 6).u(e.flags & 1, 1)
            w.u(0 if e.fit > 0.0 else 1, 1)
        else:
            w.s(sc(e.idot, 43), 14).u(e.code, 2).u(e.week % 1024, 10).u(sva, 4)
            w.u(e.health, 6).s(_r(e.tgd[0] / _P2[31]), 8).u(e.iodc, 10)
            w.u(0 if e.fit == 2.0 else 1, 1)
    elif mt in (1045, 1046):
        toe = _r(e.toe_sow / 60.0)
        toc = _r(_sow(e.toc) / 60.0)
        w.u(mt, 12).u(e.prn, 6).u((e.week - GST_WEEK0) % 4096, 12).u(e.iode, 10).u(sva, 8)
        w.s(sc(e.idot, 43), 14).u(toc, 14)
        w.s(_r(e.af2 / _P2[59]), 6).s(_r(e.af1 / _P2[46]), 21).s(_r(e.af0 / _P2[34]), 31)
        w.s(_r(e.crs / _P2[5]), 16).s(sc(e.deltan, 43), 16).s(sc(e.m0, 31), 32)
        w.s(_r(e.cuc / _P2[29]), 16).u(ecc, 32).s(_r(e.cus / _P2[29]), 16)
        w.u(sqrta, 32).u(toe, 14).s(_r(e.cic / _P2[29]), 16).s(sc(e.omg0, 31), 32)
        w.s(_r(e.cis / _P2[29]), 16).s(sc(e.i0, 31), 32).s(_r(e.crc / _P2[5]), 16)
        w.s(sc(e.omg, 31), 32).s(sc(e.omgd, 43), 24).s(_r(e.tgd[0] / _P2[32]), 10)
        h = e.health
        if mt == 1045:
            w.u((h >> 4) & 3, 2).u((h >> 3) & 1, 1).u(0, 7)
        else:
            w.s(_r(e.tgd[1] / _P2[32]), 10)
            w.u((h >> 7) & 3, 2).u((h >> 6) & 1, 1).u((h >> 1) & 3, 2).u(h & 1, 1).u(0, 2)
    elif mt == 1042:
        toe = _r(e.toe_sow / 8.0)
        toc = _r(_sow(e.toc - BDT_OFFSET) / 8.0)
        w.u(1042, 12).u(e.prn, 6).u(e.week % 8192, 13).u(sva, 4).s(sc(e.idot, 43), 14)
        w.u(e.iode, 5).u(toc, 17)
        w.s(_r(e.af2 / _P2[66]), 11).s(_r(e.af1 / _P2[50]), 22).s(_r(e.af0 / _P2[33]), 24)
        w.u(e.iodc, 5).s(_r(e.crs / _P2[6]), 18).s(sc(e.deltan, 43), 16).s(sc(e.m0, 31), 32)
        w.s(_r(e.cuc / _P2[31]), 18).u(ecc, 32).s(_r(e.cus / _P2[31]), 18)
        w.u(sqrta, 32).u(toe, 17).s(_r(e.cic / _P2[31]), 18).s(sc(e.omg0, 31), 32)
        w.s(_r(e.cis / _P2[31]), 18).s(sc(e.i0, 31), 32).s(_r(e.crc / _P2[6]), 18)
        w.s(sc(e.omg, 31), 32).s(sc(e.omgd, 43), 24)
        w.s(_r(e.tgd[0] / 1e-10), 10).s(_r(e.tgd[1] / 1e-10), 10).u(e.health & 1, 1)
    else:
        raise ValueError(f"cannot encode message {mt}")
    return rtcm3.frame(w.to_bytes())


def _moscow(t_gps: float) -> _dt.datetime:
    """GLONASS (Moscow, UTC(SU)+3h) calendar time of a GPS time."""
    return gtime.gps_to_datetime(t_gps - gtime.leap_seconds_gps(t_gps) + 10800.0)


def _encode_1020(g: GloEph) -> bytes:
    tf = _moscow(g.tof)
    tod_f = tf.hour * 3600 + tf.minute * 60 + tf.second + tf.microsecond * 1e-6
    tk = _r(tod_f / 30.0) % 2880
    tk_h, tk_m, tk_s = tk // 120, (tk % 120) // 2, tk % 2
    y4 = tf.year // 4 * 4
    nt = (tf.date() - _dt.date(y4, 1, 1)).days + 1
    te = _moscow(g.toe)
    tod_e = te.hour * 3600 + te.minute * 60 + te.second + te.microsecond * 1e-6
    tb = _r(tod_e / 900.0)
    if tb == 0:
        tb = 96
    w = rtcm3.BitWriter()
    w.u(1020, 12).u(g.prn, 6).u(g.fcn + 7, 5).u(0, 1).u(0, 1).u(0, 2)
    w.u(tk_h, 5).u(tk_m, 6).u(tk_s, 1).u(g.health & 1, 1).u(0, 1).u(tb, 7)
    for k in range(3):
        _setg(w, _r(g.vel[k] / _P2[20] / 1e3), 24)
        _setg(w, _r(g.pos[k] / _P2[11] / 1e3), 27)
        _setg(w, _r(g.acc[k] / _P2[30] / 1e3), 5)
    w.u(0, 1)                                  # P3
    _setg(w, _r(g.gamn / _P2[40]), 11)
    w.u(0, 2).u(0, 1)                          # P, ln
    _setg(w, _r(g.taun / _P2[30]), 22)
    _setg(w, _r(g.dtaun / _P2[30]), 5)
    w.u(g.age & 31, 5).u(0, 1).u(0, 4).u(nt, 11).u(0, 2)  # En, P4, FT, NT, M
    w.u(0, 1).u(0, 11).u(0, 32).u(0, 5).u(0, 22).u(0, 1).u(0, 7)
    return rtcm3.frame(w.to_bytes())


# --------------------------------------------------------------------------
# satellite position / clock
# --------------------------------------------------------------------------
def is_bds_geo(prn: int) -> bool:
    return prn <= 5 or prn >= 59


def _kepler_consts(sys: str) -> tuple[float, float]:
    if sys == "E":
        return MU_GAL, OMGE_GAL
    if sys == "C":
        return MU_CMP, OMGE_CMP
    return MU_GPS, OMGE_GPS


def satclk(eph, t: float) -> float:
    """Clock bias (s) from the clock polynomial only (no relativity), with
    ``t`` the time read from the satellite clock, as RTKLIB eph2clk/geph2clk."""
    if isinstance(eph, GloEph):
        dt = t - eph.toe
        for _ in range(2):
            dt -= -eph.taun + eph.gamn * dt
        return -eph.taun + eph.gamn * dt
    dt = t - eph.toc
    for _ in range(2):
        dt -= eph.af0 + eph.af1 * dt + eph.af2 * dt * dt
    return eph.af0 + eph.af1 * dt + eph.af2 * dt * dt


def _kepler_pos(e: KepEph, t: float):
    mu, omge = _kepler_consts(e.sys)
    a = e.sqrta * e.sqrta
    if a <= 0.0:
        return 0.0, 0.0, 0.0, 0.0
    tk = t - e.toe
    m = e.m0 + (math.sqrt(mu / (a * a * a)) + e.deltan) * tk
    ek, prev, n = m, 0.0, 0
    while abs(ek - prev) > RTOL_KEPLER and n < MAX_ITER_KEPLER:
        prev = ek
        ek -= (ek - e.e * math.sin(ek) - m) / (1.0 - e.e * math.cos(ek))
        n += 1
    sin_e, cos_e = math.sin(ek), math.cos(ek)
    u = math.atan2(math.sqrt(1.0 - e.e * e.e) * sin_e, cos_e - e.e) + e.omg
    r = a * (1.0 - e.e * cos_e)
    i = e.i0 + e.idot * tk
    sin2u, cos2u = math.sin(2.0 * u), math.cos(2.0 * u)
    u += e.cus * sin2u + e.cuc * cos2u
    r += e.crs * sin2u + e.crc * cos2u
    i += e.cis * sin2u + e.cic * cos2u
    x, y, cosi = r * math.cos(u), r * math.sin(u), math.cos(i)
    if e.sys == "C" and is_bds_geo(e.prn):
        o = e.omg0 + e.omgd * tk - omge * e.toe_sow
        sin_o, cos_o = math.sin(o), math.cos(o)
        xg = x * cos_o - y * cosi * sin_o
        yg = x * sin_o + y * cosi * cos_o
        zg = y * math.sin(i)
        sino, coso = math.sin(omge * tk), math.cos(omge * tk)
        X = xg * coso + yg * sino * COS_5 + zg * sino * SIN_5
        Y = -xg * sino + yg * coso * COS_5 + zg * coso * SIN_5
        Z = -yg * SIN_5 + zg * COS_5
    else:
        o = e.omg0 + (e.omgd - omge) * tk - omge * e.toe_sow
        sin_o, cos_o = math.sin(o), math.cos(o)
        X = x * cos_o - y * cosi * sin_o
        Y = x * sin_o + y * cosi * cos_o
        Z = y * math.sin(i)
    tc = t - e.toc
    dts = e.af0 + e.af1 * tc + e.af2 * tc * tc
    dts -= 2.0 * math.sqrt(mu * a) * e.e * sin_e / (CLIGHT * CLIGHT)
    return X, Y, Z, dts


def _glo_deq(x, acc):
    r2 = x[0] * x[0] + x[1] * x[1] + x[2] * x[2]
    if r2 <= 0.0:
        return [0.0] * 6
    r3 = r2 * math.sqrt(r2)
    omg2 = OMGE_GLO * OMGE_GLO
    a = 1.5 * J2_GLO * MU_GLO * RE_GLO * RE_GLO / r2 / r3
    b = 5.0 * x[2] * x[2] / r2
    c = -MU_GLO / r3 - a * (1.0 - b)
    return [x[3], x[4], x[5],
            (c + omg2) * x[0] + 2.0 * OMGE_GLO * x[4] + acc[0],
            (c + omg2) * x[1] - 2.0 * OMGE_GLO * x[3] + acc[1],
            (c - 2.0 * a) * x[2] + acc[2]]


def _glorbit(h: float, x: list, acc) -> list:
    k1 = _glo_deq(x, acc)
    k2 = _glo_deq([x[i] + k1[i] * h / 2.0 for i in range(6)], acc)
    k3 = _glo_deq([x[i] + k2[i] * h / 2.0 for i in range(6)], acc)
    k4 = _glo_deq([x[i] + k3[i] * h for i in range(6)], acc)
    return [x[i] + (k1[i] + 2.0 * k2[i] + 2.0 * k3[i] + k4[i]) * h / 6.0 for i in range(6)]


def _glo_pos(g: GloEph, t: float):
    dt = t - g.toe
    dts = -g.taun + g.gamn * dt
    x = list(g.pos) + list(g.vel)
    h = -TSTEP if dt < 0.0 else TSTEP
    while abs(dt) > 1e-9:
        if abs(dt) < TSTEP:
            h = dt
        x = _glorbit(h, x, g.acc)
        dt -= h
    return x[0], x[1], x[2], dts


def satpos(eph, t: float) -> tuple[float, float, float, float]:
    """ECEF position (m) and clock bias (s) at GPS time ``t``.

    Kepler orbits: the clock includes the relativistic correction but no
    TGD/BGD; GLONASS: dts = -taun + gamn (t - toe), PZ-90 frame.
    """
    if isinstance(eph, GloEph):
        return _glo_pos(eph, t)
    return _kepler_pos(eph, t)


# --------------------------------------------------------------------------
# ephemeris store
# --------------------------------------------------------------------------
def _key(eph) -> tuple:
    if isinstance(eph, GloEph):
        return ("R", eph.prn, round(eph.toe), eph.iode, 0)
    return (eph.sys, eph.prn, round(eph.toe), eph.iode, eph.msg if eph.sys == "E" else 0)


class NavStore:
    """All received ephemerides, with RTKLIB-like selection."""

    MAX_PER_SAT = 512

    def __init__(self) -> None:
        self._by_sat: dict[tuple[str, int], list] = {}
        self._keys: set = set()
        self._fcn: dict[int, int] = {}
        self.updates = 0

    def add(self, eph) -> bool:
        k = _key(eph)
        if k in self._keys:
            return False
        self._keys.add(k)
        lst = self._by_sat.setdefault((eph.sys, eph.prn), [])
        lst.append(eph)
        lst.sort(key=lambda x: x.toe)
        if len(lst) > self.MAX_PER_SAT:
            old = lst.pop(0)
            self._keys.discard(_key(old))
        if isinstance(eph, GloEph):
            self._fcn[eph.prn] = eph.fcn
        self.updates += 1
        return True

    def get(self, sys: str, prn: int, t: float, iode: int | None = None):
        tmax = MAXDTOE.get(sys, 7200.0)
        best, best_key = None, None
        for e in self._by_sat.get((sys, prn), ()):
            if e.health != 0:
                continue
            if iode is not None and e.iode != iode:
                continue
            dt = abs(t - e.toe)
            if dt > tmax:
                continue
            # prefer smaller |t - toe|, then Galileo I/NAV, then the latest received
            key = (dt, 0 if getattr(e, "msg", 0) == 1046 else 1)
            if best_key is None or key <= best_key:
                best, best_key = e, key
        return best

    def satpos(self, sys: str, prn: int, t: float):
        e = self.get(sys, prn, t)
        if e is None:
            return None
        x, y, z, dts = satpos(e, t)
        return x, y, z, dts, e

    def fcn(self, slot: int) -> int | None:
        return self._fcn.get(slot)

    def all(self) -> list:
        out = [e for lst in self._by_sat.values() for e in lst]
        out.sort(key=lambda e: (e.sys, e.prn, e.toe))
        return out

    def systems(self) -> dict[str, int]:
        out: dict[str, int] = {}
        for (sys, _), lst in self._by_sat.items():
            if lst:
                out[sys] = out.get(sys, 0) + 1
        return out

    def __len__(self) -> int:
        return sum(1 for lst in self._by_sat.values() if lst)


# --------------------------------------------------------------------------
# RINEX 3.04 navigation output
# --------------------------------------------------------------------------
def _rnx_num(v: float) -> str:
    """One D19.12 field, RTKLIB style: ' -.123456789012E+03' (19 chars)."""
    v = float(v)
    if v == 0.0 or abs(v) < 1e-99:
        return "  .000000000000E+00"
    exp = math.floor(math.log10(abs(v))) + 1
    mant = _r(abs(v) / 10.0 ** (exp - 12))
    if mant >= 10 ** 12:
        mant //= 10
        exp += 1
    elif mant < 10 ** 11:          # log10 rounding at a power of ten
        exp -= 1
        mant = _r(abs(v) / 10.0 ** (exp - 12))
    return " %s.%012dE%+03d" % ("-" if v < 0 else " ", mant, exp)


def _rnx_line(vals, first: str | None = None) -> str:
    head = first if first is not None else "    "
    return head + "".join(_rnx_num(v) for v in vals) + "\n"


def rinex_nav_header(version: str = "3.04", program: str = "Castor Inspector",
                     leap: int | None = None, run_by: str = "",
                     date: _dt.datetime | None = None) -> str:
    """Mixed RINEX 3 navigation file header."""
    if date is None:
        date = _dt.datetime.now(_dt.timezone.utc)
    lines = [
        "%9.2f           %-20s%-20s%-20s" % (float(version), "N: GNSS NAV DATA", "M: Mixed",
                                             "RINEX VERSION / TYPE"),
        "%-20.20s%-20.20s%-20.20s%-20s" % (program, run_by, date.strftime("%Y%m%d %H%M%S UTC"),
                                         "PGM / RUN BY / DATE"),
    ]
    if leap is not None:
        lines.append("%6d%54s%-20s" % (leap, "", "LEAP SECONDS"))
    lines.append("%60s%-20s" % ("", "END OF HEADER"))
    return "\n".join(lines) + "\n"


def _epoch_str(sys: str, prn: int, t: _dt.datetime) -> str:
    return "%s%02d %04d %02d %02d %02d %02d %02d" % (
        sys, prn, t.year, t.month, t.day, t.hour, t.minute, t.second)


def _rounded_dt(t_s: float) -> _dt.datetime:
    return gtime.gps_to_datetime(float(_r(t_s)))


def rinex_nav_record(eph) -> str:
    """RINEX 3.04 navigation record of one ephemeris."""
    if isinstance(eph, GloEph):
        return _rinex_glo(eph)
    e = eph
    if e.sys == "C":
        epoch = _rounded_dt(e.toc - BDT_OFFSET)
        ttr_scale = BDT_OFFSET
        week_gps = e.week + BDS_WEEK0
    else:
        epoch = _rounded_dt(e.toc)
        ttr_scale = 0.0
        week_gps = e.week
    if e.ttr > 0.0:
        ttr = e.ttr - ttr_scale - week_gps * WEEK      # seconds relative to eph week
    else:
        ttr = e.toe_sow
    out = [_rnx_line((e.af0, e.af1, e.af2), _epoch_str(e.sys, e.prn, epoch))]
    out.append(_rnx_line((e.iode, e.crs, e.deltan, e.m0)))
    out.append(_rnx_line((e.cuc, e.e, e.cus, e.sqrta)))
    out.append(_rnx_line((e.toe_sow, e.cic, e.omg0, e.cis)))
    out.append(_rnx_line((e.i0, e.crc, e.omg, e.omgd)))
    if e.sys == "E":
        src = e.code or (GAL_SRC_FNAV if e.msg == 1045 else GAL_SRC_INAV)
        out.append(_rnx_line((e.idot, src, e.week, 0.0)))
        out.append(_rnx_line((e.ura, e.health, e.tgd[0], e.tgd[1])))
        out.append(_rnx_line((ttr,)))
    elif e.sys == "C":
        out.append(_rnx_line((e.idot, 0.0, e.week, 0.0)))
        out.append(_rnx_line((e.ura, e.health, e.tgd[0], e.tgd[1])))
        out.append(_rnx_line((ttr, e.iodc)))
    else:
        out.append(_rnx_line((e.idot, e.code, e.week, e.flags)))
        out.append(_rnx_line((e.ura, e.health, e.tgd[0], e.iodc)))
        if e.sys == "J":
            fit = 0.0 if e.fit == 2.0 else 1.0      # QZSS: fit interval flag
        else:
            fit = e.fit
        out.append(_rnx_line((ttr, fit)))
    return "".join(out)


def _rinex_glo(g: GloEph) -> str:
    leap = gtime.leap_seconds_gps(g.toe)
    epoch = _rounded_dt(g.toe - leap)                  # UTC
    tof_utc = g.tof - gtime.leap_seconds_gps(g.tof)
    tof_sow = tof_utc - math.floor(tof_utc / WEEK) * WEEK
    out = [_rnx_line((-g.taun, g.gamn, tof_sow), _epoch_str("R", g.prn, epoch))]
    out.append(_rnx_line((g.pos[0] / 1e3, g.vel[0] / 1e3, g.acc[0] / 1e3, g.health)))
    out.append(_rnx_line((g.pos[1] / 1e3, g.vel[1] / 1e3, g.acc[1] / 1e3, g.fcn)))
    out.append(_rnx_line((g.pos[2] / 1e3, g.vel[2] / 1e3, g.acc[2] / 1e3, g.age)))
    return "".join(out)


def write_rinex_nav(path: str, ephs, leap: int | None = None,
                    program: str = "Castor Inspector") -> int:
    """Write a mixed RINEX 3.04 navigation file; returns the number of records."""
    ephs = sorted(ephs, key=lambda e: ("GRECJ".find(e.sys), e.prn, e.toe))
    with open(path, "w", newline="\n") as fh:
        fh.write(rinex_nav_header(program=program, leap=leap))
        for e in ephs:
            fh.write(rinex_nav_record(e))
    return len(ephs)
