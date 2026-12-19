"""Satellite geometry for a station epoch: ranges, elevations, receiver clock."""
from __future__ import annotations

import math
import statistics
from dataclasses import dataclass

from ..geo import ecef_to_llh
from .consts import CLIGHT, OMGE
from .eph import EphStore, satpos
from .obs import Epoch


@dataclass
class SatGeom:
    rho: float        # geometric range incl. Earth rotation, minus c*dts  (m)
    el: float         # elevation (rad)
    az: float
    iode: int
    pos: tuple[float, float, float]


def enu_matrix(lat: float, lon: float):
    sl, cl = math.sin(math.radians(lat)), math.cos(math.radians(lat))
    so, co = math.sin(math.radians(lon)), math.cos(math.radians(lon))
    return ((-so, co, 0.0), (-sl * co, -sl * so, cl), (cl * co, cl * so, sl))


def tropo(lat: float, h: float, el: float, humi: float = 0.7) -> float:
    """Saastamoinen model with a standard atmosphere (as in RTKLIB)."""
    if h < -100.0 or h > 1e4 or el <= 0:
        return 0.0
    hgt = max(h, 0.0)
    pres = 1013.25 * (1.0 - 2.2557e-5 * hgt) ** 5.2568
    temp = 15.0 - 6.5e-3 * hgt + 273.16
    e = 6.108 * humi * math.exp((17.15 * temp - 4684.0) / (temp - 38.45))
    z = math.pi / 2.0 - el
    trph = 0.0022768 * pres / (1.0 - 0.00266 * math.cos(2.0 * math.radians(lat)) - 0.00028 * hgt / 1e3) / math.cos(z)
    trpw = 0.002277 * (1255.0 / temp + 0.05) * e / math.cos(z)
    return trph + trpw


def mapping(el: float) -> float:
    return 1.0 / math.sqrt(math.sin(el) ** 2 + 0.002)


class Station:
    """Known coordinates of a reference station."""

    def __init__(self, x: float, y: float, z: float):
        self.xyz = (x, y, z)
        self.lat, self.lon, self.h = ecef_to_llh(x, y, z)
        self.enu = enu_matrix(self.lat, self.lon)

    def geometry(self, ep: Epoch, ephs: EphStore, min_el: float = 0.0) -> tuple[dict[int, SatGeom], float]:
        """Per-satellite geometry and the receiver clock offset (s)."""
        dtr = 0.0
        out: dict[int, SatGeom] = {}
        for it in range(2):
            out = {}
            resid = []
            for prn, o in ep.sats.items():
                if math.isnan(o.P1):
                    continue
                eph = ephs.get(prn, ep.tow)
                if eph is None:
                    continue
                t_rx = ep.tow - dtr
                tau = o.P1 / CLIGHT - dtr
                x = y = z = dts = 0.0
                for _ in range(2):
                    x, y, z, dts = satpos(eph, t_rx - tau)
                    rot = OMGE * tau
                    xr = x * math.cos(rot) + y * math.sin(rot)
                    yr = -x * math.sin(rot) + y * math.cos(rot)
                    dx, dy, dz = xr - self.xyz[0], yr - self.xyz[1], z - self.xyz[2]
                    r = math.sqrt(dx * dx + dy * dy + dz * dz)
                    tau = r / CLIGHT
                e = self.enu
                east = e[0][0] * dx + e[0][1] * dy + e[0][2] * dz
                north = e[1][0] * dx + e[1][1] * dy + e[1][2] * dz
                up = e[2][0] * dx + e[2][1] * dy + e[2][2] * dz
                el = math.asin(up / r)
                if el < min_el:
                    continue
                rho = r - CLIGHT * dts
                out[prn] = SatGeom(rho, el, math.atan2(east, north), eph.iode, (xr, yr, z))
                if el > math.radians(10):
                    resid.append(o.P1 - rho)
            if not resid:
                break
            dtr = statistics.median(resid) / CLIGHT
        return out, dtr
