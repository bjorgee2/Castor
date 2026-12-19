"""Synthetic GPS reference-station network with known truth.

Generates dual-frequency observations for any number of stations from a
synthetic constellation, with a spatially varying ionosphere, per-station
troposphere, orbit errors, receiver clock offsets/jumps, noise and optional
cycle slips.  Used by the tests and by ``tools/simulate_network.py``.
"""
from __future__ import annotations

import math
import random
from dataclasses import dataclass, field

from ..geo import ecef_to_llh, llh_to_ecef
from .consts import CLIGHT, F1, GAMMA, LAM1, LAM2, OMGE
from .eph import Eph, satpos
from .geometry import enu_matrix, tropo
from .obs import Epoch, SatObs


def constellation(toe: float, seed: int = 7) -> list[Eph]:
    rnd = random.Random(seed)
    ephs = []
    prn = 1
    for plane in range(6):
        for slot in range(5 if plane % 2 else 6):
            if prn > 31:
                break
            e = Eph(prn=prn, week=2300, toe=toe, toc=toe, iode=rnd.randrange(1, 255))
            e.iodc = e.iode
            e.sqrta = 5153.65 + rnd.uniform(-1, 1)
            e.e = rnd.uniform(0.002, 0.015)
            e.i0 = math.radians(55.0 + rnd.uniform(-1, 1))
            e.omg0 = math.radians(plane * 60.0 + rnd.uniform(-2, 2))
            e.omg = math.radians(rnd.uniform(0, 360))
            e.m0 = math.radians(slot * 360.0 / 6 + plane * 15 + rnd.uniform(-5, 5)) - e.omg
            e.m0 = (e.m0 + math.pi) % (2 * math.pi) - math.pi
            e.omg = (e.omg + math.pi) % (2 * math.pi) - math.pi
            e.omgd = -8.0e-9
            e.deltan = 4.5e-9
            e.af0 = rnd.uniform(-3e-4, 3e-4)
            e.af1 = rnd.uniform(-5e-12, 5e-12)
            ephs.append(e)
            prn += 1
    return ephs


@dataclass
class SimStation:
    name: str
    lat: float
    lon: float
    h: float
    station_id: int
    zwd_extra: float = 0.0          # unmodelled zenith wet delay (m)
    clock: float = 1e-4             # receiver clock offset (s)
    drift: float = 2e-9             # s/s
    xyz: tuple = field(init=False)

    def __post_init__(self):
        self.xyz = llh_to_ecef(self.lat, self.lon, self.h)


class NetworkSim:
    def __init__(self, stations: list[SimStation], tow0: float = 302400.0, seed: int = 1,
                 vtec: float = 20.0, vtec_grad_n: float = 4.0, vtec_grad_e: float = -2.0,
                 orbit_error: float = 1.0, phase_noise: float = 0.002, code_noise: float = 0.3):
        self.stations = {s.name: s for s in stations}
        self.rnd = random.Random(seed)
        self.tow0 = tow0
        self.ephs = constellation(tow0 + 3600, seed)
        self.orbit_err = {e.prn: tuple(self.rnd.gauss(0, orbit_error) for _ in range(3)) for e in self.ephs}
        self.vtec, self.gn, self.ge = vtec, vtec_grad_n, vtec_grad_e   # TECU, TECU/100 km
        self.ref_lat = sum(s.lat for s in stations) / len(stations)
        self.ref_lon = sum(s.lon for s in stations) / len(stations)
        self.phase_noise, self.code_noise = phase_noise, code_noise
        self.amb: dict[tuple[str, int], tuple[int, int]] = {}
        self.lock: dict[tuple[str, int], float] = {}
        self.slips: set[tuple[str, int, float]] = set()
        self.truth: dict[tuple[str, int, float], dict] = {}

    # --- truth models ------------------------------------------------------
    def sat_true(self, prn: int, t: float):
        e = next(x for x in self.ephs if x.prn == prn)
        x, y, z, dts = satpos(e, t)
        ox, oy, oz = self.orbit_err[prn]
        return x + ox, y + oy, z + oz, dts, e

    def iono_l1(self, sta: SimStation, el: float, az: float, t: float) -> float:
        re, hion = 6378137.0, 350000.0
        psi = math.pi / 2 - el - math.asin(re / (re + hion) * math.cos(el))
        lat = math.asin(math.sin(math.radians(sta.lat)) * math.cos(psi) +
                        math.cos(math.radians(sta.lat)) * math.sin(psi) * math.cos(az))
        lon = math.radians(sta.lon) + math.asin(math.sin(psi) * math.sin(az) / math.cos(lat))
        dn = (math.degrees(lat) - self.ref_lat) * 111.0
        de = (math.degrees(lon) - self.ref_lon) * 111.0 * math.cos(lat)
        tec = self.vtec * (1 + 0.1 * math.sin((t - self.tow0) / 3600.0)) + self.gn * dn / 100 + self.ge * de / 100
        slant = 1.0 / math.sqrt(1 - (re * math.cos(el) / (re + hion)) ** 2)
        return 40.3e16 * max(tec, 1.0) * slant / F1 ** 2

    def tropo_true(self, sta: SimStation, el: float) -> float:
        return tropo(sta.lat, sta.h, el) + sta.zwd_extra / math.sin(el)

    # --- observation generation ----------------------------------------------
    def epoch(self, name: str, tow: float) -> Epoch:
        sta = self.stations[name]
        dt_el = tow - self.tow0
        dtr = sta.clock + sta.drift * dt_el
        dtr = (dtr + 0.0005) % 0.001 - 0.0005 if abs(sta.drift) > 0 else dtr  # 1 ms clock jumps
        ep = Epoch(sta.station_id, tow)
        enu = enu_matrix(sta.lat, sta.lon)
        for e in self.ephs:
            prn = e.prn
            t_rx = tow - dtr
            tau = 0.075
            for _ in range(3):
                x, y, z, dts, _ = self.sat_true(prn, t_rx - tau - 0.0)
                rot = OMGE * tau
                xr = x * math.cos(rot) + y * math.sin(rot)
                yr = -x * math.sin(rot) + y * math.cos(rot)
                dx, dy, dz = xr - sta.xyz[0], yr - sta.xyz[1], z - sta.xyz[2]
                r = math.sqrt(dx * dx + dy * dy + dz * dz)
                tau = r / CLIGHT
            up = enu[2][0] * dx + enu[2][1] * dy + enu[2][2] * dz
            el = math.asin(up / r)
            if el < math.radians(5):
                self.lock.pop((name, prn), None)
                continue
            az = math.atan2(enu[0][0] * dx + enu[0][1] * dy + enu[0][2] * dz,
                            enu[1][0] * dx + enu[1][1] * dy + enu[1][2] * dz)
            T = self.tropo_true(sta, el)
            I1 = self.iono_l1(sta, el, az, tow)
            clk = CLIGHT * (dtr - dts)
            key = (name, prn)
            base = r + clk + T
            if key not in self.lock or (name, prn, tow) in self.slips:
                # receivers start the phase close to the pseudorange
                n1 = self.rnd.randint(-40, 40)
                n2 = self.rnd.randint(-40, 40)
                self.amb[key] = (n1, n2)
                self.lock[key] = tow
            n1, n2 = self.amb[key]
            g = self.rnd.gauss
            o = SatObs(code1="1C", code2="2W")
            o.P1 = base + I1 + g(0, self.code_noise)
            o.P2 = base + GAMMA * I1 + g(0, self.code_noise)
            o.L1 = (base - I1 + g(0, self.phase_noise)) / LAM1 + n1
            o.L2 = (base - GAMMA * I1 + g(0, self.phase_noise)) / LAM2 + n2
            o.lock1 = o.lock2 = int((tow - self.lock[key]) * 1000)
            o.snr1 = 45.0
            ep.sats[prn] = o
            # truth for validation: orbit error projected on the line of sight
            xb, yb, zb, _ = satpos(e, t_rx - tau)
            rot = OMGE * tau
            xbr = xb * math.cos(rot) + yb * math.sin(rot)
            ybr = -xb * math.sin(rot) + yb * math.cos(rot)
            r_b = math.dist((xbr, ybr, zb), sta.xyz)
            self.truth[(name, prn, round(tow, 1))] = {"T": T, "I1": I1, "orb": r - r_b, "el": el,
                                                       "N1": n1, "N2": n2}
        return ep

    def position(self, name: str):
        s = self.stations[name]
        return s.xyz


def default_network() -> list[SimStation]:
    return [
        SimStation("MASTER", 44.50, -93.20, 300.0, 101, zwd_extra=0.02, clock=1.2e-4, drift=5e-8),
        SimStation("NORTH", 44.80, -93.10, 280.0, 102, zwd_extra=-0.03, clock=-3e-4, drift=0),
        SimStation("EAST", 44.45, -92.75, 320.0, 103, zwd_extra=0.05, clock=4e-6, drift=-2e-9),
    ]


def llh(xyz):
    return ecef_to_llh(*xyz)
