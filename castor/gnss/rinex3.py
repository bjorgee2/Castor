"""RINEX 3.04 observation file writer (mixed constellations).

Epochs are spooled to a small side file while recording, so the header can
list exactly the observation types that actually occurred (signals often
appear only after a while).  :meth:`RinexObsWriter.close` writes the final
RINEX file and removes the spool.
"""
from __future__ import annotations

import datetime as _dt
import json
import math
import os
from dataclasses import dataclass, field

from . import gtime
from .msm import ObsEpoch
from .signals import SYS_ORDER

OBS_KINDS = "CLDS"


@dataclass
class RinexHeader:
    marker: str = "UNKNOWN"
    marker_number: str = ""
    marker_type: str = "GEODETIC"
    observer: str = ""
    agency: str = ""
    receiver_number: str = ""
    receiver_type: str = ""
    receiver_version: str = ""
    antenna_number: str = ""
    antenna_type: str = ""
    approx_xyz: tuple = (0.0, 0.0, 0.0)
    delta_hen: tuple = (0.0, 0.0, 0.0)
    program: str = "Castor Inspector"
    run_by: str = ""
    comments: list = field(default_factory=list)


def _line(content: str, label: str) -> str:
    return f"{content:<60.60s}{label:<20s}\n"


def _ssi(cnr: float) -> str:
    if not cnr:
        return " "
    return str(max(1, min(9, int(cnr / 6))))


def _code_key(code: str) -> tuple:
    return (code[0], code[1])


class RinexObsWriter:
    def __init__(self, path: str, header: RinexHeader | None = None):
        self.path = path
        self.header = header or RinexHeader()
        self.spool_path = path + ".spool"
        self._spool = open(self.spool_path, "w", encoding="ascii")
        self.types: dict[str, set[str]] = {}         # sys -> {"C1C", "L1C", ...}
        self.fcn: dict[int, int] = {}
        self.first: float | None = None
        self.last: float | None = None
        self.steps: dict[float, int] = {}
        self.epochs = 0
        self.closed = False

    def add(self, ep: ObsEpoch, lli: dict | None = None) -> None:
        """Add an epoch.  ``lli`` maps (sat id, code) -> loss-of-lock indicator (bit 0 = slip)."""
        if self.closed:
            raise ValueError("writer closed")
        recs = []
        for sid, sigs in ep.sats.items():
            sys = sid[0]
            tset = self.types.setdefault(sys, set())
            for code, s in sigs.items():
                vals = {}
                if not math.isnan(s.P):
                    vals["C"] = round(s.P, 3)
                if not math.isnan(s.L):
                    vals["L"] = round(s.L, 3)
                if not math.isnan(s.D):
                    vals["D"] = round(s.D, 3)
                if s.cnr:
                    vals["S"] = round(s.cnr, 3)
                if not vals:
                    continue
                flag = (lli or {}).get((sid, code), 0) | (2 if s.half else 0)
                for k in vals:
                    tset.add(k + code)
                recs.append([sid, code, vals.get("C"), vals.get("L"), vals.get("D"), vals.get("S"), flag])
        if not recs:
            return
        self.fcn.update(ep.fcn)
        if self.last is not None:
            step = round(ep.t - self.last, 3)
            if step > 0:
                self.steps[step] = self.steps.get(step, 0) + 1
        if self.first is None:
            self.first = ep.t
        self.last = ep.t
        self.epochs += 1
        self._spool.write(json.dumps([ep.t, recs], separators=(",", ":")) + "\n")

    # ------------------------------------------------------------------
    def _obs_types(self) -> dict[str, list[str]]:
        out = {}
        for sys in SYS_ORDER:
            t = self.types.get(sys)
            if not t:
                continue
            codes = sorted({x[1:] for x in t}, key=_code_key)
            out[sys] = [k + c for c in codes for k in OBS_KINDS if (k + c) in t]
        return out

    def _header(self, types: dict[str, list[str]]) -> str:
        h = self.header
        systems = list(types)
        if len(systems) == 1:
            sysdesc = {"G": "G: GPS", "R": "R: GLONASS", "E": "E: GALILEO", "C": "C: BEIDOU",
                       "J": "J: QZSS", "S": "S: SBAS", "I": "I: NavIC"}[systems[0]]
        else:
            sysdesc = "M: MIXED"
        now = _dt.datetime.now(_dt.timezone.utc).strftime("%Y%m%d %H%M%S UTC")
        s = f"{'3.04':>9s}{'':11s}{'OBSERVATION DATA':<20s}{sysdesc:<20s}RINEX VERSION / TYPE\n"
        s += f"{h.program:<20.20s}{h.run_by:<20.20s}{now:<20.20s}PGM / RUN BY / DATE \n"
        for c in h.comments:
            s += _line(c, "COMMENT")
        s += _line(h.marker, "MARKER NAME")
        if h.marker_number:
            s += _line(h.marker_number, "MARKER NUMBER")
        s += _line(h.marker_type, "MARKER TYPE")
        s += _line(f"{h.observer:<20.20s}{h.agency:<40.40s}", "OBSERVER / AGENCY")
        s += _line(f"{h.receiver_number:<20.20s}{h.receiver_type:<20.20s}{h.receiver_version:<20.20s}",
                   "REC # / TYPE / VERS")
        s += _line(f"{h.antenna_number:<20.20s}{h.antenna_type:<20.20s}", "ANT # / TYPE")
        x, y, z = h.approx_xyz
        s += _line(f"{x:14.4f}{y:14.4f}{z:14.4f}", "APPROX POSITION XYZ")
        dh, de, dn = h.delta_hen
        s += _line(f"{dh:14.4f}{de:14.4f}{dn:14.4f}", "ANTENNA: DELTA H/E/N")
        for sys, obs in types.items():
            for i in range(0, len(obs), 13):
                part = "".join(f" {o:3s}" for o in obs[i:i + 13])
                lead = f"{sys}  {len(obs):3d}" if i == 0 else " " * 6
                s += _line(lead + part, "SYS / # / OBS TYPES")
        interval = self.interval
        if interval:
            s += _line(f"{interval:10.3f}", "INTERVAL")
        for t, label in ((self.first, "TIME OF FIRST OBS"), (self.last, "TIME OF LAST OBS")):
            if t is None:
                continue
            d = gtime.gps_to_datetime(t)
            sec = d.second + d.microsecond / 1e6
            s += _line(f"  {d.year:04d}{d.month:6d}{d.day:6d}{d.hour:6d}{d.minute:6d}{sec:13.7f}     GPS",
                       label)
        for sys in types:
            s += _line(f"{sys}", "SYS / PHASE SHIFT")
        if "R" in types:
            slots = sorted(self.fcn)
            for i in range(0, max(1, len(slots)), 8):
                part = "".join(f" R{p:02d} {self.fcn[p]:2d}" for p in slots[i:i + 8])
                lead = f"{len(slots):3d}" if i == 0 else "   "
                s += _line(lead + part, "GLONASS SLOT / FRQ #")
            s += _line(" C1C    0.000 C1P    0.000 C2C    0.000 C2P    0.000", "GLONASS COD/PHS/BIS")
        if self.last is not None:
            s += _line(f"{gtime.leap_seconds_gps(self.last):6d}", "LEAP SECONDS")
        s += _line("", "END OF HEADER")
        return s

    @property
    def interval(self) -> float | None:
        if not self.steps:
            return None
        return max(self.steps.items(), key=lambda kv: kv[1])[0]

    def close(self) -> str | None:
        """Write the RINEX file; returns its path (None if no epochs were recorded)."""
        if self.closed:
            return self.path if os.path.exists(self.path) else None
        self.closed = True
        self._spool.close()
        if not self.epochs:
            os.remove(self.spool_path)
            return None
        types = self._obs_types()
        index = {sys: {o: i for i, o in enumerate(obs)} for sys, obs in types.items()}
        tmp = self.path + ".part"
        with open(self.spool_path, encoding="ascii") as src, open(tmp, "w", encoding="ascii", newline="\n") as out:
            out.write(self._header(types))
            for line in src:
                t, recs = json.loads(line)
                by_sat: dict[str, list] = {}
                for sid, code, C, L, D, S, flag in recs:
                    row = by_sat.setdefault(sid, [None] * len(types[sid[0]]))
                    idx = index[sid[0]]
                    for k, v in (("C", C), ("L", L), ("D", D), ("S", S)):
                        if v is not None and (k + code) in idx:
                            row[idx[k + code]] = (v, flag if k == "L" else 0, S if k == "L" else None)
                d = gtime.gps_to_datetime(t)
                sec = d.second + d.microsecond / 1e6
                sats = sorted(by_sat, key=lambda s: (SYS_ORDER.index(s[0]), s))
                out.write(f"> {d.year:04d} {d.month:02d} {d.day:02d} {d.hour:02d} {d.minute:02d}"
                          f"{sec:11.7f}  0{len(sats):3d}\n")
                for sid in sats:
                    parts = [sid]
                    for cell in by_sat[sid]:
                        if cell is None:
                            parts.append(" " * 16)
                            continue
                        v, flag, cnr = cell
                        lli = str(flag) if flag else " "
                        parts.append(f"{v:14.3f}{lli}{_ssi(cnr) if cnr is not None else ' '}")
                    out.write("".join(parts).rstrip() + "\n")
        os.replace(tmp, self.path)
        os.remove(self.spool_path)
        return self.path


def rinex_name(marker: str, start_gps: float, period: str = "01H", interval_s: float = 1.0,
               country: str = "XXX", kind: str = "MO") -> str:
    """RINEX 3 long file name, e.g. ``BASE00USA_R_20263541400_01H_01S_MO.rnx``."""
    d = gtime.gps_to_utc(start_gps)
    doy = d.timetuple().tm_yday
    m = (marker.upper() + "XXXX")[:4]
    iv = f"{int(round(interval_s)):02d}S" if interval_s >= 1 else f"{int(round(1 / interval_s)):02d}Z"
    return f"{m}00{country[:3].upper()}_R_{d.year:04d}{doy:03d}{d.hour:02d}{d.minute:02d}_{period}_{iv}_{kind}.rnx"
