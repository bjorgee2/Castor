"""Minimal RINEX 2.x observation / navigation readers (GPS only).

Used to replay recorded data as a live base station and for tests.
"""
from __future__ import annotations

import math

from .eph import Eph
from .obs import Epoch, SatObs


def _f(s: str) -> float:
    s = s.strip().replace("D", "E").replace("d", "e")
    return float(s) if s else 0.0


def read_nav(path: str) -> list[Eph]:
    with open(path) as fh:
        lines = fh.read().splitlines()
    i = next(k for k, l in enumerate(lines) if "END OF HEADER" in l) + 1
    out = []
    while i + 7 < len(lines):
        blk = lines[i:i + 8]
        i += 8
        prn = int(blk[0][:2])
        vals = [_f(blk[0][22 + 19 * k:41 + 19 * k]) for k in range(3)]
        for ln in blk[1:]:
            vals += [_f(ln[3 + 19 * k:22 + 19 * k]) for k in range(4)]
        sec = _f(blk[0][17:22])
        hh, mm = int(blk[0][12:14]), int(blk[0][15:17])
        e = Eph(prn=prn)
        e.af0, e.af1, e.af2 = vals[0:3]
        e.iode, e.crs, e.deltan, e.m0 = int(vals[3]), vals[4], vals[5], vals[6]
        e.cuc, e.e, e.cus, e.sqrta = vals[7:11]
        e.toe, e.cic, e.omg0, e.cis = vals[11:15]
        e.i0, e.crc, e.omg, e.omgd = vals[15:19]
        e.idot, _, week, _ = vals[19:23]
        e.week = int(week)
        e.sva, e.health, e.tgd, e.iodc = int(vals[23]), int(vals[24]), vals[25], int(vals[26])
        dow = round((e.toe - (hh * 3600 + mm * 60 + sec)) / 86400.0)
        e.toc = dow * 86400.0 + hh * 3600 + mm * 60 + sec
        out.append(e)
    return out


def read_obs(path: str, station_id: int = 0) -> tuple[tuple[float, float, float], list[Epoch]]:
    import datetime as dt
    with open(path) as fh:
        lines = fh.read().splitlines()
    types: list[str] = []
    xyz = (0.0, 0.0, 0.0)
    i = 0
    while "END OF HEADER" not in lines[i]:
        ln = lines[i]
        if "APPROX POSITION XYZ" in ln:
            xyz = tuple(float(v) for v in ln[:60].split()[:3])
        if "# / TYPES OF OBSERV" in ln:
            if not types:
                n = int(ln[:6])
            types += ln[6:60].split()
            types = types[:n]
        i += 1
    i += 1
    epochs = []
    while i < len(lines):
        h = lines[i]
        if len(h) < 32 or not h[1:3].strip():
            i += 1
            continue
        try:
            yy, mo, dd, hh, mi = (int(h[k:k + 3]) for k in (0, 3, 6, 9, 12))
            sec = float(h[15:26])
            flag = int(h[26:29])
            nsat = int(h[29:32])
        except ValueError:
            i += 1
            continue
        if flag > 1:  # event records: header lines follow
            i += 1 + nsat
            continue
        sats_s = h[32:68].ljust(36)
        j = i + 1
        for _ in range((nsat - 1) // 12):
            sats_s += lines[j][32:68].ljust(36)
            j += 1
        prns = [sats_s[k * 3:k * 3 + 3].replace(" ", "0") for k in range(nsat)]
        i = j
        year = yy + (2000 if yy < 80 else 1900)
        t = dt.datetime(year, mo, dd, hh, mi) + dt.timedelta(seconds=sec)
        gps0 = dt.datetime(1980, 1, 6)
        tow = ((t - gps0).total_seconds()) % 604800
        ep = Epoch(station_id, tow)
        nl = (len(types) + 4) // 5
        for prn_s in prns:
            vals = {}
            rec = "".join(lines[i + k].ljust(80) for k in range(nl))
            i += nl
            for k, typ in enumerate(types):
                field = rec[16 * k:16 * k + 14]
                lli = rec[16 * k + 14:16 * k + 15]
                vals[typ] = (float(field) if field.strip() else math.nan, lli.strip())
            if prn_s[0] not in "G0":
                continue
            prn = int(prn_s[1:])
            o = SatObs(code1="1C" if "C1" in vals and not math.isnan(vals["C1"][0]) else "1W", code2="2W")
            o.P1 = vals.get("C1", vals.get("P1", (math.nan, "")))[0]
            if math.isnan(o.P1):
                o.P1 = vals.get("P1", (math.nan, ""))[0]
            o.L1 = vals.get("L1", (math.nan, ""))[0]
            o.P2 = vals.get("P2", vals.get("C2", (math.nan, "")))[0]
            o.L2 = vals.get("L2", (math.nan, ""))[0]
            slip = any(vals.get(k, (0, ""))[1] in ("1", "3", "5", "7") for k in ("L1", "L2"))
            o.slip = slip
            ep.sats[prn] = o
        epochs.append(ep)
    return xyz, epochs
