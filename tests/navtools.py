"""Test-only readers: RINEX 2 GPS/GLONASS navigation files and SP3-c orbits,
plus a small RINEX 3 navigation parser used to check our own output."""
from __future__ import annotations

import datetime as dt

from castor.gnss import gtime
from castor.gnss.nav import GloEph, KepEph, ura_index


def _f(s: str) -> float:
    s = s.strip().replace("D", "E").replace("d", "e")
    return float(s) if s else 0.0


def _year(y: int) -> int:
    return y + (2000 if y < 80 else 1900) if y < 100 else y


def _body(path: str) -> list[str]:
    with open(path) as fh:
        lines = fh.read().splitlines()
    i = next(k for k, ln in enumerate(lines) if "END OF HEADER" in ln) + 1
    return [ln for ln in lines[i:] if ln.strip()]


def _rnx2_block(blk: list[str]) -> tuple[int, dt.datetime, list[float]]:
    h = blk[0]
    prn = int(h[:2])
    t = dt.datetime(_year(int(h[3:5])), int(h[6:8]), int(h[9:11]), int(h[12:14]), int(h[15:17]))
    t += dt.timedelta(seconds=_f(h[17:22]))
    vals = [_f(h[22 + 19 * k:41 + 19 * k]) for k in range(3)]
    for ln in blk[1:]:
        vals += [_f(ln[3 + 19 * k:22 + 19 * k]) for k in range(4)]
    return prn, t, vals


def read_rinex2_gps(path: str) -> list[KepEph]:
    lines = _body(path)
    out = []
    for i in range(0, len(lines) - 7, 8):
        prn, t, v = _rnx2_block(lines[i:i + 8])
        week = int(v[21])
        toes = v[11]
        toe = gtime.from_week_tow(week, toes)
        toc = gtime.nearest((t - dt.datetime(1980, 1, 6)).total_seconds(), gtime.WEEK, toe)
        ttr_sow = v[27]
        out.append(KepEph(
            sys="G", prn=prn, toe=toe, toc=toc, week=week, toe_sow=toes,
            iode=int(v[3]), iodc=int(v[26]), sqrta=v[10], e=v[8], i0=v[15], omg0=v[13],
            omg=v[17], m0=v[6], deltan=v[5], omgd=v[18], idot=v[19], crc=v[16],
            crs=v[4], cuc=v[7], cus=v[9], cic=v[12], cis=v[14], af0=v[0], af1=v[1],
            af2=v[2], tgd=(v[25], 0.0), health=int(v[24]), ura=v[23], msg=1019,
            code=int(v[20]), fit=v[28] if len(v) > 28 else 0.0, flags=int(v[22]),
            sva=ura_index(v[23]), ttr=gtime.from_week_tow(week, ttr_sow)))
    return out


def read_rinex2_glo(path: str) -> list[GloEph]:
    lines = _body(path)
    out = []
    for i in range(0, len(lines) - 3, 4):
        prn, t_utc, v = _rnx2_block(lines[i:i + 4])
        toe = gtime.utc_to_gps(t_utc)
        leap = gtime.leap_seconds_gps(toe)
        tod = v[2] % 86400.0
        tof = gtime.nearest(tod, gtime.DAY, toe - leap) + leap
        tod_moscow = (t_utc.hour * 3600 + t_utc.minute * 60 + t_utc.second + 10800) % 86400
        out.append(GloEph(
            sys="R", prn=prn, fcn=int(v[10]), toe=toe, tof=tof,
            pos=(v[3] * 1e3, v[7] * 1e3, v[11] * 1e3),
            vel=(v[4] * 1e3, v[8] * 1e3, v[12] * 1e3),
            acc=(v[5] * 1e3, v[9] * 1e3, v[13] * 1e3),
            taun=-v[0], gamn=v[1], dtaun=0.0, health=int(v[6]), age=int(v[14]),
            iode=int(round(tod_moscow / 900.0)) & 0x7F))
    return out


def read_sp3(path: str) -> dict[float, dict[str, tuple]]:
    """{GPS seconds: {'G01': (x, y, z [m], clock [s] or None)}}."""
    out: dict[float, dict[str, tuple]] = {}
    cur = None
    with open(path) as fh:
        for ln in fh:
            if ln.startswith("*"):
                p = ln[1:].split()
                t = dt.datetime(int(p[0]), int(p[1]), int(p[2]), int(p[3]), int(p[4]))
                t += dt.timedelta(seconds=float(p[5]))
                cur = out.setdefault((t - dt.datetime(1980, 1, 6)).total_seconds(), {})
            elif ln.startswith("P") and cur is not None:
                sid = ln[1:4]
                if sid[0] == " " or sid[0].isdigit():
                    sid = "G" + sid[1:]
                sat = "%s%02d" % (sid[0], int(sid[1:]))
                x, y, z, c = (float(ln[4 + 14 * k:18 + 14 * k]) for k in range(4))
                if x == 0.0 and y == 0.0 and z == 0.0:
                    continue
                clk = None if c >= 999999.0 else c * 1e-6
                cur[sat] = (x * 1e3, y * 1e3, z * 1e3, clk)
    return out


def parse_rinex3_nav(text: str) -> list[tuple[str, int, dt.datetime, list[float]]]:
    """Records of a RINEX 3 navigation file: (sys, prn, epoch, values)."""
    lines = text.splitlines()
    i = next(k for k, ln in enumerate(lines) if "END OF HEADER" in ln) + 1
    nlines = {"G": 8, "J": 8, "E": 8, "C": 8, "R": 4}
    out = []
    while i < len(lines):
        h = lines[i]
        sys = h[0]
        n = nlines[sys]
        t = dt.datetime(int(h[4:8]), int(h[9:11]), int(h[12:14]), int(h[15:17]),
                        int(h[18:20]), int(h[21:23]))
        vals = [_f(h[23 + 19 * k:42 + 19 * k]) for k in range(3)]
        for ln in lines[i + 1:i + n]:
            assert ln.startswith("    ")
            vals += [_f(ln[4 + 19 * k:23 + 19 * k]) for k in range(4) if ln[4 + 19 * k:23 + 19 * k].strip()]
        out.append((sys, int(h[1:3]), t, vals))
        i += n
    return out


def drop_mislabeled(ephs: list) -> tuple[list, list]:
    """Remove broadcast records filed under the wrong PRN.

    IGS merged brdc files occasionally carry another satellite's ephemeris
    under a second PRN (brdc1820.10n: PRN 23's 06:00 set also appears as
    PRN 1).  For records with identical orbit parameters under different
    PRNs, keep only the one consistent with that PRN's previous ephemeris.
    """
    import math

    from castor.gnss.nav import satpos

    groups: dict[tuple, list] = {}
    for e in ephs:
        groups.setdefault((e.sqrta, e.m0, e.e, e.toe), []).append(e)
    dropped = []
    for grp in groups.values():
        if len({e.prn for e in grp}) < 2:
            continue
        for e in grp:
            prev = [p for p in ephs if p.prn == e.prn and p.toe < e.toe and p is not e]
            if not prev:
                continue
            p = max(prev, key=lambda q: q.toe)
            if math.dist(satpos(p, e.toe)[:3], satpos(e, e.toe)[:3]) > 1000.0:
                dropped.append(e)
    return [e for e in ephs if not any(e is d for d in dropped)], dropped
