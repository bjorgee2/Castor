"""Base coordinate checks: point positioning and the carrier-phase baseline check."""
import datetime as dt
import math
from pathlib import Path

import pytest

from castor import rtcm3
from castor.gnss import gtime, msm, nav
from castor.gnss.msm import ObsEpoch, Sig
from castor_inspector.survey import BaselineCheck, SppSurvey, enu_offset, spp

DATA = Path(__file__).parent / "data"


def replay(name, day):
    frames = rtcm3.Framer().feed((DATA / name).read_bytes())
    store = nav.NavStore()
    asm = msm.EpochAssembler(lambda: gtime.utc_to_gps(day))
    ref, eps = None, []
    for f in frames:
        mt = rtcm3.message_type(f)
        if mt in (1019, 1020, 1042, 1044, 1045, 1046):
            e = nav.decode(f, asm.last_t or gtime.utc_to_gps(day))
            if e:
                store.add(e)
        elif mt in (1005, 1006):
            i = rtcm3.decode_1005_1006(f)
            ref = (i.x, i.y, i.z)
        eps += [(ep, ref) for ep in asm.feed(f)]
    return store, eps


def test_spp_real_stream_near_published_position():
    store, eps = replay("testglo.rtcm3", dt.datetime(2009, 12, 19))
    sv = SppSurvey(decimate=1)
    n = 0
    for ep, ref in eps:
        sv.set_reference(ref)
        sol = sv.add(ep, store)
        if sol is not None:
            n += 1
            assert sol.nsat >= 8 and {"G", "R"} <= set(sol.clocks)
            e, nn, u = enu_offset(sol.xyz, ref)
            assert math.hypot(e, nn) < 6 and abs(u) < 10     # single epochs, iono-free code
    st = sv.stats()
    assert n > 120 and st["horizontal"] < 2.5 and abs(st["up"]) < 3
    assert sv.verdict().level == "pending"                    # under 10 minutes of data
    sv.MIN_SPAN = 60
    assert sv.verdict().level == "ok"


def test_spp_starts_from_nothing_and_flags_wrong_coordinates():
    store, eps = replay("testglo.rtcm3", dt.datetime(2009, 12, 19))
    ep, ref = eps[-1]
    sol = spp(ep, store)                                       # no a-priori position
    assert sol is not None and math.dist(sol.xyz, ref) < 10
    # the published position is 40 m east of the truth and 4 m low: "bad"
    from castor.geo import ecef_to_llh, llh_to_ecef
    lat, lon, h = ecef_to_llh(*ref)
    wrong = llh_to_ecef(lat, lon + 40 / (111320 * math.cos(math.radians(lat))), h - 4)
    sv = SppSurvey(decimate=1)
    sv.MIN_SPAN = 60
    sv.set_reference(wrong)
    for ep, _ in eps:
        sv.add(ep, store)
    v = sv.verdict()
    st = sv.stats()
    assert v.level == "bad" and 37 < -st["east"] < 43 and "toward W" in v.text
    assert "another point" in v.text


def _kep(e, week):
    return nav.KepEph(sys="G", prn=e.prn, toe=week * 604800 + e.toe, toc=week * 604800 + e.toc, week=week,
                      toe_sow=e.toe, iode=e.iode, iodc=e.iodc, sqrta=e.sqrta, e=e.e, i0=e.i0, omg0=e.omg0,
                      omg=e.omg, m0=e.m0, deltan=e.deltan, omgd=e.omgd, idot=e.idot, crc=e.crc, crs=e.crs,
                      cuc=e.cuc, cus=e.cus, cic=e.cic, cis=e.cis, af0=e.af0, af1=e.af1, af2=e.af2,
                      tgd=(e.tgd, 0.0), health=e.health, ura=2.0, msg=1019)


def _obs_epoch(e, week, sid):
    sats = {}
    for prn, o in e.sats.items():
        sats[f"G{prn:02d}"] = {
            o.code1: Sig(P=o.P1, L=o.L1, lock_ms=o.lock1 or 100000, Lm=o.L1 * 0.190293672798365),
            o.code2: Sig(P=o.P2, L=o.L2, lock_ms=o.lock2 or 100000, Lm=o.L2 * 0.244210213424568)}
    return ObsEpoch(week * 604800 + e.tow, sid, sats)


@pytest.mark.skipif(not (DATA / "07590920.05o").exists(), reason="real data not present")
def test_baseline_check_finds_known_coordinate_error():
    """GEONET 0759-3040 (3.3 km): the RINEX header position of 3040 is off by
    (-0.1625, -0.0305, +0.0686) m ECEF against an independent static solution."""
    from castor.gnss.rinex import read_nav, read_obs
    week = 1316                                    # 2005-04-02 (day 092)
    store = nav.NavStore()
    for e in read_nav(str(DATA / "07590920.05n")):
        store.add(_kep(e, week))
    xa, ea = read_obs(str(DATA / "07590920.05o"), 1)
    xb, eb = read_obs(str(DATA / "30400920.05o"), 2)
    bc = BaselineCheck(coord_sigma=1.0)
    bc.set_coordinates(xa, xb)
    bt = {round(e.tow, 1): e for e in eb}
    for e in ea:
        if round(e.tow, 1) in bt:
            bc.add(_obs_epoch(e, week, 1), _obs_epoch(bt[round(e.tow, 1)], week, 2), store)
    r = bc.result()
    truth = enu_offset((xb[0] + 0.1625, xb[1] + 0.0305, xb[2] - 0.0686), xb)
    assert abs(r["baseline_km"] - 3.3) < 0.2
    assert r["fixed"] >= 4 and r["sigma"] < 0.05
    assert abs(r["east"] - truth[0]) < 0.03 and abs(r["north"] - truth[1]) < 0.03
    assert abs(r["up"] - truth[2]) < 0.06
    v = bc.verdict()
    assert v.level in ("suspect", "bad") and "cm horizontally" in v.text
