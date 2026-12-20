"""Tests for castor.gnss.nav: RTCM ephemeris codecs, orbits vs precise SP3, store, RINEX 3."""
from __future__ import annotations

import dataclasses
import datetime as dt
import math
import os
import random
import statistics
import sys

import pytest

from castor import rtcm3
from castor.gnss import gtime, nav
from castor.gnss.nav import GloEph, KepEph

sys.path.insert(0, os.path.dirname(__file__))
import navtools  # noqa: E402

RTKLIB = "/home/user/tomojitakasu/rtklib/test/data"
HERE = os.path.join(os.path.dirname(__file__), "data")
PI = nav.SC2RAD
P2 = lambda n: 2.0 ** -n  # noqa: E731


def _data(sub: str, name: str) -> str:
    for p in (os.path.join(RTKLIB, sub, name), os.path.join(HERE, name)):
        if os.path.exists(p):
            return p
    pytest.skip(f"test data {name} not available")


# --------------------------------------------------------------------------
# random ephemerides with per-field quantization
# --------------------------------------------------------------------------
APPROX = gtime.utc_to_gps(dt.datetime(2024, 6, 12, 13, 20))


def _q(rng, lsb, bits, signed=True, lo=None, hi=None):
    """Random value in a field's range, deliberately off the quantization grid."""
    if lo is None:
        m = (1 << (bits - 1)) - 1 if signed else (1 << bits) - 1
        lo, hi = (-m if signed else 0), m
    raw = rng.randint(lo, hi)
    off = rng.uniform(-0.45, 0.45)
    if raw == lo:
        off = abs(off)
    if raw == hi:
        off = -abs(off)
    return (raw + off) * lsb


def _kep_fields(sys_, msg):
    """{field: (lsb, bits, signed)} as in the RTCM messages."""
    f = {"idot": (P2(43) * PI, 14), "deltan": (P2(43) * PI, 16), "m0": (P2(31) * PI, 32),
         "omg0": (P2(31) * PI, 32), "i0": (P2(31) * PI, 32), "omg": (P2(31) * PI, 32),
         "omgd": (P2(43) * PI, 24)}
    if sys_ in "GJ":
        f.update(af0=(P2(31), 22), af1=(P2(43), 16), af2=(P2(55), 8), crs=(P2(5), 16),
                 crc=(P2(5), 16), cuc=(P2(29), 16), cus=(P2(29), 16), cic=(P2(29), 16),
                 cis=(P2(29), 16), tgd0=(P2(31), 8))
    elif sys_ == "E":
        f.update(af0=(P2(34), 31), af1=(P2(46), 21), af2=(P2(59), 6), crs=(P2(5), 16),
                 crc=(P2(5), 16), cuc=(P2(29), 16), cus=(P2(29), 16), cic=(P2(29), 16),
                 cis=(P2(29), 16), tgd0=(P2(32), 10))
        if msg == 1046:
            f["tgd1"] = (P2(32), 10)
    else:
        f.update(af0=(P2(33), 24), af1=(P2(50), 22), af2=(P2(66), 11), crs=(P2(6), 18),
                 crc=(P2(6), 18), cuc=(P2(31), 18), cus=(P2(31), 18), cic=(P2(31), 18),
                 cis=(P2(31), 18), tgd0=(1e-10, 10), tgd1=(1e-10, 10))
    return f


def random_kep(rng, sys_, msg, approx=APPROX):
    fields = _kep_fields(sys_, msg)
    v = {k: _q(rng, lsb, bits) for k, (lsb, bits) in fields.items()}
    step = {"G": 16.0, "J": 16.0, "E": 60.0, "C": 8.0}[sys_]
    off = gtime.BDT_OFFSET if sys_ == "C" else 0.0
    # toe on the message grid (system time), within +-3 h of approx
    t_sys = approx - off + rng.uniform(-10800, 10800)
    wk = int(t_sys // gtime.WEEK)
    toe_sow = round((t_sys - wk * gtime.WEEK) / step) * step
    if toe_sow >= gtime.WEEK:
        wk, toe_sow = wk + 1, 0.0
    toe = wk * gtime.WEEK + toe_sow + off
    toc = toe + rng.choice((0.0, -step * 3))
    if sys_ == "C":
        week = wk - gtime.BDS_WEEK0
    else:
        week = wk
    prn = {"G": rng.randint(1, 32), "J": rng.randint(1, 10), "E": rng.randint(1, 36),
           "C": rng.choice((1, 3, 5, 10, 25, 46, 60))}[sys_]
    if sys_ == "E":
        sva = rng.randint(0, 125)
        ura = nav.sisa_value(sva)
        health = rng.choice((0, 0b110000011 if msg == 1046 else 0b111000))
        if msg == 1045:
            health &= 0b111000
        code = nav.GAL_SRC_INAV if msg == 1046 else nav.GAL_SRC_FNAV
    else:
        sva = rng.randint(0, 15)
        ura = nav.ura_value(sva)
        health = rng.randint(0, 1) if sys_ == "C" else rng.choice((0, 0, 63, 5))
        code = rng.randint(0, 3) if sys_ in "GJ" else 0
    iode = {"G": rng.randint(0, 255), "J": rng.randint(0, 255), "E": rng.randint(0, 1023),
            "C": rng.randint(0, 31)}[sys_]
    iodc = {"G": rng.randint(0, 1023), "J": rng.randint(0, 1023), "E": 0, "C": rng.randint(0, 31)}[sys_]
    fit = {"G": rng.choice((0.0, 4.0)), "J": rng.choice((0.0, 2.0))}.get(sys_, 0.0)
    return KepEph(
        sys=sys_, prn=prn, toe=toe, toc=toc, week=week, toe_sow=toe_sow, iode=iode,
        iodc=iodc, sqrta=_q(rng, P2(19), 32, False, int(5153.0 * 2 ** 19), int(6500.0 * 2 ** 19)),
        e=_q(rng, P2(33), 32, False, 0, int(0.03 * 2 ** 33)),
        i0=v["i0"], omg0=v["omg0"], omg=v["omg"], m0=v["m0"], deltan=v["deltan"],
        omgd=v["omgd"], idot=v["idot"], crc=v["crc"], crs=v["crs"], cuc=v["cuc"],
        cus=v["cus"], cic=v["cic"], cis=v["cis"], af0=v["af0"], af1=v["af1"],
        af2=v["af2"], tgd=(v["tgd0"], v.get("tgd1", 0.0)), health=health, ura=ura,
        msg=msg, code=code, fit=fit, flags=rng.randint(0, 1) if sys_ == "G" else 0, sva=sva,
        ttr=approx)


def random_glo(rng, approx=APPROX):
    leap = gtime.leap_seconds_gps(approx)
    utc = approx - leap
    tb_utc = round((utc + rng.uniform(-1800, 1800)) / 900.0) * 900.0
    tof_utc = tb_utc - rng.randint(0, 40) * 30.0
    g = lambda lsb, bits: _q(rng, lsb, bits)  # noqa: E731
    return GloEph(
        sys="R", prn=rng.randint(1, 24), fcn=rng.randint(-7, 6), toe=tb_utc + leap,
        tof=tof_utc + leap,
        pos=tuple(g(P2(11) * 1e3, 27) for _ in range(3)),
        vel=tuple(g(P2(20) * 1e3, 24) for _ in range(3)),
        acc=tuple(g(P2(30) * 1e3, 5) for _ in range(3)),
        taun=g(P2(30), 22), gamn=g(P2(40), 11), dtaun=g(P2(30), 5),
        health=rng.randint(0, 1), age=rng.randint(0, 31),
        iode=int(round(((tb_utc + 10800.0) % 86400.0) / 900.0)) & 0x7F)


def _assert_kep_close(a: KepEph, b: KepEph):
    tol = _kep_fields(a.sys, a.msg)
    for k, (lsb, _) in tol.items():
        if k.startswith("tgd"):
            va, vb = a.tgd[int(k[3])], b.tgd[int(k[3])]
        else:
            va, vb = getattr(a, k), getattr(b, k)
        assert abs(va - vb) <= lsb * 0.5 * (1 + 1e-9) + 1e-300, (a.sys, a.msg, k, va, vb)
    assert abs(a.sqrta - b.sqrta) <= P2(19) / 2 * 1.0000001
    assert abs(a.e - b.e) <= P2(33) / 2 * 1.0000001
    for k in ("sys", "prn", "toe", "toc", "week", "toe_sow", "iode", "iodc", "health", "msg",
              "code", "sva", "fit", "flags"):
        assert getattr(a, k) == getattr(b, k), (a.sys, a.msg, k, getattr(a, k), getattr(b, k))
    assert a.ura == pytest.approx(b.ura)


def _assert_glo_close(a: GloEph, b: GloEph):
    for k, lsb in (("pos", P2(11) * 1e3), ("vel", P2(20) * 1e3), ("acc", P2(30) * 1e3)):
        for x, y in zip(getattr(a, k), getattr(b, k)):
            assert abs(x - y) <= lsb / 2 * 1.0000001, (k, x, y)
    assert abs(a.taun - b.taun) <= P2(30) / 2 * 1.0000001
    assert abs(a.gamn - b.gamn) <= P2(40) / 2 * 1.0000001
    assert abs(a.dtaun - b.dtaun) <= P2(30) / 2 * 1.0000001
    for k in ("prn", "fcn", "toe", "tof", "health", "age", "iode", "sys", "msg"):
        assert getattr(a, k) == getattr(b, k), (k, getattr(a, k), getattr(b, k))


# --------------------------------------------------------------------------
# 1. encode / decode round trip
# --------------------------------------------------------------------------
@pytest.mark.parametrize("sys_,msg", [("G", 1019), ("J", 1044), ("E", 1045), ("E", 1046), ("C", 1042)])
def test_kepler_roundtrip(sys_, msg):
    rng = random.Random(msg)
    for _ in range(60):
        e = random_kep(rng, sys_, msg)
        f = nav.encode(e)
        assert rtcm3.message_type(f) == msg
        assert len(rtcm3.payload_of(f)) * 8 >= nav._MSG_BITS[msg]
        assert rtcm3.Framer().feed(f) == [f]
        d = nav.decode(f, APPROX)
        assert d is not None
        _assert_kep_close(e, d)
        # re-encoding the decoded ephemeris is bit-exact
        assert nav.encode(d) == f


def test_glonass_roundtrip():
    rng = random.Random(1020)
    for _ in range(60):
        g = random_glo(rng)
        f = nav.encode(g)
        assert len(rtcm3.payload_of(f)) == 45
        d = nav.decode(f, APPROX)
        _assert_glo_close(g, d)
        assert nav.encode(d) == f


def test_week_resolution_near_boundaries():
    rng = random.Random(7)
    # approx just after a week change, ephemeris from the end of the previous week
    wk = 2318
    approx = wk * gtime.WEEK + 600.0
    for sys_, msg in (("G", 1019), ("E", 1046), ("C", 1042), ("J", 1044)):
        e = random_kep(rng, sys_, msg, approx=approx - 3000.0)
        d = nav.decode(nav.encode(e), approx)
        assert d.toe == e.toe and d.week == e.week and d.toc == e.toc, sys_
    # GLONASS near midnight Moscow / UTC
    for h in (20.9, 21.1, 23.95, 0.05):
        t = gtime.utc_to_gps(dt.datetime(2024, 6, 12)) + h * 3600.0
        g = random_glo(rng, approx=t)
        assert nav.decode(nav.encode(g), t + 200.0).toe == g.toe


def test_decode_rejects_other_and_bad():
    assert nav.decode(rtcm3.encode_1005(rtcm3.StationInfo(1, 1.0, 2.0, 3.0)), APPROX) is None
    e = random_kep(random.Random(1), "G", 1019)
    f = nav.encode(e)
    short = rtcm3.frame(rtcm3.payload_of(f)[:40])
    assert nav.decode(short, APPROX) is None


def test_pyrtcm_agrees():
    pyrtcm = pytest.importorskip("pyrtcm")
    rng = random.Random(99)
    for sys_, msg in (("G", 1019), ("J", 1044), ("E", 1045), ("E", 1046), ("C", 1042)):
        e = random_kep(rng, sys_, msg)
        m = pyrtcm.RTCMReader.parse(nav.encode(e))
        if msg == 1019:
            assert (m.DF009, m.DF076, m.DF071, m.DF093) == (e.prn % 32, e.week % 1024, e.iode, e.toe_sow)
            assert m.DF092 == pytest.approx(e.sqrta, abs=P2(19))
            assert m.DF088 * PI == pytest.approx(e.m0, abs=P2(31) * PI)
        elif msg == 1044:
            assert (m.DF429, m.DF434, m.DF442, m.DF452) == (e.prn, e.iode, e.toe_sow, e.week % 1024)
            assert m.DF441 == pytest.approx(e.sqrta, abs=P2(19))
        elif msg in (1045, 1046):
            assert (m.DF252, m.DF289, m.DF290, m.DF304) == (e.prn, e.week - 1024, e.iode, e.toe_sow)
            assert m.DF303 == pytest.approx(e.sqrta, abs=P2(19))
            assert m.DF296 == pytest.approx(e.af0, abs=P2(34))
        else:
            assert (m.DF488, m.DF489, m.DF492, m.DF505) == (e.prn, e.week, e.iode, e.toe_sow)
            assert m.DF504 == pytest.approx(e.sqrta, abs=P2(19))
            assert m.DF496 == pytest.approx(e.af0, abs=P2(33))
    g = random_glo(rng)
    m = pyrtcm.RTCMReader.parse(nav.encode(g))
    assert (m.DF038, m.DF040, m.DF110, m.DF126) == (g.prn, g.fcn + 7, g.iode, g.age)
    assert m.DF112 * 1e3 == pytest.approx(g.pos[0], abs=P2(11) * 1e3)
    assert m.DF111 * 1e3 == pytest.approx(g.vel[0], abs=P2(20) * 1e3)


# --------------------------------------------------------------------------
# 2. real RTCM streams
# --------------------------------------------------------------------------
def _decode_file(path, approx):
    frames = rtcm3.Framer().feed(open(path, "rb").read())
    out = [nav.decode(f, approx) for f in frames if rtcm3.message_type(f) in (1019, 1020)]
    assert all(e is not None for e in out)
    return out


def _check_real(ephs, approx, unhealthy=()):
    fcn = {}
    for e in ephs:
        x, y, z, dts = nav.satpos(e, e.toe)
        r = math.sqrt(x * x + y * y + z * z) / 1e3
        if e.sys == "G":
            assert 26200 < r < 26900, (e.prn, r)
            assert abs(dts) < 1e-3
        else:
            assert 25400 < r < 25600, (e.prn, r)
            assert -7 <= e.fcn <= 6
            assert fcn.setdefault(e.prn, e.fcn) == e.fcn
            assert abs(e.tof - e.toe) < 3600
        assert e.health == (63 if (e.sys, e.prn) in unhealthy else 0), (e.sys, e.prn, e.health)
        assert abs(e.toe - approx) < 4 * 3600
        # re-encoding a real message reproduces it
        assert nav.decode(nav.encode(e), approx) == e
    return fcn


def test_real_rtcm_gmsd():
    approx = gtime.utc_to_gps(dt.datetime(2012, 10, 14, 1))
    ephs = _decode_file(_data("rcvraw", "GMSD7_20121014.rtcm3"), approx)
    assert {e.sys for e in ephs} == {"G", "R"}
    fcn = _check_real(ephs, approx)
    # known GLONASS channel assignments (2012)
    assert fcn[1] == 1 and fcn[15] == 0 and fcn[16] == -1
    st = nav.NavStore()
    for e in ephs:
        st.add(e)
    assert st.fcn(1) == 1
    assert st.systems()["G"] >= 8 and st.systems()["R"] >= 6


def test_real_rtcm_testglo():
    # 1019 week (mod 1024) 538 with toe 518400 -> GPS week 1562, 2009-12-19
    approx = gtime.from_week_tow(1562, 518400.0)
    ephs = _decode_file(_data("rcvraw", "testglo.rtcm3"), approx)
    assert {e.sys for e in ephs} == {"G", "R"}
    # GPS PRN 25 (SVN 25) was set unhealthy in December 2009 before decommissioning
    _check_real(ephs, approx, unhealthy={("G", 25)})
    assert all(e.week == 1562 for e in ephs if e.sys == "G")


# --------------------------------------------------------------------------
# 3. accuracy against IGS precise orbits
# --------------------------------------------------------------------------
def _compare_sp3(store, sp3, sys_):
    pos2, clk, worst, sats = [], [], 0.0, set()
    for t, sats_t in sp3.items():
        for sat, (x, y, z, c) in sats_t.items():
            if sat[0] != sys_:
                continue
            r = store.satpos(sys_, int(sat[1:]), t)
            if r is None:
                continue
            d = math.dist(r[:3], (x, y, z))
            pos2.append(d * d)
            worst = max(worst, d)
            sats.add(sat)
            if c is not None:
                clk.append(nav.satclk(r[4], t) - c)
    return math.sqrt(sum(pos2) / len(pos2)), worst, len(pos2), len(sats), clk


def test_gps_broadcast_vs_sp3(capsys):
    ephs = navtools.read_rinex2_gps(_data("rinex", "brdc1820.10n"))
    ephs, dropped = navtools.drop_mislabeled(ephs)
    assert [(e.prn, e.iode) for e in dropped] == [(1, 90)]
    st = nav.NavStore()
    for e in ephs:
        st.add(e)
    sp3 = navtools.read_sp3(_data("sp3", "igs15904.sp3"))
    rms, worst, n, nsat, clk = _compare_sp3(st, sp3, "G")
    clk_rms = math.sqrt(sum(c * c for c in clk) / len(clk))
    clk_mean, clk_sd = statistics.mean(clk), statistics.pstdev(clk)
    with capsys.disabled():
        print(f"\nGPS brdc vs igs15904.sp3: {n} pts {nsat} sats, 3D RMS {rms:.2f} m, max {worst:.2f} m; "
              f"clock RMS {clk_rms * 1e9:.2f} ns (mean {clk_mean * 1e9:.2f}, sd {clk_sd * 1e9:.2f})")
    assert n > 2500 and nsat >= 29
    assert rms < 5.0 and worst < 15.0
    assert clk_rms < 10e-9

    # RTCM 1019 round trip of the real ephemerides keeps satpos within 1 cm
    for e in ephs[::7]:
        d = nav.decode(nav.encode(e), e.toe + 1000.0)
        for t in (e.toe - 3600.0, e.toe, e.toe + 5400.0):
            a, b = nav.satpos(e, t), nav.satpos(d, t)
            assert math.dist(a[:3], b[:3]) < 0.01
            assert abs(a[3] - b[3]) < 1e-12


def test_glonass_broadcast_vs_sp3(capsys):
    ephs = navtools.read_rinex2_glo(_data("rinex", "brdc0910.09g"))
    st = nav.NavStore()
    for e in ephs:
        st.add(e)
    sp3 = navtools.read_sp3(_data("sp3", "igl15253.sp3"))
    rms, worst, n, nsat, clk = _compare_sp3(st, sp3, "R")
    # broadcast clocks are in GLONASS time, SP3 in GPS time: remove the
    # per-epoch common offset (GLONASS-GPS time offset) before the RMS
    clk_mean = statistics.mean(clk)
    clk_sd = statistics.pstdev(clk)
    with capsys.disabled():
        print(f"\nGLONASS brdc vs igl15253.sp3: {n} pts {nsat} sats, 3D RMS {rms:.2f} m, max {worst:.2f} m; "
              f"clock offset {clk_mean * 1e9:.1f} ns, sd {clk_sd * 1e9:.2f} ns")
    assert n > 1500 and nsat >= 17
    assert rms < 15.0 and worst < 40.0
    assert clk_sd < 20e-9

    for e in ephs[::5]:
        d = nav.decode(nav.encode(e), e.toe + 600.0)
        assert d.fcn == e.fcn and d.toe == e.toe and d.iode == e.iode
        for t in (e.toe - 900.0, e.toe + 1200.0):
            a, b = nav.satpos(e, t), nav.satpos(d, t)
            assert math.dist(a[:3], b[:3]) < 0.01
            assert abs(a[3] - b[3]) < 1e-12


def test_glonass_integration_step_independent():
    """The RK4 integration (60 s steps) agrees with a much finer integration."""
    g = navtools.read_rinex2_glo(_data("rinex", "brdc0910.09g"))[0]
    t = g.toe + 1500.0
    x = list(g.pos) + list(g.vel)
    for _ in range(1500):
        x = nav._glorbit(1.0, x, g.acc)
    assert math.dist(x[:3], nav.satpos(g, t)[:3]) < 0.01


def test_bds_geo_rotation():
    """BeiDou GEO: the -5 deg tilt + earth-rotation transform keeps a geosynchronous
    orbit nearly fixed in ECEF (geometry checked exactly in test_against_rtklib_c)."""
    rng = random.Random(3)
    e = random_kep(rng, "C", 1042)
    geo = dataclasses.replace(e, prn=3, sqrta=math.sqrt(42164170.0), e=0.0005, i0=0.0,
                              omgd=-7e-9, deltan=0.0, idot=0.0, cuc=0.0, cus=0.0, crc=0.0,
                              crs=0.0, cic=0.0, cis=0.0)
    ps = [nav.satpos(geo, geo.toe + k * 900.0) for k in range(-12, 13)]
    for p in ps:
        assert 42000e3 < math.sqrt(sum(v * v for v in p[:3])) < 42300e3
        # an equatorial orbit in the BDS GEO frame is tilted by 5 deg in ECEF
        assert abs(p[2]) < 42200e3 * math.sin(math.radians(5.01))
    assert max(abs(p[2]) for p in ps) > 3000e3
    assert max(math.dist(a[:3], b[:3]) for a, b in zip(ps, ps[1:])) < 300e3
    meo = dataclasses.replace(geo, prn=10)        # same elements, no GEO transform
    assert math.dist(nav.satpos(meo, geo.toe)[:3], ps[12][:3]) > 1e6
    assert nav.is_bds_geo(1) and nav.is_bds_geo(5) and nav.is_bds_geo(59) and nav.is_bds_geo(62)
    assert not nav.is_bds_geo(6) and not nav.is_bds_geo(58)


# --------------------------------------------------------------------------
# 4. NavStore
# --------------------------------------------------------------------------
def _gps(rng, toe, iode, health=0, prn=5):
    e = random_kep(rng, "G", 1019)
    return dataclasses.replace(e, prn=prn, toe=toe, toc=toe, iode=iode, health=health)


def test_navstore_selection():
    rng = random.Random(5)
    t0 = 1_400_000_000.0
    st = nav.NavStore()
    a, b = _gps(rng, t0, 1), _gps(rng, t0 + 7200, 2)
    assert st.add(a) and st.add(b)
    assert not st.add(dataclasses.replace(a))           # duplicate
    assert st.get("G", 5, t0 + 3000) is a
    assert st.get("G", 5, t0 + 4000) is b
    assert st.get("G", 5, t0 - 7200) is a
    assert st.get("G", 5, t0 - 7300) is None             # outside MAXDTOE
    assert st.get("G", 5, t0 + 7200 + 7300) is None
    assert st.get("G", 5, t0 + 6000, iode=1) is a        # requested IODE
    assert st.get("G", 5, t0, iode=9) is None
    st.add(_gps(rng, t0 + 3600, 3, health=1))            # unhealthy is skipped
    assert st.get("G", 5, t0 + 3600).iode in (1, 2)
    assert st.get("G", 7, t0) is None
    r = st.satpos("G", 5, t0 + 10)
    assert r is not None and r[4] is a and len(r) == 5

    # Galileo: I/NAV preferred over F/NAV for the same toe, F/NAV used otherwise
    te = t0 + 600
    fnav = dataclasses.replace(random_kep(rng, "E", 1045), prn=11, toe=te, toc=te, iode=40, health=0)
    inav = dataclasses.replace(random_kep(rng, "E", 1046), prn=11, toe=te, toc=te, iode=40, health=0)
    assert st.add(fnav) and st.add(inav)
    assert st.get("E", 11, te + 100) is inav
    st2 = nav.NavStore()
    st2.add(inav)
    st2.add(fnav)
    assert st2.get("E", 11, te + 100) is inav
    assert st2.get("E", 11, te + 14000) is inav          # Galileo validity 4 h
    assert st2.get("E", 11, te + 14500) is None
    st3 = nav.NavStore()
    st3.add(fnav)
    st3.add(dataclasses.replace(inav, health=0b110000000))
    assert st3.get("E", 11, te) is fnav

    # BeiDou 6 h, GLONASS 30 min
    c = dataclasses.replace(random_kep(rng, "C", 1042), prn=20, toe=t0, toc=t0, health=0)
    st.add(c)
    assert st.get("C", 20, t0 + 21000) is c and st.get("C", 20, t0 + 22000) is None
    g = dataclasses.replace(random_glo(rng), prn=4, fcn=6, toe=t0, health=0)
    st.add(g)
    assert st.get("R", 4, t0 + 1790) is g and st.get("R", 4, t0 + 1810) is None
    assert st.fcn(4) == 6 and st.fcn(5) is None
    assert st.systems() == {"G": 1, "E": 1, "C": 1, "R": 1}
    assert len(st.all()) == 7


def test_ura_variance():
    rng = random.Random(4)
    e = random_kep(rng, "G", 1019)
    assert nav.ura_variance(dataclasses.replace(e, sva=0)) == pytest.approx(2.4 ** 2)
    assert nav.ura_variance(dataclasses.replace(e, sva=15)) == pytest.approx(6144.0 ** 2)
    assert nav.ura_variance(dataclasses.replace(e, sva=-1, ura=13.0)) == pytest.approx(13.65 ** 2)
    g = random_kep(rng, "E", 1046)
    assert nav.ura_variance(dataclasses.replace(g, sva=107)) == pytest.approx((2.0 + 7 * 0.16) ** 2)
    assert nav.ura_variance(dataclasses.replace(g, sva=255)) == pytest.approx(500.0 ** 2)
    assert nav.ura_variance(random_glo(rng)) == 25.0
    for i in range(126):
        assert nav.sisa_index(nav.sisa_value(i)) == i
    for i in range(15):
        assert nav.ura_index(nav.ura_value(i)) == i


# --------------------------------------------------------------------------
# 5. RINEX 3.04 navigation output
# --------------------------------------------------------------------------
def _sample_ephs():
    rng = random.Random(11)
    out = [random_kep(rng, s, m) for s, m in (("G", 1019), ("E", 1046), ("E", 1045),
                                              ("C", 1042), ("C", 1042), ("J", 1044))]
    out.append(random_glo(rng))
    # make them decodable (on-grid) so that the values are realistic broadcast values
    return [nav.decode(nav.encode(e), APPROX) for e in out]


def test_rinex_header_layout():
    h = nav.rinex_nav_header(leap=18, date=dt.datetime(2024, 6, 12, 10, 0, 0))
    lines = h.splitlines()
    assert lines[0] == "     3.04           N: GNSS NAV DATA    M: Mixed            RINEX VERSION / TYPE"
    assert lines[1][:20] == "Castor Inspector    " and lines[1][40:60] == "20240612 100000 UTC "
    assert lines[1][60:] == "PGM / RUN BY / DATE "
    assert lines[2] == "%6d%54s%-20s" % (18, "", "LEAP SECONDS")
    assert lines[3][60:] == "END OF HEADER       " and lines[3][:60].strip() == ""
    assert all(len(ln) == 80 for ln in lines)
    assert "LEAP SECONDS" not in nav.rinex_nav_header()


def test_rinex_record_layout_and_values():
    ephs = _sample_ephs()
    g = dataclasses.replace(ephs[0], prn=1, toc=gtime.utc_to_gps(dt.datetime(2010, 7, 1)) - 15)
    first = nav.rinex_nav_record(g).splitlines()[0]
    assert first.startswith("G01 2010 07 01 00 00 00")
    text = nav.rinex_nav_header(leap=18) + "".join(nav.rinex_nav_record(e) for e in ephs)
    for ln in text.splitlines()[4:]:
        if ln[0] != " ":
            assert len(ln) == 23 + 3 * 19 and ln[3] == " " and ln[8] == " "
        else:
            assert ln[:4] == "    " and (len(ln) - 4) % 19 == 0 and len(ln) <= 80
        for k in range(23 if ln[0] != " " else 4, len(ln), 19):
            fld = ln[k:k + 19]
            assert fld[0] == " " and fld[15] == "E" and fld[-4] == "E", fld
    recs = navtools.parse_rinex3_nav(text)
    assert [r[0] for r in recs] == [e.sys for e in ephs]
    for (sys_, prn, epoch, v), e in zip(recs, ephs):
        assert prn == e.prn

        def close(a, b):
            return abs(a - b) <= 1e-11 * max(abs(b), 1e-300) + 1e-300

        if sys_ == "R":
            utc = gtime.gps_to_datetime(e.toe - gtime.leap_seconds_gps(e.toe)).replace(tzinfo=None)
            assert epoch == utc
            assert len(v) == 15
            exp = [-e.taun, e.gamn, None, e.pos[0] / 1e3, e.vel[0] / 1e3, e.acc[0] / 1e3, e.health,
                   e.pos[1] / 1e3, e.vel[1] / 1e3, e.acc[1] / 1e3, e.fcn,
                   e.pos[2] / 1e3, e.vel[2] / 1e3, e.acc[2] / 1e3, e.age]
            tof_utc = e.tof - gtime.leap_seconds_gps(e.tof)
            assert v[2] == pytest.approx(tof_utc % gtime.WEEK)
        else:
            off = gtime.BDT_OFFSET if sys_ == "C" else 0.0
            assert epoch == gtime.gps_to_datetime(e.toc - off).replace(tzinfo=None)
            exp = [e.af0, e.af1, e.af2, e.iode, e.crs, e.deltan, e.m0, e.cuc, e.e, e.cus, e.sqrta,
                   e.toe_sow, e.cic, e.omg0, e.cis, e.i0, e.crc, e.omg, e.omgd, e.idot]
            if sys_ == "E":
                exp += [e.code, e.week, 0.0, e.ura, e.health, e.tgd[0], e.tgd[1]]
                assert e.week == int(e.toe // gtime.WEEK)       # GAL week aligned to GPS week
                assert int(v[20]) == (517 if e.msg == 1046 else 258)
            elif sys_ == "C":
                exp += [0.0, e.week, 0.0, e.ura, e.health, e.tgd[0], e.tgd[1], None, e.iodc]
                assert e.week == int((e.toe - off) // gtime.WEEK) - gtime.BDS_WEEK0
            else:
                exp += [e.code, e.week, e.flags, e.ura, e.health, e.tgd[0], e.iodc, None,
                        e.fit if sys_ == "G" else (0.0 if e.fit == 2.0 else 1.0)]
        for a, b in zip(v, exp):
            if b is not None:
                assert close(a, b), (sys_, a, b)


def test_rinex_georinex(tmp_path):
    georinex = pytest.importorskip("georinex")
    ephs = _sample_ephs()
    # georinex wants one record per system/PRN/epoch: make them distinct
    path = tmp_path / "test.24p"
    n = nav.write_rinex_nav(str(path), ephs, leap=18)
    assert n == len(ephs)
    ds = georinex.load(str(path))
    svs = set(str(s) for s in ds.sv.values)
    for e in ephs:
        assert "%s%02d" % (e.sys, e.prn) in svs
    gps = [e for e in ephs if e.sys == "G"][0]
    sv = "G%02d" % gps.prn
    sq = ds.sel(sv=sv)["sqrtA"].dropna(dim="time").values
    assert sq[0] == pytest.approx(gps.sqrta, rel=1e-11)


# --------------------------------------------------------------------------
# 6. cross-check with the RTKLIB C implementation (compiled on the fly)
# --------------------------------------------------------------------------
_RTKLIB_C = r'''
#include "rtklib.h"
int main(void) {
    char sys[4]; int prn, week, i; double v[22], rs[6], dts, var;
    while (scanf("%3s %d %d", sys, &prn, &week) == 3) {
        for (i = 0; i < 22; i++) scanf("%lf", v + i);
        if (sys[0] == 'R') {
            geph_t g = {0};
            g.sat = satno(SYS_GLO, prn);
            g.toe = gpst2time(week, v[0]);
            for (i = 0; i < 3; i++) { g.pos[i] = v[1 + i]; g.vel[i] = v[4 + i]; g.acc[i] = v[7 + i]; }
            g.taun = v[10]; g.gamn = v[11];
            geph2pos(timeadd(g.toe, v[20]), &g, rs, &dts, &var);
        } else {
            eph_t e = {0};
            int s = sys[0] == 'C' ? SYS_CMP : sys[0] == 'E' ? SYS_GAL : sys[0] == 'J' ? SYS_QZS : SYS_GPS;
            e.sat = satno(s, s == SYS_QZS ? prn + 192 : prn);
            e.toes = v[0];
            if (s == SYS_CMP) {
                e.toe = bdt2gpst(bdt2time(week, v[0])); e.toc = bdt2gpst(bdt2time(week, v[1]));
            } else {
                e.toe = gpst2time(week, v[0]); e.toc = gpst2time(week, v[1]);
            }
            e.A = v[2] * v[2]; e.e = v[3]; e.i0 = v[4]; e.OMG0 = v[5]; e.omg = v[6]; e.M0 = v[7];
            e.deln = v[8]; e.OMGd = v[9]; e.idot = v[10]; e.crc = v[11]; e.crs = v[12];
            e.cuc = v[13]; e.cus = v[14]; e.cic = v[15]; e.cis = v[16];
            e.f0 = v[17]; e.f1 = v[18]; e.f2 = v[19];
            eph2pos(timeadd(e.toe, v[20]), &e, rs, &dts, &var);
        }
        printf("%.6f %.6f %.6f %.15e\n", rs[0], rs[1], rs[2], dts);
    }
    return 0;
}
'''


@pytest.fixture(scope="module")
def rtklib_bin(tmp_path_factory):
    import shutil
    import subprocess
    src = "/home/user/tomojitakasu/rtklib/src"
    if not shutil.which("gcc") or not os.path.exists(os.path.join(src, "ephemeris.c")):
        pytest.skip("gcc or RTKLIB source not available")
    d = tmp_path_factory.mktemp("rtklib")
    (d / "t.c").write_text(_RTKLIB_C)
    files = ["ephemeris.c", "rtkcmn.c", "preceph.c", "sbas.c", "qzslex.c", "rtcm.c", "rtcm2.c",
             "rtcm3.c", "rtcm3e.c"]
    cmd = ["gcc", "-O1", "-w", "-I" + src, "-DENAGLO", "-DENAGAL", "-DENAQZS", "-DENACMP",
           str(d / "t.c")] + [os.path.join(src, f) for f in files] + ["-lm", "-lpthread", "-o", str(d / "t")]
    if subprocess.run(cmd, capture_output=True).returncode != 0:
        pytest.skip("could not build RTKLIB reference")
    return str(d / "t")


def test_against_rtklib_c(rtklib_bin):
    """Kepler (GPS, QZSS, Galileo, BeiDou MEO/IGSO/GEO) and GLONASS orbits agree
    with RTKLIB's eph2pos/geph2pos to < 1 mm and clocks to ~1e-15 s."""
    import subprocess
    rng = random.Random(2024)
    cases, lines = [], []
    for sys_, msg in (("G", 1019), ("J", 1044), ("E", 1046), ("E", 1045), ("C", 1042), ("C", 1042)):
        for _ in range(8):
            e = random_kep(rng, sys_, msg)
            if sys_ == "C":                  # this RTKLIB version knows BDS PRN 1..35 (GEO: 1..5)
                e = dataclasses.replace(e, prn=rng.choice((1, 2, 5, 8, 13, 30)))
            if sys_ == "E":                  # ... and Galileo PRN 1..30
                e = dataclasses.replace(e, prn=min(e.prn, 30))
            if sys_ == "C" and e.prn <= 5:   # realistic GEO orbit
                e = dataclasses.replace(e, sqrta=math.sqrt(42164e3), e=0.0003, i0=0.09)
            dt_ = rng.uniform(-7000, 7000)
            off = gtime.BDT_OFFSET if sys_ == "C" else 0.0
            toc_sow = (e.toc - off) - (e.week + (gtime.BDS_WEEK0 if sys_ == "C" else 0)) * gtime.WEEK
            lines.append("%s %d %d %s" % (sys_, e.prn, e.week, " ".join(repr(x) for x in (
                e.toe_sow, toc_sow, e.sqrta, e.e, e.i0, e.omg0, e.omg, e.m0, e.deltan, e.omgd,
                e.idot, e.crc, e.crs, e.cuc, e.cus, e.cic, e.cis, e.af0, e.af1, e.af2, dt_, 0.0))))
            cases.append((e, e.toe + dt_))
    for g in navtools.read_rinex2_glo(_data("rinex", "brdc0910.09g"))[:10]:
        wk, sow = gtime.week_tow(g.toe)
        dt_ = rng.uniform(-1800, 1800)
        lines.append("R %d %d %s" % (g.prn, wk, " ".join(repr(x) for x in (
            (sow,) + g.pos + g.vel + g.acc + (g.taun, g.gamn) + (0.0,) * 8 + (dt_, 0.0)))))
        cases.append((g, g.toe + dt_))
    out = subprocess.run([rtklib_bin], input="\n".join(lines) + "\n", capture_output=True,
                         text=True, check=True).stdout.split("\n")
    for (e, t), ln in zip(cases, out):
        ref = [float(x) for x in ln.split()]
        mine = nav.satpos(e, t)
        assert math.dist(mine[:3], ref[:3]) < 1e-3, (e.sys, e.prn, mine, ref)
        assert abs(mine[3] - ref[3]) < 1e-15 + 1e-13 * abs(ref[3])
