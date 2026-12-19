"""MSM -> legacy 1004/1012 conversion."""
import asyncio
import base64
import math
import os
import random

import pytest

from castor import config as C
from castor import rtcm3
from castor.gnss.consts import LAM1, LAM2
from castor.gnss.obs import _decode_1004, _decode_msm, encode_msm7, msm_ext_indicator, ObsDecoder
from castor.gnss.simulate import NetworkSim, default_network
from castor.legacy import GLO_MOD, LegacyConverter, glo_lam, lock_indicator
from castor.server import Caster
from castor.geo import make_gga

DATA = os.path.join(os.path.dirname(__file__), "data")


# ---------------------------------------------------------------------------
# helpers
# ---------------------------------------------------------------------------
def encode_msm(mt, station, epoch, sats, ext=None, multi=False):
    """Generic MSM4/MSM7 encoder: sats = {sv: {sig: (P_m, L_m, lock_ms, cnr)}}."""
    kind = mt % 10
    RMS = 299792.458
    svs = sorted(sats)
    sigs = sorted({g for s in svs for g in sats[s]})
    w = rtcm3.BitWriter()
    w.u(mt, 12).u(station, 12).u(epoch, 30).u(int(multi), 1).u(0, 3).u(0, 7).u(0, 2).u(0, 2).u(0, 1).u(0, 3)
    for i in range(1, 65):
        w.u(int(i in svs), 1)
    for i in range(1, 33):
        w.u(int(i in sigs), 1)
    cells = []
    for s in svs:
        for g in sigs:
            w.u(int(g in sats[s]), 1)
            if g in sats[s]:
                cells.append((s, g, sats[s][g]))
    rough = {}
    for s in svs:
        ms = next(iter(sats[s].values()))[0] / RMS
        ri, rm = int(ms), round((ms - int(ms)) * 1024)
        if rm == 1024:
            ri, rm = ri + 1, 0
        rough[s] = (ri, rm)
    for s in svs:
        w.u(rough[s][0], 8)
    if kind == 7:
        for s in svs:
            w.u((ext or {}).get(s, 15), 4)
    for s in svs:
        w.u(rough[s][1], 10)
    if kind == 7:
        for s in svs:
            w.s(0, 14)

    def r(s):
        return rough[s][0] + rough[s][1] / 1024
    psc, csc, pb, cb = (2 ** -24, 2 ** -29, 15, 22) if kind == 4 else (2 ** -29, 2 ** -31, 20, 24)
    for s, g, (P, L, lk, cn) in cells:
        w.s(round((P / RMS - r(s)) / psc), pb)
    for s, g, (P, L, lk, cn) in cells:
        w.s(-(1 << (cb - 1)) if math.isnan(L) else round((L / RMS - r(s)) / csc), cb)
    for s, g, (P, L, lk, cn) in cells:
        if kind == 4:
            w.u(0 if lk < 32 else min(15, int(math.log2(lk)) - 4), 4)
        else:
            w.u(min(1023, msm_ext_indicator(int(lk))), 10)
    for s, g, (P, L, lk, cn) in cells:
        w.u(0, 1)
    for s, g, (P, L, lk, cn) in cells:
        if kind == 4:
            w.u(int(cn), 6)
        else:
            w.u(round(cn / 0.0625), 10)
    if kind == 7:
        for _ in cells:
            w.s(0, 15)
    return rtcm3.frame(w.to_bytes())


def encode_1020(slot, fcn):
    w = rtcm3.BitWriter()
    w.u(1020, 12).u(slot, 6).u(fcn + 7, 5).u(0, 360 - 23)
    return rtcm3.frame(w.to_bytes())


def decode_1012(frame):
    p = rtcm3.payload_of(frame)
    b = [12]

    def u(n):
        v = rtcm3.getbitu(p, b[0], n); b[0] += n; return v

    def s(n):
        v = rtcm3.getbits(p, b[0], n); b[0] += n; return v
    out = {"station": u(12), "tod": u(27), "sync": u(1)}
    n = u(5); u(4)
    sats = {}
    for _ in range(n):
        slot, c1, f = u(6), u(1), u(5) - 7
        pr1, ppr1, lk1, amb, cn1, c2, pr21, ppr2, lk2, cn2 = u(25), s(20), u(7), u(7), u(8), u(2), s(14), s(20), u(7), u(8)
        P1 = pr1 * 0.02 + amb * GLO_MOD
        sats[slot] = dict(fcn=f, code1=c1, code2=c2, P1=P1, L1=P1 + ppr1 * 0.0005, P2=P1 + pr21 * 0.02,
                          L2=P1 + ppr2 * 0.0005, lock1=lk1, lock2=lk2, cnr1=cn1 * 0.25, cnr2=cn2 * 0.25)
    out["sats"] = sats
    return out


def run(conv, frames, now=0.0):
    out = []
    for f in frames:
        b, a = conv.feed(f, now)
        out += b + [f] + a
    return out


# ---------------------------------------------------------------------------
def test_lock_indicator_inverse():
    from castor.gnss.obs import lock_1004_ms
    for t in range(0, 1200):
        ind = lock_indicator(t * 1000)
        assert lock_1004_ms(ind) <= t * 1000
        if ind < 127:
            assert lock_1004_ms(ind + 1) > t * 1000


def test_gps_msm7_to_1004_matches_input():
    """Simulated GPS epochs with ionosphere, noise and cycle slips: the 1004s
    carry the same code, the same carrier phase up to a constant whole number
    of cycles per lock arc, and a lock time that restarts at every slip."""
    sim = NetworkSim(default_network())
    first = sorted(sim.epoch("MASTER", sim.tow0).sats)[:3]
    sim = NetworkSim(default_network())
    sim.slips = {("MASTER", p, sim.tow0 + 150) for p in first}
    conv = LegacyConverter()
    offsets = {}
    n_slips = 0
    for i in range(400):
        tow = sim.tow0 + i
        msm = encode_msm7(sim.epoch("MASTER", tow))
        _, _, _, ref = _decode_msm(rtcm3.payload_of(msm), 1077)
        before, after = conv.feed(msm, 0.0)
        assert not before and len(after) == 1 and rtcm3.message_type(after[0]) == 1004
        sta, t1004, sync, got = _decode_1004(rtcm3.payload_of(after[0]))
        assert sta == 101 and abs(t1004 - tow) < 1e-9 and not sync
        assert set(got) == set(ref)
        for prn, o in got.items():
            r = ref[prn]
            assert abs(o.P1 - r.P1) < 0.011 and abs(o.P2 - r.P2) < 0.022
            k1, k2 = o.L1 - r.L1, o.L2 - r.L2
            assert abs(k1 - round(k1)) < 0.01 and abs(k2 - round(k2)) < 0.01
            prev = offsets.get(prn)
            if prev and o.lock1 >= prev[2]:     # continuous lock: same integer shift
                assert round(k1) == prev[0] and round(k2) == prev[1]
            elif prev:
                n_slips += 1
                assert o.lock1 <= r.lock1
            offsets[prn] = (round(k1), round(k2), o.lock1)
            assert o.lock1 <= r.lock1 + 1 and o.code1 == "1C" and o.code2 == "2W"
    assert n_slips >= len(first)   # the injected slips must show up


def test_phase_far_from_code_is_wrapped():
    """MSM phase up to ~1 km from the code still fits the +/-262 m legacy field."""
    conv = LegacyConverter()
    P = 21_000_123.456
    for i, off in enumerate((800.0, 800.3)):
        sats = {5: {2: (P + i, P + i + off, 5000 + i * 1000, 45), 10: (P + i + 2, P + i + off - 1, 5000 + i * 1000, 40)}}
        _, after = conv.feed(encode_msm(1077, 3, 100000 + i * 1000, sats), 0.0)
        _, _, _, got = _decode_1004(rtcm3.payload_of(after[0]))
        o = got[5]
        d1 = o.L1 * LAM1 - (P + i + off)
        d2 = o.L2 * LAM2 - (P + i + off - 1)
        assert abs(d1 / LAM1 - round(d1 / LAM1)) < 0.01 and abs(d2 / LAM2 - round(d2 / LAM2)) < 0.01
        assert abs(o.L1 * LAM1 - o.P1) < 262
        if i == 0:
            k = round(d1 / LAM1)
        else:
            assert round(d1 / LAM1) == k   # same shift on the next epoch


@pytest.mark.parametrize("mt", [1084, 1087])
def test_glonass_msm_to_1012(mt):
    """GLONASS: channel numbers from MSM7 or 1020; unknown channel -> satellite left out."""
    conv = LegacyConverter()
    rnd = random.Random(3)
    fcns = {1: 1, 2: -4, 9: -2, 17: 4}
    sats, truth = {}, {}
    for slot, fcn in fcns.items():
        l1, l2 = glo_lam(fcn)
        P = rnd.uniform(19.1e6, 24.5e6)
        L1 = P + 3.1 + 7 * l1
        L2 = P + 5.2 - 4 * l2
        sats[slot] = {2: (P, L1, 70000, 44), 9: (P + 1.7, L2, 70000, 39)}
        truth[slot] = (P, L1, P + 1.7, L2)
    epoch = (3 << 27) | 45_000_000
    gps = encode_msm(1077, 7, 302400000, {12: {2: (22e6, 22e6 + 1, 1000, 45), 10: (22e6 + 2, 22e6, 1000, 40)}}, multi=True)
    ext = {s: f + 7 for s, f in fcns.items()} if mt == 1087 else None
    if mt == 1084:   # MSM4 carries no channel number: only slots 1 and 9 come from 1020
        for slot in (1, 9):
            conv.feed(encode_1020(slot, fcns[slot]), 0.0)
    glo = encode_msm(mt, 7, epoch, sats, ext)
    out = run(conv, [gps, glo])
    types = [rtcm3.message_type(f) for f in out]
    assert types == [1077, mt, 1004, 1012]
    assert rtcm3.getbitu(rtcm3.payload_of(out[2]), 54, 1) == 1      # 1004: 1012 follows
    d = decode_1012(out[3])
    assert d["station"] == 7 and d["tod"] == 45_000_000 and d["sync"] == 0
    expect = set(fcns) if mt == 1087 else {1, 9}
    assert set(d["sats"]) == expect
    if mt == 1084:
        assert conv.skipped_no_fcn == {2, 17}
    for slot in expect:
        g, (P1, L1, P2, L2) = d["sats"][slot], truth[slot]
        l1, l2 = glo_lam(fcns[slot])
        assert g["fcn"] == fcns[slot] and g["code1"] == 0 and g["code2"] == 1
        tol = 0.011 if mt == 1087 else 0.05
        assert abs(g["P1"] - P1) < tol and abs(g["P2"] - P2) < tol
        for got, want, lam in ((g["L1"], L1, l1), (g["L2"], L2, l2)):
            k = (got - want) / lam
            assert abs(k - round(k)) < 0.01
        assert lock_indicator(64000) <= g["lock1"] <= lock_indicator(70000)
    pyrtcm = pytest.importorskip("pyrtcm")
    m = pyrtcm.RTCMReader.parse(out[3])
    assert m.identity == "1012" and m.DF035 == len(expect)
    assert m.DF040_01 == fcns[min(expect)] + 7
    m4 = pyrtcm.RTCMReader.parse(out[2])
    assert m4.identity == "1004" and m4.DF009_01 == 12 and m4.DF005 == 1


def test_auto_mode_leaves_native_legacy_alone():
    sim = NetworkSim(default_network())
    ep = sim.epoch("MASTER", sim.tow0)
    conv = LegacyConverter()
    native = rtcm3.frame(rtcm3.BitWriter().u(1004, 12).u(101, 12).u(0, 30).u(1, 1).u(0, 5).u(0, 4).to_bytes())
    out = run(conv, [native, encode_msm7(ep)], now=10.0)
    assert [rtcm3.message_type(f) for f in out] == [1004, 1077]       # nothing added
    out = run(conv, [encode_msm7(sim.epoch("MASTER", sim.tow0 + 1))], now=100.0)
    assert [rtcm3.message_type(f) for f in out] == [1077, 1004]       # native stopped: convert


def test_real_gps_data_through_msm():
    """Real GSI observations (code-carrier offsets, real noise) -> MSM7 -> 1004."""
    from castor.gnss.rinex import read_obs
    _, eps = read_obs(os.path.join(DATA, "07590920.05o"))
    conv = LegacyConverter()
    shift = {}
    checked = 0
    for ep in eps[:600]:
        for prn, o in ep.sats.items():   # a receiver keeps phase near the code: do the same
            if o.dual:
                if prn not in shift or o.slip:
                    shift[prn] = (round(o.L1 - o.P1 / LAM1) - 1000, round(o.L2 - o.P2 / LAM2) + 2000)
                o.L1 -= shift[prn][0]
                o.L2 -= shift[prn][1]
        ep.sats = {p: o for p, o in ep.sats.items() if o.dual}
        if not ep.sats:
            continue
        ep.station_id = 759
        for o in ep.sats.values():
            o.code1, o.code2 = "1C", "2W"
        _, after = conv.feed(encode_msm7(ep), 0.0)
        _, _, _, got = _decode_1004(rtcm3.payload_of(after[0]))
        for prn, o in ep.sats.items():
            g = got[prn]
            assert abs(g.P1 - o.P1) < 0.011 and abs(g.P2 - o.P2) < 0.022
            k1 = g.L1 - o.L1
            assert abs(k1 - round(k1)) < 0.01 and abs(g.L1 * LAM1 - g.P1) < 262
            checked += 1
    assert checked > 800


def test_obs_decoder_ignores_converted_1004():
    """The MAC engine's decoder must not see the same epoch twice."""
    sim = NetworkSim(default_network())
    conv = LegacyConverter()
    dec = ObsDecoder()
    epochs = []
    for i in range(5):
        for f in run(conv, [encode_msm7(sim.epoch("MASTER", sim.tow0 + i))]):
            epochs += dec.feed(f)
    assert [round(e.tow - sim.tow0) for e in epochs] == [0, 1, 2, 3, 4]


async def test_caster_legacy_conversion_end_to_end():
    """A base sending only MSM7; a rover on the legacy profile gets 1004 (and
    no MSM), a rover with 'pass everything' gets both."""
    sim = NetworkSim(default_network())
    cfg = C.Config(port=0, listen_host="127.0.0.1")
    cfg.users = [C.User("rover", C.hash_password("pw"))]
    cfg.mounts = [C.Mount("BASE", source_password=C.hash_password("src"), legacy_obs=True),
                  C.Mount("OLD", kind=C.IMAX, members=["BASE"], profile=C.PROFILE_LEGACY)]
    caster = Caster(cfg)
    await caster.start()
    try:
        r, w = await asyncio.open_connection("127.0.0.1", caster.port)
        w.write(b"SOURCE src /BASE\r\nSource-Agent: NTRIP test\r\n\r\n")
        assert b"200" in await r.readline()
        sta = sim.stations["MASTER"]
        w.write(rtcm3.encode_1005(rtcm3.StationInfo(sta.station_id, *sta.xyz)))
        await w.drain()
        await asyncio.sleep(0.2)
        auth = base64.b64encode(b"rover:pw").decode()
        rovers = {}
        for mnt in ("OLD", "BASE"):
            rr, rw = await asyncio.open_connection("127.0.0.1", caster.port)
            rw.write(f"GET /{mnt} HTTP/1.0\r\nUser-Agent: NTRIP test\r\nAuthorization: Basic {auth}\r\n\r\n".encode())
            rw.write(make_gga(44.5, -93.2, 300).encode())
            assert b"200" in await rr.readline()
            rovers[mnt] = (rr, rw)
        await asyncio.sleep(0.2)
        sta = sim.stations["MASTER"]
        for i in range(5):
            w.write(rtcm3.encode_1005(rtcm3.StationInfo(sta.station_id, *sta.xyz)))
            msm = encode_msm7(sim.epoch("MASTER", sim.tow0 + i))
            w.write(msm[:20])            # split a frame across writes
            await w.drain()
            await asyncio.sleep(0.02)
            w.write(msm[20:])
            await w.drain()
            await asyncio.sleep(0.05)
        await asyncio.sleep(0.3)
        got = {}
        for mnt, (rr, rw) in rovers.items():
            data = b""
            try:
                while True:
                    data += await asyncio.wait_for(rr.read(65536), 0.3)
            except asyncio.TimeoutError:
                pass
            got[mnt] = [rtcm3.message_type(f) for f in rtcm3.Framer().feed(data.split(b"\r\n\r\n", 1)[-1])]
            rw.close()
        assert got["OLD"].count(1004) == 5 and 1077 not in got["OLD"] and 1005 in got["OLD"]
        assert got["BASE"].count(1004) == 5 and got["BASE"].count(1077) == 5
        snap = next(s for s in caster.snapshot()["streams"] if s["name"] == "BASE")
        assert snap["converted"] == {1004: 5} and 1004 not in snap["messages"]
        assert "1004(" in caster.sourcetable()
        w.close()
    finally:
        await caster.stop()


def test_nct_format_rejected():
    cfg = C.Config()
    cfg.mounts = [C.Mount("B", source_password="x", format="NCT")]
    assert any("NCT" in p for p in cfg.validate())


def test_values_against_independent_decoder():
    """pyrtcm decodes both the source MSM and our 1004/1012: code equal within
    quantisation, phase equal up to whole cycles, GLONASS channel kept."""
    pyrtcm = pytest.importorskip("pyrtcm")
    CL = 299792458.0

    def msm_cells(frame):
        _, sd, cells = pyrtcm.parse_msm(pyrtcm.RTCMReader.parse(frame))
        rough = {x["PRN"]: x["DF397"] + x["DF398"] for x in sd}
        return {(int(c["CELLPRN"]), c["CELLSIG"]): ((rough[c["CELLPRN"]] + c["DF405"]) * CL * 1e-3,
                                                    (rough[c["CELLPRN"]] + c["DF406"]) * CL * 1e-3)
                for c in cells}
    conv = LegacyConverter()
    sim = NetworkSim(default_network())
    msm = encode_msm7(sim.epoch("MASTER", sim.tow0 + 5))
    ref = msm_cells(msm)
    m = pyrtcm.RTCMReader.parse(run(conv, [msm])[1])
    for i in range(1, m.DF006 + 1):
        g = lambda k: getattr(m, f"{k}_{i:02d}")  # noqa: E731
        prn = g("DF009")
        P1 = g("DF011") + g("DF014") * 299792.458
        for (P, L), lam, Pq, Lq in ((ref[(prn, "1C")], LAM1, P1, P1 + g("DF012")),
                                    (ref[(prn, "2W")], LAM2, P1 + g("DF017"), P1 + g("DF018"))):
            assert abs(Pq - P) < 0.021
            k = (Lq - L) / lam
            assert abs(k - round(k)) < 0.012
    fcns = {1: 1, 2: -4, 9: -2}
    rnd = random.Random(1)
    sats = {}
    for s, f in fcns.items():
        P = rnd.uniform(19e6, 24e6)
        l1, l2 = glo_lam(f)
        sats[s] = {2: (P, P + 2 + 9 * l1, 70000, 44), 9: (P + 1.5, P + 3 - 5 * l2, 70000, 39)}
    msm = encode_msm(1087, 7, (2 << 27) | 1234000, sats, {s: f + 7 for s, f in fcns.items()})
    ref = msm_cells(msm)
    m = pyrtcm.RTCMReader.parse(run(conv, [msm])[1])
    assert m.DF034 == 1234000 and m.DF035 == 3
    for i in range(1, 4):
        g = lambda k: getattr(m, f"{k}_{i:02d}")  # noqa: E731
        s, f = g("DF038"), g("DF040") - 7
        assert f == fcns[s]
        l1, l2 = glo_lam(f)
        P1 = g("DF041") + g("DF044") * GLO_MOD
        for (P, L), lam, Pq, Lq in ((ref[(s, "1C")], l1, P1, P1 + g("DF042")),
                                    (ref[(s, "2P")], l2, P1 + g("DF047"), P1 + g("DF048"))):
            assert abs(Pq - P) < 0.021
            k = (Lq - L) / lam
            assert abs(k - round(k)) < 0.012
