"""Built-in network RTK (MAC) engine: codecs, ambiguity resolution, corrections."""
import asyncio
import base64
import itertools
import math
from pathlib import Path

import numpy as np
import pytest

from castor import config as C
from castor import rtcm3
from castor.geo import ecef_to_llh, make_gga
from castor.gnss.eph import decode_1019, encode_1019, satpos
from castor.gnss.lambda_ils import lambda_ils
from castor.gnss.mac import MacEngine, decode_1017
from castor.gnss.obs import ObsDecoder, encode_msm7
from castor.gnss.rinex import read_nav, read_obs
from castor.gnss.simulate import NetworkSim, default_network
from castor.server import Caster

DATA = Path(__file__).parent / "data"


def test_lambda_matches_brute_force():
    rng = np.random.default_rng(1)
    for _ in range(100):
        n = int(rng.integers(2, 5))
        A = rng.normal(size=(n, n))
        Q = A @ A.T * 0.05 + np.eye(n) * 0.01
        a = rng.normal(size=n) * 3
        sols, dists, ps = lambda_ils(a, Q)
        Qi = np.linalg.inv(Q)
        best = min((float((a - c) @ Qi @ (a - c)), c) for c in
                   (np.array(t) for t in itertools.product(*[range(round(v) - 3, round(v) + 4) for v in a])))
        assert np.allclose(sols[0], best[1]) and abs(dists[0] - best[0]) < 1e-6
        assert 0.0 <= ps <= 1.0


def test_1019_and_msm7_roundtrip():
    sim = NetworkSim(default_network())
    e = sim.ephs[3]
    d = decode_1019(encode_1019(e))
    for t in (e.toe - 3600, e.toe, e.toe + 5000):
        p1, p2 = satpos(e, t), satpos(d, t)
        assert math.dist(p1[:3], p2[:3]) < 0.05 and abs(p1[3] - p2[3]) < 1e-9  # field resolution
    ep = sim.epoch("MASTER", sim.tow0)
    out = ObsDecoder().feed(encode_msm7(ep))
    assert len(out) == 1 and out[0].tow == ep.tow and set(out[0].sats) == set(ep.sats)
    for p, o in ep.sats.items():
        g = out[0].sats[p]
        assert abs(g.P1 - o.P1) < 0.001 and abs(g.L1 - o.L1) < 0.001
        assert abs(g.P2 - o.P2) < 0.001 and abs(g.L2 - o.L2) < 0.001


def run_sim(duration=1800.0, step=5.0, slips=()):
    sim = NetworkSim(default_network())
    eng = MacEngine(coord_sigma=0.02)
    for e in sim.ephs:
        eng.feed_frame("MASTER", encode_1019(e))
    for s in sim.stations.values():
        eng.feed_frame(s.name, rtcm3.encode_1005(rtcm3.StationInfo(s.station_id, *s.xyz)))
    sim.slips.update(slips)
    tow = sim.tow0
    while tow < sim.tow0 + duration:
        for name in sim.stations:
            eng.feed_frame(name, encode_msm7(sim.epoch(name, tow)))
        tow += step
    return sim, eng


def truth_dd(sim, aux, p, ref, key):
    t = lambda st, s: sim.truth[(st, s, key)]  # noqa: E731
    iono = (t(aux, p)["I1"] - t("MASTER", p)["I1"]) - (t(aux, ref)["I1"] - t("MASTER", ref)["I1"])
    geo = -((t(aux, p)["T"] + t(aux, p)["orb"] - t("MASTER", p)["T"] - t("MASTER", p)["orb"])
            - (t(aux, ref)["T"] + t(aux, ref)["orb"] - t("MASTER", ref)["T"] - t("MASTER", ref)["orb"]))
    return iono, geo


def test_engine_on_simulated_network():
    """40 km baselines with ionospheric gradient, troposphere, orbit errors,
    clock jumps and a cycle slip: integers must be right and the correction
    differences must equal the true atmosphere/orbit differences."""
    sim, eng = run_sim(slips={("NORTH", 5, 302400.0 + 600)})
    for aux in ("NORTH", "EAST"):
        res = eng.result("MASTER", aux)
        assert len(res.sats) >= 8, eng.baselines
        key = round(res.tow, 1)
        sats = sorted(res.sats)
        ref = sats[0]
        a, b = sorted(("MASTER", aux))
        bl = eng.baselines[(a, b)]
        for p in sats[1:]:
            ti, tg = truth_dd(sim, aux, p, ref, key)
            assert abs((res.sats[p].iono - res.sats[ref].iono) - ti) < 0.03
            assert abs((res.sats[p].geo - res.sats[ref].geo) - tg) < 0.04
            s, sr = bl.sats[p], bl.sats[ref]
            tr = lambda st, q: sim.truth[(st, q, key)]  # noqa: E731
            assert s.nl_int - sr.nl_int == (tr(b, p)["N1"] - tr(a, p)["N1"]) - (tr(b, ref)["N1"] - tr(a, ref)["N1"])
            assert (s.nl_int - s.wl_int) - (sr.nl_int - sr.wl_int) == \
                (tr(b, p)["N2"] - tr(a, p)["N2"]) - (tr(b, ref)["N2"] - tr(a, ref)["N2"])
        # the correction differences must explain most of the true DD atmosphere
        true_rms = math.sqrt(np.mean([truth_dd(sim, aux, p, ref, key)[0] ** 2 for p in sats[1:]]))
        assert true_rms > 0.05  # the scenario really has a significant gradient


@pytest.mark.skipif(not (DATA / "07590920.05o").exists(), reason="real data not present")
@pytest.mark.parametrize("coord_error, sigma", [(False, 0.02), (True, 0.5)])
def test_engine_on_real_gsi_baseline(coord_error, sigma):
    """Real GEONET data (3.3 km, 30 s).  The RINEX header position of 3040 is
    ~18 cm off; with an honest (loose) coordinate sigma the engine must still
    end up with the right integers, which were verified independently by a
    static least-squares baseline solution."""
    eng = MacEngine(coord_sigma=sigma)
    for e in read_nav(str(DATA / "07590920.05n")):
        eng.ephs.add(e)
    xa, ea = read_obs(str(DATA / "07590920.05o"), 1)
    xb, eb = read_obs(str(DATA / "30400920.05o"), 2)
    if not coord_error:
        xb = (xb[0] + 0.1625, xb[1] + 0.0305, xb[2] - 0.0686)  # static solution
    eng.set_coordinates("S0759", xa)
    eng.set_coordinates("S3040", xb)
    bt = {round(e.tow, 1): e for e in eb}
    for e in ea:
        eng.add_epoch("S0759", e)
        if round(e.tow, 1) in bt:
            eng.add_epoch("S3040", bt[round(e.tow, 1)])
    bl = eng.baselines[("S0759", "S3040")]
    # independently determined DD integers (static solution, reference G07)
    n1 = {11: -45341840, 19: -75417490, 20: -13767777, 24: -10697171, 28: -16872439}
    n2 = {11: -35334044, 19: -58764769, 20: -10733619, 24: -8366054, 28: -13149224}
    fixed = [p for p in n1 if bl.sats[p].nl_int is not None]
    assert len(fixed) >= 4
    r = fixed[0]
    for p in fixed[1:]:
        s, sr = bl.sats[p], bl.sats[r]
        assert s.nl_int - sr.nl_int == n1[p] - n1[r]
        assert (s.nl_int - s.wl_int) - (sr.nl_int - sr.wl_int) == n2[p] - n2[r]


def test_engine_refuses_to_fix_with_bad_coordinates_claimed_good():
    """Coordinates 18 cm off but declared accurate to 5 cm: no wrong integers."""
    eng = MacEngine(coord_sigma=0.05)
    for e in read_nav(str(DATA / "07590920.05n")):
        eng.ephs.add(e)
    xa, ea = read_obs(str(DATA / "07590920.05o"), 1)
    xb, eb = read_obs(str(DATA / "30400920.05o"), 2)
    eng.set_coordinates("S0759", xa)
    eng.set_coordinates("S3040", xb)
    bt = {round(e.tow, 1): e for e in eb}
    for e in ea:
        eng.add_epoch("S0759", e)
        if round(e.tow, 1) in bt:
            eng.add_epoch("S3040", bt[round(e.tow, 1)])
    bl = eng.baselines[("S0759", "S3040")]
    n1 = {7: 0, 11: -45341840, 19: -75417490, 20: -13767777, 24: -10697171, 28: -16872439}
    fixed = [p for p in n1 if bl.sats[p].nl_int is not None]
    for p in fixed[1:]:
        assert bl.sats[p].nl_int - bl.sats[fixed[0]].nl_int == n1[p] - n1[fixed[0]]


# ---------------------------------------------------------------------------
async def test_mac_mountpoint_end_to_end():
    """Simulated bases push RTCM to the caster; a rover on the MAC mountpoint
    receives its master's observations plus 1014/1017 for its auxiliaries,
    whose values match the simulation truth."""
    sim = NetworkSim(default_network())
    cfg = C.Config(port=0, listen_host="127.0.0.1")
    cfg.users = [C.User("rover", C.hash_password("pw"))]
    for s in sim.stations.values():
        cfg.mounts.append(C.Mount(s.name, source_password=C.hash_password("src")))
    cfg.mounts.append(C.Mount("NET_MAC", kind=C.MAC, members=list(sim.stations), aux_count=2,
                              coord_sigma_m=0.02, network_id=7))
    caster = Caster(cfg)
    await caster.start()
    try:
        writers = {}
        for name in sim.stations:
            r, w = await asyncio.open_connection("127.0.0.1", caster.port)
            w.write(f"SOURCE src /{name}\r\nSource-Agent: NTRIP sim\r\n\r\n".encode())
            assert b"200" in await r.readline()
            writers[name] = w
        await asyncio.sleep(0.1)
        for s in sim.stations.values():
            w = writers[s.name]
            w.write(rtcm3.encode_1005(rtcm3.StationInfo(s.station_id, *s.xyz)))
            if s.name == "MASTER":
                for e in sim.ephs:
                    w.write(encode_1019(e))
        # rover close to the master
        rr, rw = await asyncio.open_connection("127.0.0.1", caster.port)
        auth = base64.b64encode(b"rover:pw").decode()
        rw.write(f"GET /NET_MAC HTTP/1.0\r\nUser-Agent: NTRIP test\r\nAuthorization: Basic {auth}\r\n\r\n".encode())
        rw.write(make_gga(44.55, -93.1, 300).encode())
        assert b"200" in await rr.readline()

        received = bytearray()

        async def reader():
            while True:
                data = await rr.read(65536)
                if not data:
                    return
                received.extend(data)
        rtask = asyncio.create_task(reader())
        tow = sim.tow0
        while tow < sim.tow0 + 1500:
            for name, w in writers.items():
                w.write(encode_msm7(sim.epoch(name, tow)))
                await w.drain()
            if int(tow) % 60 == 0:
                rw.write(make_gga(44.55, -93.1, 300).encode())
            await asyncio.sleep(0.003)
            tow += 5.0
        await asyncio.sleep(0.5)
        rtask.cancel()

        frames = rtcm3.Framer().feed(bytes(received))
        types = [rtcm3.message_type(f) for f in frames]
        assert 1077 in types and 1014 in types and 1017 in types
        # every rover-bound observation comes from the master only
        assert {rtcm3.station_id_of(f) for f in frames if rtcm3.message_type(f) == 1077} == {101}
        f1014 = [f for f in frames if rtcm3.message_type(f) == 1014]
        p = rtcm3.payload_of(f1014[-1])
        assert rtcm3.getbitu(p, 12, 8) == 7 and rtcm3.getbitu(p, 29, 12) == 101
        assert rtcm3.getbitu(p, 24, 5) == 2  # two auxiliaries announced
        aux_id = rtcm3.getbitu(p, 41, 12)
        aux_name = next(s.name for s in sim.stations.values() if s.station_id == aux_id)
        lat_m, lon_m, _ = ecef_to_llh(*sim.stations["MASTER"].xyz)
        lat_a, lon_a, _ = ecef_to_llh(*sim.stations[aux_name].xyz)
        assert abs(rtcm3.getbits(p, 53, 20) * 25e-6 - (lat_a - lat_m)) < 1e-4
        assert abs(rtcm3.getbits(p, 73, 21) * 25e-6 - (lon_a - lon_m)) < 1e-4

        # Compare every received 1017 against the simulator's truth.  The
        # single-epoch error of a between-satellite difference is noise of
        # ~1.2 cm (geometric, ionosphere-free) / ~0.9 cm (iono), so single
        # values are checked at ~5 sigma and the mean must be bias-free.
        msgs = [decode_1017(f) for f in frames if rtcm3.message_type(f) == 1017]
        assert msgs and len(msgs[-1]["sats"]) >= 6
        err_i, err_g = [], []
        for m in msgs:
            assert m["master"] == 101 and m["network"] == 7
            aux = next(s.name for s in sim.stations.values() if s.station_id == m["aux"])
            key = round(m["tow"], 1)
            sats = sorted(p for p, c in m["sats"].items() if c.flag == 1)
            for prn in sats[1:]:
                ti, tg = truth_dd(sim, aux, prn, sats[0], key)
                c, cr = m["sats"][prn], m["sats"][sats[0]]
                err_i.append((c.iono - cr.iono) - ti)
                err_g.append((c.geo - cr.geo) - tg)
        assert len(err_g) >= 10
        assert max(map(abs, err_i)) < 0.045 and max(map(abs, err_g)) < 0.06
        assert abs(sum(err_i) / len(err_i)) < 0.01
        assert abs(sum(err_g) / len(err_g)) < 0.01

        # independent decoder (pyrtcm) agrees with our bit layout
        pyrtcm = pytest.importorskip("pyrtcm")
        msg = pyrtcm.RTCMReader.parse(frames[types.index(1017)])
        assert msg.identity == "1017"
        msg14 = pyrtcm.RTCMReader.parse(f1014[-1])
        assert msg14.DF060 == 101 and msg14.DF061 == aux_id
        snap = caster.snapshot()
        net = next(n for n in snap["networks"] if n["name"] == "NET_MAC")
        assert net["engine"] == "built-in MAC" and len(net["baselines"]) == 3
        assert any(c["aux"] for c in snap["clients"])
        rw.close()
        for w in writers.values():
            w.close()
    finally:
        await caster.stop()
