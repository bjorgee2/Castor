"""Rover session against a simulated OEM7 receiver: relay, A/B switching, statistics."""
import asyncio
import csv

from castor import config as C
from castor import rtcm3
from castor.geo import llh_to_ecef
from castor.server import Caster
from castor_inspector.engine import Engine
from castor_inspector.links import LinkConfig
from castor_inspector.rover import ControlPoint, RoverConfig
from castor_inspector.simrover import SimRover

LAT, LON, H = 45.0, -93.0, 250.0


def base_frames(sta, lat, lon):
    x, y, z = llh_to_ecef(lat, lon, 260)
    msm = rtcm3.frame(rtcm3.BitWriter().u(1077, 12).u(sta, 12).u(0, 200).to_bytes())
    extra = rtcm3.frame(rtcm3.BitWriter().u(1015, 12).u(0, 12).u(sta, 12).u(0, 100).to_bytes()) if sta == 101 else b""
    return rtcm3.encode_1005(rtcm3.StationInfo(sta, x, y, z)) + msm + extra


async def push(port, mount, sta, lat, lon, stop):
    r, w = await asyncio.open_connection("127.0.0.1", port)
    w.write(f"SOURCE src /{mount}\r\nSource-Agent: NTRIP test\r\n\r\n".encode())
    await w.drain()
    await r.readline()
    while not stop.is_set():
        w.write(base_frames(sta, lat, lon))
        await w.drain()
        await asyncio.sleep(0.2)
    w.close()


async def test_ab_comparison(tmp_path, monkeypatch):
    cfg = C.Config(port=0, listen_host="127.0.0.1")
    cfg.users = [C.User("rover", C.hash_password("pw"))]
    for m in ("MAC", "SB"):
        cfg.mounts.append(C.Mount(m, source_password=C.hash_password("src")))
    caster = Caster(cfg)
    await caster.start()
    stop = asyncio.Event()
    pushers = [asyncio.create_task(push(caster.port, "MAC", 101, 45.1, -93.0, stop)),
               asyncio.create_task(push(caster.port, "SB", 202, 45.2, -93.1, stop))]
    sim = await SimRover(LAT, LON, H, rate=20, fix_after=0.4,
                         biases={101: (0.0, 0.0, 0.0), 202: (0.04, -0.03, 0.06)}).start()
    from castor_inspector.rover import RoverSession
    monkeypatch.setattr(RoverSession, "MIN_COMPARE", 15)         # short test run (slow CI machines give ~20-30 fixes per source)
    eng = Engine()
    try:
        def src(mount):
            return LinkConfig(kind="ntrip", host="127.0.0.1", port=caster.port, mount=mount, user="rover",
                              password="pw", send_gga=True)
        rc = RoverConfig(rover=LinkConfig(kind="tcp", host="127.0.0.1", port=sim.port), rx_port="COM1",
                         rate=20, sources=[("MAC", src("MAC")), ("Single base", src("SB"))],
                         switch_every=2.0, settle=0.3, control=ControlPoint(LAT, LON, H),
                         csv_path=str(tmp_path / "rover.csv"))
        eng.start_rover(rc)
        await asyncio.sleep(8.5)
        snap = await asyncio.get_running_loop().run_in_executor(None, eng.snapshot)
    finally:
        await asyncio.get_running_loop().run_in_executor(None, eng.stop_rover)
        eng.shutdown()
        stop.set()
        await asyncio.gather(*pushers, return_exceptions=True)
        await sim.stop()
        await caster.stop()

    assert any(c.startswith("LOG COM1 BESTPOSA ONTIME 20") for c in sim.commands)
    assert "INTERFACEMODE COM1 AUTO NOVATEL ON" in sim.commands
    assert not any(c.startswith(("SAVECONFIG", "FRESET", "RTKSOURCE")) for c in sim.commands)
    r = snap["rover"]
    assert r["state"] == "connected" and r["position"]["quality"] in ("fixed", "float")
    assert r["version"] and r["gga"]
    rows = {s["label"]: s for s in r["comparison"]["sources"]}
    mac, sb = rows["MAC"], rows["Single base"]
    for s in (mac, sb):
        assert s["n_fixed"] >= 15 and s["fix_rate"] > 0.6 and s["switches"] >= 1
        assert s["ttff_median"] is not None and s["ttff_median"] < 2.0
    assert mac["stations"] == ["101"] and sb["stations"] == ["202"]
    assert mac["network_messages"] == [1015] and sb["network_messages"] == []
    assert abs(mac["mean_e"]) < 0.01 and abs(mac["mean_u"]) < 0.015
    assert abs(sb["mean_e"] - 0.04) < 0.01 and abs(sb["mean_n"] + 0.03) < 0.01 and abs(sb["mean_u"] - 0.06) < 0.015
    assert mac["h95"] < sb["h95"]
    assert "Tighter: MAC" in r["comparison"]["verdict"]
    with open(tmp_path / "rover.csv") as f:
        rows = list(csv.DictReader(f))
    assert len(rows) > 50 and {"MAC", "Single base"} <= {x["source"] for x in rows}
