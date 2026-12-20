"""Inspector engine: file replay with recording, and live NTRIP through a real caster."""
import asyncio
import time
from pathlib import Path

import pytest

from castor import config as C
from castor.server import Caster
from castor_inspector.engine import Engine, RecordConfig
from castor_inspector.links import LinkConfig
from castor_inspector.ntrip import NtripClient, NtripError, fetch_sourcetable, parse_sourcetable

DATA = Path(__file__).parent / "data"


def wait_for(fn, timeout=20.0):
    end = time.time() + timeout
    while time.time() < end:
        r = fn()
        if r:
            return r
        time.sleep(0.05)
    raise AssertionError("timed out")


def test_file_replay_records_rinex(tmp_path):
    eng = Engine()
    try:
        rec = RecordConfig(directory=str(tmp_path), raw=False, rinex=True, marker="TGLO")
        eng.start_stream("base", LinkConfig(kind="file", path=str(DATA / "testglo.rtcm3"),
                                                       date="2009-12-19"), rec)
        wait_for(lambda: eng.snapshot()["sessions"]["base"]["state"] == "finished")
        snap = eng.snapshot()
        b = snap["sessions"]["base"]
        types = {m["type"]: m["count"] for m in b["messages"]}
        assert types[1004] == 186 and types[1012] == 186 and types[1005] == 19
        assert b["station"] and abs(b["station"]["lat"] - 35.87) < 0.05
        assert b["quality"]["epochs"] == 186 and b["epoch_sats"] >= 12
        assert snap["nav"].get("G", 0) >= 8 and snap["nav"].get("R", 0) >= 5
        # satellite geometry and expected satellites come from the broadcast ephemerides
        rows = {r["sid"]: r for r in b["sats"]}
        assert rows["G03"]["el"] is not None and rows["G03"]["expected"] > 0
        assert b["quality"]["completeness"] > 0.8
        assert b["spp"]["last"]["nsat"] >= 8 and b["spp"]["stats"]["horizontal"] < 3
        files = sorted(p.name for p in tmp_path.iterdir())
        assert any(f.endswith("_MO.rnx") for f in files) and any(f.endswith("_MN.rnx") for f in files)
        obs = next(tmp_path.glob("*_MO.rnx")).read_text()
        assert "TGLO" in obs and "APPROX POSITION XYZ" in obs and "-3869297.5138" in obs
        georinex = pytest.importorskip("georinex")
        ds = georinex.load(next(tmp_path.glob("*_MO.rnx")))
        assert ds.sizes["time"] == 186
        nv = georinex.load(next(tmp_path.glob("*_MN.rnx")))
        assert len(nv.sv) >= 10
    finally:
        eng.shutdown()


def test_sourcetable_parsing():
    st = parse_sourcetable(
        "SOURCETABLE 200 OK\r\n"
        "CAS;caster.example;2101;Example;Org;0;USA;45.00;-93.00;0.0.0.0;0;http://x\r\n"
        "NET;NET1;Org;B;N;http://x;;;none\r\n"
        "STR;BASE1;Farm;RTCM 3.2;1005(10),1077(1),1087(1),1230(10);2;GPS+GLO;NET1;USA;45.12;-93.45;0;0;"
        "Trimble;none;B;N;5600;misc\r\n"
        "STR;MAC;Network;RTCM 3.1;1004(1),1012(1),1014,1015(1);2;GPS+GLO;NET1;USA;45.00;-93.00;1;1;"
        "sNTRIP;none;B;N;9600;\r\n"
        "ENDSOURCETABLE\r\n")
    assert [s.mount for s in st.streams] == ["BASE1", "MAC"]
    a, m = st.streams
    assert a.messages() == {1005: 10.0, 1077: 1.0, 1087: 1.0, 1230: 10.0} and not a.nmea and a.bitrate == 5600
    assert m.nmea and m.solution == 1 and m.messages()[1014] is None
    assert len(st.casters) == 1 and len(st.networks) == 1


async def _caster_with_stream():
    cfg = C.Config(port=0, listen_host="127.0.0.1")
    cfg.users = [C.User("rover", C.hash_password("pw"))]
    cfg.mounts.append(C.Mount("TGLO", source_password=C.hash_password("src")))
    c = Caster(cfg)
    await c.start()
    r, w = await asyncio.open_connection("127.0.0.1", c.port)
    w.write(b"SOURCE src /TGLO\r\nSource-Agent: NTRIP test\r\n\r\n")
    await w.drain()
    assert b"200" in await r.readline()
    return c, w


async def _feed(w, data, chunk=600, delay=0.01):
    for k in range(0, len(data), chunk):
        w.write(data[k:k + chunk])
        await w.drain()
        await asyncio.sleep(delay)


@pytest.mark.parametrize("version", [1, 2])
async def test_ntrip_client_against_caster(version):
    c, w = await _caster_with_stream()
    try:
        st = await fetch_sourcetable("127.0.0.1", c.port, version=version)
        assert "TGLO" in [s.mount for s in st.streams]
        with pytest.raises(NtripError, match="401|password"):
            await NtripClient("127.0.0.1", c.port, "TGLO", "rover", "bad", version).connect()
        with pytest.raises(NtripError, match="not found"):
            await NtripClient("127.0.0.1", c.port, "NOPE", "rover", "pw", version).connect()

        eng = Engine()
        try:
            eng.start_stream("base", LinkConfig(kind="ntrip", host="127.0.0.1", port=c.port, mount="TGLO",
                                                user="rover", password="pw", ntrip_version=version,
                                                send_gga=True, gga_interval=1))
            await asyncio.get_running_loop().run_in_executor(
                None, wait_for, lambda: eng.snapshot()["sessions"]["base"]["state"] == "connected")
            await _feed(w, (DATA / "testglo.rtcm3").read_bytes())

            def done():
                s = eng.snapshot()["sessions"]["base"]
                return s["quality"]["epochs"] >= 150 and s
            s = await asyncio.get_running_loop().run_in_executor(None, wait_for, done)
            assert s["crc_errors"] == 0 and s["station"] is not None
            # an old recording played live: the time of week is resolved to this week, so
            # the epochs appear hours/days old
            assert abs(s["quality"]["latency"]) > 2
            assert any(i["title"] == "High latency" for i in s["issues"])
        finally:
            eng.shutdown()
    finally:
        w.close()
        await c.stop()
