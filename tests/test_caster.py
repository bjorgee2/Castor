"""End-to-end tests: a real caster on a free port, simulated bases and rovers."""
import asyncio
import base64
import copy
import sys

import pytest

from castor import config as C
from castor import rtcm3
from castor.geo import llh_to_ecef, make_gga
from castor.server import Caster
from castor.streams import Dechunker, chunk

BASES = {"NORTH": (45.0, -93.0, 11), "SOUTH": (44.0, -93.0, 22)}


def base_frames(name: str) -> bytes:
    lat, lon, sta = BASES[name]
    x, y, z = llh_to_ecef(lat, lon, 250)
    eph = rtcm3.frame(rtcm3.BitWriter().u(1019, 12).u(0, 476).to_bytes())
    msm = rtcm3.frame(rtcm3.BitWriter().u(1077, 12).u(sta, 12).u(0, 200).to_bytes())
    return rtcm3.encode_1005(rtcm3.StationInfo(sta, x, y, z)) + msm + eph


def make_config(**extra) -> C.Config:
    cfg = C.Config(port=0, listen_host="127.0.0.1")
    cfg.users = [C.User("rover", C.hash_password("pw")),
                 C.User("limited", C.hash_password("pw"), mounts=["NORTH"])]
    for name in BASES:
        cfg.mounts.append(C.Mount(name, source_password=C.hash_password("src")))
    cfg.mounts.append(C.Mount("NET", kind=C.IMAX, members=list(BASES), switch_hysteresis_km=5))
    cfg.mounts.append(C.Mount("DEERE", kind=C.IMAX, members=list(BASES), profile=C.PROFILE_DEERE,
                              inject_1033="ANT;RX;1.0"))
    for k, v in extra.items():
        setattr(cfg, k, v)
    return cfg


def auth(user="rover", pw="pw"):
    return base64.b64encode(f"{user}:{pw}".encode()).decode()


async def source_v1(port, mount, pw="src"):
    r, w = await asyncio.open_connection("127.0.0.1", port)
    w.write(f"SOURCE {pw} /{mount}\r\nSource-Agent: NTRIP test\r\n\r\n".encode())
    await w.drain()
    return r, w, (await r.readline()).decode().strip()


async def source_v2(port, mount, pw="src"):
    r, w = await asyncio.open_connection("127.0.0.1", port)
    w.write((f"POST /{mount} HTTP/1.1\r\nNtrip-Version: Ntrip/2.0\r\nAuthorization: Basic "
             f"{base64.b64encode(f'base:{pw}'.encode()).decode()}\r\n"
             "Transfer-Encoding: chunked\r\n\r\n").encode())
    await w.drain()
    status = (await r.readline()).decode().strip()
    while (await r.readline()) not in (b"\r\n", b""):
        pass
    return r, w, status


async def rover(port, mount, v2=False, user="rover", pw="pw", gga=None):
    r, w = await asyncio.open_connection("127.0.0.1", port)
    lines = [f"GET /{mount} HTTP/1.1" if v2 else f"GET /{mount} HTTP/1.0",
             "User-Agent: NTRIP testrover", f"Authorization: Basic {auth(user, pw)}"]
    if v2:
        lines.append("Ntrip-Version: Ntrip/2.0")
    w.write(("\r\n".join(lines) + "\r\n\r\n").encode())
    if gga:
        w.write(gga.encode())
    await w.drain()
    status = (await r.readline()).decode().strip()
    if v2 and "200" in status:
        while (await r.readline()) not in (b"\r\n", b""):
            pass
    return r, w, status


async def read_frames(r, n_types, dech=None, timeout=3.0):
    fr = rtcm3.Framer()
    got = []
    loop = asyncio.get_running_loop()
    end = loop.time() + timeout
    while len(got) < n_types and loop.time() < end:
        try:
            data = await asyncio.wait_for(r.read(4096), end - loop.time())
        except asyncio.TimeoutError:
            break
        if not data:
            break
        if dech:
            data = dech.feed(data)
        got += fr.feed(data)
    return got


@pytest.fixture
async def caster():
    c = Caster(make_config())
    await c.start()
    yield c
    await c.stop()


async def test_sourcetable(caster):
    r, w = await asyncio.open_connection("127.0.0.1", caster.port)
    w.write(b"GET / HTTP/1.0\r\nUser-Agent: NTRIP x\r\n\r\n")
    data = await asyncio.wait_for(r.read(65536), 3)
    text = data.decode()
    assert text.startswith("SOURCETABLE 200 OK")
    assert "STR;NORTH;" in text and "STR;NET;" in text and text.rstrip().endswith("ENDSOURCETABLE")
    assert ";iMAX;" in text


async def test_single_base_v1_and_v2(caster):
    _, sw, status = await source_v1(caster.port, "NORTH")
    assert status == "ICY 200 OK"
    r1, w1, st1 = await rover(caster.port, "NORTH")
    r2, w2, st2 = await rover(caster.port, "NORTH", v2=True)
    assert st1 == "ICY 200 OK" and st2 == "HTTP/1.1 200 OK"
    await asyncio.sleep(0.05)
    sw.write(base_frames("NORTH"))
    await sw.drain()
    f1 = await read_frames(r1, 3)
    f2 = await read_frames(r2, 3, Dechunker())
    assert [rtcm3.message_type(f) for f in f1] == [1005, 1077, 1019]
    assert [rtcm3.message_type(f) for f in f2] == [1005, 1077, 1019]
    snap = caster.snapshot()
    north = next(s for s in snap["streams"] if s["name"] == "NORTH")
    assert north["online"] and north["station_id"] == 11 and abs(north["lat"] - 45) < 1e-6
    # a second source for the same mount is refused
    _, _, status = await source_v1(caster.port, "NORTH")
    assert status.startswith("ERROR")
    for w in (sw, w1, w2):
        w.close()


async def test_source_v2_chunked_and_auth(caster):
    _, _, bad = await source_v1(caster.port, "SOUTH", pw="wrong")
    assert bad == "ERROR - Bad Password"
    _, sw, status = await source_v2(caster.port, "SOUTH")
    assert "200" in status
    _, _, denied = await rover(caster.port, "SOUTH", pw="bad")
    assert "401" in denied
    _, _, denied = await rover(caster.port, "SOUTH", user="limited")
    assert "401" in denied
    r, w, ok = await rover(caster.port, "SOUTH")
    assert "200" in ok
    await asyncio.sleep(0.05)
    sw.write(chunk(base_frames("SOUTH")))
    await sw.drain()
    frames = await read_frames(r, 3)
    assert rtcm3.station_id_of(frames[0]) == 22
    sw.close()
    w.close()


async def test_imax_nearest_base_and_switch(caster):
    north = (await source_v1(caster.port, "NORTH"))[1]
    south = (await source_v1(caster.port, "SOUTH"))[1]
    for w, n in ((north, "NORTH"), (south, "SOUTH")):
        w.write(base_frames(n))  # announce positions via 1005
        await w.drain()
    await asyncio.sleep(0.1)
    r, w, st = await rover(caster.port, "NET", gga=make_gga(44.1, -93.0, 200))
    assert "200" in st
    await asyncio.sleep(0.1)
    for sw, n in ((north, "NORTH"), (south, "SOUTH")):
        sw.write(base_frames(n))
        await sw.drain()
    frames = await read_frames(r, 3)
    assert {rtcm3.station_id_of(f) for f in frames if rtcm3.message_type(f) == 1005} == {22}

    # drive north: just past the midpoint the hysteresis keeps SOUTH ...
    w.write(make_gga(44.52, -93.0, 200).encode())
    await w.drain()
    await asyncio.sleep(0.1)
    client = next(iter(caster.clients))
    assert client.base.name == "SOUTH"
    # ... well north of it we switch to NORTH
    w.write(make_gga(44.9, -93.0, 200).encode())
    await w.drain()
    await asyncio.sleep(0.1)
    assert client.base.name == "NORTH"
    # master goes offline -> automatic fail-over to the other base
    north.close()
    await asyncio.sleep(0.2)
    assert client.base.name == "SOUTH"
    south.close()
    w.close()


async def test_deere_profile_filters_and_injects_1033(caster):
    sw = (await source_v1(caster.port, "NORTH"))[1]
    sw.write(base_frames("NORTH"))
    await sw.drain()
    await asyncio.sleep(0.1)
    r, w, _ = await rover(caster.port, "DEERE", gga=make_gga(45.0, -93.01))
    await asyncio.sleep(0.1)
    sw.write(base_frames("NORTH"))
    await sw.drain()
    frames = await read_frames(r, 3, timeout=1.5)
    types = [rtcm3.message_type(f) for f in frames]
    assert types == [1005, 1033, 1077]  # 1019 ephemeris filtered out
    sw.close()
    w.close()


async def test_vrs_engine_relay_and_fallback():
    """VRS mount backed by an engine (another caster), plus fallback when it dies."""
    engine = Caster(make_config())
    await engine.start()
    cfg = make_config()
    cfg.mounts.append(C.Mount("VRS", kind=C.VRS, members=["SOUTH"], engine_host="127.0.0.1",
                              engine_port=engine.port, engine_mount="NORTH",
                              engine_user="rover", engine_password="pw"))
    main = Caster(cfg)
    await main.start()
    try:
        esw = (await source_v1(engine.port, "NORTH"))[1]
        r, w, st = await rover(main.port, "VRS", v2=True, gga=make_gga(44.5, -93.0))
        assert "200" in st
        await asyncio.sleep(0.3)
        esw.write(base_frames("NORTH"))
        await esw.drain()
        frames = await read_frames(r, 3, Dechunker())
        assert rtcm3.station_id_of(frames[0]) == 11  # came through the engine
        client = next(iter(main.clients))
        assert client.status.startswith("VRS engine")

        # engine dies -> rover falls back to the nearest member base
        msw = (await source_v1(main.port, "SOUTH"))[1]
        msw.write(base_frames("SOUTH"))
        await msw.drain()
        await engine.stop()
        await asyncio.sleep(0.3)
        w.write(make_gga(44.5, -93.0).encode())
        await w.drain()
        await asyncio.sleep(0.2)
        assert client.base is not None and client.base.name == "SOUTH"
        assert "fallback" in client.status
        msw.close()
        w.close()
    finally:
        await main.stop()
        await engine.stop()


async def test_outputs_tcp_server_and_external_converter(tmp_path):
    conv = tmp_path / "conv.py"
    conv.write_text("import sys\nfor b in iter(lambda: sys.stdin.buffer.read1(4096), b''):\n"
                    "    sys.stdout.buffer.write(b'NCT:' + b.hex().encode() + b'\\n'); sys.stdout.flush()\n")
    cfg = make_config()
    cfg.outputs = [
        C.Output("radio", "NORTH", kind=C.OUT_TCP_SERVER, host="127.0.0.1", port=0,
                 profile=C.PROFILE_DEERE),
    ]
    c = Caster(cfg)
    await c.start()
    try:
        out = c.outputs["radio"]
        await asyncio.sleep(0.1)
        port = out._server.sockets[0].getsockname()[1]
        rr, rw = await asyncio.open_connection("127.0.0.1", port)
        await asyncio.sleep(0.05)
        sw = (await source_v1(c.port, "NORTH"))[1]
        sw.write(base_frames("NORTH"))
        await sw.drain()
        frames = await read_frames(rr, 2)
        assert [rtcm3.message_type(f) for f in frames] == [1005, 1077]

        # switch the output to an external converter via live reconfiguration
        new = copy.deepcopy(cfg)
        new.outputs = [C.Output("radio", "NORTH", kind=C.OUT_TCP_SERVER, host="127.0.0.1", port=0,
                                encoder=C.ENC_EXTERNAL,
                                encoder_command=f"{sys.executable} -u {conv}")]
        await c.apply_config(new)
        await asyncio.sleep(0.5)
        out = c.outputs["radio"]
        port = out._server.sockets[0].getsockname()[1]
        rr, rw = await asyncio.open_connection("127.0.0.1", port)
        await asyncio.sleep(0.1)
        sw.write(base_frames("NORTH"))
        await sw.drain()
        line = await asyncio.wait_for(rr.readline(), 3)
        assert line.startswith(b"NCT:d3")
        # source connection on NORTH survived the output-only change
        assert c.streams["NORTH"].online
        sw.close()
        rw.close()
    finally:
        await c.stop()


async def test_rover_waiting_for_base_gets_assigned(caster):
    r, w, _ = await rover(caster.port, "NET", gga=make_gga(44.9, -93.0))
    await asyncio.sleep(0.1)
    client = next(iter(caster.clients))
    assert client.base is None
    sw = (await source_v1(caster.port, "NORTH"))[1]
    sw.write(base_frames("NORTH"))
    await sw.drain()
    await asyncio.sleep(2.5)
    assert client.base is not None and client.base.name == "NORTH"
    sw.close()
    w.close()


async def test_plain_http_clients_get_http_replies(caster):
    r, w = await asyncio.open_connection("127.0.0.1", caster.port)
    w.write(b"GET / HTTP/1.1\r\nUser-Agent: curl/8\r\n\r\n")
    data = await asyncio.wait_for(r.read(65536), 3)
    assert data.startswith(b"HTTP/1.1 200 OK") and b"STR;NORTH;" in data
    r, w = await asyncio.open_connection("127.0.0.1", caster.port)
    w.write(f"GET /NORTH HTTP/1.1\r\nUser-Agent: curl/8\r\nAuthorization: Basic {auth()}\r\n\r\n".encode())
    assert (await asyncio.wait_for(r.readline(), 3)).startswith(b"HTTP/1.0 200 OK")
    w.close()
