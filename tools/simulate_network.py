#!/usr/bin/env python3
"""Pretend to be a small GPS reference network: push realistic RTCM 3 data
(1005, 1019 ephemerides, MSM7 code + carrier phase with ionosphere,
troposphere, orbit errors, noise and cycle slips) for three simulated bases
to a caster, so the built-in MAC engine can be tried without hardware.

    python3 tools/simulate_network.py --password changeme --speed 10

Create three single-base mountpoints MASTER, NORTH and EAST (push source,
same source password), plus a MAC network mountpoint with those members,
before starting.  With --speed > 1 the simulated time runs faster than real
time, so the MAC baselines fix within a minute or two instead of minutes.
The simulation covers 3 hours of GPS time and then stops.
The data is synthetic; it is not a replacement for testing with real bases.
"""
import argparse
import asyncio
import os
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from castor import rtcm3  # noqa: E402
from castor.gnss.eph import encode_1019  # noqa: E402
from castor.gnss.obs import encode_msm7  # noqa: E402
from castor.gnss.simulate import NetworkSim, default_network  # noqa: E402


async def main(a):
    sim = NetworkSim(default_network())
    writers = {}
    for name in sim.stations:
        for attempt in range(30):
            try:
                r, w = await asyncio.open_connection(a.host, a.port)
                break
            except OSError:
                if attempt == 0:
                    print(f"waiting for the caster on {a.host}:{a.port} ...")
                await asyncio.sleep(2)
        else:
            print("caster not reachable")
            return
        w.write(f"SOURCE {a.password} /{a.prefix}{name}\r\nSource-Agent: NTRIP simulate_network\r\n\r\n".encode())
        await w.drain()
        reply = (await r.readline()).decode().strip()
        print(f"{a.prefix}{name}: {reply}")
        if "200" not in reply:
            return
        writers[name] = w
    tow, n = sim.tow0, 0
    start = time.monotonic()
    # the simulated broadcast ephemerides are valid for 3 hours of simulated time
    while tow < sim.tow0 + 3 * 3600:
        for s in sim.stations.values():
            w = writers[s.name]
            out = b""
            if n % 10 == 0:
                out += rtcm3.encode_1005(rtcm3.StationInfo(s.station_id, *s.xyz))
            if n % 60 == 0 and s.name == "MASTER":
                out += b"".join(encode_1019(e) for e in sim.ephs)
            out += encode_msm7(sim.epoch(s.name, tow))
            w.write(out)
            await w.drain()
        n += 1
        tow += a.interval
        if n % 60 == 0:
            print(f"simulated {n * a.interval:.0f} s")
        delay = start + n * a.interval / a.speed - time.monotonic()
        await asyncio.sleep(max(delay, 0))
    print("end of the 3 h simulation window: restart the caster and the simulator to run again")


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=2101)
    ap.add_argument("--password", default="changeme", help="source password of the three mountpoints")
    ap.add_argument("--prefix", default="", help="prefix for the mountpoint names (MASTER, NORTH, EAST)")
    ap.add_argument("--interval", type=float, default=1.0, help="epoch interval in simulated seconds")
    ap.add_argument("--speed", type=float, default=1.0, help="simulated seconds per real second")
    try:
        asyncio.run(main(ap.parse_args()))
    except KeyboardInterrupt:
        pass
