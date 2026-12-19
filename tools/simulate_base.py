#!/usr/bin/env python3
"""Pretend to be a base station: push RTCM 3 (1005 + dummy MSM7) to a caster.

    python3 tools/simulate_base.py --mount BASE1 --password changeme --lat 44.5 --lon -93.2

Useful to try the caster, network mountpoints and outputs without hardware.
The observation messages are placeholders, not real GNSS data.
"""
import argparse
import asyncio
import base64
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from castor import rtcm3  # noqa: E402
from castor.geo import llh_to_ecef  # noqa: E402


async def main(a):
    r, w = await asyncio.open_connection(a.host, a.port)
    if a.ntrip2:
        cred = base64.b64encode(f"{a.user}:{a.password}".encode()).decode()
        w.write((f"POST /{a.mount} HTTP/1.1\r\nHost: {a.host}\r\nNtrip-Version: Ntrip/2.0\r\n"
                 f"Authorization: Basic {cred}\r\nUser-Agent: NTRIP simulate_base\r\n\r\n").encode())
    else:
        w.write(f"SOURCE {a.password} /{a.mount}\r\nSource-Agent: NTRIP simulate_base\r\n\r\n".encode())
    await w.drain()
    reply = (await r.readline()).decode().strip()
    print("caster:", reply)
    if "200" not in reply:
        return
    x, y, z = llh_to_ecef(a.lat, a.lon, a.height)
    sta = rtcm3.encode_1005(rtcm3.StationInfo(a.station, x, y, z, gps=True, glonass=True, galileo=True))
    n = 0
    while True:
        msm = rtcm3.frame(rtcm3.BitWriter().u(1077, 12).u(a.station, 12).u(n % 2**30, 30).u(0, 400).to_bytes())
        w.write((sta if n % 5 == 0 else b"") + msm)
        await w.drain()
        n += 1
        await asyncio.sleep(1)


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=2101)
    ap.add_argument("--mount", default="BASE1")
    ap.add_argument("--password", default="changeme")
    ap.add_argument("--user", default="base")
    ap.add_argument("--ntrip2", action="store_true")
    ap.add_argument("--station", type=int, default=1)
    ap.add_argument("--lat", type=float, default=44.5)
    ap.add_argument("--lon", type=float, default=-93.2)
    ap.add_argument("--height", type=float, default=300.0)
    try:
        asyncio.run(main(ap.parse_args()))
    except KeyboardInterrupt:
        pass
