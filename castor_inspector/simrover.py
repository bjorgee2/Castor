"""A pretend NovAtel OEM7 rover on a TCP port, for demos and tests (no real GNSS).

It answers commands with ``<OK``, logs BESTPOSA/RTKPOSA/GPGGA (plus VERSIONA,
REFSTATIONA, RXSTATUSA when asked), and "solves" RTK from the RTCM it receives:
SINGLE without corrections, NARROW_FLOAT for a few seconds after the base
station changes, then NARROW_INT.  The fixed position is the true position plus
a bias that depends on the base station id (``biases``) and centimetre noise -
so an A/B comparison has something to find.
"""
from __future__ import annotations

import asyncio
import math
import random
import time

from castor import rtcm3
from castor.geo import llh_to_ecef, make_gga

from .novatel import crc32


def _log(name: str, body: str, week: int = 2400, sec: float = 0.0) -> bytes:
    hdr = f"{name},COM1,0,80.0,FINESTEERING,{week},{sec:.3f},02000000,c5a1,16809"
    text = f"{hdr};{body}"
    return f"#{text}*{crc32(text.encode()):08x}\r\n".encode()


class SimRover:
    def __init__(self, lat=45.0, lon=-93.0, h=250.0, rate=1.0, fix_after=2.0,
                 biases: dict[int, tuple[float, float, float]] | None = None, seed=1):
        self.lat, self.lon, self.h = lat, lon, h
        self.rate, self.fix_after = rate, fix_after
        self.biases = biases or {}
        self.rnd = random.Random(seed)
        self.server = None
        self.port = 0
        self.commands: list[str] = []
        self.station: int | None = None
        self.station_since = 0.0
        self.last_corr = 0.0
        self.base_xyz = None
        self.corr_bytes = 0

    async def start(self, host="127.0.0.1", port=0):
        self.server = await asyncio.start_server(self._client, host, port)
        self.port = self.server.sockets[0].getsockname()[1]
        return self

    async def stop(self):
        if self.server:
            self.server.close()
            await self.server.wait_closed()

    async def _client(self, reader, writer):
        framer = rtcm3.Framer()
        logs = {"BESTPOSA", "GPGGA"}
        out = asyncio.create_task(self._output(writer, logs))
        line = bytearray()
        try:
            while True:
                data = await reader.read(4096)
                if not data:
                    break
                self.corr_bytes += len(data)
                for fr in framer.feed(data):
                    self._on_rtcm(fr)
                for b in data:
                    if b in (10, 13):
                        if line:
                            cmd = line.decode("latin-1", "replace").strip()
                            line.clear()
                            if cmd and cmd[0].isalpha() and cmd.isprintable():
                                self.commands.append(cmd)
                                await self._command(cmd, writer, logs)
                    elif 32 <= b < 127 and len(line) < 200:
                        line.append(b)
                    else:
                        line.clear()
        except (ConnectionError, asyncio.CancelledError):
            pass
        finally:
            out.cancel()
            writer.close()

    def _on_rtcm(self, fr: bytes) -> None:
        mt = rtcm3.message_type(fr)
        if not (mt in (1005, 1006) or 1001 <= mt <= 1012 or 1071 <= mt <= 1137):
            return                     # only station-identified observation / position messages
        sid = rtcm3.station_id_of(fr)
        if sid is None:
            return
        now = time.time()
        if sid != self.station:
            self.station, self.station_since = sid, now
        self.last_corr = now
        if rtcm3.message_type(fr) in (1005, 1006):
            i = rtcm3.decode_1005_1006(fr)
            self.base_xyz = (i.x, i.y, i.z)

    async def _command(self, cmd: str, writer, logs: set) -> None:
        writer.write(b"<OK\r\n[COM1]")
        parts = cmd.upper().split()
        if parts[0] == "LOG" and len(parts) >= 3:
            name = parts[2] if len(parts) > 2 and parts[1] in ("COM1", "COM2", "THISPORT", "USB1", "ICOM1") \
                else parts[1]
            if "ONCE" in parts or "ONCHANGED" in parts:
                writer.write(self._once(name))
            else:
                logs.add(name)
        await writer.drain()

    def _once(self, name: str) -> bytes:
        if name == "VERSIONA":
            return _log("VERSIONA", '1,GPSCARD,"FFNRNNCBES1","DMHE12345678","OEM7720-1.01",'
                                    '"OM7MR0810RN0000","OM7BR0001RBG000","2022/Jan/01","00:00:00"')
        if name == "RXSTATUSA":
            return _log("RXSTATUSA", "00000000,4,00000000,00000000,00000000,00000000,00000000,00000000,"
                                     "00000000,00000000,00000000,00000000,00000000,00000000,00000000,"
                                     "00000000,00000000,00000000")
        if name == "REFSTATIONA" and self.base_xyz:
            x, y, z = self.base_xyz
            return _log("REFSTATIONA", f'00000000,{x:.3f},{y:.3f},{z:.3f},0,RTCMV3,"{self.station}"')
        return b""

    def solution(self):
        now = time.time()
        corr = now - self.last_corr < 5 and self.station is not None
        if not corr:
            typ, noise, bias, age = "SINGLE", 1.0, (0.0, 0.0, 0.0), 0.0
        elif now - self.station_since < self.fix_after:
            typ, noise, bias, age = "NARROW_FLOAT", 0.15, (0.0, 0.0, 0.0), now - self.last_corr + 0.5
        else:
            typ, noise, bias, age = "NARROW_INT", 0.01, self.biases.get(self.station, (0.0, 0.0, 0.0)), \
                now - self.last_corr + 0.5
        e = bias[0] + self.rnd.gauss(0, noise)
        n = bias[1] + self.rnd.gauss(0, noise)
        u = bias[2] + self.rnd.gauss(0, noise * 1.5)
        lat = self.lat + n / 111320.0
        lon = self.lon + e / (111320.0 * math.cos(math.radians(self.lat)))
        return typ, lat, lon, self.h + u, noise, age

    async def _output(self, writer, logs: set) -> None:
        und = -28.5
        try:
            while True:
                await asyncio.sleep(1.0 / self.rate)
                typ, lat, lon, h, sig, age = self.solution()
                sec = time.time() % 604800
                stn = f'"{self.station}"' if typ != "SINGLE" else '"0"'
                body = (f"SOL_COMPUTED,{typ},{lat:.11f},{lon:.11f},{h - und:.4f},{und:.4f},WGS84,"
                        f"{sig:.4f},{sig:.4f},{sig * 1.5:.4f},{stn},{age:.3f},0.000,24,20,20,18,0,33,30,33")
                if "BESTPOSA" in logs:
                    writer.write(_log("BESTPOSA", body, sec=sec))
                if "RTKPOSA" in logs and typ != "SINGLE":
                    writer.write(_log("RTKPOSA", body, sec=sec))
                if "GPGGA" in logs:
                    q = {"SINGLE": 1, "NARROW_FLOAT": 5, "NARROW_INT": 4}[typ]
                    g = make_gga(lat, lon, h - und, time.strftime("%H%M%S.00", time.gmtime()))
                    f = g.split(",")
                    f[6] = str(q)
                    body_g = ",".join(f).split("*")[0]
                    cs = 0
                    for ch in body_g[1:]:
                        cs ^= ord(ch)
                    writer.write(f"{body_g}*{cs:02X}\r\n".encode())
                await writer.drain()
        except (ConnectionError, asyncio.CancelledError):
            pass


def true_xyz(sim: SimRover):
    return llh_to_ecef(sim.lat, sim.lon, sim.h)

