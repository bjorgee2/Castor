"""Byte links the inspector reads RTCM from (and writes to, for a rover).

Every link has ``await open()``, ``await read() -> bytes`` (b'' = closed),
``await write(data)`` and ``close()``.  ``describe()`` gives a one-line label.
"""
from __future__ import annotations

import asyncio
import os
from dataclasses import dataclass

from .ntrip import NtripClient


@dataclass
class LinkConfig:
    kind: str = "ntrip"            # ntrip, tcp, serial, file
    host: str = ""
    port: int = 2101
    mount: str = ""
    user: str = ""
    password: str = ""
    ntrip_version: int = 2
    send_gga: bool = False         # send a GGA (network mountpoints need it)
    gga_interval: float = 10.0
    gga_lat: str = ""              # position for the GGA; empty = the station's own position
    gga_lon: str = ""
    gga_height: str = ""
    device: str = ""               # serial port, e.g. COM3 or /dev/ttyUSB0
    baud: int = 115200
    path: str = ""                 # file to replay
    speed: float = 0.0             # file replay: 0 = as fast as possible, 1 = real time, 10 = 10x
    date: str = ""                 # file replay: day of the recording (YYYY-MM-DD); RTCM carries no
                                   # full date, empty = the file's modification time

    def describe(self) -> str:
        if self.kind == "ntrip":
            return f"NTRIP {self.host}:{self.port}/{self.mount}"
        if self.kind == "tcp":
            return f"TCP {self.host}:{self.port}"
        if self.kind == "serial":
            return f"Serial {self.device} @ {self.baud}"
        if self.kind == "file":
            return f"File {os.path.basename(self.path)}"
        return self.kind

    def to_dict(self) -> dict:
        return dict(self.__dict__)

    @classmethod
    def from_dict(cls, d: dict) -> "LinkConfig":
        known = {k: v for k, v in (d or {}).items() if k in cls.__dataclass_fields__}
        return cls(**known)


class Link:
    paced = False                  # the engine sleeps between epochs (file replay)

    def __init__(self, cfg: LinkConfig):
        self.cfg = cfg

    async def open(self, gga: str | None = None) -> None:
        raise NotImplementedError

    async def read(self) -> bytes:
        raise NotImplementedError

    async def write(self, data: bytes) -> None:
        pass

    async def send_gga(self, gga: str) -> None:
        pass

    def close(self) -> None:
        pass

    def describe(self) -> str:
        return self.cfg.describe()


class NtripLink(Link):
    async def open(self, gga: str | None = None) -> None:
        c = self.cfg
        self.client = NtripClient(c.host, c.port, c.mount, c.user, c.password, c.ntrip_version)
        await self.client.connect(gga if c.send_gga else None)

    async def read(self) -> bytes:
        return await self.client.read()

    async def write(self, data: bytes) -> None:
        if self.client.writer is not None:
            self.client.writer.write(data)
            await self.client.writer.drain()

    async def send_gga(self, gga: str) -> None:
        await self.client.send_gga(gga)

    def close(self) -> None:
        self.client.close()


class TcpLink(Link):
    async def open(self, gga: str | None = None) -> None:
        self.reader, self.writer = await asyncio.wait_for(
            asyncio.open_connection(self.cfg.host, self.cfg.port), 15)

    async def read(self) -> bytes:
        return await self.reader.read(8192)

    async def write(self, data: bytes) -> None:
        self.writer.write(data)
        await self.writer.drain()

    async def send_gga(self, gga: str) -> None:
        await self.write(gga.strip().encode() + b"\r\n")

    def close(self) -> None:
        try:
            self.writer.close()
        except Exception:
            pass


class SerialLink(Link):
    """pyserial port; blocking reads run in a worker thread."""

    async def open(self, gga: str | None = None) -> None:
        import serial  # pyserial
        loop = asyncio.get_running_loop()
        self.ser = await loop.run_in_executor(
            None, lambda: serial.Serial(self.cfg.device, self.cfg.baud, timeout=0.2))
        self._closed = False

    async def read(self) -> bytes:
        loop = asyncio.get_running_loop()
        while not self._closed:
            data = await loop.run_in_executor(None, self._read_some)
            if data:
                return data
        return b""

    def _read_some(self) -> bytes:
        try:
            n = self.ser.in_waiting
            return self.ser.read(max(1, min(n, 8192)))
        except Exception:
            self._closed = True
            return b""

    async def write(self, data: bytes) -> None:
        loop = asyncio.get_running_loop()
        await loop.run_in_executor(None, self.ser.write, data)

    async def send_gga(self, gga: str) -> None:
        await self.write(gga.strip().encode() + b"\r\n")

    def close(self) -> None:
        self._closed = True
        try:
            self.ser.close()
        except Exception:
            pass


class FileLink(Link):
    """Replays a recorded RTCM file."""

    def __init__(self, cfg: LinkConfig):
        super().__init__(cfg)
        self.paced = cfg.speed > 0

    async def open(self, gga: str | None = None) -> None:
        self.f = open(self.cfg.path, "rb")
        self.size = os.path.getsize(self.cfg.path)

    async def read(self) -> bytes:
        data = self.f.read(4096)
        if not self.paced:
            await asyncio.sleep(0)            # stay responsive
        return data

    @property
    def progress(self) -> float:
        try:
            return self.f.tell() / self.size if self.size else 1.0
        except Exception:
            return 1.0

    def close(self) -> None:
        try:
            self.f.close()
        except Exception:
            pass


def make_link(cfg: LinkConfig) -> Link:
    return {"ntrip": NtripLink, "tcp": TcpLink, "serial": SerialLink, "file": FileLink}[cfg.kind](cfg)


def serial_ports() -> list[tuple[str, str]]:
    """(device, description) of the serial ports on this computer."""
    try:
        from serial.tools import list_ports
        return [(p.device, p.description or p.device) for p in list_ports.comports()]
    except Exception:
        return []
