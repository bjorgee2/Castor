"""NTRIP client (rev 1 and rev 2): sourcetable browsing and stream download.

Rev 2 requests are HTTP/1.1 with ``Ntrip-Version: Ntrip/2.0`` (replies may be
chunked); rev 1 requests are ``HTTP/1.0`` and the caster answers ``ICY 200 OK``.
Both send GGA in-band for network (VRS/MAC/iMAX) mountpoints.
"""
from __future__ import annotations

import asyncio
import base64
import math
from dataclasses import dataclass, field

from castor.streams import Dechunker

from . import __version__

AGENT = f"NTRIP CastorInspector/{__version__}"


class NtripError(Exception):
    pass


@dataclass
class StreamEntry:
    mount: str
    identifier: str = ""
    format: str = ""
    format_details: str = ""
    carrier: int = 0
    nav_system: str = ""
    network: str = ""
    country: str = ""
    lat: float = math.nan
    lon: float = math.nan
    nmea: bool = False            # the caster wants GGA from the client
    solution: int = 0             # 0 single base, 1 network
    generator: str = ""
    compression: str = ""
    auth: str = ""                # N, B, D
    fee: str = ""
    bitrate: int = 0
    misc: str = ""

    def messages(self) -> dict[int, float | None]:
        """Parse ``format-details`` such as ``1004(1),1005(10),1012(1)`` -> {type: interval}."""
        out: dict[int, float | None] = {}
        for part in self.format_details.replace(";", ",").split(","):
            part = part.strip()
            if not part:
                continue
            num, _, rest = part.partition("(")
            try:
                mt = int(num)
            except ValueError:
                continue
            try:
                out[mt] = float(rest.rstrip(")")) if rest else None
            except ValueError:
                out[mt] = None
        return out


@dataclass
class Sourcetable:
    streams: list[StreamEntry] = field(default_factory=list)
    casters: list[list[str]] = field(default_factory=list)
    networks: list[list[str]] = field(default_factory=list)
    raw: str = ""


def _num(s: str, cast=float, default=None):
    try:
        return cast(s)
    except (TypeError, ValueError):
        return default


def parse_sourcetable(text: str) -> Sourcetable:
    st = Sourcetable(raw=text)
    for line in text.splitlines():
        f = line.strip().split(";")
        if f[0] == "STR" and len(f) >= 2:
            f += [""] * (19 - len(f))
            st.streams.append(StreamEntry(
                mount=f[1], identifier=f[2], format=f[3], format_details=f[4],
                carrier=_num(f[5], int, 0), nav_system=f[6], network=f[7], country=f[8],
                lat=_num(f[9], float, math.nan), lon=_num(f[10], float, math.nan),
                nmea=f[11].strip() == "1", solution=_num(f[12], int, 0), generator=f[13],
                compression=f[14], auth=f[15], fee=f[16], bitrate=_num(f[17], int, 0),
                misc=";".join(f[18:]).rstrip(";")))
        elif f[0] == "CAS":
            st.casters.append(f[1:])
        elif f[0] == "NET":
            st.networks.append(f[1:])
    return st


def _request(host: str, port: int, path: str, user: str, password: str, version: int,
             gga: str | None) -> bytes:
    path = "/" + path.lstrip("/")
    if version == 2:
        lines = [f"GET {path} HTTP/1.1", f"Host: {host}:{port}", "Ntrip-Version: Ntrip/2.0",
                 f"User-Agent: {AGENT}", "Connection: close"]
        if gga:
            lines.append(f"Ntrip-GGA: {gga.strip()}")
    else:
        lines = [f"GET {path} HTTP/1.0", f"User-Agent: {AGENT}", "Accept: */*", "Connection: close"]
    if user:
        tok = base64.b64encode(f"{user}:{password}".encode()).decode()
        lines.append(f"Authorization: Basic {tok}")
    return ("\r\n".join(lines) + "\r\n\r\n").encode()


async def _headers(reader: asyncio.StreamReader, timeout: float) -> tuple[str, dict[str, str]]:
    first = await asyncio.wait_for(reader.readline(), timeout)
    if not first:
        raise NtripError("the caster closed the connection without answering")
    status = first.decode("latin-1").strip()
    headers: dict[str, str] = {}
    if status.startswith("ICY"):
        return status, headers
    while True:
        line = await asyncio.wait_for(reader.readline(), timeout)
        if not line or line in (b"\r\n", b"\n"):
            break
        k, _, v = line.decode("latin-1").partition(":")
        headers[k.strip().lower()] = v.strip()
    return status, headers


def explain_status(status: str) -> str:
    if " 401" in status:
        return "user name or password rejected (401 Unauthorized)"
    if " 403" in status:
        return "access forbidden (403) - account not allowed on this mountpoint?"
    if " 404" in status:
        return "mountpoint not found (404)"
    if " 409" in status or " 503" in status:
        return f"caster busy or account already in use ({status})"
    return f"caster refused: {status or 'no reply'}"


async def fetch_sourcetable(host: str, port: int, user: str = "", password: str = "",
                            version: int = 2, timeout: float = 15.0) -> Sourcetable:
    reader, writer = await asyncio.wait_for(asyncio.open_connection(host, port), timeout)
    try:
        writer.write(_request(host, port, "", user, password, version, None))
        await writer.drain()
        status, headers = await _headers(reader, timeout)
        if status.startswith("SOURCETABLE") or " 200" in status:
            if "chunked" in headers.get("transfer-encoding", "").lower():
                d = Dechunker()
                body = b""
                while not d.finished:
                    data = await asyncio.wait_for(reader.read(65536), timeout)
                    if not data:
                        break
                    body += d.feed(data)
            else:
                body = b""
                while True:
                    data = await asyncio.wait_for(reader.read(65536), timeout)
                    if not data:
                        break
                    body += data
                    if b"ENDSOURCETABLE" in body:
                        break
            return parse_sourcetable(body.decode("latin-1"))
        raise NtripError(explain_status(status))
    finally:
        writer.close()


class NtripClient:
    """One NTRIP download.  ``await connect()``, then ``await read()`` until it returns b''."""

    def __init__(self, host: str, port: int, mount: str, user: str = "", password: str = "",
                 version: int = 2, timeout: float = 15.0):
        self.host, self.port, self.mount = host, int(port), mount.lstrip("/")
        self.user, self.password, self.version, self.timeout = user, password, version, timeout
        self.reader = self.writer = None
        self.dechunker: Dechunker | None = None
        self.status = ""
        self.headers: dict[str, str] = {}

    async def connect(self, gga: str | None = None) -> None:
        if not self.mount:
            raise NtripError("no mountpoint given")
        self.reader, self.writer = await asyncio.wait_for(
            asyncio.open_connection(self.host, self.port), self.timeout)
        self.writer.write(_request(self.host, self.port, self.mount, self.user, self.password,
                                   self.version, gga))
        await self.writer.drain()
        try:
            self.status, self.headers = await _headers(self.reader, self.timeout)
        except Exception:
            self.close()
            raise
        if self.status.startswith("SOURCETABLE"):
            self.close()
            raise NtripError(f"mountpoint '{self.mount}' not found (the caster sent its sourcetable)")
        if " 200" not in self.status:
            self.close()
            raise NtripError(explain_status(self.status))
        if "gnss/sourcetable" in self.headers.get("content-type", ""):
            self.close()
            raise NtripError(f"mountpoint '{self.mount}' not found (the caster sent its sourcetable)")
        if "chunked" in self.headers.get("transfer-encoding", "").lower():
            self.dechunker = Dechunker()
        if gga:
            await self.send_gga(gga)

    async def read(self, n: int = 8192) -> bytes:
        while True:
            data = await self.reader.read(n)
            if not data:
                return b""
            if self.dechunker is None:
                return data
            out = self.dechunker.feed(data)
            if out or self.dechunker.finished:
                return out

    async def send_gga(self, gga: str) -> None:
        if self.writer is None:
            return
        line = gga.strip() + "\r\n"
        self.writer.write(line.encode())
        await self.writer.drain()

    def close(self) -> None:
        if self.writer is not None:
            try:
                self.writer.close()
            except Exception:
                pass
