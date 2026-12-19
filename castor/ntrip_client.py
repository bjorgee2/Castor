"""Outbound NTRIP connections: pulling streams and pushing to other casters."""
from __future__ import annotations

import asyncio
import base64

from . import __version__
from .streams import Dechunker, chunk

AGENT = f"NTRIP Castor/{__version__}"


class NtripError(Exception):
    pass


def basic_auth(user: str, password: str) -> str:
    return base64.b64encode(f"{user}:{password}".encode()).decode()


async def _read_headers(reader: asyncio.StreamReader, timeout: float) -> tuple[str, dict[str, str], bytes]:
    """Read a status line + headers.  Tolerates v1 'ICY 200 OK' replies."""
    first = await asyncio.wait_for(reader.readline(), timeout)
    if not first:
        raise NtripError("connection closed before reply")
    status = first.decode("latin-1").strip()
    headers: dict[str, str] = {}
    if status.startswith("ICY"):
        return status, headers, b""
    if status.startswith("SOURCETABLE"):
        raise NtripError("mountpoint not found (caster returned its sourcetable)")
    while True:
        line = await asyncio.wait_for(reader.readline(), timeout)
        if not line or line in (b"\r\n", b"\n"):
            break
        key, _, value = line.decode("latin-1").partition(":")
        headers[key.strip().lower()] = value.strip()
    return status, headers, b""


class NtripStream:
    """A pulled NTRIP stream (client role)."""

    def __init__(self, reader, writer, dechunker: Dechunker | None):
        self.reader, self.writer, self.dechunker = reader, writer, dechunker

    async def read(self, n: int = 4096) -> bytes:
        while True:
            data = await self.reader.read(n)
            if not data:
                return b""
            if self.dechunker is None:
                return data
            out = self.dechunker.feed(data)
            if self.dechunker.finished:
                return out
            if out:
                return out

    async def send_gga(self, gga: str) -> None:
        self.writer.write(gga.encode())
        await self.writer.drain()

    def close(self) -> None:
        try:
            self.writer.close()
        except Exception:
            pass


async def open_stream(host: str, port: int, mount: str, user: str = "", password: str = "",
                      gga: str | None = None, timeout: float = 15.0) -> NtripStream:
    reader, writer = await asyncio.wait_for(asyncio.open_connection(host, port), timeout)
    lines = [f"GET /{mount.lstrip('/')} HTTP/1.1", f"Host: {host}:{port}",
             "Ntrip-Version: Ntrip/2.0", f"User-Agent: NTRIP {AGENT}", "Connection: close"]
    if user:
        lines.append(f"Authorization: Basic {basic_auth(user, password)}")
    if gga:
        lines.append(f"Ntrip-GGA: {gga.strip()}")
    writer.write(("\r\n".join(lines) + "\r\n\r\n").encode())
    await writer.drain()
    try:
        status, headers, _ = await _read_headers(reader, timeout)
    except Exception:
        writer.close()
        raise
    if " 200" not in status:
        writer.close()
        raise NtripError(f"upstream refused: {status}")
    dech = Dechunker() if "chunked" in headers.get("transfer-encoding", "").lower() else None
    stream = NtripStream(reader, writer, dech)
    if gga:
        await stream.send_gga(gga if gga.endswith("\r\n") else gga.strip() + "\r\n")
    return stream


class NtripPush:
    """Act as an NTRIP server and push data into a remote caster."""

    def __init__(self, writer, chunked: bool):
        self.writer, self.chunked = writer, chunked

    async def send(self, data: bytes) -> None:
        self.writer.write(chunk(data) if self.chunked else data)
        await asyncio.wait_for(self.writer.drain(), 30)

    def close(self) -> None:
        try:
            self.writer.close()
        except Exception:
            pass


async def open_push(host: str, port: int, mount: str, user: str, password: str,
                    timeout: float = 15.0) -> NtripPush:
    reader, writer = await asyncio.wait_for(asyncio.open_connection(host, port), timeout)
    mount = mount.lstrip("/")
    if user:  # NTRIP 2.0
        req = (f"POST /{mount} HTTP/1.1\r\nHost: {host}:{port}\r\nNtrip-Version: Ntrip/2.0\r\n"
               f"User-Agent: NTRIP {AGENT}\r\nAuthorization: Basic {basic_auth(user, password)}\r\n"
               "Transfer-Encoding: chunked\r\nConnection: close\r\n\r\n")
    else:     # NTRIP 1.0
        req = f"SOURCE {password} /{mount}\r\nSource-Agent: NTRIP {AGENT}\r\n\r\n"
    writer.write(req.encode())
    await writer.drain()
    try:
        first = await asyncio.wait_for(reader.readline(), timeout)
    except Exception:
        writer.close()
        raise
    status = first.decode("latin-1").strip()
    if "200" not in status and "OK" not in status:
        writer.close()
        raise NtripError(f"remote caster refused: {status or 'no reply'}")
    if status.startswith("HTTP"):
        while True:  # skip response headers
            line = await asyncio.wait_for(reader.readline(), timeout)
            if not line or line in (b"\r\n", b"\n"):
                break
    return NtripPush(writer, chunked=bool(user))
