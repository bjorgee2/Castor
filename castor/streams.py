"""Correction streams (one per single-base mountpoint) and their subscribers."""
from __future__ import annotations

import asyncio
import logging
import time
from collections import Counter, deque

from . import rtcm3
from .geo import ecef_to_llh
from .legacy import LegacyConverter

log = logging.getLogger("castor")


class Subscriber:
    """Anything that wants data from a :class:`Stream`."""

    #: "raw" = byte-for-byte relay; "frames" = only complete RTCM frames
    mode = "raw"

    def deliver(self, stream: "Stream", raw: bytes, frames: list[bytes]) -> None:
        raise NotImplementedError

    def stream_state(self, stream: "Stream", online: bool) -> None:
        """Called when the stream's base goes on/off line or is removed."""


class Stream:
    """Fan-out hub for one reference station."""

    def __init__(self, name: str, lat: float = 0.0, lon: float = 0.0, height: float = 0.0,
                 legacy: bool = False):
        self.name = name
        # optional MSM -> 1004/1012 conversion for older receivers
        self.converter: LegacyConverter | None = LegacyConverter() if legacy else None
        self.cfg_lat, self.cfg_lon, self.cfg_height = lat, lon, height
        self.framer = rtcm3.Framer()
        self.subscribers: set[Subscriber] = set()
        self.online = False
        self.source_desc = ""
        self.source_agent = ""
        self.connected_at = 0.0
        self.last_data = 0.0
        self.bytes_in = 0
        self.message_counts: Counter[int] = Counter()
        self.station: rtcm3.StationInfo | None = None
        self.station_llh: tuple[float, float, float] | None = None
        self.has_1033 = False
        self._rate_window: deque[tuple[float, int]] = deque()
        self.closed = False

    # ------------------------------------------------------------------
    @property
    def position(self) -> tuple[float, float] | None:
        """Best known (lat, lon) of the base: from 1005/1006, else configured."""
        if self.station_llh:
            return self.station_llh[0], self.station_llh[1]
        if self.cfg_lat or self.cfg_lon:
            return self.cfg_lat, self.cfg_lon
        return None

    @property
    def rate_bps(self) -> float:
        now = time.monotonic()
        while self._rate_window and now - self._rate_window[0][0] > 10:
            self._rate_window.popleft()
        return sum(n for _, n in self._rate_window) * 8 / 10.0

    # ------------------------------------------------------------------
    def set_online(self, desc: str, agent: str = "") -> None:
        self.online = True
        self.source_desc = desc
        self.source_agent = agent
        self.connected_at = time.time()
        self.framer = rtcm3.Framer()
        if self.converter:
            self.converter = LegacyConverter()
        log.info("[%s] source online: %s %s", self.name, desc, agent)
        for sub in list(self.subscribers):
            sub.stream_state(self, True)

    def set_offline(self, reason: str = "") -> None:
        if not self.online:
            return
        self.online = False
        log.info("[%s] source offline %s", self.name, reason)
        for sub in list(self.subscribers):
            sub.stream_state(self, False)

    def close(self) -> None:
        self.closed = True
        self.online = False
        for sub in list(self.subscribers):
            sub.stream_state(self, False)
        self.subscribers.clear()

    def feed(self, data: bytes) -> None:
        if not data:
            return
        now = time.monotonic()
        self.bytes_in += len(data)
        self.last_data = time.time()
        self._rate_window.append((now, len(data)))
        frames = self.framer.feed(data)
        for f in frames:
            mt = rtcm3.message_type(f)
            self.message_counts[mt] += 1
            if mt in (1005, 1006):
                info = rtcm3.decode_1005_1006(f)
                if info and (info.x or info.y or info.z):
                    self.station = info
                    self.station_llh = ecef_to_llh(info.x, info.y, info.z)
            elif mt == 1033:
                self.has_1033 = True
        if self.converter:
            # insert the converted legacy frames right after the epoch they belong to;
            # the relayed bytes are then the re-framed stream
            out: list[bytes] = []
            for f in frames:
                before, after = self.converter.feed(f)
                out += before
                out.append(f)
                out += after
            frames = out
            data = b"".join(out)
            if not data:
                return
        for sub in list(self.subscribers):
            try:
                sub.deliver(self, data, frames)
            except Exception:  # never let one subscriber break the stream
                log.exception("[%s] subscriber failed", self.name)
                self.subscribers.discard(sub)

    def subscribe(self, sub: Subscriber) -> None:
        self.subscribers.add(sub)

    def unsubscribe(self, sub: Subscriber) -> None:
        self.subscribers.discard(sub)

    def snapshot(self) -> dict:
        pos = self.position
        return {
            "name": self.name,
            "online": self.online,
            "source": self.source_desc,
            "agent": self.source_agent,
            "connected_at": self.connected_at,
            "last_data": self.last_data,
            "bytes_in": self.bytes_in,
            "rate_bps": self.rate_bps,
            "station_id": self.station.station_id if self.station else None,
            "lat": pos[0] if pos else None,
            "lon": pos[1] if pos else None,
            "position_from": "RTCM 1005/1006" if self.station_llh else ("config" if pos else ""),
            "messages": dict(sorted(self.message_counts.items())),
            "converted": dict(sorted(self.converter.counts.items())) if self.converter else {},
            "glonass_no_channel": sorted(self.converter.skipped_no_fcn) if self.converter else [],
            "frames": self.framer.frames,
            "crc_errors": self.framer.crc_errors,
            "subscribers": len(self.subscribers),
        }


class FrameFilter:
    """Applies a mountpoint/output message profile to RTCM frames."""

    def __init__(self, allowed: set[int] | None, inject_1033: str = ""):
        self.allowed = allowed
        parts = (inject_1033.split(";") + ["", "", ""])[:3] if inject_1033 else None
        self.descriptor = parts  # antenna; receiver; firmware

    @property
    def passthrough(self) -> bool:
        return self.allowed is None and self.descriptor is None

    def apply(self, stream: Stream | None, frames: list[bytes]) -> bytes:
        out = bytearray()
        for f in frames:
            mt = rtcm3.message_type(f)
            if self.allowed is not None and mt not in self.allowed:
                continue
            out += f
            if self.descriptor and mt in (1005, 1006) and not (stream and stream.has_1033):
                sta = rtcm3.station_id_of(f) or 0
                ant, rx, fw = self.descriptor
                out += rtcm3.encode_1033(sta, antenna=ant.strip(), receiver=rx.strip(),
                                         firmware=fw.strip())
        return bytes(out)


def chunk(data: bytes) -> bytes:
    """HTTP/1.1 chunked transfer encoding of one chunk."""
    return b"%X\r\n%s\r\n" % (len(data), data)


class Dechunker:
    """Incremental HTTP/1.1 chunked transfer decoder."""

    def __init__(self) -> None:
        self.buf = bytearray()
        self.remaining = 0  # bytes left in current chunk (+2 for CRLF handled)
        self.state = "size"
        self.finished = False

    def feed(self, data: bytes) -> bytes:
        self.buf += data
        out = bytearray()
        while True:
            if self.state == "size":
                idx = self.buf.find(b"\r\n")
                if idx < 0:
                    if len(self.buf) > 64:
                        raise ValueError("bad chunk header")
                    break
                line = bytes(self.buf[:idx]).split(b";")[0].strip()
                del self.buf[:idx + 2]
                if not line:
                    continue
                self.remaining = int(line, 16)
                if self.remaining == 0:
                    self.finished = True
                    break
                self.state = "data"
            elif self.state == "data":
                if not self.buf:
                    break
                take = min(self.remaining, len(self.buf))
                out += self.buf[:take]
                del self.buf[:take]
                self.remaining -= take
                if self.remaining == 0:
                    self.state = "crlf"
            elif self.state == "crlf":
                if len(self.buf) < 2:
                    break
                del self.buf[:2]
                self.state = "size"
        return bytes(out)


class QueueSink(Subscriber):
    """A subscriber that queues bytes for an asyncio writer task."""

    def __init__(self, filt: FrameFilter | None = None, maxsize: int = 512):
        self.filter = filt or FrameFilter(None)
        self.queue: asyncio.Queue[bytes | None] = asyncio.Queue(maxsize=maxsize)
        self.overflowed = False
        self.bytes_out = 0
        self.mode = "raw" if self.filter.passthrough else "frames"

    def push(self, data: bytes) -> None:
        if not data or self.overflowed:
            return
        try:
            self.queue.put_nowait(data)
        except asyncio.QueueFull:
            self.overflowed = True
            self.on_overflow()

    def on_overflow(self) -> None:
        pass

    def deliver(self, stream: Stream, raw: bytes, frames: list[bytes]) -> None:
        if self.mode == "raw":
            self.push(raw)
        else:
            self.push(self.filter.apply(stream, frames))
