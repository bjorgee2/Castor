"""Pulled base-station sources: another caster, a raw TCP port or a serial port."""
from __future__ import annotations

import asyncio
import logging
import threading

from . import config as C
from .geo import make_gga
from .ntrip_client import open_stream
from .streams import Stream

log = logging.getLogger("castor")


class PullSource:
    """Keeps a single-base stream fed, reconnecting forever with back-off."""

    def __init__(self, mount: C.Mount, stream: Stream):
        self.mount = mount
        self.stream = stream
        self.task: asyncio.Task | None = None
        self.status = "starting"
        self._serial = None

    def start(self) -> None:
        self.task = asyncio.get_running_loop().create_task(self._run(), name=f"pull-{self.mount.name}")

    async def stop(self) -> None:
        if self._serial is not None:
            try:
                self._serial.close()
            except Exception:
                pass
        if self.task:
            self.task.cancel()
            try:
                await self.task
            except (asyncio.CancelledError, Exception):
                pass
        self.stream.set_offline("stopped")

    async def _run(self) -> None:
        delay = 1.0
        while True:
            try:
                await self._once()
                delay = 1.0
            except asyncio.CancelledError:
                raise
            except Exception as exc:
                self.status = f"error: {exc}"
                log.warning("[%s] source: %s (retry in %.0fs)", self.mount.name, exc, delay)
            self.stream.set_offline("disconnected")
            await asyncio.sleep(delay)
            delay = min(delay * 2, 30.0)

    async def _once(self) -> None:
        m = self.mount
        if m.source == C.SRC_NTRIP:
            gga = make_gga(m.latitude, m.longitude, m.height) if (m.latitude or m.longitude) else None
            up = await open_stream(m.host, m.port, m.remote_mount, m.remote_user, m.remote_password, gga)
            self.status = "connected"
            self.stream.set_online(f"ntrip://{m.host}:{m.port}/{m.remote_mount}")
            try:
                last_gga = asyncio.get_running_loop().time()
                while True:
                    data = await asyncio.wait_for(up.read(), 60)
                    if not data:
                        raise ConnectionError("upstream closed")
                    self.stream.feed(data)
                    now = asyncio.get_running_loop().time()
                    if gga and now - last_gga > 10:
                        await up.send_gga(gga)
                        last_gga = now
            finally:
                up.close()
        elif m.source == C.SRC_TCP:
            reader, writer = await asyncio.wait_for(asyncio.open_connection(m.host, m.port), 15)
            self.status = "connected"
            self.stream.set_online(f"tcp://{m.host}:{m.port}")
            try:
                while True:
                    data = await asyncio.wait_for(reader.read(4096), 60)
                    if not data:
                        raise ConnectionError("TCP source closed")
                    self.stream.feed(data)
            finally:
                writer.close()
        elif m.source == C.SRC_SERIAL:
            await self._serial_loop()
        else:
            raise ValueError(f"unknown source {m.source}")

    async def _serial_loop(self) -> None:
        import serial  # pyserial

        m = self.mount
        loop = asyncio.get_running_loop()
        port = serial.Serial(m.serial_port, m.baudrate, timeout=1)
        self._serial = port
        done = loop.create_future()
        self.status = "connected"
        self.stream.set_online(f"serial:{m.serial_port}@{m.baudrate}")

        def reader():
            try:
                while port.is_open:
                    data = port.read(4096)
                    if data:
                        loop.call_soon_threadsafe(self.stream.feed, data)
            except Exception as exc:
                loop.call_soon_threadsafe(lambda e=exc: done.done() or done.set_exception(e))
                return
            loop.call_soon_threadsafe(lambda: done.done() or done.set_result(None))

        threading.Thread(target=reader, daemon=True, name=f"serial-{m.name}").start()
        try:
            await done
        finally:
            port.close()
            self._serial = None
