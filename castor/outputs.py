"""Active correction outputs (serial radio, TCP, push to another caster).

These are how corrections are *sent* to equipment that is not an NTRIP
client, e.g. a radio modem next to a John Deere StarFire base/receiver.

Encoders
--------
``rtcm3``     forward the (profile-filtered) RTCM 3 frames.
``external``  pipe the RTCM 3 frames through a converter program and send its
              stdout.  This is the hook for proprietary formats such as
              Deere's NCT, whose specification is not public: any
              translator that reads RTCM 3 on stdin and writes the target
              format on stdout can be plugged in here.
"""
from __future__ import annotations

import asyncio
import logging
import os
import shlex
import threading
import time

from . import config as C
from .ntrip_client import open_push
from .streams import FrameFilter, QueueSink, Stream

log = logging.getLogger("castor")


class OutputRunner(QueueSink):
    def __init__(self, cfg: C.Output, stream: Stream):
        filt = FrameFilter(C.allowed_messages(cfg.profile, cfg.custom_messages))
        super().__init__(filt, maxsize=256)
        self.cfg = cfg
        self.stream = stream
        self.status = "starting"
        self.bytes_out = 0
        self.task: asyncio.Task | None = None
        self.proc: asyncio.subprocess.Process | None = None
        self._tcp_clients: set[asyncio.StreamWriter] = set()
        self._server: asyncio.base_events.Server | None = None
        self._serial = None

    def on_overflow(self) -> None:
        # Outputs never give up: drop the backlog and continue.
        while not self.queue.empty():
            self.queue.get_nowait()
        self.overflowed = False
        log.warning("[output %s] sink too slow, dropped backlog", self.cfg.name)

    # ------------------------------------------------------------------
    def start(self) -> None:
        self.stream.subscribe(self)
        self.task = asyncio.get_running_loop().create_task(self._run(), name=f"out-{self.cfg.name}")

    async def stop(self) -> None:
        self.stream.unsubscribe(self)
        if self.task:
            self.task.cancel()
            try:
                await self.task
            except (asyncio.CancelledError, Exception):
                pass
        await self._cleanup()

    async def _cleanup(self) -> None:
        if self.proc and self.proc.returncode is None:
            self.proc.kill()
        self.proc = None
        if self._server:
            self._server.close()
            self._server = None
        for w in list(self._tcp_clients):
            w.close()
        self._tcp_clients.clear()
        if self._serial is not None:
            try:
                self._serial.close()
            except Exception:
                pass
            self._serial = None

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
                log.warning("[output %s] %s (retry in %.0fs)", self.cfg.name, exc, delay)
            await self._cleanup()
            await asyncio.sleep(delay)
            delay = min(delay * 2, 30.0)

    # ------------------------------------------------------------------
    async def _open_sink(self):
        """Return an async ``send(bytes)`` callable for the configured target."""
        o = self.cfg
        if o.kind == C.OUT_SERIAL:
            import serial

            port = serial.Serial(o.serial_port, o.baudrate, write_timeout=5)
            self._serial = port
            lock = threading.Lock()
            loop = asyncio.get_running_loop()

            def write(data):
                with lock:
                    port.write(data)

            async def send(data: bytes) -> None:
                await loop.run_in_executor(None, write, data)
            self.status = f"open {o.serial_port}@{o.baudrate}"
            return send
        if o.kind == C.OUT_TCP_CLIENT:
            reader, writer = await asyncio.wait_for(asyncio.open_connection(o.host, o.port), 15)
            self.status = f"connected to {o.host}:{o.port}"

            async def send(data: bytes) -> None:
                if writer.is_closing():
                    raise ConnectionError("TCP peer closed")
                writer.write(data)
                await asyncio.wait_for(writer.drain(), 30)
            return send
        if o.kind == C.OUT_TCP_SERVER:
            async def on_client(reader, writer):
                self._tcp_clients.add(writer)
                log.info("[output %s] TCP client %s", o.name, writer.get_extra_info("peername"))
                try:
                    while await reader.read(1024):
                        pass
                finally:
                    self._tcp_clients.discard(writer)
            self._server = await asyncio.start_server(on_client, o.host or "0.0.0.0", o.port)
            self.status = f"listening on {o.host or '0.0.0.0'}:{o.port}"

            async def send(data: bytes) -> None:
                for w in list(self._tcp_clients):
                    if w.transport.get_write_buffer_size() > 256 * 1024:
                        w.close()
                        self._tcp_clients.discard(w)
                        continue
                    w.write(data)
            return send
        if o.kind == C.OUT_NTRIP_PUSH:
            push = await open_push(o.host, o.port, o.remote_mount, o.remote_user, o.remote_password)
            self.status = f"pushing to {o.host}:{o.port}/{o.remote_mount}"
            return push.send
        raise ValueError(f"unknown output kind {o.kind}")

    async def _once(self) -> None:
        send = await self._open_sink()
        while not self.queue.empty():  # don't send stale corrections
            self.queue.get_nowait()
        if self.cfg.encoder == C.ENC_EXTERNAL:
            await self._run_external(send)
        else:
            while True:
                data = await self.queue.get()
                await send(data)
                self.bytes_out += len(data)

    async def _run_external(self, send) -> None:
        args = shlex.split(self.cfg.encoder_command, posix=os.name != "nt")
        if os.name == "nt":   # non-POSIX mode keeps backslashes but also the quotes
            args = [a[1:-1] if len(a) > 1 and a[0] == a[-1] == '"' else a for a in args]
        self.proc = await asyncio.create_subprocess_exec(
            *args, stdin=asyncio.subprocess.PIPE, stdout=asyncio.subprocess.PIPE,
            stderr=asyncio.subprocess.PIPE)
        proc = self.proc
        log.info("[output %s] converter started: %s (pid %s)", self.cfg.name, args[0], proc.pid)

        async def feed():
            while True:
                data = await self.queue.get()
                proc.stdin.write(data)
                await proc.stdin.drain()

        async def drain_out():
            while True:
                data = await proc.stdout.read(4096)
                if not data:
                    raise ConnectionError(f"converter exited ({await proc.wait()})")
                await send(data)
                self.bytes_out += len(data)

        async def drain_err():
            async for line in proc.stderr:
                log.info("[output %s] converter: %s", self.cfg.name, line.decode(errors="replace").rstrip())

        tasks = [asyncio.create_task(c) for c in (feed(), drain_out(), drain_err())]
        try:
            done, _ = await asyncio.wait(tasks[:2], return_when=asyncio.FIRST_EXCEPTION)
            for t in done:
                t.result()
        finally:
            for t in tasks:
                t.cancel()

    def snapshot(self) -> dict:
        return {"name": self.cfg.name, "mount": self.cfg.mount, "kind": self.cfg.kind,
                "status": self.status, "bytes_out": self.bytes_out,
                "encoder": self.cfg.encoder, "profile": self.cfg.profile,
                "source_online": self.stream.online, "time": time.time()}
