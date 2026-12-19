"""Runs the asyncio caster in a background thread (used by the GUI)."""
from __future__ import annotations

import asyncio
import copy
import threading

from . import config as C
from .server import Caster


class CasterService:
    def __init__(self) -> None:
        self.loop: asyncio.AbstractEventLoop | None = None
        self.thread: threading.Thread | None = None
        self.caster: Caster | None = None

    @property
    def running(self) -> bool:
        return self.caster is not None and self.caster.server is not None

    def _ensure_loop(self) -> None:
        if self.loop is None:
            self.loop = asyncio.new_event_loop()
            self.thread = threading.Thread(target=self.loop.run_forever, daemon=True, name="caster")
            self.thread.start()

    def _call(self, coro, timeout: float = 15):
        return asyncio.run_coroutine_threadsafe(coro, self.loop).result(timeout)

    def start(self, cfg: C.Config) -> None:
        self._ensure_loop()

        async def go():
            caster = Caster(copy.deepcopy(cfg))
            await caster.start()
            return caster
        self.caster = self._call(go())

    def stop(self) -> None:
        if self.caster and self.loop:
            self._call(self.caster.stop())
        self.caster = None

    def apply(self, cfg: C.Config) -> None:
        if self.caster:
            self._call(self.caster.apply_config(copy.deepcopy(cfg)))

    def snapshot(self) -> dict | None:
        if not self.caster:
            return None

        async def snap():
            return self.caster.snapshot()
        try:
            return self._call(snap(), timeout=2)
        except Exception:
            return None

    def kick(self, client_id: int) -> None:
        if not self.caster:
            return

        async def kick():
            for c in list(self.caster.clients):
                if c.id == client_id:
                    c.close()
        self._call(kick())

    def shutdown(self) -> None:
        try:
            self.stop()
        finally:
            if self.loop:
                self.loop.call_soon_threadsafe(self.loop.stop)
