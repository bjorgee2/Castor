"""The NTRIP caster: protocol handling (NTRIP 1.0 and 2.0), mountpoints,
network RTK sessions (iMAX / MAC / VRS) and live reconfiguration."""
from __future__ import annotations

import asyncio
import base64
import itertools
import logging
import time
from dataclasses import asdict
from email.utils import formatdate

from . import __version__
from . import config as C
from . import rtcm3
from .geo import Fix, distance_km, find_ggas
from .macnet import MacNetwork
from .ntrip_client import open_stream
from .outputs import OutputRunner
from .sources import PullSource
from .streams import Dechunker, FrameFilter, QueueSink, Stream, chunk

log = logging.getLogger("castor")
SERVER = f"NTRIP Castor/{__version__}"
_ids = itertools.count(1)


# ---------------------------------------------------------------------------
# Network RTK
# ---------------------------------------------------------------------------
class NetworkMount:
    """A network mountpoint built from several single-base streams.

    Built-in behaviour (no processing engine configured), all modes:
        each rover is served by the *nearest online member base* to the
        position in its GGA ("individualised master").  The master is kept
        until it goes offline, the rover leaves ``max_distance_km`` or another
        base is closer by more than ``switch_hysteresis_km``; switches happen
        on RTCM frame boundaries.  This is iMAX's station-selection logic.

    With a processing engine (``engine_host``) - recommended for MAC and VRS:
        every rover gets its own upstream connection to the engine (Leica
        Spider, Trimble Pivot, GNSMART, Alberding, an RTKLIB-based server ...)
        which receives the rover's GGA and returns the computed MAC
        (1014-1017) or VRS stream.  If the engine is unreachable the caster
        falls back to the nearest base so rovers keep working.
    """

    def __init__(self, cfg: C.Mount, caster: "Caster"):
        self.cfg = cfg
        self.caster = caster
        self.mac: MacNetwork | None = None
        if cfg.kind == C.MAC and not cfg.engine_host:
            self.mac = MacNetwork(cfg, caster)

    def members(self) -> list[Stream]:
        out = []
        for name in self.cfg.members:
            st = self.caster.streams.get(name)
            if st is not None:
                out.append(st)
        return out

    def ranked(self, fix: Fix) -> list[tuple[float, Stream]]:
        ranked = []
        for st in self.members():
            pos = st.position
            if not st.online or pos is None:
                continue
            ranked.append((distance_km(fix.lat, fix.lon, pos[0], pos[1]), st))
        ranked.sort(key=lambda t: t[0])
        return ranked

    def choose(self, fix: Fix, current: Stream | None) -> tuple[Stream | None, float | None]:
        ranked = self.ranked(fix)
        if not ranked:
            return None, None
        limit = self.cfg.max_distance_km
        best_d, best = ranked[0]
        if limit and best_d > limit:
            return None, best_d
        if current is not None:
            cur = next(((d, s) for d, s in ranked if s is current), None)
            if cur is not None:
                cur_d = cur[0]
                within = not limit or cur_d <= limit
                if within and cur_d - best_d <= self.cfg.switch_hysteresis_km:
                    return current, cur_d
        return best, best_d

    @property
    def position(self) -> tuple[float, float] | None:
        pts = [s.position for s in self.members() if s.position]
        if not pts:
            return None
        return sum(p[0] for p in pts) / len(pts), sum(p[1] for p in pts) / len(pts)

    def snapshot(self) -> dict:
        mem = self.members()
        return {"name": self.cfg.name, "kind": self.cfg.kind,
                "members": len(self.cfg.members),
                "online": sum(1 for s in mem if s.online),
                "engine": f"{self.cfg.engine_host}:{self.cfg.engine_port}/{self.cfg.engine_mount}"
                          if self.cfg.engine_host else ("built-in MAC" if self.mac else ""),
                "baselines": self.mac.snapshot() if self.mac else []}


# ---------------------------------------------------------------------------
# Rover sessions
# ---------------------------------------------------------------------------
class ClientSession(QueueSink):
    def __init__(self, caster: "Caster", writer: asyncio.StreamWriter, mount: C.Mount,
                 user: str, chunked: bool, agent: str):
        filt = FrameFilter(C.allowed_messages(mount.profile, mount.custom_messages), mount.inject_1033)
        super().__init__(filt)
        self.id = next(_ids)
        self.caster = caster
        self.writer = writer
        self.mount = mount
        self.user = user
        self.chunked = chunked
        self.agent = agent
        self.peer = "%s:%s" % (writer.get_extra_info("peername") or ("?", 0))[:2]
        self.connected_at = time.time()
        self.fix: Fix | None = None
        self.fix_time = 0.0
        self.base: Stream | None = None
        self.base_distance: float | None = None
        self.status = "waiting for GGA" if mount.is_network else "connected"
        self.closed = False
        self.network: NetworkMount | None = caster.networks.get(mount.name) if mount.is_network else None
        if self.network:
            self.mode = "frames"  # switch bases only on frame boundaries
        self._fix_event = asyncio.Event()
        self._engine = None
        self._engine_task: asyncio.Task | None = None
        self._engine_ok = False
        self._engine_failed = False
        self.aux: list[str] = []
        self.mac_bytes = 0
        if self.network and self.network.mac:
            self.network.mac.sessions.add(self)

    # --- data path --------------------------------------------------------
    def on_overflow(self) -> None:
        log.warning("[%s] client %s too slow, disconnecting", self.mount.name, self.peer)
        self.close()

    def deliver(self, stream: Stream, raw: bytes, frames: list[bytes]) -> None:
        if self.network and stream is not self.base:
            return
        super().deliver(stream, raw, frames)

    def stream_state(self, stream: Stream, online: bool) -> None:
        if self.network:
            if stream is self.base and not online:
                stream.unsubscribe(self)
                self.base = None
                self.reselect("master went offline")
        elif stream.closed:
            self.close()

    def push_mac(self, data: bytes) -> None:
        """Queue MAC network messages (1014/1017) unless the profile excludes them."""
        if self.filter.allowed is not None and 1017 not in self.filter.allowed:
            return
        self.mac_bytes += len(data)
        self.push(data)

    def _update_aux(self) -> None:
        mac = self.network.mac if self.network else None
        if not mac or self.base is None or self.fix is None:
            self.aux = []
            return
        aux = mac.choose_aux(self.base.name, self.fix.lat, self.fix.lon)
        if aux != self.aux:
            self.aux = aux
            log.info("[%s] %s: MAC master %s, auxiliaries %s", self.mount.name, self.peer,
                     self.base.name, ", ".join(aux) or "none yet")
        master = f"master {self.base.name} ({self.base_distance:.1f} km)" if self.base_distance is not None \
            else f"master {self.base.name}"
        self.status = master + (f", aux {', '.join(aux)}" if aux else ", no aux fixed yet")

    def close(self) -> None:
        if self.closed:
            return
        self.closed = True
        if self.network and self.network.mac:
            self.network.mac.sessions.discard(self)
        if self.base is not None:
            self.base.unsubscribe(self)
        for st in self.caster.streams.values():
            st.unsubscribe(self)
        if self._engine_task:
            self._engine_task.cancel()
        try:
            self.queue.put_nowait(None)
        except asyncio.QueueFull:
            pass
        try:
            self.writer.close()
        except Exception:
            pass

    async def pump(self) -> None:
        w = self.writer
        while True:
            data = await self.queue.get()
            if data is None or self.closed:
                break
            w.write(chunk(data) if self.chunked else data)
            self.bytes_out += len(data)
            await asyncio.wait_for(w.drain(), 30)

    # --- rover upload (GGA) ------------------------------------------------
    def on_upload(self, data: bytes) -> None:
        fixes = find_ggas(data)
        if not fixes:
            return
        self.fix = fixes[-1]
        self.fix_time = time.time()
        self._fix_event.set()
        if not self.network:
            return
        if self.mount.engine_host:
            if self._engine is not None and self._engine_ok:
                asyncio.get_running_loop().create_task(self._send_engine_gga(self.fix.raw))
            elif self._engine_failed:
                self.reselect()  # engine down: nearest-base fallback
            return
        self.reselect()

    async def _send_engine_gga(self, gga: str) -> None:
        try:
            await self._engine.send_gga(gga.strip() + "\r\n")
        except Exception:
            pass

    def reselect(self, why: str = "") -> None:
        if self.closed or not self.network or self.fix is None:
            return
        if self.mount.engine_host and self._engine_ok:
            return
        new, dist = self.network.choose(self.fix, self.base)
        self.base_distance = dist
        if new is self.base:
            self._update_aux()
            return
        old = self.base
        if old is not None:
            old.unsubscribe(self)
        self.base = new
        if new is None:
            self.status = ("no base within %.0f km" % self.mount.max_distance_km
                           if dist is not None else "no member base online")
            log.info("[%s] %s: %s", self.mount.name, self.peer, self.status)
            return
        new.subscribe(self)
        prefix = "engine down, fallback " if self.mount.engine_host else ""
        self.status = f"{prefix}master {new.name} ({dist:.1f} km)"
        self._update_aux()
        log.info("[%s] %s -> master %s at %.1f km%s%s", self.mount.name, self.peer, new.name, dist,
                 f" (was {old.name})" if old else "", f" [{why}]" if why else "")

    # --- processing engine (MAC / VRS) --------------------------------------
    def start_engine(self) -> None:
        self._engine_task = asyncio.get_running_loop().create_task(self._engine_loop())

    async def _engine_loop(self) -> None:
        m = self.mount
        await self._fix_event.wait()
        delay = 2.0
        while not self.closed:
            try:
                self._engine = await open_stream(m.engine_host, m.engine_port, m.engine_mount,
                                                 m.engine_user, m.engine_password, gga=self.fix.raw)
                self._engine_ok = True
                self._engine_failed = False
                if self.base is not None:
                    self.base.unsubscribe(self)
                    self.base = None
                self.status = f"{m.kind.upper()} engine {m.engine_host}"
                log.info("[%s] %s: engine stream started", m.name, self.peer)
                framer = rtcm3.Framer()
                delay = 2.0
                while not self.closed:
                    data = await asyncio.wait_for(self._engine.read(), 60)
                    if not data:
                        raise ConnectionError("engine closed the stream")
                    if self.filter.passthrough:
                        self.push(data)
                    else:
                        self.push(self.filter.apply(None, framer.feed(data)))
            except asyncio.CancelledError:
                raise
            except Exception as exc:
                self._engine_failed = True
                log.warning("[%s] %s: engine error: %s", m.name, self.peer, exc)
            finally:
                self._engine_ok = False
                if self._engine:
                    self._engine.close()
                    self._engine = None
            if self.closed:
                break
            self.reselect("engine unavailable")  # fallback to nearest base
            if self.base is None:
                self.status = "engine unavailable"
            await asyncio.sleep(delay)
            delay = min(delay * 2, 60.0)

    def snapshot(self) -> dict:
        return {
            "id": self.id, "peer": self.peer, "user": self.user, "mount": self.mount.name,
            "kind": self.mount.kind, "agent": self.agent, "connected_at": self.connected_at,
            "bytes_out": self.bytes_out, "status": self.status,
            "lat": self.fix.lat if self.fix else None, "lon": self.fix.lon if self.fix else None,
            "fix_quality": self.fix.quality if self.fix else None,
            "fix_age": time.time() - self.fix_time if self.fix else None,
            "base": self.base.name if self.base else "",
            "distance_km": self.base_distance,
            "ntrip2": self.chunked,
            "aux": list(self.aux),
            "mac_bytes": self.mac_bytes,
        }


# ---------------------------------------------------------------------------
# Caster
# ---------------------------------------------------------------------------
class Request:
    def __init__(self, method: str, path: str, version: str, headers: dict[str, str], body: bytes):
        self.method, self.path, self.version, self.headers, self.body = method, path, version, headers, body

    @property
    def ntrip2(self) -> bool:
        return "ntrip/2" in self.headers.get("ntrip-version", "").lower()

    @property
    def http_client(self) -> bool:
        """Browsers, curl etc.: not an NTRIP agent, so answer in plain HTTP."""
        return not self.ntrip2 and not self.headers.get("user-agent", "").upper().startswith("NTRIP")

    def basic_auth(self) -> tuple[str, str] | None:
        auth = self.headers.get("authorization", "")
        if not auth.lower().startswith("basic "):
            return None
        try:
            user, _, pw = base64.b64decode(auth[6:].strip()).decode("utf-8", "replace").partition(":")
        except Exception:
            return None
        return user, pw


class Caster:
    def __init__(self, config: C.Config):
        self.config = config
        self.streams: dict[str, Stream] = {}
        self.networks: dict[str, NetworkMount] = {}
        self.pulls: dict[str, PullSource] = {}
        self.push_writers: dict[str, asyncio.StreamWriter] = {}
        self.outputs: dict[str, OutputRunner] = {}
        self.clients: set[ClientSession] = set()
        self.server: asyncio.base_events.Server | None = None
        self.started_at = 0.0
        self.total_connections = 0
        self.rejected = 0

    # --- lifecycle ---------------------------------------------------------
    async def start(self) -> None:
        for m in self.config.mounts:
            self._add_mount(m)
        for o in self.config.outputs:
            self._add_output(o)
        await self._listen()
        self.started_at = time.time()
        self._maint = asyncio.get_running_loop().create_task(self._maintenance())

    async def _maintenance(self) -> None:
        """Give network rovers that are waiting for a base another chance
        (e.g. they connected before any base had reported its position)."""
        while True:
            for nm in list(self.networks.values()):
                if nm.mac:
                    nm.mac.attach()
            for c in list(self.clients):
                if c.network and c.network.mac and c.base is not None:
                    c._update_aux()
            await asyncio.sleep(2)
            for c in list(self.clients):
                if c.network and c.base is None and c.fix is not None and not c._engine_ok:
                    if not c.mount.engine_host or c._engine_failed:
                        c.reselect("base became available")

    async def _listen(self) -> None:
        cfg = self.config
        self.server = await asyncio.start_server(self._handle, cfg.listen_host, cfg.port,
                                                 reuse_address=True, limit=64 * 1024)
        log.info("Caster listening on %s:%s", cfg.listen_host, cfg.port)

    async def stop(self) -> None:
        if getattr(self, "_maint", None):
            self._maint.cancel()
        if self.server:
            self.server.close()
            self.server = None
        for name in list(self.outputs):
            await self.outputs.pop(name).stop()
        for name in list(self.streams) + list(self.networks):
            await self._remove_mount(name)
        for c in list(self.clients):
            c.close()
        log.info("Caster stopped")

    @property
    def port(self) -> int:
        if self.server and self.server.sockets:
            return self.server.sockets[0].getsockname()[1]
        return self.config.port

    def _add_mount(self, m: C.Mount) -> None:
        if not m.enabled:
            return
        if m.is_network:
            nm = self.networks[m.name] = NetworkMount(m, self)
            if nm.mac:
                nm.mac.attach()
            return
        st = Stream(m.name, m.latitude, m.longitude, m.height, legacy=m.legacy_obs)
        self.streams[m.name] = st
        if m.source != C.SRC_PUSH:
            ps = PullSource(m, st)
            self.pulls[m.name] = ps
            ps.start()

    async def _remove_mount(self, name: str) -> None:
        nm = self.networks.pop(name, None)
        if nm and nm.mac:
            nm.mac.close()
        ps = self.pulls.pop(name, None)
        if ps:
            await ps.stop()
        w = self.push_writers.pop(name, None)
        if w:
            w.close()
        st = self.streams.pop(name, None)
        if st:
            st.close()
        for c in list(self.clients):
            if c.mount.name == name:
                c.close()
        for oname, out in list(self.outputs.items()):
            if out.cfg.mount == name:
                await self.outputs.pop(oname).stop()

    def _add_output(self, o: C.Output) -> None:
        st = self.streams.get(o.mount)
        if not o.enabled or st is None:
            return
        runner = OutputRunner(o, st)
        self.outputs[o.name] = runner
        runner.start()

    async def apply_config(self, new: C.Config) -> None:
        """Apply a new configuration, touching only what changed."""
        old = self.config
        self.config = new
        old_m = {m.name: asdict(m) for m in old.mounts}
        new_m = {m.name: asdict(m) for m in new.mounts}
        changed = {n for n in old_m if new_m.get(n) != old_m[n]}
        for name in changed:
            await self._remove_mount(name)
        for m in new.mounts:
            if m.name in changed or m.name not in old_m:
                self._add_mount(m)
        old_o = {o.name: asdict(o) for o in old.outputs}
        for o in new.outputs:
            runner = self.outputs.get(o.name)
            if runner and (old_o.get(o.name) != asdict(o) or runner.stream is not self.streams.get(o.mount)):
                await self.outputs.pop(o.name).stop()
            if o.name not in self.outputs:
                self._add_output(o)
        for name in set(self.outputs) - {o.name for o in new.outputs}:
            await self.outputs.pop(name).stop()
        # re-point network sessions at possibly re-created member streams
        for c in list(self.clients):
            if c.network:
                c.network = self.networks.get(c.mount.name)
                if c.network is None:
                    c.close()
                elif c.base is None:
                    c.reselect("configuration changed")
        if (old.port, old.listen_host) != (new.port, new.listen_host):
            if self.server:
                self.server.close()
            await self._listen()
        log.info("Configuration applied")

    # --- request handling --------------------------------------------------
    async def _read_request(self, reader: asyncio.StreamReader) -> Request | None:
        buf = bytearray()
        while True:
            for sep in (b"\r\n\r\n", b"\n\n"):
                idx = buf.find(sep)
                if idx >= 0:
                    head, body = bytes(buf[:idx]), bytes(buf[idx + len(sep):])
                    return self._parse_request(head, body)
            # NTRIP 1 sources sometimes send only "SOURCE pw mnt\r\n" + data
            if buf.startswith(b"SOURCE") and b"\n" in buf and len(buf) > 512:
                idx = buf.find(b"\n")
                return self._parse_request(bytes(buf[:idx]), bytes(buf[idx + 1:]))
            if len(buf) > 8192:
                return None
            data = await reader.read(2048)
            if not data:
                return None
            buf += data

    @staticmethod
    def _parse_request(head: bytes, body: bytes) -> Request | None:
        lines = head.decode("latin-1").replace("\r\n", "\n").split("\n")
        first = lines[0].strip()
        headers = {}
        for line in lines[1:]:
            k, _, v = line.partition(":")
            if k:
                headers[k.strip().lower()] = v.strip()
        if first.upper().startswith("SOURCE "):
            parts = first.split(" ", 2)
            if len(parts) < 3:
                return None
            headers["x-source-password"] = parts[1]
            return Request("SOURCE", parts[2].strip(), "NTRIP/1.0", headers, body)
        parts = first.split()
        if len(parts) < 2:
            return None
        version = parts[2] if len(parts) > 2 else "HTTP/1.0"
        return Request(parts[0].upper(), parts[1], version, headers, body)

    async def _handle(self, reader: asyncio.StreamReader, writer: asyncio.StreamWriter) -> None:
        self.total_connections += 1
        try:
            req = await asyncio.wait_for(self._read_request(reader), 15)
            if req is None:
                await self._reply(writer, "HTTP/1.1 400 Bad Request", close=True)
                return
            mount = req.path.split("?")[0].lstrip("/")
            if req.method == "SOURCE" or req.method == "POST":
                await self._handle_source(req, mount, reader, writer)
            elif req.method == "GET":
                if not mount:
                    await self._send_sourcetable(writer, req)
                else:
                    await self._handle_client(req, mount, reader, writer)
            else:
                await self._reply(writer, "HTTP/1.1 405 Method Not Allowed", close=True)
        except (asyncio.TimeoutError, ConnectionError, asyncio.IncompleteReadError):
            pass
        except Exception:
            log.exception("connection handler failed")
        finally:
            try:
                writer.close()
            except Exception:
                pass

    async def _reply(self, writer, status: str, headers: dict | None = None,
                     body: bytes = b"", close: bool = False) -> None:
        if status.startswith(("ICY", "ERROR", "SOURCETABLE")):
            writer.write(status.encode() + b"\r\n" + body)
        else:
            hdr = {"Server": SERVER, "Date": formatdate(usegmt=True), "Connection": "close"}
            hdr.update(headers or {})
            if body or close:
                hdr.setdefault("Content-Length", str(len(body)))
            text = status + "\r\n" + "".join(f"{k}: {v}\r\n" for k, v in hdr.items()) + "\r\n"
            writer.write(text.encode() + body)
        await writer.drain()

    # --- sourcetable -------------------------------------------------------
    def sourcetable(self) -> str:
        cfg = self.config
        rows = []
        host = cfg.listen_host if cfg.listen_host not in ("0.0.0.0", "", "::") else "0.0.0.0"
        rows.append(f"CAS;{host};{self.port};{cfg.caster_name};{cfg.operator or 'Castor'};0;"
                    f"{cfg.country};0.00;0.00;0.0.0.0;0;{SERVER}")
        nets = sorted({m.network for m in cfg.mounts if m.network})
        for n in nets:
            rows.append(f"NET;{n};{cfg.operator or 'Castor'};B;N;;;;")
        for m in cfg.mounts:
            if not m.enabled:
                continue
            if m.is_network:
                nm = self.networks.get(m.name)
                pos = nm.position if nm else None
                nmea, solution = 1, 1
                carrier = 2
                gen = {"imax": "iMAX", "mac": "MAC", "vrs": "VRS"}[m.kind]
            else:
                st = self.streams.get(m.name)
                pos = st.position if st else None
                nmea, solution, carrier, gen = 0, 0, 2, "Single base"
            lat, lon = pos if pos else (m.latitude, m.longitude)
            fd = m.format_details
            if not fd and not m.is_network and (st := self.streams.get(m.name)):
                msgs = dict(st.message_counts)
                if st.converter:
                    msgs.update({mt: n for mt, n in st.converter.counts.items() if mt not in msgs})
                fd = ",".join(f"{mt}({max(1, cnt)})" for mt, cnt in list(msgs.items())[:20])
            ident = (m.description or m.name).replace(";", ",")
            auth = "B" if m.require_auth else "N"
            rows.append(f"STR;{m.name};{ident};{m.format};{fd};{carrier};{m.nav_system};"
                        f"{m.network or 'none'};{m.country or cfg.country};{lat:.2f};{lon:.2f};"
                        f"{nmea};{solution};{gen};none;{auth};N;9600;")
        return "\r\n".join(rows) + "\r\n"

    async def _send_sourcetable(self, writer, req: Request, status_ok: bool = True) -> None:
        table = self.sourcetable().encode()
        if req.ntrip2 or req.http_client:
            hdr = {"Content-Type": "gnss/sourcetable" if req.ntrip2 else "text/plain"}
            if req.ntrip2:
                hdr["Ntrip-Version"] = "Ntrip/2.0"
            await self._reply(writer, "HTTP/1.1 200 OK", hdr, table + b"ENDSOURCETABLE\r\n")
        else:
            body = table + b"ENDSOURCETABLE\r\n"
            head = (f"Server: {SERVER}\r\nDate: {formatdate(usegmt=True)}\r\n"
                    f"Content-Type: text/plain\r\nContent-Length: {len(body)}\r\n\r\n").encode()
            await self._reply(writer, "SOURCETABLE 200 OK", body=head + body)

    # --- rovers -------------------------------------------------------------
    def _authenticate_user(self, req: Request, mount: C.Mount) -> tuple[bool, str]:
        creds = req.basic_auth()
        if not mount.require_auth:
            return True, creds[0] if creds else "(anonymous)"
        if not creds:
            return False, ""
        user = self.config.user(creds[0])
        if not user or not C.verify_password(user.password, creds[1]) or not user.may_access(mount.name):
            return False, creds[0]
        if user.max_connections:
            active = sum(1 for c in self.clients if c.user == user.username)
            if active >= user.max_connections:
                return False, creds[0]
        return True, user.username

    async def _handle_client(self, req: Request, name: str, reader, writer) -> None:
        mount = self.config.mount(name)
        available = mount and mount.enabled and (name in self.streams or name in self.networks)
        if not available:
            if req.ntrip2 or req.http_client:
                await self._reply(writer, "HTTP/1.1 404 Not Found", close=True)
            else:
                await self._send_sourcetable(writer, req)
            return
        ok, user = self._authenticate_user(req, mount)
        if not ok:
            self.rejected += 1
            log.info("[%s] auth failed for %r from %s", name, user, writer.get_extra_info("peername"))
            await self._reply(writer, "HTTP/1.1 401 Unauthorized",
                              {"WWW-Authenticate": f'Basic realm="/{name}"'}, close=True)
            return
        if len(self.clients) >= self.config.max_clients:
            self.rejected += 1
            await self._reply(writer, "HTTP/1.1 503 Service Unavailable", close=True)
            return
        agent = req.headers.get("user-agent", "")
        session = ClientSession(self, writer, mount, user, req.ntrip2, agent)
        if req.ntrip2:
            await self._reply(writer, "HTTP/1.1 200 OK", {
                "Ntrip-Version": "Ntrip/2.0", "Cache-Control": "no-store, no-cache, max-age=0",
                "Pragma": "no-cache", "Content-Type": "gnss/data", "Transfer-Encoding": "chunked"})
        elif req.http_client:
            await self._reply(writer, "HTTP/1.0 200 OK", {"Content-Type": "gnss/data",
                                                          "Cache-Control": "no-store"})
        else:
            await self._reply(writer, "ICY 200 OK", body=b"\r\n")
        self.clients.add(session)
        log.info("[%s] rover %s connected (user %s, %s)", name, session.peer, user,
                 "NTRIP 2" if req.ntrip2 else "NTRIP 1")
        if mount.is_network:
            if mount.engine_host:
                session.start_engine()
        else:
            self.streams[name].subscribe(session)
        gga_hdr = req.headers.get("ntrip-gga", "")
        initial = req.body + (gga_hdr.encode() + b"\r\n" if gga_hdr else b"")
        initial_tail = self._lines(session, initial) if initial else b""
        pump = asyncio.create_task(session.pump())
        try:
            tail = initial_tail
            while not session.closed:
                read = asyncio.create_task(reader.read(4096))
                done, _ = await asyncio.wait({read, pump}, return_when=asyncio.FIRST_COMPLETED)
                if pump in done:
                    read.cancel()
                    break
                data = read.result()
                if not data:
                    break
                tail = self._lines(session, tail + data)
        finally:
            session.close()
            pump.cancel()
            self.clients.discard(session)
            log.info("[%s] rover %s disconnected (%d bytes sent)", name, session.peer, session.bytes_out)

    @staticmethod
    def _lines(session: ClientSession, buf: bytes) -> bytes:
        """Hand complete NMEA lines to the session, return the unfinished tail."""
        idx = buf.rfind(b"\n")
        if idx >= 0:
            session.on_upload(buf[:idx + 1])
            buf = buf[idx + 1:]
        return buf[-512:]

    # --- base stations (NTRIP servers) ---------------------------------------
    async def _handle_source(self, req: Request, name: str, reader, writer) -> None:
        mount = self.config.mount(name)
        v2 = req.method == "POST"
        bad = "HTTP/1.1 401 Unauthorized" if v2 else "ERROR - Bad Password"
        if not mount or mount.is_network or mount.source != C.SRC_PUSH or name not in self.streams:
            log.info("source for unknown/invalid mountpoint %r rejected", name)
            await self._reply(writer, "HTTP/1.1 404 Not Found" if v2 else "ERROR - Mount Point Invalid",
                              close=v2)
            return
        if v2:
            creds = req.basic_auth()
            ok = bool(creds) and C.verify_password(mount.source_password, creds[1]) and (
                not mount.source_user or creds[0] == mount.source_user)
        else:
            ok = C.verify_password(mount.source_password, req.headers.get("x-source-password", ""))
        if not ok:
            log.warning("[%s] source rejected: bad password from %s", name, writer.get_extra_info("peername"))
            await self._reply(writer, bad, close=v2)
            return
        stream = self.streams[name]
        if stream.online and name in self.push_writers:
            await self._reply(writer, "HTTP/1.1 409 Conflict" if v2 else "ERROR - Mount Point Taken",
                              close=v2)
            return
        if v2:
            await self._reply(writer, "HTTP/1.1 200 OK", {"Ntrip-Version": "Ntrip/2.0"})
        else:
            await self._reply(writer, "ICY 200 OK", body=b"\r\n")
        peer = "%s:%s" % (writer.get_extra_info("peername") or ("?", 0))[:2]
        agent = req.headers.get("source-agent") or req.headers.get("user-agent", "")
        self.push_writers[name] = writer
        stream.set_online(peer, agent)
        dech = Dechunker() if "chunked" in req.headers.get("transfer-encoding", "").lower() else None
        try:
            data = req.body
            while True:
                if data:
                    stream.feed(dech.feed(data) if dech else data)
                    if dech and dech.finished:
                        break
                data = await asyncio.wait_for(reader.read(8192), 120)
                if not data:
                    break
        except asyncio.TimeoutError:
            log.warning("[%s] source timed out (no data for 120 s)", name)
        finally:
            if self.push_writers.get(name) is writer:
                del self.push_writers[name]
                stream.set_offline("source disconnected")

    # --- status --------------------------------------------------------------
    def snapshot(self) -> dict:
        return {
            "running": self.server is not None,
            "port": self.port,
            "started_at": self.started_at,
            "total_connections": self.total_connections,
            "rejected": self.rejected,
            "streams": [s.snapshot() for s in self.streams.values()],
            "networks": [n.snapshot() for n in self.networks.values()],
            "clients": [c.snapshot() for c in self.clients],
            "outputs": [o.snapshot() for o in self.outputs.values()],
        }
