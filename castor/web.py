"""Web admin page for the headless caster: status, mountpoints, users, outputs and the log.

Started by ``castor --headless --web-port 8080``.  Everything except ``/health`` and the page
itself needs the admin password (``castor --set-admin-password``).  Plain asyncio, no
dependencies, like the rest of the caster.
"""
from __future__ import annotations

import asyncio
import collections
import json
import logging
import secrets
import time
from importlib import resources
from pathlib import Path

from . import __version__
from . import config as C

log = logging.getLogger("castor.web")

SESSION_HOURS = 12
COOKIE = "castor_session"
# password fields: hashed ones are stored as pbkdf2, plain ones must be sent upstream as typed
HASHED = {"users": ("password",), "mounts": ("source_password",)}
PLAIN = {"mounts": ("remote_password", "engine_password"), "outputs": ("remote_password",)}
KEYS = {"users": "username", "mounts": "name", "outputs": "name"}


class LogBuffer(logging.Handler):
    """Keeps the last lines of the log for the page."""

    def __init__(self, size: int = 1000):
        super().__init__(logging.INFO)
        self.lines: collections.deque[tuple[int, str]] = collections.deque(maxlen=size)
        self.n = 0
        self.setFormatter(logging.Formatter("%(asctime)s %(levelname)-7s %(message)s", "%Y-%m-%d %H:%M:%S"))

    def emit(self, record: logging.LogRecord) -> None:
        try:
            self.n += 1
            self.lines.append((self.n, self.format(record)))
        except Exception:  # never let logging break the caster
            pass

    def since(self, n: int) -> list[tuple[int, str]]:
        return [x for x in self.lines if x[0] > n]


def public_config(cfg: C.Config) -> dict:
    """The configuration without any password: each one becomes a has_<field> flag."""
    d = cfg.to_dict()
    d.pop("admin_password", None)
    for section in KEYS:
        for item in d[section]:
            for f in HASHED.get(section, ()) + PLAIN.get(section, ()):
                item["has_" + f] = bool(item.get(f))
                item[f] = ""
    return d


def merge_config(old: C.Config, data: dict) -> C.Config:
    """Build a new Config from the page's JSON.  A password left empty keeps the old one
    (matched by ``_orig`` name, so a rename keeps it too); ``clear_<field>`` removes it."""
    data = json.loads(json.dumps(data))  # private copy
    olds = {s: {getattr(x, KEYS[s]): x for x in getattr(old, s)} for s in KEYS}
    for section, key in KEYS.items():
        for item in data.get(section, []):
            prev = olds[section].get(item.get("_orig") or item.get(key))
            for f in HASHED.get(section, ()) + PLAIN.get(section, ()):
                typed = item.get(f) or ""
                if item.get("clear_" + f):
                    item[f] = ""
                elif typed:
                    item[f] = C.hash_password(typed) if f in HASHED.get(section, ()) else typed
                else:
                    item[f] = getattr(prev, f, "") if prev else ""
    new = C.Config.from_dict(data)
    new.admin_password = old.admin_password
    return new


class WebAdmin:
    def __init__(self, caster, cfg_path: str | Path, logbuf: LogBuffer, host: str = "0.0.0.0", port: int = 8080):
        self.caster = caster
        self.cfg_path = Path(cfg_path)
        self.logbuf = logbuf
        self.host, self.port = host, port
        self.sessions: dict[str, float] = {}
        self.failures: dict[str, list[float]] = {}
        self.server: asyncio.base_events.Server | None = None
        self.page = resources.files("castor").joinpath("web.html").read_bytes()

    async def start(self) -> None:
        self.server = await asyncio.start_server(self._handle, self.host, self.port, reuse_address=True)
        log.info("Web admin page on http://%s:%s/", self.host, self.bound_port)
        if not self._admin_hash():
            log.warning("web admin: no admin password yet; run  castor --config %s --set-admin-password",
                        self.cfg_path)

    @property
    def bound_port(self) -> int:
        return self.server.sockets[0].getsockname()[1] if self.server and self.server.sockets else self.port

    async def stop(self) -> None:
        if self.server:
            self.server.close()
            self.server = None

    # --- HTTP -----------------------------------------------------------------
    async def _handle(self, reader: asyncio.StreamReader, writer: asyncio.StreamWriter) -> None:
        try:
            head = await asyncio.wait_for(reader.readuntil(b"\r\n\r\n"), 30)
            lines = head.decode("latin-1").split("\r\n")
            method, target, _ = lines[0].split(" ", 2)
            headers = {}
            for ln in lines[1:]:
                if ":" in ln:
                    k, v = ln.split(":", 1)
                    headers[k.strip().lower()] = v.strip()
            n = int(headers.get("content-length", "0") or 0)
            if n > 2_000_000:
                return await self._send(writer, 413, {"error": "too large"})
            body = await asyncio.wait_for(reader.readexactly(n), 30) if n else b""
            peer = (writer.get_extra_info("peername") or ("?",))[0]
            # behind a proxy (Caddy) the last address is the one the proxy added; a client can't fake it
            peer = headers.get("x-forwarded-for", peer).split(",")[-1].strip()
            status, payload, extra = await self.route(method, target.split("?")[0], headers, body, peer)
            await self._send(writer, status, payload, extra)
        except (asyncio.IncompleteReadError, asyncio.TimeoutError, asyncio.LimitOverrunError,
                ConnectionError, ValueError):
            pass
        except Exception:
            log.exception("web admin request failed")
            try:
                await self._send(writer, 500, {"error": "internal error, see the log"})
            except Exception:
                pass
        finally:
            writer.close()

    async def _send(self, writer, status: int, payload, extra: dict | None = None) -> None:
        reason = {200: "OK", 204: "No Content", 400: "Bad Request", 401: "Unauthorized", 403: "Forbidden",
                  404: "Not Found", 409: "Conflict", 413: "Payload Too Large", 429: "Too Many Requests",
                  500: "Internal Server Error", 503: "Service Unavailable"}.get(status, "OK")
        if isinstance(payload, bytes):
            body, ctype = payload, "text/html; charset=utf-8"
        elif isinstance(payload, str):
            body, ctype = payload.encode(), "text/plain; charset=utf-8"
        else:
            body, ctype = json.dumps(payload).encode(), "application/json"
        hdr = {"Content-Type": ctype, "Content-Length": str(len(body)), "Cache-Control": "no-store",
               "X-Content-Type-Options": "nosniff", "X-Frame-Options": "DENY",
               "Referrer-Policy": "no-referrer", "Connection": "close"}
        hdr.update(extra or {})
        text = f"HTTP/1.1 {status} {reason}\r\n" + "".join(f"{k}: {v}\r\n" for k, v in hdr.items()) + "\r\n"
        writer.write(text.encode() + body)
        await writer.drain()

    def _session(self, headers: dict) -> str | None:
        now = time.time()
        for k in [k for k, t in self.sessions.items() if t < now]:
            del self.sessions[k]
        for part in headers.get("cookie", "").split(";"):
            name, _, value = part.strip().partition("=")
            if name == COOKIE and value in self.sessions:
                return value
        return None

    def _cookie(self, value: str, headers: dict, max_age: int) -> dict:
        secure = "; Secure" if headers.get("x-forwarded-proto") == "https" else ""
        return {"Set-Cookie": f"{COOKIE}={value}; Path=/; HttpOnly; SameSite=Strict; Max-Age={max_age}{secure}"}

    def _admin_hash(self) -> str:
        """The admin password as saved now, so ``castor --set-admin-password`` works without a restart."""
        try:
            saved = json.loads(self.cfg_path.read_text()).get("admin_password", "")
        except (OSError, ValueError):
            saved = ""
        if saved and saved != self.caster.config.admin_password:
            self.caster.config.admin_password = saved
        return self.caster.config.admin_password

    def _limited(self, peer: str) -> bool:
        now = time.time()
        recent = [t for t in self.failures.get(peer, []) if now - t < 300]
        self.failures[peer] = recent
        return len(recent) >= 10

    async def route(self, method: str, path: str, headers: dict, body: bytes, peer: str):
        cfg = self.caster.config
        if path == "/health":
            return 200, "ok", None
        if method == "GET" and path in ("/", "/index.html"):
            return 200, self.page, None
        if not path.startswith("/api/"):
            return 404, "not found", None
        # every API call that changes something must come from the page itself (CSRF guard)
        if method != "GET" and headers.get("x-castor") != "1":
            return 403, {"error": "missing X-Castor header"}, None
        try:
            data = json.loads(body or b"{}")
        except ValueError:
            return 400, {"error": "not JSON"}, None

        if path == "/api/session" and method == "GET":
            return 200, {"signed_in": bool(self._session(headers)), "setup": bool(self._admin_hash()),
                         "version": __version__, "caster": cfg.caster_name}, None
        if path == "/api/login" and method == "POST":
            if not self._admin_hash():
                return 409, {"error": "No admin password has been set on the server yet."}, None
            if self._limited(peer):
                return 429, {"error": "Too many wrong passwords. Wait 5 minutes."}, None
            if not C.verify_password(cfg.admin_password, str(data.get("password", ""))):
                self.failures.setdefault(peer, []).append(time.time())
                log.warning("web admin: wrong password from %s", peer)
                await asyncio.sleep(1)
                return 401, {"error": "Wrong password."}, None
            self.failures.pop(peer, None)
            token = secrets.token_urlsafe(32)
            self.sessions[token] = time.time() + SESSION_HOURS * 3600
            log.info("web admin: signed in from %s", peer)
            return 200, {"ok": True}, self._cookie(token, headers, SESSION_HOURS * 3600)
        token = self._session(headers)
        if path == "/api/logout" and method == "POST":
            self.sessions.pop(token or "", None)
            return 200, {"ok": True}, self._cookie("", headers, 0)
        if not token:
            return 401, {"error": "Sign in first."}, None

        if path == "/api/status" and method == "GET":
            snap = self.caster.snapshot()
            snap["time"] = time.time()
            snap["problems"] = cfg.validate()
            return 200, snap, None
        if path.startswith("/api/log") and method == "GET":
            return 200, {"lines": self.logbuf.since(0)[-400:]}, None
        if path == "/api/config" and method == "GET":
            return 200, {"config": public_config(cfg), "labels": labels()}, None
        if path == "/api/config" and method == "PUT":
            try:
                new = merge_config(cfg, data.get("config", {}))
            except (TypeError, ValueError, KeyError) as exc:
                return 400, {"error": f"bad configuration: {exc}"}, None
            problems = new.validate()
            if problems:
                return 400, {"error": "Not saved.", "problems": problems}, None
            if new.port != cfg.port or new.listen_host != cfg.listen_host:
                return 400, {"error": "Not saved.", "problems": [
                    "The NTRIP port and address are fixed by the Docker setup; change them there."]}, None
            new.save(self.cfg_path)
            await self.caster.apply_config(new)
            log.info("web admin: configuration saved from %s", peer)
            return 200, {"ok": True, "config": public_config(new)}, None
        if path == "/api/admin-password" and method == "POST":
            if not C.verify_password(cfg.admin_password, str(data.get("current", ""))):
                return 401, {"error": "The current password is wrong."}, None
            pw = str(data.get("new", ""))
            if len(pw) < 8:
                return 400, {"error": "Use at least 8 characters."}, None
            cfg.admin_password = C.hash_password(pw)
            cfg.save(self.cfg_path)
            self.sessions = {token: self.sessions[token]}  # sign out everyone else
            log.info("web admin: admin password changed from %s", peer)
            return 200, {"ok": True}, None
        if path.startswith("/api/clients/") and method == "DELETE":
            cid = path.rsplit("/", 1)[1]
            for c in list(self.caster.clients):
                if str(c.id) == cid:
                    log.info("web admin: disconnected rover %s (%s) from %s", c.user, c.peer, peer)
                    c.close()
                    return 200, {"ok": True}, None
            return 404, {"error": "That rover is no longer connected."}, None
        return 404, {"error": "unknown request"}, None


def labels() -> dict:
    return {"kinds": C.KIND_LABELS, "sources": C.SOURCE_LABELS, "outputs": C.OUTPUT_LABELS,
            "encoders": C.ENCODER_LABELS, "profiles": {k: v[0] for k, v in C.PROFILES.items()},
            "defaults": {"mount": public_config(C.Config(mounts=[C.Mount("")]))["mounts"][0],
                         "user": public_config(C.Config(users=[C.User("")]))["users"][0],
                         "output": public_config(C.Config(outputs=[C.Output("", "")]))["outputs"][0]}}
