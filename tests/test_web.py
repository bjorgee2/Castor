"""Web admin page: sign-in, passwords never sent to the page, saving the configuration."""
import asyncio
import json

from castor import config as C
from castor.server import Caster
from castor.web import LogBuffer, WebAdmin

from test_caster import source_v1


async def http(port, method, path, body=None, cookie="", page=True):
    r, w = await asyncio.open_connection("127.0.0.1", port)
    data = json.dumps(body).encode() if body is not None else b""
    head = f"{method} {path} HTTP/1.1\r\nHost: castor.example\r\nContent-Length: {len(data)}\r\n"
    if page:
        head += "X-Castor: 1\r\n"
    if cookie:
        head += f"Cookie: castor_session={cookie}\r\n"
    w.write(head.encode() + b"\r\n" + data)
    await w.drain()
    raw = await r.read()
    w.close()
    top, _, payload = raw.partition(b"\r\n\r\n")
    lines = top.decode().split("\r\n")
    status = int(lines[0].split()[1])
    headers = dict(ln.split(": ", 1) for ln in lines[1:])
    try:
        payload = json.loads(payload)
    except ValueError:
        pass
    return status, headers, payload


def cookie_of(headers):
    return headers["Set-Cookie"].split(";")[0].split("=", 1)[1]


async def start(tmp_path, admin="secret123"):
    cfg = C.Config(port=0, listen_host="127.0.0.1", admin_password=C.hash_password(admin) if admin else "")
    cfg.users = [C.User("rover", C.hash_password("pw"))]
    cfg.mounts = [C.Mount("BASE1", source_password=C.hash_password("src")),
                  C.Mount("PULL", source=C.SRC_NTRIP, host="127.0.0.1", port=1, remote_mount="X",
                          remote_password="upstream-secret")]
    path = tmp_path / "config.json"
    cfg.save(path)
    caster = Caster(cfg)
    await caster.start()
    web = WebAdmin(caster, path, LogBuffer(), "127.0.0.1", 0)
    await web.start()
    return caster, web, path


async def test_sign_in_and_secrets(tmp_path):
    caster, web, path = await start(tmp_path)
    port = web.bound_port
    try:
        st, _, body = await http(port, "GET", "/health")
        assert st == 200 and body == b"ok"
        st, _, page = await http(port, "GET", "/")
        assert st == 200 and b"Castor NTRIP caster" in page
        st, _, _ = await http(port, "GET", "/api/status")
        assert st == 401
        st, _, body = await http(port, "POST", "/api/login", {"password": "wrong"})
        assert st == 401
        # without the page's header a request is refused (another site posting a form)
        st, _, _ = await http(port, "POST", "/api/login", {"password": "secret123"}, page=False)
        assert st == 403
        st, hdr, _ = await http(port, "POST", "/api/login", {"password": "secret123"})
        assert st == 200 and "HttpOnly" in hdr["Set-Cookie"] and "SameSite=Strict" in hdr["Set-Cookie"]
        ck = cookie_of(hdr)

        st, _, s = await http(port, "GET", "/api/status", cookie=ck)
        assert st == 200 and {x["name"] for x in s["streams"]} == {"BASE1", "PULL"}

        st, _, j = await http(port, "GET", "/api/config", cookie=ck)
        text = json.dumps(j)
        assert "upstream-secret" not in text and "pbkdf2" not in text and "admin_password" not in text
        cfg = j["config"]
        assert cfg["users"][0]["has_password"] and cfg["mounts"][1]["has_remote_password"]

        # add a user, rename BASE1 keeping its source password, change nothing else
        cfg["users"].append({"username": "tractor7", "password": "tpw", "mounts": ["BASE2"]})
        cfg["mounts"][0]["_orig"] = "BASE1"
        cfg["mounts"][0]["name"] = "BASE2"
        st, _, r = await http(port, "PUT", "/api/config", {"config": cfg}, cookie=ck)
        assert st == 200, r
        saved = C.Config.load(path)
        assert saved.mount("BASE2") and C.verify_password(saved.mount("BASE2").source_password, "src")
        assert saved.mount("PULL").remote_password == "upstream-secret"
        assert C.verify_password(saved.user("tractor7").password, "tpw")
        assert C.verify_password(saved.user("rover").password, "pw")
        assert C.verify_password(saved.admin_password, "secret123")
        assert "BASE2" in caster.streams and "BASE1" not in caster.streams

        # the renamed base can connect with its old password
        _, w, status = await source_v1(caster.port, "BASE2")
        assert status == "ICY 200 OK"
        w.close()

        # a broken configuration is refused and nothing changes
        cfg = (await http(port, "GET", "/api/config", cookie=ck))[2]["config"]
        cfg["mounts"].append(dict(cfg["mounts"][0]))
        st, _, r = await http(port, "PUT", "/api/config", {"config": cfg}, cookie=ck)
        assert st == 400 and any("Duplicate" in p for p in r["problems"])
        assert len(C.Config.load(path).mounts) == 2

        # sign out
        await http(port, "POST", "/api/logout", {}, cookie=ck)
        st, _, _ = await http(port, "GET", "/api/status", cookie=ck)
        assert st == 401
    finally:
        await web.stop()
        await caster.stop()


async def test_no_admin_password_yet_then_set_by_command(tmp_path):
    caster, web, path = await start(tmp_path, admin="")
    port = web.bound_port
    try:
        st, _, s = await http(port, "GET", "/api/session")
        assert st == 200 and s["setup"] is False
        st, _, _ = await http(port, "POST", "/api/login", {"password": ""})
        assert st == 409
        # what  castor --set-admin-password  does: write the file; no restart needed
        cfg = C.Config.load(path)
        cfg.admin_password = C.hash_password("newpass99")
        cfg.save(path)
        st, hdr, _ = await http(port, "POST", "/api/login", {"password": "newpass99"})
        assert st == 200
        ck = cookie_of(hdr)
        st, _, r = await http(port, "POST", "/api/admin-password", {"current": "newpass99", "new": "short"}, cookie=ck)
        assert st == 400
        st, _, r = await http(port, "POST", "/api/admin-password", {"current": "newpass99", "new": "longer-one"}, cookie=ck)
        assert st == 200
        assert C.verify_password(C.Config.load(path).admin_password, "longer-one")
    finally:
        await web.stop()
        await caster.stop()


async def test_too_many_wrong_passwords(tmp_path, monkeypatch):
    caster, web, _ = await start(tmp_path)
    port = web.bound_port

    async def no_wait(_):
        return None
    monkeypatch.setattr("castor.web.asyncio.sleep", no_wait)
    try:
        for _ in range(10):
            assert (await http(port, "POST", "/api/login", {"password": "x"}))[0] == 401
        assert (await http(port, "POST", "/api/login", {"password": "secret123"}))[0] == 429
    finally:
        await web.stop()
        await caster.stop()
