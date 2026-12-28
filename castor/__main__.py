"""Entry point:  ``castor`` (GUI) or ``castor --headless`` (service / server)."""
from __future__ import annotations

import argparse
import asyncio
import logging
import os
import signal
import sys

from . import __version__
from . import config as C


def setup_logging(level=logging.INFO, log_file: str = "") -> None:
    handlers = [logging.StreamHandler()]
    if log_file:
        handlers.append(logging.FileHandler(log_file))
    logging.basicConfig(level=level, handlers=handlers,
                        format="%(asctime)s %(levelname)-7s %(message)s")


async def run_headless(cfg_path: str, web_port: int = 0, web_host: str = "0.0.0.0",
                       logbuf=None) -> None:
    from .server import Caster

    cfg = C.Config.load(cfg_path)
    problems = cfg.validate()
    for p in problems:
        logging.warning("config: %s", p)
    caster = Caster(cfg)
    await caster.start()
    web = None
    if web_port:
        from .web import LogBuffer, WebAdmin
        web = WebAdmin(caster, cfg_path, logbuf or LogBuffer(), web_host, web_port)
        await web.start()
    stop = asyncio.Event()
    loop = asyncio.get_running_loop()
    for sig in (signal.SIGINT, signal.SIGTERM):
        loop.add_signal_handler(sig, stop.set)

    def reload():
        try:
            new = C.Config.load(cfg_path)
            loop.create_task(caster.apply_config(new))
            logging.info("configuration reloaded from %s", cfg_path)
        except Exception as exc:
            logging.error("reload failed: %s", exc)
    loop.add_signal_handler(signal.SIGHUP, reload)
    await stop.wait()
    if web:
        await web.stop()
    await caster.stop()


def set_admin_password(cfg_path: str) -> int:
    import getpass
    cfg = C.Config.load(cfg_path)
    pw = getpass.getpass("New admin password for the web page: ")
    if len(pw) < 8:
        print("Use at least 8 characters. Nothing changed.")
        return 1
    if getpass.getpass("Type it again: ") != pw:
        print("The two did not match. Nothing changed.")
        return 1
    cfg.admin_password = C.hash_password(pw)
    cfg.save(cfg_path)
    print("Saved. It works at once; there is no need to restart.")
    return 0


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(prog="castor", description="Castor NTRIP caster")
    ap.add_argument("--config", default=str(C.DEFAULT_PATH), help="configuration file (JSON)")
    ap.add_argument("--headless", action="store_true", help="run without the GUI (SIGHUP reloads config)")
    ap.add_argument("--init-config", action="store_true", help="write a default config and exit")
    ap.add_argument("--web-port", type=int, default=int(os.environ.get("CASTOR_WEB_PORT", "0") or 0),
                    help="with --headless: serve the web admin page on this port (0 = off)")
    ap.add_argument("--web-host", default=os.environ.get("CASTOR_WEB_HOST", "0.0.0.0"))
    ap.add_argument("--set-admin-password", action="store_true",
                    help="set the web admin page password (asked for, hidden) and exit")
    ap.add_argument("--debug", action="store_true")
    ap.add_argument("--version", action="version", version=__version__)
    args = ap.parse_args(argv)

    if args.init_config:
        C.Config.default().save(args.config)
        print(f"wrote {args.config}  (rover user: rover/rover, BASE1 source password: changeme)")
        return 0
    if args.set_admin_password:
        return set_admin_password(args.config)
    if args.headless:
        cfg = C.Config.load(args.config)
        setup_logging(logging.DEBUG if args.debug else logging.INFO, cfg.log_file)
        logbuf = None
        if args.web_port:
            from .web import LogBuffer
            logbuf = LogBuffer()
            logging.getLogger().addHandler(logbuf)
        asyncio.run(run_headless(args.config, args.web_port, args.web_host, logbuf))
        return 0
    from .gui.app import run_gui
    return run_gui(args.config)


if __name__ == "__main__":
    sys.exit(main())
