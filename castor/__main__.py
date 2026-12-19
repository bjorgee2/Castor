"""Entry point:  ``castor`` (GUI) or ``castor --headless`` (service / server)."""
from __future__ import annotations

import argparse
import asyncio
import logging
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


async def run_headless(cfg_path: str) -> None:
    from .server import Caster

    cfg = C.Config.load(cfg_path)
    problems = cfg.validate()
    for p in problems:
        logging.warning("config: %s", p)
    caster = Caster(cfg)
    await caster.start()
    stop = asyncio.Event()
    loop = asyncio.get_running_loop()
    for sig in (signal.SIGINT, signal.SIGTERM):
        loop.add_signal_handler(sig, stop.set)

    def reload():
        try:
            new = C.Config.load(cfg_path)
            loop.create_task(caster.apply_config(new))
        except Exception as exc:
            logging.error("reload failed: %s", exc)
    loop.add_signal_handler(signal.SIGHUP, reload)
    await stop.wait()
    await caster.stop()


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(prog="castor", description="Castor NTRIP caster")
    ap.add_argument("--config", default=str(C.DEFAULT_PATH), help="configuration file (JSON)")
    ap.add_argument("--headless", action="store_true", help="run without the GUI (SIGHUP reloads config)")
    ap.add_argument("--init-config", action="store_true", help="write a default config and exit")
    ap.add_argument("--debug", action="store_true")
    ap.add_argument("--version", action="version", version=__version__)
    args = ap.parse_args(argv)

    if args.init_config:
        C.Config.default().save(args.config)
        print(f"wrote {args.config}  (rover user: rover/rover, BASE1 source password: changeme)")
        return 0
    if args.headless:
        cfg = C.Config.load(args.config)
        setup_logging(logging.DEBUG if args.debug else logging.INFO, cfg.log_file)
        asyncio.run(run_headless(args.config))
        return 0
    from .gui.app import run_gui
    return run_gui(args.config)


if __name__ == "__main__":
    sys.exit(main())
