"""``python -m castor_inspector`` starts the GUI; ``--report FILE.rtcm3`` prints a text report."""
from __future__ import annotations

import argparse
import sys


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(prog="castor-inspector", description="RTK base station inspector")
    ap.add_argument("--report", metavar="RTCM_FILE", help="analyse a recorded RTCM 3 file and print a report")
    ap.add_argument("--date", default="", help="recording date YYYY-MM-DD for --report")
    ap.add_argument("--rinex", metavar="DIR", help="with --report: also write RINEX files to DIR")
    a = ap.parse_args(argv)
    if a.report:
        from .cli import report
        return report(a.report, a.date, a.rinex)
    from .gui.app import main as gui
    return gui()


if __name__ == "__main__":
    sys.exit(main())
