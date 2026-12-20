"""Command-line report of a recorded RTCM file (no GUI)."""
from __future__ import annotations

import time

from .engine import Engine, RecordConfig
from .links import LinkConfig


def report(path: str, date: str = "", rinex_dir: str | None = None) -> int:
    eng = Engine()
    try:
        rec = RecordConfig(directory=rinex_dir or "", rinex=bool(rinex_dir))
        eng.start_stream("base", LinkConfig(kind="file", path=path, date=date), rec)
        while True:
            snap = eng.snapshot()
            s = snap["sessions"]["base"]
            if s["state"] in ("finished", "error"):
                break
            time.sleep(0.2)
        if s["state"] == "error":
            print("error:", s["error"])
            return 1
        q = s["quality"]
        print(f"Source: {s['source']}")
        print(f"Frames: {s['frames']}  CRC errors: {s['crc_errors']}  junk bytes: {s['junk']}")
        st = s["station"]
        if st:
            print(f"Station {st['id']}: {st['lat']:.8f} {st['lon']:.8f} {st['h']:.3f} m")
        for k, v in s["descriptor"].items():
            print(f"  {k}: {v}")
        print(f"Epochs: {q['epochs']}  interval: {q['interval']} s  missing: {q['missing_epochs']}  "
              f"completeness: {q['completeness'] and round(q['completeness'] * 100, 1)}%")
        print("Messages:")
        for m in s["messages"]:
            print(f"  {m['type']:5d} {m['name']:<40s} {m['count']:6d}")
        print("Signal bands:")
        for k, b in sorted(q["bands"].items()):
            print(f"  {k}  {','.join(b['codes']):<12s} obs {b['obs']:6d}  C/N0>30deg {b['cn0_high'] or 0:5.1f}  "
                  f"slips/1000 {b['slips_per_1000'] or 0:5.1f}  MP {b['mp_rms'] or 0:.2f} m")
        print("Findings:")
        for i in s["issues"] or [{"severity": "ok", "title": "no problems found", "detail": ""}]:
            print(f"  [{i['severity']}] {i['title']}  {i['detail']}")
        v = s["spp"]["verdict"]
        print(f"Position check [{v['level']}]: {v['text']}")
        for f in s["recording"]["rinex_files"]:
            print("wrote", f)
        return 0
    finally:
        eng.shutdown()
