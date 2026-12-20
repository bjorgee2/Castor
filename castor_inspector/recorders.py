"""Recording: raw RTCM, RINEX 3 observation and navigation files, split by the hour/day."""
from __future__ import annotations

import datetime as dt
import os

from castor.gnss import gtime
from castor.gnss.msm import ObsEpoch
from castor.gnss.rinex3 import RinexHeader, RinexObsWriter, rinex_name

def _utc_seconds(t: float) -> float:
    d = gtime.gps_to_utc(t)
    if d.tzinfo is not None:
        d = d.replace(tzinfo=None)
    return (d - dt.datetime(1970, 1, 1)).total_seconds()


PERIODS = {"15M": 900, "01H": 3600, "06H": 21600, "01D": 86400}


class RawRecorder:
    """Writes every byte of a stream to ``<dir>/<name>_YYYYMMDD_HH.rtcm3`` (new file each hour)."""

    def __init__(self, directory: str, name: str):
        self.directory, self.name = directory, "".join(c if c.isalnum() or c in "-_" else "_" for c in name)
        self.f = None
        self.hour = None
        self.path = ""
        self.bytes = 0
        os.makedirs(directory, exist_ok=True)

    def write(self, data: bytes) -> None:
        now = dt.datetime.now(dt.timezone.utc)
        key = now.strftime("%Y%m%d_%H")
        if key != self.hour:
            self.close()
            self.hour = key
            self.path = os.path.join(self.directory, f"{self.name}_{key}.rtcm3")
            self.f = open(self.path, "ab")
        self.f.write(data)
        self.bytes += len(data)

    def close(self) -> None:
        if self.f:
            self.f.close()
            self.f = None


class RinexRecorder:
    """RINEX 3.04 observation files (one per period) plus a mixed navigation file per period.

    LLI bit 0 is set on a phase observation when the receiver's lock time went down
    (or the signal is new after a gap), i.e. a possible cycle slip.
    """

    def __init__(self, directory: str, marker: str = "BASE", period: str = "01H",
                 header: RinexHeader | None = None, country: str = "XXX"):
        self.directory, self.marker, self.period = directory, marker or "BASE", period
        self.header = header or RinexHeader(marker=self.marker)
        self.country = country
        self.obs: RinexObsWriter | None = None
        self.nav_f = None
        self.nav_path = ""
        self.block: int | None = None
        self.files: list[str] = []
        self.lock: dict[tuple[str, str], tuple[int, float]] = {}
        self.interval = 1.0
        self.navs_written: set = set()
        self.epochs = 0
        os.makedirs(directory, exist_ok=True)

    def set_position(self, xyz, antenna_height: float = 0.0) -> None:
        self.header.approx_xyz = tuple(xyz)
        self.header.delta_hen = (antenna_height, 0.0, 0.0)

    def _open(self, t: float) -> None:
        self.close()
        sec = PERIODS[self.period]
        start = t - _utc_seconds(t) % sec
        self.block = int(_utc_seconds(t) // sec)
        name = rinex_name(self.marker, start, self.period, self.interval, self.country, "MO")
        path = os.path.join(self.directory, name)
        self.obs = RinexObsWriter(path, self.header)
        self.nav_path = os.path.join(self.directory, rinex_name(self.marker, start, self.period,
                                                                  self.interval, self.country, "MN"))
        self.nav_f = None
        self.navs_written = set()

    def add_epoch(self, ep: ObsEpoch) -> None:
        sec = PERIODS[self.period]
        if self.block is None or int(_utc_seconds(ep.t) // sec) != self.block:
            self._open(ep.t)
        lli = {}
        for sid, sigs in ep.sats.items():
            for code, s in sigs.items():
                prev = self.lock.get((sid, code))
                if prev is None or s.lock_ms < prev[0] or ep.t - prev[1] > 3 * self.interval + 1:
                    if prev is not None:
                        lli[(sid, code)] = 1
                self.lock[(sid, code)] = (s.lock_ms, ep.t)
        self.obs.add(ep, lli)
        self.epochs += 1

    def add_nav(self, eph, leap: int | None = None) -> None:
        """Write one ephemeris to the current period's navigation file (once per ephemeris)."""
        if self.block is None:
            return
        from castor.gnss import nav
        key = nav._key(eph)
        if key in self.navs_written:
            return
        self.navs_written.add(key)
        if self.nav_f is None:
            self.nav_f = open(self.nav_path, "w", newline="\n")
            self.nav_f.write(nav.rinex_nav_header(leap=leap))
            self.files.append(self.nav_path)
        self.nav_f.write(nav.rinex_nav_record(eph))
        self.nav_f.flush()

    def close(self) -> None:
        if self.obs is not None:
            p = self.obs.close()
            if p:
                self.files.append(p)
            self.obs = None
        if self.nav_f is not None:
            self.nav_f.close()
            self.nav_f = None
