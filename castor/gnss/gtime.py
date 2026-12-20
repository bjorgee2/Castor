"""GNSS time scales.

All times inside the multi-GNSS code are *GPS seconds*: continuous seconds of
GPS time since 1980-01-06 00:00:00 (no leap seconds).  Helpers convert from
the week/time-of-week, day/time-of-day and other representations that RTCM
messages carry; those are ambiguous, so they are resolved against an
approximate time (the computer clock for live data, the file date for replays).
"""
from __future__ import annotations

import datetime as _dt

WEEK = 604800.0
DAY = 86400.0
GPS_EPOCH = _dt.datetime(1980, 1, 6, tzinfo=_dt.timezone.utc)
BDS_WEEK0 = 1356           # BDT week 0 = GPS week 1356 (2006-01-01)
BDT_OFFSET = 14.0          # GPS time = BDT + 14 s
GST_WEEK0 = 1024           # Galileo system time week 0 = GPS week 1024

# (first UTC instant it applies, GPS-UTC seconds)
_LEAPS = [
    (_dt.datetime(2017, 1, 1), 18), (_dt.datetime(2015, 7, 1), 17), (_dt.datetime(2012, 7, 1), 16),
    (_dt.datetime(2009, 1, 1), 15), (_dt.datetime(2006, 1, 1), 14), (_dt.datetime(1999, 1, 1), 13),
    (_dt.datetime(1997, 7, 1), 12), (_dt.datetime(1996, 1, 1), 11), (_dt.datetime(1994, 7, 1), 10),
    (_dt.datetime(1993, 7, 1), 9), (_dt.datetime(1992, 7, 1), 8), (_dt.datetime(1991, 1, 1), 7),
    (_dt.datetime(1990, 1, 1), 6), (_dt.datetime(1988, 1, 1), 5), (_dt.datetime(1985, 7, 1), 4),
    (_dt.datetime(1983, 7, 1), 3), (_dt.datetime(1982, 7, 1), 2), (_dt.datetime(1981, 7, 1), 1),
]


def leap_seconds_utc(utc: _dt.datetime) -> int:
    u = utc.replace(tzinfo=None)
    for start, n in _LEAPS:
        if u >= start:
            return n
    return 0


def leap_seconds_gps(gps_s: float) -> int:
    """GPS-UTC at a GPS time."""
    approx = GPS_EPOCH.replace(tzinfo=None) + _dt.timedelta(seconds=gps_s)
    n = leap_seconds_utc(approx - _dt.timedelta(seconds=18))
    return leap_seconds_utc(approx - _dt.timedelta(seconds=n))


def from_week_tow(week: int, tow: float) -> float:
    return week * WEEK + tow


def week_tow(gps_s: float) -> tuple[int, float]:
    w = int(gps_s // WEEK)
    return w, gps_s - w * WEEK


def utc_to_gps(utc: _dt.datetime) -> float:
    if utc.tzinfo is None:
        utc = utc.replace(tzinfo=_dt.timezone.utc)
    return (utc - GPS_EPOCH).total_seconds() + leap_seconds_utc(utc)


def gps_to_utc(gps_s: float) -> _dt.datetime:
    return GPS_EPOCH + _dt.timedelta(seconds=gps_s - leap_seconds_gps(gps_s))


def gps_to_datetime(gps_s: float) -> _dt.datetime:
    """GPS time as a calendar date/time *in the GPS time scale* (as RINEX writes it)."""
    return GPS_EPOCH + _dt.timedelta(seconds=gps_s)


def now_gps() -> float:
    return utc_to_gps(_dt.datetime.now(_dt.timezone.utc))


def nearest(t: float, period: float, approx: float) -> float:
    """The time congruent to ``t`` modulo ``period`` that is closest to ``approx``."""
    k = round((approx - t) / period)
    return t + k * period


def resolve_tow(tow: float, approx: float) -> float:
    """GPS seconds from a time of week (GPS/Galileo/QZSS scale)."""
    return nearest(tow, WEEK, approx)


def resolve_bdt_tow(tow_bdt: float, approx: float) -> float:
    return nearest(tow_bdt + BDT_OFFSET, WEEK, approx)


def resolve_glo_tod(tod_glo: float, approx: float) -> float:
    """GPS seconds from GLONASS time of day (UTC(SU) + 3 h)."""
    t = tod_glo - 10800.0                          # -> UTC time of day
    t_gps = nearest(t, DAY, approx - leap_seconds_gps(approx))
    return t_gps + leap_seconds_gps(approx)


def resolve_week(week_mod: int, bits: int, approx: float, offset: int = 0) -> int:
    """Full GPS-scale week from a truncated week number (``offset`` = week 0 of that system in GPS weeks)."""
    approx_week = int(approx // WEEK) - offset
    period = 1 << bits
    k = round((approx_week - week_mod) / period)
    return week_mod + k * period + offset
