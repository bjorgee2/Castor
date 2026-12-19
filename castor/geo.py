"""Coordinate helpers and NMEA GGA parsing."""
from __future__ import annotations

import math
import re
from dataclasses import dataclass

A = 6378137.0
F = 1 / 298.257223563
E2 = F * (2 - F)


def llh_to_ecef(lat_deg: float, lon_deg: float, h: float) -> tuple[float, float, float]:
    lat, lon = math.radians(lat_deg), math.radians(lon_deg)
    n = A / math.sqrt(1 - E2 * math.sin(lat) ** 2)
    return ((n + h) * math.cos(lat) * math.cos(lon),
            (n + h) * math.cos(lat) * math.sin(lon),
            (n * (1 - E2) + h) * math.sin(lat))


def ecef_to_llh(x: float, y: float, z: float) -> tuple[float, float, float]:
    lon = math.atan2(y, x)
    p = math.hypot(x, y)
    if p < 1e-9 and abs(z) < 1e-9:
        return 0.0, 0.0, -A
    lat = math.atan2(z, p * (1 - E2))
    h = 0.0
    for _ in range(10):
        n = A / math.sqrt(1 - E2 * math.sin(lat) ** 2)
        h = p / math.cos(lat) - n if abs(math.cos(lat)) > 1e-12 else abs(z) - n * (1 - E2)
        lat = math.atan2(z, p * (1 - E2 * n / (n + h)))
    return math.degrees(lat), math.degrees(lon), h


def distance_km(lat1: float, lon1: float, lat2: float, lon2: float) -> float:
    """Great-circle distance in kilometres."""
    r = 6371.0088
    p1, p2 = math.radians(lat1), math.radians(lat2)
    dp, dl = p2 - p1, math.radians(lon2 - lon1)
    a = math.sin(dp / 2) ** 2 + math.cos(p1) * math.cos(p2) * math.sin(dl / 2) ** 2
    return 2 * r * math.asin(min(1.0, math.sqrt(a)))


@dataclass
class Fix:
    lat: float
    lon: float
    height: float
    quality: int
    sats: int
    raw: str


_GGA_RE = re.compile(rb"\$(?:GP|GN|GL|GA|GB|BD|GQ)GGA,[^\r\n$]*")


def nmea_checksum_ok(sentence: str) -> bool:
    if "*" not in sentence:
        return True  # many rovers omit it; accept
    body, _, cs = sentence[1:].partition("*")
    calc = 0
    for ch in body:
        calc ^= ord(ch)
    try:
        return calc == int(cs[:2], 16)
    except ValueError:
        return False


def parse_gga(sentence: str) -> Fix | None:
    sentence = sentence.strip()
    if not nmea_checksum_ok(sentence):
        return None
    parts = sentence.split("*")[0].split(",")
    if len(parts) < 10 or not parts[2] or not parts[4]:
        return None
    try:
        lat = int(parts[2][:2]) + float(parts[2][2:]) / 60.0
        if parts[3] == "S":
            lat = -lat
        lon = int(parts[4][:3]) + float(parts[4][3:]) / 60.0
        if parts[5] == "W":
            lon = -lon
        quality = int(parts[6] or 0)
        sats = int(parts[7] or 0)
        height = float(parts[9] or 0) + (float(parts[11]) if len(parts) > 11 and parts[11] else 0.0)
    except (ValueError, IndexError):
        return None
    if not (-90 <= lat <= 90 and -180 <= lon <= 180):
        return None
    if lat == 0 and lon == 0:
        return None
    return Fix(lat, lon, height, quality, sats, sentence)


def find_ggas(data: bytes) -> list[Fix]:
    """Extract every parseable GGA sentence from a chunk of client upload."""
    fixes = []
    for m in _GGA_RE.finditer(data):
        fix = parse_gga(m.group(0).decode("ascii", "replace"))
        if fix:
            fixes.append(fix)
    return fixes


def make_gga(lat: float, lon: float, height: float = 0.0, utc: str = "000000.00") -> str:
    """Build a GGA sentence (used when pulling network streams that need a position)."""
    ns, ew = ("N" if lat >= 0 else "S"), ("E" if lon >= 0 else "W")
    alat, alon = abs(lat), abs(lon)
    lat_s = f"{int(alat):02d}{(alat - int(alat)) * 60:08.5f}"
    lon_s = f"{int(alon):03d}{(alon - int(alon)) * 60:08.5f}"
    body = f"GPGGA,{utc},{lat_s},{ns},{lon_s},{ew},1,12,1.0,{height:.3f},M,0.000,M,,"
    cs = 0
    for ch in body:
        cs ^= ord(ch)
    return f"${body}*{cs:02X}\r\n"
