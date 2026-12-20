"""GNSS systems, RTCM MSM signal IDs, RINEX observation codes and carrier frequencies."""
from __future__ import annotations

CLIGHT = 299792458.0

SYSTEMS = {"G": "GPS", "R": "GLONASS", "E": "Galileo", "C": "BeiDou", "J": "QZSS", "S": "SBAS", "I": "NavIC"}
SYS_ORDER = "GRECJSI"

# MSM message base (first digits) -> system letter: 107x GPS, 108x GLONASS, ...
MSM_SYSTEM = {107: "G", 108: "R", 109: "E", 110: "S", 111: "J", 112: "C", 113: "I"}

# MSM signal ID (1..32) -> RINEX 3.04 code (band digit + attribute); RTCM 10403.3 tables 3.5-91 .. 3.5-108
MSM_SIGNALS: dict[str, dict[int, str]] = {
    "G": {2: "1C", 3: "1P", 4: "1W", 8: "2C", 9: "2P", 10: "2W", 15: "2S", 16: "2L", 17: "2X",
          22: "5I", 23: "5Q", 24: "5X", 30: "1S", 31: "1L", 32: "1X"},
    "R": {2: "1C", 3: "1P", 8: "2C", 9: "2P", 11: "3I", 12: "3Q", 13: "3X"},
    "E": {2: "1C", 3: "1A", 4: "1B", 5: "1X", 6: "1Z", 8: "6C", 9: "6A", 10: "6B", 11: "6X", 12: "6Z",
          14: "7I", 15: "7Q", 16: "7X", 18: "8I", 19: "8Q", 20: "8X", 22: "5I", 23: "5Q", 24: "5X"},
    "S": {2: "1C", 22: "5I", 23: "5Q", 24: "5X"},
    "J": {2: "1C", 9: "6S", 10: "6L", 11: "6X", 15: "2S", 16: "2L", 17: "2X", 22: "5I", 23: "5Q",
          24: "5X", 30: "1S", 31: "1L", 32: "1X"},
    "C": {2: "2I", 3: "2Q", 4: "2X", 8: "6I", 9: "6Q", 10: "6X", 14: "7I", 15: "7Q", 16: "7X",
          22: "5D", 23: "5P", 24: "5X", 25: "7D", 30: "1D", 31: "1P", 32: "1X"},
    "I": {22: "5A"},
}

# carrier frequency per system and RINEX band digit (Hz); GLONASS FDMA bands handled in freq()
FREQS = {
    "G": {"1": 1575.42e6, "2": 1227.60e6, "5": 1176.45e6},
    "J": {"1": 1575.42e6, "2": 1227.60e6, "5": 1176.45e6, "6": 1278.75e6},
    "S": {"1": 1575.42e6, "5": 1176.45e6},
    "E": {"1": 1575.42e6, "5": 1176.45e6, "7": 1207.14e6, "8": 1191.795e6, "6": 1278.75e6},
    "C": {"2": 1561.098e6, "1": 1575.42e6, "5": 1176.45e6, "7": 1207.14e6, "8": 1191.795e6, "6": 1268.52e6},
    "R": {"3": 1202.025e6, "4": 1600.995e6, "6": 1248.06e6},
    "I": {"5": 1176.45e6, "9": 2492.028e6},
}

BAND_NAMES = {
    "G": {"1": "L1", "2": "L2", "5": "L5"}, "J": {"1": "L1", "2": "L2", "5": "L5", "6": "L6"},
    "S": {"1": "L1", "5": "L5"}, "E": {"1": "E1", "5": "E5a", "7": "E5b", "8": "E5", "6": "E6"},
    "C": {"2": "B1I", "1": "B1C", "5": "B2a", "7": "B2", "8": "B2a+b", "6": "B3"},
    "R": {"1": "G1", "2": "G2", "3": "G3"}, "I": {"5": "L5", "9": "S"},
}


def freq(sys: str, code: str, fcn: int | None = None) -> float | None:
    """Carrier frequency (Hz) of a signal; GLONASS G1/G2 need the frequency channel number."""
    band = code[0]
    if sys == "R" and band in "12":
        if fcn is None:
            return None
        return (1602e6 + fcn * 0.5625e6) if band == "1" else (1246e6 + fcn * 0.4375e6)
    return FREQS.get(sys, {}).get(band)


def wavelength(sys: str, code: str, fcn: int | None = None) -> float | None:
    f = freq(sys, code, fcn)
    return CLIGHT / f if f else None


def band_name(sys: str, code: str) -> str:
    return BAND_NAMES.get(sys, {}).get(code[0], "B" + code[0])


def sat_id(sys: str, prn: int) -> str:
    return f"{sys}{prn:02d}"


# preferred tracking code per band, for choosing one signal per frequency (quality checks, SPP)
CODE_PRIORITY = {
    "G": {"1": "CWPSLX", "2": "WPLXSC", "5": "QXI"},
    "J": {"1": "CSLX", "2": "LXS", "5": "QXI", "6": "LSX"},
    "S": {"1": "C", "5": "IQX"},
    "E": {"1": "CXBAZ", "5": "QXI", "7": "QXI", "8": "QXI", "6": "CXBAZ"},
    "C": {"2": "IXQ", "1": "PXD", "5": "PXD", "7": "IXQD", "6": "IXQ", "8": "X"},
    "R": {"1": "CP", "2": "PC", "3": "QXI"},
    "I": {"5": "A"},
}

# the two bands used for dual-frequency combinations (ionosphere-free, multipath, slips)
PRIMARY_BANDS = {"G": ("1", "2"), "J": ("1", "2"), "E": ("1", "5"), "C": ("2", "6"),
                 "R": ("1", "2"), "S": ("1", "5"), "I": ("5", "9")}


def best_code(sys: str, band: str, codes) -> str | None:
    """Pick the preferred signal of a band among the codes present (e.g. '1C' over '1W')."""
    present = [c for c in codes if c[0] == band]
    if not present:
        return None
    order = CODE_PRIORITY.get(sys, {}).get(band, "")
    return min(present, key=lambda c: order.index(c[1]) if c[1] in order else 99)
