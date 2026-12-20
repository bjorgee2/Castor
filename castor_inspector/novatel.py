"""NovAtel OEM7 receiver support (SMART7 rover): ASCII log parsing and commands.

The receiver's port carries a mix of traffic: NovAtel ASCII logs
(``#BESTPOSA,...*crc``), short-header ASCII logs (``%NAME,...*crc``),
abbreviated-ASCII command responses (``<OK`` / ``<ERROR:...``), port prompts
(``[COM1]``), NMEA sentences (``$GPGGA,...``), NovAtel binary logs
(``AA 44 12``) and RTCM 3 frames (``D3``).  :class:`NovatelStream` splits that
byte stream into typed items and skips binary and garbage without losing sync.

Sources (see the module's test file for the example logs used):

* Log layouts and enumerations: NovAtel's own message database,
  ``database/database.json`` in github.com/novatel/novatel_edie (the decoder
  library NovAtel publishes; database meta version 3.0.0, 2026-11-17).
* CRC: ``novatel_edie`` ``crc.hpp`` -- reflected polynomial 0xEDB88320,
  initial value 0, no final xor, over the bytes between the sync character and
  ``*``.  Checked against the example logs shipped with that library.
* RXSTATUS bit texts: github.com/novatel/novatel_oem7_driver
  ``receiverstatus_handler.cpp`` (NovAtel's ROS driver).

docs.novatel.com itself was not reachable when this was written, so where the
module states something that neither source covers it says so.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

__all__ = [
    "crc32", "AsciiLog", "NmeaSentence", "Response", "Prompt", "BinaryFrame",
    "NovatelStream", "BestPos", "parse_bestpos", "parse_bestsats",
    "parse_version", "parse_rxstatus", "parse_time", "parse_dop",
    "parse_bestvel", "parse_refstation", "parse", "POS_TYPES", "SOL_STATUS",
    "SAT_STATUS", "setup_commands", "command_bytes", "signals_used",
    "decode_ext_status",
]

# --------------------------------------------------------------------------
# CRC
# --------------------------------------------------------------------------
_CRC_TABLE: list[int] = []
for _i in range(256):
    _c = _i
    for _ in range(8):
        _c = (_c >> 1) ^ 0xEDB88320 if _c & 1 else _c >> 1
    _CRC_TABLE.append(_c)
del _i, _c


def crc32(data: bytes) -> int:
    """NovAtel 32-bit CRC (reflected 0xEDB88320, init 0, no final xor)."""
    crc = 0
    table = _CRC_TABLE
    for b in data:
        crc = table[(crc ^ b) & 0xFF] ^ (crc >> 8)
    return crc


def _crc24q(data: bytes) -> int:
    crc = 0
    for b in data:
        crc ^= b << 16
        for _ in range(8):
            crc <<= 1
            if crc & 0x1000000:
                crc ^= 0x1864CFB
    return crc & 0xFFFFFF


# --------------------------------------------------------------------------
# enumerations (names/meanings from NovAtel's message database)
# --------------------------------------------------------------------------
SOL_STATUS: dict[str, str] = {
    "SOL_COMPUTED": "Solution computed",
    "INSUFFICIENT_OBS": "Insufficient observations",
    "NO_CONVERGENCE": "No convergence",
    "SINGULARITY": "Singularity at parameters matrix",
    "COV_TRACE": "Covariance trace exceeds maximum (trace > 1000 m)",
    "TEST_DIST": "Test distance exceeded (max of 3 rejections if distance > 10 km)",
    "COLD_START": "Not yet converged from cold start",
    "V_H_LIMIT": "Height or velocity limits exceeded (export licensing restrictions)",
    "VARIANCE": "Variance exceeds limits",
    "RESIDUALS": "Residuals are too large",
    "DELTA_POS": "Delta position is too large",
    "NEGATIVE_VAR": "Negative variance",
    "OLD_SOLUTION": "The position is old",
    "INTEGRITY_WARNING": "Large residuals make position questionable (RAIM)",
    "INS_INACTIVE": "INS has not started yet",
    "INS_ALIGNING": "INS doing its coarse alignment",
    "INS_BAD": "INS position is bad",
    "IMU_UNPLUGGED": "No IMU detected",
    "PENDING": "Not enough satellites yet to verify a FIX POSITION",
    "INVALID_FIX": "Fixed position is not valid",
    "UNAUTHORIZED": "Position type not authorized (model/licence)",
    "ANTENNA_WARNING": "Antenna warning",
    "INVALID_RATE": "Selected logging rate is not supported for this solution type",
    "INS_AIDED": "INS aided",
}

# name -> (quality class, description).  Classes: none, single, dgps, float,
# fixed, ppp, other.
POS_TYPES: dict[str, tuple[str, str]] = {
    "NONE": ("none", "No solution"),
    "FIXEDPOS": ("other", "Position fixed by the FIX POSITION command"),
    "FIXEDHEIGHT": ("other", "Height fixed by the FIX HEIGHT/AUTO command"),
    "FIXEDVEL": ("other", "Velocity fixed by command"),
    "FLOATCONV": ("float", "Solution from floating-point carrier phase ambiguities"),
    "WIDELANE": ("float", "Solution from wide-lane ambiguities"),
    "NARROWLANE": ("float", "Solution from narrow-lane ambiguities"),
    "DOPPLER_VELOCITY": ("other", "Velocity computed using instantaneous Doppler"),
    "SINGLE": ("single", "Single point position"),
    "PSRDIFF": ("dgps", "Pseudorange differential solution"),
    "WAAS": ("dgps", "Solution calculated using SBAS corrections"),
    "PROPAGATED": ("other", "Propagated by a Kalman filter without new observations"),
    "OMNISTAR": ("dgps", "OmniSTAR VBS position"),
    "L1_FLOAT": ("float", "Single-frequency RTK float solution"),
    "IONOFREE_FLOAT": ("float", "Multi-frequency RTK float, iono-free combination"),
    "NARROW_FLOAT": ("float", "Multi-frequency RTK float solution"),
    "L1L2_FLOAT": ("float", "L1/L2 RTK float solution"),
    "L1L2_INT": ("fixed", "L1/L2 RTK fixed solution"),
    "L1L2_INT_VERIFIED": ("fixed", "L1/L2 RTK fixed solution, verified"),
    "L1_INT": ("fixed", "Single-frequency RTK solution with integer ambiguities"),
    "WIDE_INT": ("fixed", "Multi-frequency RTK, wide-lane integer ambiguities"),
    "NARROW_INT": ("fixed", "Multi-frequency RTK, narrow-lane integer ambiguities (full fix)"),
    "RTK_DIRECT_INS": ("other", "RTK status where the RTK filter is directly initialized from INS"),
    "INS_SBAS": ("dgps", "INS solution with SBAS-corrected GNSS"),
    "INS_PSRSP": ("single", "INS solution with single-point GNSS"),
    "INS_PSRDIFF": ("dgps", "INS solution with pseudorange-differential GNSS"),
    "INS_RTKFLOAT": ("float", "INS solution with RTK float GNSS"),
    "INS_RTKFIXED": ("fixed", "INS solution with RTK fixed GNSS"),
    "INS_OMNISTAR": ("dgps", "INS using OmniSTAR VBS"),
    "INS_OMNISTAR_HP": ("ppp", "INS using OmniSTAR HP"),
    "INS_OMNISTAR_XP": ("ppp", "INS using OmniSTAR XP"),
    "OMNISTAR_HP": ("ppp", "OmniSTAR high precision"),
    "OMNISTAR_XP": ("ppp", "OmniSTAR XP"),
    "CDGPS": ("dgps", "Position solution using CDGPS corrections"),
    "EXT_CONSTRAINED": ("other", "Externally constrained solution"),
    "PPP_CONVERGING": ("ppp", "Converging TerraStar-C/C PRO/X PPP solution"),
    "PPP": ("ppp", "Converged TerraStar-C/C PRO/X PPP solution"),
    "OPERATIONAL": ("other", "Solution accuracy within the ALIGN operational limit"),
    "WARNING": ("other", "Solution accuracy within the ALIGN warning limit"),
    "OUT_OF_BOUNDS": ("other", "Solution accuracy outside the ALIGN limits"),
    "INS_PPP_CONVERGING": ("ppp", "INS with converging PPP solution"),
    "INS_PPP": ("ppp", "INS with converged PPP solution"),
    "PPP_PLUS": ("ppp", "PPP+ solution"),
    "INS_PPP_PLUS": ("ppp", "INS with PPP+ solution"),
    "PPP_BASIC_CONVERGING": ("ppp", "Converging TerraStar-L PPP solution"),
    "PPP_BASIC": ("ppp", "Converged TerraStar-L PPP solution"),
    "INS_PPP_BASIC_CONVERGING": ("ppp", "INS with converging TerraStar-L PPP"),
    "INS_PPP_BASIC": ("ppp", "INS with converged TerraStar-L PPP"),
}

# Observation status used by BESTSATS / RTKSATS / PSRSATS.
SAT_STATUS: dict[str, str] = {
    "GOOD": "Observation is good (used in the solution)",
    "BADHEALTH": "Satellite is flagged bad health in ephemeris or almanac",
    "OLDEPHEMERIS": "Ephemeris more than 3 hours old",
    "ELEVATIONERROR": "Satellite below the elevation cutoff",
    "MISCLOSURE": "Observation too far from the predicted value",
    "NODIFFCORR": "No differential correction available for this satellite",
    "NOEPHEMERIS": "No ephemeris available",
    "INVALIDIODE": "IODE used is invalid",
    "LOCKEDOUT": "Satellite has been locked out (LOCKOUT command)",
    "LOWPOWER": "Satellite has low signal power",
    "OBSL2": "L2 observation not directly used in the solution",
    "UNKNOWN": "Observation of an unknown type, not used",
    "NOIONOCORR": "No ionosphere delay correction available",
    "NOTUSED": "Observation not used in the solution",
    "OBSL1": "L1 observation not directly used in the solution",
    "OBSE1": "E1 observation not directly used in the solution",
    "OBSL5": "L5 observation not directly used in the solution",
    "OBSE5": "E5 observation not directly used in the solution",
    "OBSB2": "B2 observation not directly used in the solution",
    "OBSB1": "B1 observation not directly used in the solution",
    "OBSB3": "B3 observation not directly used in the solution",
    "NOSIGNALMATCH": "Signal type does not match (e.g. base lacks the signal)",
    "SUPPLEMENTARY": "Used in the solution, but possibly de-weighted / used indirectly",
    "OBSE6": "Galileo E6 observation not directly used",
    "OBSL6": "QZSS L6 observation not directly used",
    "OBSL3": "L3 observation not directly used",
    "NA": "No observation available",
    "BAD_INTEGRITY": "Observation was an outlier and was eliminated from the solution",
    "LOSSOFLOCK": "Lock was broken on this signal",
    "NOAMBIGUITY": "No RTK ambiguity type resolved",
}
# Statuses that mean the satellite contributes to the solution.
SAT_USED = frozenset({"GOOD", "SUPPLEMENTARY"})

CLOCK_MODEL_STATUS = {
    "VALID": "The clock model is valid",
    "CONVERGING": "The clock model is near validity",
    "ITERATING": "The clock model is iterating towards validity",
    "INVALID": "The clock model is not valid",
    "ERROR": "Clock model error",
}
UTC_STATUS = {
    "INVALID": "UTC time is unknown",
    "VALID": "UTC time is correct",
    "WARNING": "UTC time uses the default leap-second offset",
}
# Header time status (GPS reference time quality).
TIME_STATUS = {
    "UNKNOWN": "Time validity is unknown",
    "APPROXIMATE": "Time is set approximately",
    "COARSEADJUSTING": "Time is approaching coarse precision",
    "COARSE": "Time is valid to coarse precision",
    "COARSESTEERING": "Time is coarse set and is being steered",
    "FREEWHEELING": "Position is lost and the range bias cannot be calculated",
    "FINEADJUSTING": "Time is adjusting to fine precision",
    "FINE": "Time has fine precision",
    "FINEBACKUPSTEERING": "Time is fine, steered by the backup system",
    "FINESTEERING": "Time is fine set and is being steered",
    "SATTIME": "Time from satellite (ephemeris/almanac only)",
    "EXTERNAL": "Time from an external source",
    "EXACT": "Time is known exactly",
}

PSR_IONO_CORRECTION = {
    0: "Unknown or default Klobuchar model",
    1: "Klobuchar broadcast",
    2: "SBAS broadcast",
    3: "Multi-frequency computed",
    4: "PSRDiff correction",
    5: "NovAtel blended iono value",
}

# Per-system signal bits of the BESTSATS/RTKSATS "signal mask" (database
# bitmask "SignalMask").
SAT_SIGNAL_BITS: dict[str, dict[int, str]] = {
    "GPS": {0: "L1", 1: "L2", 2: "L5"},
    "GLONASS": {0: "L1", 1: "L2", 2: "L3"},
    "GALILEO": {0: "E1", 1: "E5a", 2: "E5b", 3: "AltBOC", 4: "E6"},
    "BEIDOU": {0: "B1I", 1: "B2I", 2: "B3", 3: "B1C", 4: "B2a", 5: "B2b"},
    "QZSS": {0: "L1", 1: "L2", 2: "L5", 3: "L6"},
    "NAVIC": {2: "L5"},
}

# Signal masks at the end of BESTPOS.  NOT in the database at bit level; these
# bit assignments are from the OEM7 manual as remembered (unverified here).
GPS_GLO_MASK_BITS = {0: "GPS L1", 1: "GPS L2", 2: "GPS L5",
                     4: "GLONASS L1", 5: "GLONASS L2", 6: "GLONASS L3"}
GAL_BDS_MASK_BITS = {0: "Galileo E1", 1: "Galileo E5a", 2: "Galileo E5b",
                     3: "Galileo AltBOC", 4: "BeiDou B1", 5: "BeiDou B2",
                     6: "BeiDou B3", 7: "Galileo E6"}

# RXSTATUS bit texts (from NovAtel's OEM7 ROS driver).  Each entry is
# (text, severity) with severity 'error', 'warning' or 'info'.
_E, _W, _I = "error", "warning", "info"
RX_ERROR_BITS: dict[int, tuple[str, str]] = {
    0: ("DRAM failure", _E), 1: ("Invalid firmware", _E), 2: ("ROM failure", _E),
    4: ("ESN access failure", _E), 5: ("Authorization code invalid", _E),
    7: ("Supply voltage error", _E), 9: ("Temperature error", _E),
    10: ("MINOS failure", _E), 11: ("PLL RF error", _E), 15: ("NVM error", _E),
    16: ("Software resource limit exceeded", _E),
    17: ("Model invalid for this receiver", _E),
    20: ("Remote loading has begun", _E), 21: ("Export restriction", _E),
    22: ("Safe mode", _E), 31: ("Component hardware failure", _E),
}
RX_STATUS_BITS: dict[int, tuple[str, str]] = {
    0: ("Receiver error flag set (see error word)", _E),
    1: ("Temperature warning", _W), 2: ("Voltage supply warning", _W),
    3: ("Primary antenna not powered", _W), 4: ("LNA failure", _E),
    5: ("Primary antenna open circuit", _E),
    6: ("Primary antenna short circuit", _E), 7: ("CPU overload", _W),
    8: ("COM port transmit buffer overrun", _W), 11: ("Link overrun", _W),
    12: ("Input overrun", _W), 13: ("Aux transmit overrun", _W),
    14: ("Antenna gain out of range", _W), 15: ("Jammer detected", _W),
    16: ("INS reset", _W), 17: ("IMU communication failure", _W),
    18: ("GPS almanac invalid", _W), 19: ("Position solution invalid", _W),
    20: ("Position fixed (FIX POSITION active)", _I),
    21: ("Clock steering disabled", _W), 22: ("Clock model invalid", _W),
    23: ("External oscillator locked", _I),
    24: ("Software resource warning", _W),
    26: ("Status/error bits use OEM7 format", _I),
    27: ("Tracking mode: HDR", _I), 28: ("Digital filtering enabled", _I),
    29: ("Aux3 status event", _I), 30: ("Aux2 status event", _I),
    31: ("Aux1 status event", _I),
}
RX_AUX1_BITS: dict[int, tuple[str, str]] = {
    0: ("Jammer detected on RF1", _W), 1: ("Jammer detected on RF2", _W),
    2: ("Jammer detected on RF3", _W), 3: ("Position averaging on", _I),
    4: ("Jammer detected on RF4", _W), 5: ("Jammer detected on RF5", _W),
    6: ("Jammer detected on RF6", _W), 7: ("USB not connected", _I),
    8: ("USB1 buffer overrun", _W), 9: ("USB2 buffer overrun", _W),
    10: ("USB3 buffer overrun", _W), 12: ("Profile activation error", _W),
    13: ("Throttled Ethernet reception", _W), 18: ("Ethernet not connected", _I),
    19: ("ICOM1 buffer overrun", _W), 20: ("ICOM2 buffer overrun", _W),
    21: ("ICOM3 buffer overrun", _W), 22: ("NCOM1 buffer overrun", _W),
    23: ("NCOM2 buffer overrun", _W), 24: ("NCOM3 buffer overrun", _W),
    31: ("IMU measurement outlier detected", _W),
}
RX_AUX2_BITS: dict[int, tuple[str, str]] = {
    0: ("SPI communication failure", _E), 1: ("I2C communication failure", _E),
    2: ("COM4 buffer overrun", _W), 3: ("COM5 buffer overrun", _W),
    9: ("COM1 buffer overrun", _W), 10: ("COM2 buffer overrun", _W),
    11: ("COM3 buffer overrun", _W), 12: ("PLL RF1 unlock", _E),
    13: ("PLL RF2 unlock", _E), 14: ("PLL RF3 unlock", _E),
    15: ("PLL RF4 unlock", _E), 16: ("PLL RF5 unlock", _E),
    17: ("PLL RF6 unlock", _E), 18: ("CCOM1 buffer overrun", _W),
    19: ("CCOM2 buffer overrun", _W), 20: ("CCOM3 buffer overrun", _W),
    21: ("CCOM4 buffer overrun", _W), 22: ("CCOM5 buffer overrun", _W),
    23: ("CCOM6 buffer overrun", _W), 24: ("ICOM4 buffer overrun", _W),
    25: ("ICOM5 buffer overrun", _W), 26: ("ICOM6 buffer overrun", _W),
    27: ("ICOM7 buffer overrun", _W), 28: ("Secondary antenna not powered", _W),
    29: ("Secondary antenna open circuit", _W),
    30: ("Secondary antenna short circuit", _W),
    31: ("Reset loop detected", _E),
}
RX_AUX3_BITS: dict[int, tuple[str, str]] = {
    0: ("SCOM buffer overrun", _W), 1: ("WCOM1 buffer overrun", _W),
    2: ("FILE buffer overrun", _W),
    29: ("Web content is corrupt or does not exist", _W),
    30: ("RF calibration data present and in error", _E),
    31: ("RF calibration data exists and has no errors", _I),
}
RX_AUX4_BITS: dict[int, tuple[str, str]] = {
    0: ("<60% of available satellites are tracked well", _W),
    1: ("<15% of available satellites are tracked well", _E),
    12: ("Clock freewheeling due to bad position integrity", _W),
    14: ("Usable RTK corrections < 60%", _W),
    15: ("Usable RTK corrections < 15%", _E),
    16: ("Bad RTK geometry", _W), 19: ("Long RTK baseline", _W),
    20: ("Poor RTK COM link", _W), 21: ("Poor ALIGN COM link", _I),
    22: ("GLIDE not active", _I), 23: ("Bad PDP geometry", _I),
    24: ("No TerraStar subscription", _I), 28: ("Bad PPP geometry", _I),
    30: ("No INS alignment", _I), 31: ("INS not converged", _I),
}
_RX_WORD_TABLES = [("receiver", RX_STATUS_BITS), ("aux1", RX_AUX1_BITS),
                   ("aux2", RX_AUX2_BITS), ("aux3", RX_AUX3_BITS),
                   ("aux4", RX_AUX4_BITS)]


# --------------------------------------------------------------------------
# stream items
# --------------------------------------------------------------------------
@dataclass
class AsciiLog:
    """One NovAtel ASCII log.  ``fields`` are the data fields with surrounding
    double quotes removed; ``raw`` is the whole line without CR/LF."""
    name: str
    port: str
    week: int
    seconds: float
    time_status: str
    rx_status: int
    fields: list[str]
    crc_ok: bool
    raw: str
    sequence: int = 0
    idle: float = math.nan
    msg_def_crc: str = ""
    sw_version: int = 0
    short_header: bool = False

    @property
    def base_name(self) -> str:
        """Log name without the trailing ASCII 'A' (BESTPOSA -> BESTPOS)."""
        n = self.name
        return n[:-1] if n.endswith("A") and len(n) > 1 else n


class NmeaSentence(str):
    """An NMEA sentence (``$...``) without CR/LF."""

    @property
    def checksum_ok(self) -> bool | None:
        """True/False if a ``*hh`` checksum is present, None if not."""
        body, star, cs = self[1:].rpartition("*")
        if not star or len(cs) != 2:
            return None
        x = 0
        for ch in body.encode("ascii", "replace"):
            x ^= ch
        try:
            return x == int(cs, 16)
        except ValueError:
            return False

    @property
    def talker_type(self) -> str:
        """e.g. 'GPGGA' or 'GNGGA'."""
        return self[1:].split(",", 1)[0]


class Response(str):
    """Abbreviated-ASCII line starting with '<' (``<OK``, ``<ERROR:...``, or an
    abbreviated log line)."""

    @property
    def ok(self) -> bool:
        return self.startswith("<OK")

    @property
    def error(self) -> str | None:
        return self[len("<ERROR"):].lstrip(":") if self.startswith("<ERROR") else None


class Prompt(str):
    """Port prompt such as ``[COM1]`` that precedes command responses."""

    @property
    def port(self) -> str:
        return self.strip("[]")


@dataclass
class BinaryFrame:
    """A binary frame seen on the port: kind is 'rtcm3' or 'novatel'."""
    kind: str
    data: bytes
    message_id: int = 0


# --------------------------------------------------------------------------
# helpers
# --------------------------------------------------------------------------
def _split_fields(text: str) -> list[str]:
    """Split on commas outside double quotes and strip the quotes."""
    out: list[str] = []
    cur: list[str] = []
    quoted = False
    for ch in text:
        if ch == '"':
            quoted = not quoted
        elif ch == "," and not quoted:
            out.append("".join(cur))
            cur = []
        else:
            cur.append(ch)
    out.append("".join(cur))
    return out


def _f(s: str | None, default: float = math.nan) -> float:
    try:
        return float(s)  # type: ignore[arg-type]
    except (TypeError, ValueError):
        return default


def _i(s: str | None, default: int = 0) -> int:
    try:
        return int(s)  # type: ignore[arg-type]
    except (TypeError, ValueError):
        try:
            return int(float(s))  # type: ignore[arg-type]
        except (TypeError, ValueError):
            return default


def _h(s: str | None, default: int = 0) -> int:
    try:
        return int(s, 16)  # type: ignore[arg-type]
    except (TypeError, ValueError):
        return default


def _bits(word: int, table: dict[int, tuple[str, str]]) -> list[dict]:
    out = []
    for bit in range(32):
        if word & (1 << bit):
            text, sev = table.get(bit, (f"bit {bit} (undocumented here)", _I))
            out.append({"bit": bit, "text": text, "severity": sev})
    return out


def parse_ascii_line(line: str) -> AsciiLog | None:
    """Parse one ``#...*crc`` or ``%...*crc`` line (no CR/LF).  Returns None
    only if the line does not even have a header."""
    line = line.rstrip("\r\n")
    if len(line) < 2 or line[0] not in "#%":
        return None
    body, star, cs = line[1:].rpartition("*")
    if not star:
        body, cs = line[1:], ""
    try:
        crc_ok = len(cs) == 8 and crc32(body.encode("latin-1")) == int(cs, 16)
    except (ValueError, UnicodeEncodeError):
        crc_ok = False
    header, semi, data = body.partition(";")
    if not semi:
        return None
    h = header.split(",")
    name = h[0]
    if not name:
        return None
    fields = _split_fields(data) if data else []
    if line[0] == "%":  # short header: %NAME,week,seconds;
        return AsciiLog(name=name, port="", week=_i(h[1] if len(h) > 1 else None),
                        seconds=_f(h[2] if len(h) > 2 else None), time_status="",
                        rx_status=0, fields=fields, crc_ok=crc_ok, raw=line,
                        short_header=True)
    g = (h + [""] * 10)[:10]
    return AsciiLog(name=name, port=g[1], sequence=_i(g[2]), idle=_f(g[3]),
                    time_status=g[4], week=_i(g[5]), seconds=_f(g[6]),
                    rx_status=_h(g[7]), msg_def_crc=g[8], sw_version=_i(g[9]),
                    fields=fields, crc_ok=crc_ok, raw=line)


# --------------------------------------------------------------------------
# stream parser
# --------------------------------------------------------------------------
_PRINTABLE = frozenset(range(0x20, 0x7F)) | {0x09}
_NOVATEL_SYNC = b"\xaa\x44\x12"


class NovatelStream:
    """Incremental parser of a byte stream from the receiver.

    ``feed()`` returns, in order of arrival: :class:`AsciiLog` (``#``/``%``
    lines, including those with a bad CRC -- check ``crc_ok``),
    :class:`NmeaSentence`, :class:`Response` (``<...``) and :class:`Prompt`
    (``[COM1]``).  RTCM 3 and NovAtel binary frames are skipped (counted in
    ``binary_frames`` / ``binary_bytes``), or returned as :class:`BinaryFrame`
    when ``emit_binary=True``.  Other bytes are dropped and counted in
    ``garbage_bytes``.  Text lines may be split arbitrarily across feeds.
    """

    MAX_LINE = 65536      # RANGEA with many signals can be > 20 kB
    MAX_NMEA = 512
    MAX_BINARY = 65536 + 32

    def __init__(self, emit_binary: bool = False) -> None:
        self.emit_binary = emit_binary
        self._buf = bytearray()
        self.garbage_bytes = 0
        self.binary_frames = 0
        self.binary_bytes = 0
        self.bad_crc = 0

    def reset(self) -> None:
        self._buf.clear()

    def feed(self, data: bytes) -> list:
        self._buf += data
        out: list = []
        buf = self._buf
        i = 0
        n = len(buf)
        while i < n:
            b = buf[i]
            if b in (0x23, 0x25, 0x24, 0x3C):        # '#', '%', '$', '<'
                res = self._text_line(buf, i, n)
                if res is None:
                    break                              # need more data
                consumed, item = res
                if item is not None:
                    out.append(item)
                else:
                    self.garbage_bytes += consumed
                i += consumed
            elif b == 0x5B:                            # '[' prompt
                j = buf.find(b"]", i + 1, min(n, i + 16))
                if j < 0:
                    if n - i < 16 and all(c in _PRINTABLE for c in buf[i + 1:n]):
                        break
                    self.garbage_bytes += 1
                    i += 1
                    continue
                txt = bytes(buf[i:j + 1])
                if all(c in _PRINTABLE for c in txt) and 2 < len(txt) <= 14:
                    out.append(Prompt(txt.decode("ascii")))
                    i = j + 1
                else:
                    self.garbage_bytes += 1
                    i += 1
            elif b == 0xD3:                            # RTCM 3
                if n - i < 3:
                    break
                if buf[i + 1] & 0xFC:
                    self.garbage_bytes += 1
                    i += 1
                    continue
                length = ((buf[i + 1] & 0x03) << 8) | buf[i + 2]
                total = length + 6
                if n - i < total:
                    break
                frame = bytes(buf[i:i + total])
                if _crc24q(frame[:-3]) == int.from_bytes(frame[-3:], "big"):
                    self._binary(out, "rtcm3", frame,
                                 ((frame[3] << 4) | (frame[4] >> 4)) if length >= 2 else 0)
                    i += total
                else:
                    self.garbage_bytes += 1
                    i += 1
            elif b == 0xAA:                            # NovAtel binary
                if n - i < 3:
                    if bytes(buf[i:n]) == _NOVATEL_SYNC[:n - i]:
                        break
                    self.garbage_bytes += 1
                    i += 1
                    continue
                if bytes(buf[i:i + 3]) != _NOVATEL_SYNC:
                    self.garbage_bytes += 1
                    i += 1
                    continue
                if n - i < 10:
                    break
                hlen = buf[i + 3]
                mlen = buf[i + 8] | (buf[i + 9] << 8)
                total = hlen + mlen + 4
                if hlen < 10 or total > self.MAX_BINARY:
                    self.garbage_bytes += 1
                    i += 1
                    continue
                if n - i < total:
                    break
                frame = bytes(buf[i:i + total])
                if crc32(frame[:-4]) == int.from_bytes(frame[-4:], "little"):
                    self._binary(out, "novatel", frame, buf[i + 4] | (buf[i + 5] << 8))
                    i += total
                else:
                    self.garbage_bytes += 1
                    i += 1
            elif b in (0x0D, 0x0A):                    # stray line ends
                i += 1
            else:
                self.garbage_bytes += 1
                i += 1
        del buf[:i]
        return out

    def _binary(self, out: list, kind: str, frame: bytes, mid: int) -> None:
        self.binary_frames += 1
        self.binary_bytes += len(frame)
        if self.emit_binary:
            out.append(BinaryFrame(kind, frame, mid))

    def _text_line(self, buf: bytearray, i: int, n: int):
        """Returns None (incomplete), or (consumed, item-or-None)."""
        sync = buf[i]
        limit = self.MAX_NMEA if sync == 0x24 else self.MAX_LINE
        j = i + 1
        end = min(n, i + limit)
        while j < end:
            c = buf[j]
            if c in (0x0D, 0x0A):
                break
            if c not in _PRINTABLE:
                # control or binary byte inside the line: broken line.
                return (j - i, None)
            j += 1
        else:
            if n - i >= limit:
                return (1, None)        # no terminator within the limit
            return None                 # wait for more data
        text = bytes(buf[i:j]).decode("ascii")
        consumed = j - i
        # swallow the CR/LF pair
        while consumed + i < n and buf[i + consumed] in (0x0D, 0x0A) and consumed < j - i + 2:
            consumed += 1
        if sync in (0x23, 0x25):
            log = parse_ascii_line(text)
            if log is None:
                return (consumed, None)
            if not log.crc_ok:
                self.bad_crc += 1
            return (consumed, log)
        if sync == 0x24:
            if len(text) < 6 or "," not in text:
                return (consumed, None)
            return (consumed, NmeaSentence(text))
        return (consumed, Response(text))


# --------------------------------------------------------------------------
# log decoders
# --------------------------------------------------------------------------
# Logs whose body has the BESTPOS layout (per NovAtel's message database).
POSITION_LOGS = frozenset({"BESTPOS", "RTKPOS", "PSRPOS", "BESTGNSSPOS",
                           "MATCHEDPOS", "PPPPOS"})


@dataclass
class BestPos:
    """BESTPOS-layout position.  ``hgt`` is height above mean sea level
    (geoid); ``undulation`` is geoid minus ellipsoid separation, so the
    ellipsoidal height is ``hgt + undulation``.  ``kind`` is the log name
    without the ASCII suffix (``BESTPOS``, ``RTKPOS``, ``PSRPOS``...).
    For PSRPOS the n_l1/n_multi slots are reserved fields in the log."""
    kind: str
    sol_status: str
    pos_type: str
    quality: str
    lat: float
    lon: float
    hgt: float
    undulation: float
    datum: str
    sig_lat: float
    sig_lon: float
    sig_hgt: float
    stn_id: str
    diff_age: float
    sol_age: float
    n_tracked: int
    n_used: int
    n_l1: int
    n_multi: int
    ext_status: int
    gal_bds_mask: int
    gps_glo_mask: int
    week: int
    seconds: float
    reserved: str = ""

    @property
    def ellipsoidal_height(self) -> float:
        return self.hgt + self.undulation

    @property
    def sig_horizontal(self) -> float:
        return math.hypot(self.sig_lat, self.sig_lon)

    @property
    def valid(self) -> bool:
        return self.sol_status == "SOL_COMPUTED" and self.pos_type != "NONE"

    @property
    def pos_description(self) -> str:
        return POS_TYPES.get(self.pos_type, ("other", self.pos_type))[1]

    @property
    def ext(self) -> dict:
        return decode_ext_status(self.ext_status)

    @property
    def signals(self) -> list[str]:
        return signals_used(self.gps_glo_mask, self.gal_bds_mask)


def quality_of(pos_type: str) -> str:
    return POS_TYPES.get(pos_type, ("other", ""))[0]


def decode_ext_status(v: int) -> dict:
    """Extended solution status byte of BESTPOS-type logs."""
    iono = (v >> 1) & 0x07
    return {
        "rtk_verified": bool(v & 0x01),
        "iono_correction": PSR_IONO_CORRECTION.get(iono, f"type {iono}"),
        "rtk_assist_active": bool(v & 0x10),
        "antenna_info_missing": bool(v & 0x20),
        "terrain_compensation": bool(v & 0x80),
    }


def signals_used(gps_glo_mask: int, gal_bds_mask: int) -> list[str]:
    """Signals named by the BESTPOS masks (bit layout unverified, see
    GPS_GLO_MASK_BITS)."""
    out = [t for b, t in GPS_GLO_MASK_BITS.items() if gps_glo_mask & (1 << b)]
    out += [t for b, t in GAL_BDS_MASK_BITS.items() if gal_bds_mask & (1 << b)]
    return out


def parse_bestpos(log: AsciiLog) -> BestPos | None:
    """Decode BESTPOSA / RTKPOSA / PSRPOSA (and BESTGNSSPOS, MATCHEDPOS,
    PPPPOS, which share the layout).  None if the name or field count is
    wrong."""
    kind = log.base_name
    if kind not in POSITION_LOGS or len(log.fields) < 21:
        return None
    f = log.fields
    return BestPos(
        kind=kind, sol_status=f[0], pos_type=f[1], quality=quality_of(f[1]),
        lat=_f(f[2]), lon=_f(f[3]), hgt=_f(f[4]), undulation=_f(f[5]),
        datum=f[6], sig_lat=_f(f[7]), sig_lon=_f(f[8]), sig_hgt=_f(f[9]),
        stn_id=f[10], diff_age=_f(f[11]), sol_age=_f(f[12]),
        n_tracked=_i(f[13]), n_used=_i(f[14]), n_l1=_i(f[15]),
        n_multi=_i(f[16]), reserved=f[17], ext_status=_h(f[18]),
        gal_bds_mask=_h(f[19]), gps_glo_mask=_h(f[20]),
        week=log.week, seconds=log.seconds)


def _sat_signals(system: str, mask: int) -> list[str]:
    table = SAT_SIGNAL_BITS.get(system, {})
    return [table.get(b, f"bit{b}") for b in range(32) if mask & (1 << b)]


def parse_bestsats(log: AsciiLog) -> list[dict]:
    """BESTSATS / RTKSATS / PSRSATS / PPPSATS: one dict per entry with keys
    system, sat (string as logged, e.g. '9-2' for GLONASS slot 9 channel -2),
    prn (int slot/PRN), glo_freq (int or None), status, status_text, used,
    signal_mask, signals."""
    f = log.fields
    if not f:
        return []
    count = _i(f[0], -1)
    out: list[dict] = []
    k = 1
    while k + 3 < len(f) and (count < 0 or len(out) < count):
        system, sat, status, mask = f[k], f[k + 1], f[k + 2], f[k + 3]
        prn_s, freq = sat, None
        for sep in ("+", "-"):
            idx = sat.find(sep, 1)
            if idx > 0:
                prn_s, freq = sat[:idx], _i(sat[idx:], 0)
                break
        m = _h(mask)
        out.append({
            "system": system, "sat": sat, "prn": _i(prn_s, -1),
            "glo_freq": freq, "status": status,
            "status_text": SAT_STATUS.get(status, status),
            "used": status in SAT_USED, "signal_mask": m,
            "signals": _sat_signals(system, m),
        })
        k += 4
    return out


parse_rtksats = parse_bestsats


def parse_version(log: AsciiLog) -> dict:
    """VERSIONA: {'components': [...], 'model', 'psn', 'firmware', 'hw'}.
    The receiver's own card is the GPSCARD component."""
    f = log.fields
    comps = []
    k = 1
    while k + 7 < len(f):
        c = f[k:k + 8]
        comps.append({"type": c[0], "model": c[1], "psn": c[2], "hw_version": c[3],
                      "sw_version": c[4], "boot_version": c[5],
                      "compile_date": c[6], "compile_time": c[7]})
        k += 8
    main = next((c for c in comps if c["type"] == "GPSCARD"), comps[0] if comps else {})
    return {"components": comps, "model": main.get("model", ""),
            "psn": main.get("psn", ""), "firmware": main.get("sw_version", ""),
            "hw_version": main.get("hw_version", ""),
            "enclosure_psn": next((c["psn"] for c in comps if c["type"] == "ENCLOSURE"), "")}


def parse_rxstatus(log: AsciiLog) -> dict:
    """RXSTATUSA: error word + status words (receiver, aux1..aux4) with their
    priority/set/clear masks.  ``messages`` lists active conditions as dicts
    (word, bit, text, severity); ``errors``/``warnings`` are the texts."""
    f = log.fields
    error = _h(f[0]) if f else 0
    nwords = _i(f[1]) if len(f) > 1 else 0
    words = []
    for w in range(nwords):
        base = 2 + 4 * w
        if base >= len(f):
            break
        vals = [(_h(f[base + j]) if base + j < len(f) else 0) for j in range(4)]
        name = _RX_WORD_TABLES[w][0] if w < len(_RX_WORD_TABLES) else f"word{w}"
        words.append({"name": name, "status": vals[0], "priority_mask": vals[1],
                      "set_mask": vals[2], "clear_mask": vals[3]})
    messages = [dict(m, word="error") for m in _bits(error, RX_ERROR_BITS)]
    for w, wd in enumerate(words):
        table = _RX_WORD_TABLES[w][1] if w < len(_RX_WORD_TABLES) else {}
        messages += [dict(m, word=wd["name"]) for m in _bits(wd["status"], table)]
    return {
        "error_word": error, "words": words, "messages": messages,
        "errors": [m["text"] for m in messages if m["severity"] == _E],
        "warnings": [m["text"] for m in messages if m["severity"] == _W],
        "info": [m["text"] for m in messages if m["severity"] == _I],
        "ok": error == 0 and not any(m["severity"] != _I for m in messages),
    }


def decode_header_rx_status(word: int) -> list[dict]:
    """Decode the receiver status word carried in every log header."""
    return _bits(word, RX_STATUS_BITS)


def parse_time(log: AsciiLog) -> dict:
    """TIMEA: clock model, receiver clock offset (s) and its std dev, GPS-UTC
    offset (s), UTC date/time and UTC status."""
    f = (log.fields + [""] * 11)[:11]
    ms = _i(f[9])
    return {
        "clock_status": f[0], "clock_text": CLOCK_MODEL_STATUS.get(f[0], f[0]),
        "offset": _f(f[1]), "offset_std": _f(f[2]), "utc_offset": _f(f[3]),
        "utc_year": _i(f[4]), "utc_month": _i(f[5]), "utc_day": _i(f[6]),
        "utc_hour": _i(f[7]), "utc_minute": _i(f[8]), "utc_ms": ms,
        "utc_status": f[10], "utc_text": UTC_STATUS.get(f[10], f[10]),
        "utc_iso": (f"{_i(f[4]):04d}-{_i(f[5]):02d}-{_i(f[6]):02d}T"
                    f"{_i(f[7]):02d}:{_i(f[8]):02d}:{ms // 1000:02d}.{ms % 1000:03d}Z"),
    }


def parse_dop(log: AsciiLog) -> dict:
    """PSRDOPA / RTKDOPA (gdop, pdop, hdop, htdop, tdop, cutoff, sats) and
    PSRDOP2A / RTKDOP2A (gdop, pdop, hdop, vdop, per-system tdop)."""
    f = log.fields
    if log.base_name.endswith("DOP2"):
        out = {"gdop": _f(f[0] if f else None), "pdop": _f(f[1] if len(f) > 1 else None),
               "hdop": _f(f[2] if len(f) > 2 else None),
               "vdop": _f(f[3] if len(f) > 3 else None), "tdop": {}}
        n = _i(f[4]) if len(f) > 4 else 0
        for k in range(n):
            if 6 + 2 * k <= len(f):
                out["tdop"][f[5 + 2 * k]] = _f(f[6 + 2 * k])
        return out
    g = (f + [""] * 7)
    n = _i(g[6])
    return {"gdop": _f(g[0]), "pdop": _f(g[1]), "hdop": _f(g[2]),
            "htdop": _f(g[3]), "tdop": _f(g[4]), "cutoff": _f(g[5]),
            "sats": [_i(x) for x in f[7:7 + n]]}


def parse_bestvel(log: AsciiLog) -> dict:
    """BESTVELA / RTKVELA / PSRVELA: status, type, latency, age, horizontal
    speed (m/s), track over ground (deg), vertical speed (m/s)."""
    f = (log.fields + [""] * 8)[:8]
    return {"sol_status": f[0], "vel_type": f[1], "latency": _f(f[2]),
            "diff_age": _f(f[3]), "hor_speed": _f(f[4]), "track": _f(f[5]),
            "vert_speed": _f(f[6])}


def parse_refstation(log: AsciiLog) -> dict:
    """REFSTATIONA: the base station the rover is using -- status word, ECEF
    X/Y/Z (m), health, type (RTCMV3 etc.) and station id.  Use it to compute
    the rover-to-base baseline length."""
    f = (log.fields + [""] * 7)[:7]
    return {"status": _h(f[0]), "valid": _h(f[0]) == 0, "x": _f(f[1]),
            "y": _f(f[2]), "z": _f(f[3]), "health": _i(f[4]), "type": f[5],
            "stn_id": f[6]}


_DECODERS = {
    "BESTSATS": parse_bestsats, "RTKSATS": parse_bestsats,
    "PSRSATS": parse_bestsats, "PPPSATS": parse_bestsats,
    "VERSION": parse_version, "RXSTATUS": parse_rxstatus, "TIME": parse_time,
    "PSRDOP": parse_dop, "RTKDOP": parse_dop, "PSRDOP2": parse_dop,
    "RTKDOP2": parse_dop, "BESTVEL": parse_bestvel, "RTKVEL": parse_bestvel,
    "PSRVEL": parse_bestvel, "REFSTATION": parse_refstation,
}


def parse(log: AsciiLog):
    """Decode any supported log; returns None for unsupported ones.  Never
    raises on malformed field contents."""
    name = log.base_name
    try:
        if name in POSITION_LOGS:
            return parse_bestpos(log)
        fn = _DECODERS.get(name)
        return fn(log) if fn else None
    except (IndexError, ValueError, TypeError):
        return None


# --------------------------------------------------------------------------
# commands
# --------------------------------------------------------------------------
def _ontime(rate: float) -> str:
    return f"{rate:g}"


def setup_commands(port: str = "THISPORT", rate: float = 1.0, gga: bool = True,
                   accept_rtcm: bool = True, unlog_first: bool = False,
                   rtk_logs: bool = True) -> list[str]:
    """Command lines (no CR/LF) that make the receiver log what the inspector
    needs on ``port``.

    * ``LOG <port> VERSIONA ONCE`` -- model, PSN, firmware.
    * ``LOG <port> BESTPOSA ONTIME <rate>`` -- position, solution/position
      type, sigmas, differential age, base station id, satellite counts.
    * ``LOG <port> BESTSATSA ONTIME <5*rate>`` -- per-satellite status.
    * ``LOG <port> RXSTATUSA ONCHANGED`` -- receiver error/status words
      (antenna open/short, temperature, buffer overruns, RTK link quality).
    * ``LOG <port> TIMEA ONTIME 10`` and ``PSRDOPA ONCHANGED``.
    * with ``rtk_logs``: ``RTKPOSA``/``RTKSATSA`` at the BESTPOS/BESTSATS
      rates and ``REFSTATIONA ONCHANGED`` (base ECEF position and id in use).
    * with ``gga``: ``LOG <port> GPGGA ONTIME <rate>`` -- the GGA sentence the
      NTRIP client forwards to network (VRS/MAC) casters.
    * with ``accept_rtcm``: ``INTERFACEMODE <port> AUTO NOVATEL ON`` so the
      same port accepts both NovAtel commands and the RTCM 3 corrections the
      app relays.  ``RTCMV3`` as receive mode would stop the port from taking
      commands; ``AUTO`` auto-detects correction formats and still takes
      commands (secondary sources; manual not reachable when written).
      ``INTERFACEMODE`` needs a real port name: with ``THISPORT`` it is sent
      as ``INTERFACEMODE AUTO NOVATEL ON`` (port omitted = the port the
      command arrives on -- unverified, so pass the real port, e.g. COM1, when
      known).
    * ``unlog_first`` prepends ``UNLOGALL <port>``.  Off by default: it drops
      every log the user configured on that port (only that port; logs on
      other ports and the saved configuration are untouched).

    Nothing here sends ``SAVECONFIG``: the changes are lost at the next power
    cycle unless the user saves them on purpose.
    """
    r = _ontime(rate)
    slow = _ontime(max(rate * 5, 1.0))
    cmds: list[str] = []
    if unlog_first:
        cmds.append(f"UNLOGALL {port}")
    if accept_rtcm:
        if port.upper() == "THISPORT":
            cmds.append("INTERFACEMODE AUTO NOVATEL ON")
        else:
            cmds.append(f"INTERFACEMODE {port} AUTO NOVATEL ON")
    cmds += [
        f"LOG {port} VERSIONA ONCE",
        f"LOG {port} BESTPOSA ONTIME {r}",
        f"LOG {port} BESTSATSA ONTIME {slow}",
        f"LOG {port} RXSTATUSA ONCHANGED",
        f"LOG {port} TIMEA ONTIME 10",
        f"LOG {port} PSRDOPA ONCHANGED",
    ]
    if rtk_logs:
        cmds += [f"LOG {port} RTKPOSA ONTIME {r}",
                 f"LOG {port} RTKSATSA ONTIME {slow}",
                 f"LOG {port} REFSTATIONA ONCHANGED"]
    if gga:
        cmds.append(f"LOG {port} GPGGA ONTIME {r}")
    return cmds


def query_commands(port: str = "THISPORT") -> list[str]:
    """Read-only queries: current INTERFACEMODE, RTK correction source, RTK
    network mode and the list of active logs (LOGLIST).  OEM7 lets settings
    commands be read back as logs; RTKSOURCEA / RTKNETWORKA as logs is
    assumed from that and not verified against the manual."""
    return [f"LOG {port} INTERFACEMODEA ONCE", f"LOG {port} RTKSOURCEA ONCE",
            f"LOG {port} RTKNETWORKA ONCE", f"LOG {port} LOGLISTA ONCE"]


def command_bytes(cmd: str) -> bytes:
    """Encode a command line for the receiver (ASCII + CR/LF)."""
    return cmd.rstrip("\r\n").encode("ascii") + b"\r\n"
