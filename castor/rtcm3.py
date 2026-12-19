"""RTCM 3.x framing, CRC and the few message codecs the caster needs.

The caster never needs to understand observation messages; it only has to:
  * split a byte stream into RTCM 3 frames (so streams can be switched or
    filtered on frame boundaries),
  * read the reference station position from 1005/1006,
  * write 1005/1006/1033 messages (descriptor injection, tests).
"""
from __future__ import annotations

from dataclasses import dataclass

PREAMBLE = 0xD3
MAX_PAYLOAD = 1023


def _make_crc_table() -> list[int]:
    table = []
    for i in range(256):
        crc = i << 16
        for _ in range(8):
            crc <<= 1
            if crc & 0x1000000:
                crc ^= 0x1864CFB
        table.append(crc & 0xFFFFFF)
    return table


_CRC_TABLE = _make_crc_table()


def crc24q(data: bytes) -> int:
    crc = 0
    for b in data:
        crc = ((crc << 8) & 0xFFFFFF) ^ _CRC_TABLE[(crc >> 16) ^ b]
    return crc


# --------------------------------------------------------------------------
# bit helpers
# --------------------------------------------------------------------------
def getbitu(buf: bytes, pos: int, length: int) -> int:
    value = 0
    for i in range(pos, pos + length):
        value = (value << 1) | ((buf[i >> 3] >> (7 - (i & 7))) & 1)
    return value


def getbits(buf: bytes, pos: int, length: int) -> int:
    value = getbitu(buf, pos, length)
    if length > 0 and value & (1 << (length - 1)):
        value -= 1 << length
    return value


class BitWriter:
    def __init__(self) -> None:
        self.bits: list[int] = []

    def u(self, value: int, length: int) -> "BitWriter":
        for i in range(length - 1, -1, -1):
            self.bits.append((value >> i) & 1)
        return self

    def s(self, value: int, length: int) -> "BitWriter":
        return self.u(value & ((1 << length) - 1), length)

    def to_bytes(self) -> bytes:
        bits = self.bits + [0] * (-len(self.bits) % 8)
        out = bytearray()
        for i in range(0, len(bits), 8):
            byte = 0
            for b in bits[i:i + 8]:
                byte = (byte << 1) | b
            out.append(byte)
        return bytes(out)


# --------------------------------------------------------------------------
# framing
# --------------------------------------------------------------------------
def frame(payload: bytes) -> bytes:
    if len(payload) > MAX_PAYLOAD:
        raise ValueError("RTCM payload too long")
    head = bytes([PREAMBLE, (len(payload) >> 8) & 0x03, len(payload) & 0xFF])
    body = head + payload
    crc = crc24q(body)
    return body + bytes([(crc >> 16) & 0xFF, (crc >> 8) & 0xFF, crc & 0xFF])


def message_type(frame_bytes: bytes) -> int:
    """Message number of a complete frame (0 if empty)."""
    if len(frame_bytes) < 6 + 2:
        return 0
    return getbitu(frame_bytes, 24, 12)


def payload_of(frame_bytes: bytes) -> bytes:
    return frame_bytes[3:-3]


class Framer:
    """Incremental RTCM 3 frame extractor.

    ``feed`` returns complete, CRC-checked frames.  Bytes that are not part of a
    valid frame are counted in ``junk_bytes`` and dropped.
    """

    def __init__(self) -> None:
        self._buf = bytearray()
        self.frames = 0
        self.crc_errors = 0
        self.junk_bytes = 0

    @staticmethod
    def _later_valid(buf: bytearray) -> int:
        pos = buf.find(PREAMBLE, 1)
        while pos > 0 and pos + 6 <= len(buf):
            if not buf[pos + 1] & 0xFC:
                total = (((buf[pos + 1] & 0x03) << 8) | buf[pos + 2]) + 6
                if pos + total <= len(buf):
                    cand = bytes(buf[pos:pos + total])
                    if crc24q(cand[:-3]) == int.from_bytes(cand[-3:], "big"):
                        return pos
            pos = buf.find(PREAMBLE, pos + 1)
        return 0

    def feed(self, data: bytes) -> list[bytes]:
        self._buf += data
        out: list[bytes] = []
        buf = self._buf
        while True:
            start = buf.find(PREAMBLE)
            if start < 0:
                self.junk_bytes += len(buf)
                buf.clear()
                break
            if start:
                self.junk_bytes += start
                del buf[:start]
            if len(buf) < 3:
                break
            if buf[1] & 0xFC:  # reserved bits must be zero
                self.junk_bytes += 1
                del buf[:1]
                continue
            length = ((buf[1] & 0x03) << 8) | buf[2]
            total = length + 6
            if len(buf) < total:
                # A false preamble can claim a long length and stall the
                # stream; if a complete valid frame starts later, resync to it.
                later = self._later_valid(buf)
                if later:
                    self.junk_bytes += later
                    del buf[:later]
                    continue
                break
            candidate = bytes(buf[:total])
            crc = (candidate[-3] << 16) | (candidate[-2] << 8) | candidate[-1]
            if crc24q(candidate[:-3]) != crc:
                self.crc_errors += 1
                self.junk_bytes += 1
                del buf[:1]
                continue
            out.append(candidate)
            self.frames += 1
            del buf[:total]
        if len(buf) > 4 * 1024:  # never hold on to an unbounded tail
            self.junk_bytes += len(buf)
            buf.clear()
        return out


# --------------------------------------------------------------------------
# station messages
# --------------------------------------------------------------------------
@dataclass
class StationInfo:
    station_id: int
    x: float
    y: float
    z: float
    height: float = 0.0  # antenna height (1006 only)
    gps: bool = True
    glonass: bool = False
    galileo: bool = False


def decode_1005_1006(frame_bytes: bytes) -> StationInfo | None:
    p = payload_of(frame_bytes)
    mt = getbitu(p, 0, 12)
    if mt not in (1005, 1006) or len(p) < 19:
        return None
    pos = 12
    sta = getbitu(p, pos, 12); pos += 12
    pos += 6  # ITRF realization year
    gps = getbitu(p, pos, 1); pos += 1
    glo = getbitu(p, pos, 1); pos += 1
    gal = getbitu(p, pos, 1); pos += 1
    pos += 1  # reference-station indicator
    x = getbits(p, pos, 38) * 1e-4; pos += 38
    pos += 2  # single receiver oscillator + reserved
    y = getbits(p, pos, 38) * 1e-4; pos += 38
    pos += 2  # quarter cycle indicator
    z = getbits(p, pos, 38) * 1e-4; pos += 38
    height = 0.0
    if mt == 1006 and len(p) >= 21:
        height = getbitu(p, pos, 16) * 1e-4
    return StationInfo(sta, x, y, z, height, bool(gps), bool(glo), bool(gal))


def encode_1005(info: StationInfo, with_height: bool = False) -> bytes:
    w = BitWriter()
    w.u(1006 if with_height else 1005, 12).u(info.station_id, 12).u(0, 6)
    w.u(int(info.gps), 1).u(int(info.glonass), 1).u(int(info.galileo), 1).u(0, 1)
    w.s(round(info.x * 1e4), 38).u(0, 1).u(0, 1)
    w.s(round(info.y * 1e4), 38).u(0, 2)
    w.s(round(info.z * 1e4), 38)
    if with_height:
        w.u(round(info.height * 1e4), 16)
    return frame(w.to_bytes())


def _str_field(w: BitWriter, text: str, maxlen: int = 31) -> None:
    raw = text.encode("ascii", "replace")[:maxlen]
    w.u(len(raw), 8)
    for b in raw:
        w.u(b, 8)


def encode_1033(station_id: int, antenna: str = "", antenna_serial: str = "",
                receiver: str = "", firmware: str = "", receiver_serial: str = "",
                setup_id: int = 0) -> bytes:
    w = BitWriter()
    w.u(1033, 12).u(station_id, 12)
    _str_field(w, antenna)
    w.u(setup_id, 8)
    _str_field(w, antenna_serial)
    _str_field(w, receiver)
    _str_field(w, firmware)
    _str_field(w, receiver_serial)
    return frame(w.to_bytes())


def station_id_of(frame_bytes: bytes) -> int | None:
    """Reference station ID for the common message families, else None."""
    mt = message_type(frame_bytes)
    if 1001 <= mt <= 1039 or 1071 <= mt <= 1137 or mt == 1230:
        return getbitu(frame_bytes, 36, 12)
    return None


MESSAGE_NAMES = {
    1004: "GPS L1/L2 obs", 1005: "Station ARP", 1006: "Station ARP+height",
    1007: "Antenna", 1008: "Antenna+serial", 1012: "GLONASS L1/L2 obs",
    1013: "System params", 1019: "GPS eph", 1020: "GLONASS eph",
    1033: "Rx & antenna descriptor", 1042: "BeiDou eph", 1044: "QZSS eph",
    1045: "Galileo F/NAV eph", 1046: "Galileo I/NAV eph", 1230: "GLONASS biases",
    1014: "Network aux station", 1015: "Iono corr diff", 1016: "Geo corr diff",
    1017: "Combined corr diff",
}
for _base, _sys in ((1070, "GPS"), (1080, "GLONASS"), (1090, "Galileo"),
                    (1100, "SBAS"), (1110, "QZSS"), (1120, "BeiDou")):
    for _n in range(1, 8):
        MESSAGE_NAMES[_base + _n] = f"{_sys} MSM{_n}"


def describe(mt: int) -> str:
    return MESSAGE_NAMES.get(mt, "")
