"""NovAtel OEM7 (SMART7 rover) ASCII parsing.

Lines marked GENUINE are receiver output with the CRC as published in NovAtel's
own decoder library (github.com/novatel/novatel_edie, python/test and
src/common/test).  Lines marked SYNTHETIC were written for these tests (layout
per NovAtel's message database) and carry a CRC computed by our crc32.
"""
import math
import random
import struct

import pytest

from castor import rtcm3
from castor_inspector import novatel as nv

# GENUINE (novatel_edie python/test/test_decode.py)
BESTPOS_WAAS = ('#BESTPOSA,COM1,0,60.5,FINESTEERING,2166,327153.000,02000000,b1f6,16248;'
                'SOL_COMPUTED,WAAS,51.15043699323,-114.03067932462,1096.9772,-17.0000,WGS84,'
                '0.6074,0.5792,0.9564,"131",7.000,0.000,42,34,34,28,00,0b,1f,37*47bbdc4f')
# GENUINE (novatel_edie src/common/test/crc_unit_test.cpp)
BESTPOS_SPECIAL = ('#BESTPOSA,SPECIAL,0,72.5,FINESTEERING,2000,202512.000,02000020,b1f6,32768;'
                   'SOL_COMPUTED,SINGLE,17.44306884140,78.37411522222,649.8119,-76.8000,WGS84,'
                   '0.9206,1.0236,1.9887,"",0.000,0.000,34,34,34,34,00,06,39,33*42d4f5cc')
# GENUINE (novatel_edie python/test/test_framer.py)
BESTPOS_SINGLE = ('#BESTPOSA,COM1,0,83.5,FINESTEERING,2163,329760.000,02400000,b1f6,65535;'
                  'SOL_COMPUTED,SINGLE,51.15043874397,-114.03066788586,1097.6822,-17.0000,WGS84,'
                  '1.3648,1.1806,3.1112,"",0.000,0.000,18,18,18,0,00,02,11,01*c3194e35')
# GENUINE (novatel_edie test resources)
TIME_LOG = ('#TIMEA,COM1,0,7.5,FINESTEERING,2180,407598.000,02400020,9924,32768;ITERATING,'
            '-8.720389968e-09,2.851254543e-09,-17.99999999838,2021,10,21,17,13,0,VALID*6046ea6b')
BESTSATS_LOG = (
    '#BESTSATSA,COM1,0,51.0,FINESTEERING,2211,419330.000,02000000,be05,32768;34,GPS,5,GOOD,'
    '00000003,GPS,29,GOOD,00000003,GPS,9,GOOD,00000003,GPS,6,GOOD,00000003,GPS,31,GOOD,00000003,'
    'GPS,2,GOOD,00000003,GPS,20,GOOD,00000003,GPS,25,GOOD,00000003,GPS,11,GOOD,00000003,QZSS,194,'
    'GOOD,00000003,GLONASS,22-3,GOOD,00000003,GLONASS,23+3,NOIONOCORR,00000000,GLONASS,21+4,GOOD,'
    '00000003,GLONASS,6-4,NOIONOCORR,00000000,GLONASS,12-1,GOOD,00000003,GLONASS,14-7,GOOD,'
    '00000003,GLONASS,13-2,GOOD,00000003,GLONASS,24+2,GOOD,00000003,GLONASS,7+5,GOOD,00000003,'
    'BEIDOU,16,GOOD,00000003,BEIDOU,46,NOIONOCORR,00000000,BEIDOU,9,GOOD,00000003,BEIDOU,43,'
    'NOIONOCORR,00000000,BEIDOU,34,NOIONOCORR,00000000,BEIDOU,33,NOIONOCORR,00000000,BEIDOU,37,'
    'NOIONOCORR,00000000,BEIDOU,21,NOIONOCORR,00000000,BEIDOU,23,NOIONOCORR,00000000,BEIDOU,6,'
    'GOOD,00000003,BEIDOU,28,NOIONOCORR,00000000,BEIDOU,11,GOOD,00000003,BEIDOU,42,NOIONOCORR,'
    '00000000,BEIDOU,14,GOOD,00000003,BEIDOU,58,BADHEALTH,00000000*156e7202')
# GENUINE (novatel_edie python/test/test_decode_encode.py)
VERSION_LOG = (
    '#VERSIONA,COM1,0,55.5,FINESTEERING,2167,254938.857,02000000,3681,16248;8,GPSCARD,'
    '"FFNBYNTMNP1","BMHR15470120X","OEM719N-0.00C","OM7CR0707RN0000","OM7BR0000RBG000",'
    '"2020/Apr/09","13:40:45",OEM7FPGA,"","","","OMV070001RN0000","","","",DEFAULT_CONFIG,"","",'
    '"","EZDCD0707RN0001","","2020/Apr/09","13:41:07",APPLICATION,"","","","EZAPR0707RN0000","",'
    '"2020/Apr/09","13:41:00",PACKAGE,"","","","EZPKR0103RN0000","","2020/Apr/09","13:41:14",'
    'ENCLOSURE,"","NMJC14520001W","0.0.0.H","","","","",IMUCARD,"Epson G320N 125","E0000114",'
    '"G320PDGN","2302","","","",RADIO,"M3-R4","1843000570","SPL0020d12","V07.34.2.5.1.11","",'
    '"",""*4b995016')
GENUINE = [BESTPOS_WAAS, BESTPOS_SPECIAL, BESTPOS_SINGLE, TIME_LOG, BESTSATS_LOG, VERSION_LOG]


def synth(body: str) -> str:
    """SYNTHETIC: wrap a header;data body with a CRC computed by nv.crc32."""
    return f"#{body}*{nv.crc32(body.encode()):08x}"


RTKPOS_FIX = synth('RTKPOSA,COM1,0,80.0,FINESTEERING,2345,123456.000,02000000,c5a1,16809;'
                   'SOL_COMPUTED,NARROW_INT,44.12345678901,-93.98765432109,301.2345,-28.5000,'
                   'WGS84,0.0081,0.0072,0.0153,"2101",1.000,0.000,31,27,27,25,0,01,30,33')
BESTPOS_FLOAT = synth('BESTPOSA,COM1,0,80.0,FINESTEERING,2345,123457.000,02000000,cdba,16809;'
                      'SOL_COMPUTED,NARROW_FLOAT,44.12345600000,-93.98765400000,301.4000,-28.5000,'
                      'WGS84,0.1200,0.0950,0.2100,"2101",3.000,0.000,31,25,25,22,00,00,30,33')
RXSTATUS_LOG = synth('RXSTATUSA,COM1,0,80.0,FINESTEERING,2345,123458.000,02000020,98f9,16809;'
                     '00000000,5,00000060,00000000,ffffffff,00000000,'
                     '00000080,00000008,ffffffff,00000000,'
                     '00000000,00000000,ffffffff,00000000,'
                     '00000000,00000000,ffffffff,00000000,'
                     '00180000,00000000,ffffffff,00000000')


def feed_all(stream, chunks):
    out = []
    for c in chunks:
        out += stream.feed(c)
    return out


# ---------------------------------------------------------------- CRC
@pytest.mark.parametrize("line", GENUINE)
def test_crc_matches_published_logs(line):
    body, cs = line[1:].rsplit("*", 1)
    assert nv.crc32(body.encode()) == int(cs, 16)
    log = nv.parse_ascii_line(line)
    assert log is not None and log.crc_ok


def test_crc_detects_corruption():
    bad = BESTPOS_WAAS.replace("1096.9772", "1096.9773")
    log = nv.parse_ascii_line(bad)
    assert log is not None and not log.crc_ok
    assert nv.parse_bestpos(log).hgt == 1096.9773   # still returned/parsed
    assert not nv.parse_ascii_line(BESTPOS_WAAS[:-1] + "0").crc_ok
    assert not nv.parse_ascii_line(BESTPOS_WAAS.rsplit("*", 1)[0]).crc_ok


# ---------------------------------------------------------------- header + BESTPOS
def test_header_fields():
    log = nv.parse_ascii_line(BESTPOS_WAAS)
    assert (log.name, log.port, log.sequence, log.idle) == ("BESTPOSA", "COM1", 0, 60.5)
    assert (log.time_status, log.week, log.seconds) == ("FINESTEERING", 2166, 327153.0)
    assert log.rx_status == 0x02000000 and log.msg_def_crc == "b1f6"
    assert log.sw_version == 16248 and log.base_name == "BESTPOS"
    assert len(log.fields) == 21


def test_bestpos_waas_exact():
    p = nv.parse_bestpos(nv.parse_ascii_line(BESTPOS_WAAS))
    assert p.kind == "BESTPOS"
    assert (p.sol_status, p.pos_type, p.quality) == ("SOL_COMPUTED", "WAAS", "dgps")
    assert p.lat == 51.15043699323 and p.lon == -114.03067932462
    assert p.hgt == 1096.9772 and p.undulation == -17.0
    assert p.ellipsoidal_height == pytest.approx(1079.9772)
    assert p.datum == "WGS84"
    assert (p.sig_lat, p.sig_lon, p.sig_hgt) == (0.6074, 0.5792, 0.9564)
    assert p.stn_id == "131" and p.diff_age == 7.0 and p.sol_age == 0.0
    assert (p.n_tracked, p.n_used, p.n_l1, p.n_multi) == (42, 34, 34, 28)
    assert (p.ext_status, p.gal_bds_mask, p.gps_glo_mask) == (0x0B, 0x1F, 0x37)
    assert p.ext["iono_correction"] == "NovAtel blended iono value"  # 0x0b: bits1-3 = 5
    assert (p.week, p.seconds) == (2166, 327153.0)
    assert p.valid and p.sig_horizontal == pytest.approx(math.hypot(0.6074, 0.5792))


def test_bestpos_single_empty_station():
    p = nv.parse_bestpos(nv.parse_ascii_line(BESTPOS_SINGLE))
    assert p.quality == "single" and p.stn_id == "" and p.diff_age == 0.0
    assert (p.n_tracked, p.n_used, p.n_l1, p.n_multi) == (18, 18, 18, 0)
    assert p.ext["iono_correction"] == "Klobuchar broadcast"
    assert p.gps_glo_mask == 0x01


def test_rtkpos_fixed_and_float():
    p = nv.parse_bestpos(nv.parse_ascii_line(RTKPOS_FIX))
    assert p.kind == "RTKPOS" and p.pos_type == "NARROW_INT" and p.quality == "fixed"
    assert p.stn_id == "2101" and p.diff_age == 1.0 and p.n_used == 27
    assert p.ext_status == 1 and p.ext["rtk_verified"]
    assert p.ellipsoidal_height == pytest.approx(301.2345 - 28.5)
    assert "GPS L1" in p.signals and "GLONASS L2" in p.signals
    f = nv.parse_bestpos(nv.parse_ascii_line(BESTPOS_FLOAT))
    assert f.quality == "float" and f.diff_age == 3.0


@pytest.mark.parametrize("t,q", [
    ("NONE", "none"), ("SINGLE", "single"), ("PSRDIFF", "dgps"), ("WAAS", "dgps"),
    ("L1_FLOAT", "float"), ("IONOFREE_FLOAT", "float"), ("NARROW_FLOAT", "float"),
    ("L1_INT", "fixed"), ("WIDE_INT", "fixed"), ("NARROW_INT", "fixed"),
    ("INS_RTKFIXED", "fixed"), ("PPP", "ppp"), ("PPP_BASIC_CONVERGING", "ppp"),
    ("FIXEDPOS", "other"), ("OUT_OF_BOUNDS", "other"), ("SOMETHING_NEW", "other"),
])
def test_quality_classes(t, q):
    assert nv.quality_of(t) == q


def test_bestpos_rejects_and_tolerates():
    assert nv.parse_bestpos(nv.parse_ascii_line(TIME_LOG)) is None
    short = synth("BESTPOSA,COM1,0,1,FINESTEERING,1,1.0,0,0,0;SOL_COMPUTED,SINGLE,1,2")
    assert nv.parse_bestpos(nv.parse_ascii_line(short)) is None
    junk = synth("PSRPOSA,COM1,0,1,FINESTEERING,1,1.0,0,0,0;" + ",".join(["x"] * 21))
    p = nv.parse_bestpos(nv.parse_ascii_line(junk))
    assert p.kind == "PSRPOS" and math.isnan(p.lat) and p.n_used == 0


# ---------------------------------------------------------------- other logs
def test_bestsats():
    sats = nv.parse_bestsats(nv.parse_ascii_line(BESTSATS_LOG))
    assert len(sats) == 34
    assert sats[0] == {"system": "GPS", "sat": "5", "prn": 5, "glo_freq": None,
                       "status": "GOOD", "status_text": nv.SAT_STATUS["GOOD"],
                       "used": True, "signal_mask": 3, "signals": ["L1", "L2"]}
    glo = sats[10]
    assert (glo["system"], glo["prn"], glo["glo_freq"]) == ("GLONASS", 22, -3)
    assert sats[11]["glo_freq"] == 3 and sats[11]["status"] == "NOIONOCORR"
    assert not sats[11]["used"] and sats[11]["signals"] == []
    assert sats[-1]["status"] == "BADHEALTH" and "bad health" in sats[-1]["status_text"]
    assert sum(s["used"] for s in sats) == 22


def test_version():
    v = nv.parse_version(nv.parse_ascii_line(VERSION_LOG))
    assert len(v["components"]) == 8
    assert v["model"] == "FFNBYNTMNP1" and v["psn"] == "BMHR15470120X"
    assert v["firmware"] == "OM7CR0707RN0000" and v["hw_version"] == "OEM719N-0.00C"
    assert v["enclosure_psn"] == "NMJC14520001W"
    assert v["components"][6]["model"] == "Epson G320N 125"


def test_time():
    t = nv.parse_time(nv.parse_ascii_line(TIME_LOG))
    assert t["clock_status"] == "ITERATING" and t["utc_status"] == "VALID"
    assert t["offset"] == pytest.approx(-8.720389968e-09)
    assert t["utc_offset"] == pytest.approx(-18.0, abs=1e-8)
    assert t["utc_iso"] == "2021-10-21T17:13:00.000Z"


def test_rxstatus():
    r = nv.parse_rxstatus(nv.parse_ascii_line(RXSTATUS_LOG))
    assert r["error_word"] == 0 and len(r["words"]) == 5
    assert r["words"][0]["status"] == 0x60
    assert "Primary antenna open circuit" in r["errors"]
    assert "Primary antenna short circuit" in r["errors"]
    assert "USB not connected" in r["info"]
    assert "Long RTK baseline" in r["warnings"] and "Poor RTK COM link" in r["warnings"]
    assert not r["ok"]
    hdr = nv.decode_header_rx_status(nv.parse_ascii_line(RXSTATUS_LOG).rx_status)
    assert [m["bit"] for m in hdr] == [5, 25]


def test_dop_refstation_vel():
    d = nv.parse(nv.parse_ascii_line(synth(
        "PSRDOPA,COM1,0,1,FINESTEERING,1,1.0,0,0,0;1.9,1.6,0.9,1.3,1.0,5.0,3,2,5,9")))
    assert d["pdop"] == 1.6 and d["sats"] == [2, 5, 9]
    d2 = nv.parse(nv.parse_ascii_line(synth(
        "RTKDOP2A,COM1,0,1,FINESTEERING,1,1.0,0,0,0;1.9,1.6,0.9,1.3,2,GPS,1.0,GLONASS,1.1")))
    assert d2["vdop"] == 1.3 and d2["tdop"] == {"GPS": 1.0, "GLONASS": 1.1}
    ref = nv.parse(nv.parse_ascii_line(synth(
        "REFSTATIONA,COM1,0,1,FINESTEERING,1,1.0,0,0,0;00000000,-1634531.570,"
        '-3664618.400,4942496.300,0,RTCMV3,"2101"')))
    assert ref["valid"] and ref["type"] == "RTCMV3" and ref["stn_id"] == "2101"
    assert ref["x"] == -1634531.57
    v = nv.parse(nv.parse_ascii_line(synth(
        "BESTVELA,COM1,0,1,FINESTEERING,1,1.0,0,0,0;SOL_COMPUTED,NARROW_INT,0.250,1.000,"
        "0.0123,12.5,-0.0010,0")))
    assert v["hor_speed"] == 0.0123 and v["vel_type"] == "NARROW_INT"
    assert nv.parse(nv.parse_ascii_line(synth("FOOA,COM1,0,1,X,1,1.0,0,0,0;1,2"))) is None


def test_short_header_log():
    log = nv.parse_ascii_line("%" + synth("RTKPOSA,2345,123456.000;" +
                                          RTKPOS_FIX.split(";", 1)[1].rsplit("*", 1)[0])[1:])
    assert log.short_header and log.crc_ok and log.week == 2345
    assert nv.parse_bestpos(log).pos_type == "NARROW_INT"


# ---------------------------------------------------------------- stream
def _novatel_binary(msg_id: int, body: bytes) -> bytes:
    hdr = bytearray(28)
    hdr[0:3] = b"\xaa\x44\x12"
    hdr[3] = 28
    struct.pack_into("<HbBH", hdr, 4, msg_id, 0, 0x20, len(body))
    frame = bytes(hdr) + body
    return frame + struct.pack("<I", nv.crc32(frame))


def _mixed_stream():
    rt = rtcm3.frame(bytes([0x3E, 0xD0]) + bytes(range(40)))     # type 1005-ish
    rt2 = rtcm3.frame(bytes([0x43, 0x50]) + b"\xd3\x00\x24#$<" * 10)  # sync-like bytes inside
    parts = [
        b"[COM1]", b"<OK\r\n", BESTPOS_WAAS.encode() + b"\r\n", rt,
        b"$GPGGA,172814.0,3723.46587704,N,12202.26957864,W,2,6,1.2,18.893,M,-25.669,M,2.0,0031*4F\r\n",
        b"\x00\xff\xd3\xaa\x44garbage\x13", _novatel_binary(42, b"\x01" * 72),
        RTKPOS_FIX.encode() + b"\r\n", rt2, b"<ERROR:Invalid Message. Field = 1\r\n",
        VERSION_LOG.encode() + b"\r\n", b"\r\n", TIME_LOG.encode() + b"\r\n",
    ]
    return b"".join(parts)


def _kinds(items):
    out = []
    for it in items:
        if isinstance(it, nv.AsciiLog):
            out.append(("log", it.name, it.crc_ok))
        else:
            out.append((type(it).__name__, str(it) if not isinstance(it, nv.BinaryFrame)
                        else it.kind))
    return out


def test_stream_mixed_content():
    s = nv.NovatelStream()
    items = s.feed(_mixed_stream())
    kinds = _kinds(items)
    assert kinds == [
        ("Prompt", "[COM1]"), ("Response", "<OK"), ("log", "BESTPOSA", True),
        ("NmeaSentence", kinds[3][1]), ("log", "RTKPOSA", True),
        ("Response", "<ERROR:Invalid Message. Field = 1"),
        ("log", "VERSIONA", True), ("log", "TIMEA", True)]
    assert items[3].checksum_ok is not None and items[3].talker_type == "GPGGA"
    assert items[1].ok and items[5].error == "Invalid Message. Field = 1"
    assert s.binary_frames == 3 and s.bad_crc == 0


def test_stream_emit_binary():
    s = nv.NovatelStream(emit_binary=True)
    bins = [i for i in s.feed(_mixed_stream()) if isinstance(i, nv.BinaryFrame)]
    assert [(b.kind, b.message_id) for b in bins] == [("rtcm3", 1005), ("novatel", 42),
                                                      ("rtcm3", 1077)]


def test_stream_split_at_every_byte():
    data = _mixed_stream()
    ref = _kinds(nv.NovatelStream().feed(data))
    for cut in range(1, len(data)):
        s = nv.NovatelStream()
        assert _kinds(feed_all(s, [data[:cut], data[cut:]])) == ref, cut
    s = nv.NovatelStream()
    assert _kinds(feed_all(s, [data[i:i + 1] for i in range(len(data))])) == ref


def test_stream_random_junk_and_chunks():
    rng = random.Random(7)
    lines = [l.encode() + b"\r\n" for l in GENUINE + [RTKPOS_FIX, BESTPOS_FLOAT]]
    data = bytearray()
    expected = []
    for _ in range(200):
        r = rng.random()
        if r < 0.4:
            line = rng.choice(lines)
            data += line
            expected.append(line.split(b",", 1)[0][1:].decode())
        elif r < 0.6:
            data += rtcm3.frame(bytes(rng.randrange(256) for _ in range(rng.randrange(2, 200))))
        else:
            # junk without CR/LF-free text runs that could swallow a line
            junk = bytes(rng.randrange(256) for _ in range(rng.randrange(1, 60)))
            data += junk + b"\r\n"
    s = nv.NovatelStream()
    pos = 0
    got = []
    while pos < len(data):
        n = rng.randrange(1, 300)
        got += s.feed(bytes(data[pos:pos + n]))
        pos += n
    logs = [i for i in got if isinstance(i, nv.AsciiLog) and i.crc_ok]
    assert [l.name for l in logs] == expected
    for l in logs:
        nv.parse(l)   # never raises


def test_stream_bad_crc_still_returned():
    s = nv.NovatelStream()
    bad = BESTPOS_WAAS.replace("WAAS", "SAAW").encode() + b"\r\n"
    items = s.feed(bad)
    assert len(items) == 1 and not items[0].crc_ok and s.bad_crc == 1


def test_stream_unterminated_garbage_does_not_stall():
    s = nv.NovatelStream()
    s.MAX_LINE = 1000
    assert s.feed(b"#" + b"A" * 1500) == []
    items = s.feed(b"\r\n" + BESTPOS_WAAS.encode() + b"\r\n")
    assert [i.name for i in items if isinstance(i, nv.AsciiLog)] == ["BESTPOSA"]


# ---------------------------------------------------------------- commands
def test_setup_commands():
    cmds = nv.setup_commands("COM2", rate=0.5)
    assert cmds[0] == "INTERFACEMODE COM2 AUTO NOVATEL ON"
    assert "LOG COM2 BESTPOSA ONTIME 0.5" in cmds
    assert "LOG COM2 GPGGA ONTIME 0.5" in cmds
    assert "LOG COM2 RXSTATUSA ONCHANGED" in cmds
    assert "LOG COM2 VERSIONA ONCE" in cmds
    assert not any(c.startswith(("UNLOGALL", "SAVECONFIG", "FRESET")) for c in cmds)
    d = nv.setup_commands(gga=False, accept_rtcm=False, unlog_first=True)
    assert d[0] == "UNLOGALL THISPORT" and not any("GPGGA" in c or "INTERFACE" in c for c in d)
    assert nv.command_bytes("LOG VERSIONA ONCE") == b"LOG VERSIONA ONCE\r\n"
    assert nv.command_bytes("LOG VERSIONA ONCE\r\n") == b"LOG VERSIONA ONCE\r\n"
