from castor import rtcm3
from castor.geo import ecef_to_llh, find_ggas, llh_to_ecef, make_gga, parse_gga
from castor.config import Config, Mount, hash_password, verify_password, IMAX
from castor.streams import Dechunker, FrameFilter, Stream, chunk


def test_crc_known_vector():
    # 1005 message from the RTCM standard example (station 2003)
    msg = bytes.fromhex("D300133ED7D30202980EDEEF34B4BD62AC0941986F33360B98")
    assert rtcm3.crc24q(msg[:-3]) == int.from_bytes(msg[-3:], "big")
    info = rtcm3.decode_1005_1006(msg)
    assert info.station_id == 2003
    assert abs(info.x - 1114104.5999) < 1e-3
    assert abs(info.y - -4850729.7108) < 1e-3
    assert abs(info.z - 3975521.4643) < 1e-3


def test_1005_roundtrip_and_framer():
    x, y, z = llh_to_ecef(44.5, -93.2, 300.0)
    f = rtcm3.encode_1005(rtcm3.StationInfo(17, x, y, z, 1.5, True, True), with_height=True)
    assert rtcm3.message_type(f) == 1006
    info = rtcm3.decode_1005_1006(f)
    assert info.station_id == 17 and abs(info.height - 1.5) < 1e-4
    lat, lon, h = ecef_to_llh(info.x, info.y, info.z)
    assert abs(lat - 44.5) < 1e-7 and abs(lon + 93.2) < 1e-7 and abs(h - 300) < 1e-3

    d = rtcm3.encode_1033(17, "TRM59800.00     NONE", receiver="TRIMBLE R10")
    fr = rtcm3.Framer()
    blob = b"junk\xd3\x00" + f + b"xx" + d
    out = []
    for i in range(0, len(blob), 5):  # dribble in
        out += fr.feed(blob[i:i + 5])
    assert [rtcm3.message_type(o) for o in out] == [1006, 1033]
    assert rtcm3.station_id_of(out[1]) == 17


def test_gga():
    s = make_gga(44.123456, -93.654321, 250.0)
    fix = parse_gga(s)
    assert abs(fix.lat - 44.123456) < 1e-6 and abs(fix.lon + 93.654321) < 1e-6
    assert find_ggas(b"garbage" + s.encode() + b"$GPGGA,bad*00\r\n")[0].lat == fix.lat
    assert parse_gga("$GPGGA,123519,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,*47").lat > 48


def test_dechunker():
    d = Dechunker()
    data = chunk(b"hello") + chunk(b" world") + b"0\r\n\r\n"
    out = b"".join(d.feed(data[i:i + 3]) for i in range(0, len(data), 3))
    assert out == b"hello world" and d.finished


def test_filter_and_inject():
    x, y, z = llh_to_ecef(44, -93, 0)
    st = Stream("S")
    f1005 = rtcm3.encode_1005(rtcm3.StationInfo(5, x, y, z))
    f1019 = rtcm3.frame(rtcm3.BitWriter().u(1019, 12).u(0, 500).to_bytes())
    filt = FrameFilter({1005, 1033}, "ANT;RX;FW")
    out = rtcm3.Framer().feed(filt.apply(st, [f1005, f1019]))
    assert [rtcm3.message_type(o) for o in out] == [1005, 1033]


def test_passwords_and_config_roundtrip(tmp_path):
    h = hash_password("secret")
    assert verify_password(h, "secret") and not verify_password(h, "nope")
    cfg = Config.default()
    cfg.mounts.append(Mount("NET", kind=IMAX, members=["BASE1"]))
    p = tmp_path / "c.json"
    cfg.save(p)
    again = Config.load(p)
    assert again.mount("NET").members == ["BASE1"]
    assert again.validate() == []
    again.mounts.append(Mount("NET2", kind=IMAX, members=["NOPE"]))
    assert any("NOPE" in e for e in again.validate())
