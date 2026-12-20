"""Multi-GNSS observation decoding (castor.gnss.msm) against real data and pyrtcm."""
import datetime as dt
import math
import os

import pytest

from castor import rtcm3
from castor.gnss import gtime, msm
from castor.gnss.signals import CLIGHT, MSM_SIGNALS, MSM_SYSTEM, wavelength

DATA = os.path.join(os.path.dirname(__file__), "data")


def frames_of(name):
    with open(os.path.join(DATA, name), "rb") as f:
        return rtcm3.Framer().feed(f.read())


def epochs_of(name, day):
    approx = gtime.utc_to_gps(day)
    asm = msm.EpochAssembler(lambda: approx)
    eps = []
    for fr in frames_of(name):
        eps += asm.feed(fr)
    return eps + asm.flush(), asm


def test_real_msm7_four_systems():
    eps, asm = epochs_of("GMSD7_20121014.rtcm3", dt.datetime(2012, 10, 14, 0, 2))
    assert len(eps) == 257
    assert all(e.systems() == {"G", "R", "J", "C"} for e in eps)
    assert asm.bds_in_gpst        # this early stream stamps BeiDou in GPS time
    steps = {round(b.t - a.t, 3) for a, b in zip(eps, eps[1:])}
    assert steps == {1.0}
    assert gtime.gps_to_utc(eps[0].t).date() == dt.date(2012, 10, 13)
    # physical sanity on every signal: code/phase consistent, Doppler matches range rate
    for e in eps[:50]:
        for sid, sigs in e.sats.items():
            for code, s in sigs.items():
                assert 1.9e7 < s.P < 4.2e7
                if not math.isnan(s.Lm):
                    assert abs(s.Lm - s.P) < 1200
                assert 0 < s.cnr < 60
    a, b = eps[100], eps[101]
    for sid in set(a.sats) & set(b.sats):
        s0, s1 = a.sats[sid].get("1C"), b.sats[sid].get("1C")
        if s0 and s1 and not math.isnan(s1.D) and not math.isnan(s1.L):
            lam = s1.Lm / s1.L
            rate = (s1.Lm - s0.Lm)
            assert abs(rate + s1.D * lam) < 2.0, sid      # Doppler = -range rate / lambda


def test_legacy_1004_1012_real():
    eps, asm = epochs_of("testglo.rtcm3", dt.datetime(2009, 12, 19))
    # 1004 carries SBAS satellites as PRN 40+ (S29 = PRN 129, S37 = PRN 137)
    assert len(eps) == 186 and all(e.systems() <= {"G", "R", "S"} for e in eps)
    assert {"S29", "S37"} <= {sid for e in eps for sid in e.sats}
    assert {"1004", "1012"} == {str(m) for m in eps[0].messages}
    # GLONASS phase is in cycles once channel numbers are known (from 1012 itself)
    e = eps[-1]
    glo = [s for sid, sg in e.sats.items() if sid[0] == "R" for s in sg.values()]
    assert glo and all(not math.isnan(s.L) for s in glo)
    from castor.gnss.obs import _decode_1004
    fr = next(f for f in frames_of("testglo.rtcm3") if rtcm3.message_type(f) == 1004)
    _, _, _, ref = _decode_1004(rtcm3.payload_of(fr))
    d = msm.decode_legacy(fr, gtime.utc_to_gps(dt.datetime(2009, 12, 19)))
    for prn, o in ref.items():
        g = d.sats[f"G{prn:02d}" if prn < 40 else f"S{prn - 20:02d}"]
        assert abs(g["1C"].P - o.P1) < 1e-6 and abs(g["1C"].L - o.L1) < 1e-6


@pytest.mark.parametrize("name", ["GMSD7_20121014.rtcm3", "pyrtcm_sample.rtcm3"])
def test_msm_values_match_pyrtcm(name):
    """Independent decoder: every cell's code, phase, Doppler, C/N0 and the GLONASS channel."""
    pyrtcm = pytest.importorskip("pyrtcm")
    checked = set()
    for fr in frames_of(name)[:400]:
        mt = rtcm3.message_type(fr)
        if mt // 10 not in MSM_SYSTEM or mt % 10 < 4:
            continue
        sys = MSM_SYSTEM[mt // 10]
        d = msm.decode_msm(fr, gtime.utc_to_gps(dt.datetime(2020, 1, 1)))
        meta, sats, cells = pyrtcm.parse_msm(pyrtcm.RTCMReader.parse(fr))
        rough = {int(s["PRN"]): s for s in sats}
        for c in cells:
            prn = int(c["CELLPRN"])
            code = c["CELLSIG"]
            if code not in MSM_SIGNALS[sys].values():
                continue
            sv = prn
            if sys == "J" and prn > 192:
                sv = prn - 192
            if sys == "S" and prn > 100:
                sv = prn - 119
            sid = f"S{sv + 19:02d}" if sys == "S" else f"{sys}{sv:02d}"
            if sid not in d.sats:
                sid = f"{sys}{prn:02d}"
            s = d.sats[sid][code]
            r = rough[prn]
            rr = (r["DF397"] + r["DF398"]) * CLIGHT * 1e-3
            assert abs(s.P - (rr + c["DF405" if "DF405" in c else "DF400"] * CLIGHT * 1e-3)) < 1e-3
            fine_cp = c.get("DF406", c.get("DF401"))
            assert abs(s.Lm - (rr + fine_cp * CLIGHT * 1e-3)) < 1e-3
            assert abs(s.cnr - c.get("DF408", c.get("DF403", 0))) < 1e-6
            if "DF404" in c and "DF399" in r and not math.isnan(s.D):
                lam = wavelength(sys, code, d.fcn.get(sv))
                assert abs(s.D + (r["DF399"] + c["DF404"]) / lam) < 1e-3
            if sys == "R" and mt % 10 in (5, 7):
                assert d.fcn[sv] == r["DF419"] - 7
            checked.add(sys)
    assert checked >= ({"G", "R", "J", "C"} if name.startswith("GMSD") else {"G", "R", "E", "C"})
