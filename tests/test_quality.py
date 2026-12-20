"""Signal quality monitor: real recordings and simulated faults."""
import datetime as dt
import math
import random

from castor.gnss.msm import ObsEpoch, Sig
from castor.gnss.signals import freq
from castor_inspector.quality import QualityMonitor
from test_msm import epochs_of

F1, F2 = freq("G", "1C"), freq("G", "2W")
C = 299792458.0


def synthetic(n=600, sats=10, mp_amp=0.0, slip_at=(), cnr=48.0, drop=(), seed=1):
    """Epochs of a static station: ranges change slowly, ionosphere drifts, optional
    code multipath (sinusoid, metres), carrier slips at (epoch, sat) and dropped sats."""
    rnd = random.Random(seed)
    out = []
    lock = {}
    jumps = {}
    for k in range(n):
        ep = ObsEpoch(t=1.3e9 + k, station_id=1)
        for i in range(sats):
            sid = f"G{i + 1:02d}"
            if (k, sid) in drop or sid in drop:
                continue
            rho = 2.1e7 + 1e5 * i + 300.0 * k
            iono = 3.0 + 0.0005 * k
            mp = mp_amp * math.sin(k / 40.0 + i)
            if (k, sid) in slip_at:
                jumps[sid] = jumps.get(sid, 0) + 7
                lock[sid] = k
            lock.setdefault(sid, -1000)
            lock_ms = (k - lock[sid]) * 1000
            g = (F1 / F2) ** 2
            sigs = {}
            for code, f, ion, j in (("1C", F1, iono, jumps.get(sid, 0)), ("2W", F2, iono * g, 0)):
                lam = C / f
                Lm = rho - ion + j * lam + rnd.gauss(0, 0.002)
                P = rho + ion + mp + rnd.gauss(0, 0.1)
                sigs[code] = Sig(P=P, L=Lm / lam, cnr=cnr, lock_ms=lock_ms, Lm=Lm)
            ep.sats[sid] = sigs
        out.append(ep)
    return out


def geom_for(ep):
    return {sid: (math.radians(20 + 5 * i), math.radians(36 * i)) for i, sid in enumerate(sorted(ep.sats))}


def run(eps, expected=None, **kw):
    q = QualityMonitor()
    for ep in eps:
        g = geom_for(ep)
        q.add(ep, g, expected(ep) if expected else None, **kw)
    return q


def test_clean_station_has_no_issues():
    q = run(synthetic())
    b = q.summary()["bands"]
    assert b["G1"]["slips_per_1000"] == 0 and b["G2"]["slips_per_1000"] == 0
    assert b["G1"]["mp_rms"] < 0.15 and b["G1"]["cn0_high"] == 48.0
    assert q.interval == 1.0 and q.missing_epochs == 0
    assert q.issues() == []


def test_multipath_and_weak_signals_flagged():
    q = run(synthetic(mp_amp=1.2, cnr=33.0))
    b = q.band_summary()["G1"]
    assert 0.7 < b["mp_rms"] < 1.0           # 1.2/sqrt(2) plus noise
    titles = [i.title for i in q.issues()]
    assert any(t.startswith("Strong multipath: G band 1") or t.startswith("Multipath: G band 1") for t in titles)
    assert any(t.startswith("Very weak signals: G band 1") for t in titles)


def test_slips_from_lock_time_and_geometry_free():
    slips = {(k, f"G{1 + k % 10:02d}") for k in range(50, 600, 10)}       # 55 slips, ~9 per 1000 obs
    q = run(synthetic(slip_at=slips))
    row = {r["sid"]: r for r in q.sat_rows()}
    total = sum(s["slips"] for r in row.values() for s in r["signals"] if s["code"] == "1C")
    assert total == len(slips)
    assert any(i.title.startswith("Cycle slips: G band 1") or i.title.startswith("Many cycle slips")
               for i in q.issues())
    # a phase jump without a lock-time reset is still caught by the geometry-free test
    eps = synthetic(n=200)
    for ep in eps[100:]:
        s = ep.sats["G03"]["1C"]
        s.Lm += 5 * C / F1
        s.L += 5
    q = run(eps)
    g3 = {s["code"]: s for s in next(r for r in q.sat_rows() if r["sid"] == "G03")["signals"]}
    assert g3["1C"]["slips"] == 1


def test_gaps_and_completeness():
    eps = [e for e in synthetic(drop={"G07", "G08", "G09"}) if not 300 <= (e.t - 1.3e9) < 340]

    def expected(ep):
        return {f"G{i + 1:02d}": (math.radians(20 + 5 * i), math.radians(36 * i)) for i in range(10)}

    q = run(eps, expected)
    assert q.missing_epochs == 40 and q.max_gap == 41
    assert abs(q.completeness() - 0.7) < 1e-9
    titles = {i.title for i in q.issues()}
    assert "Many expected satellites not tracked" in titles and "Gaps in the data" in titles
    assert q.obstruction_sectors(min_expected=10)


def test_latency_warning():
    eps = synthetic(n=60)
    q = QualityMonitor()
    for ep in eps:
        q.add(ep, geom_for(ep), arrival_gps=ep.t + 3.5)
    assert any(i.title == "High latency" for i in q.issues())


def test_real_recordings():
    for name, day, systems in (("GMSD7_20121014.rtcm3", dt.datetime(2012, 10, 14), "GRJC"),
                               ("testglo.rtcm3", dt.datetime(2009, 12, 19), "GRS")):
        eps, _ = epochs_of(name, day)
        q = QualityMonitor()
        for e in eps:
            q.add(e)
        bands = q.band_summary()
        assert {k[0] for k in bands} == set(systems)
        for key, b in bands.items():
            assert b["slips_per_1000"] < 5, (name, key, b)
            if b["mp_rms"] is not None:
                assert 0.05 < b["mp_rms"] < 0.6, (name, key, b)
        assert not [i for i in q.issues() if i.severity == "error"]
