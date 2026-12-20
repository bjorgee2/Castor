`07590920.05o`, `30400920.05o`, `07590920.05n`: GPS observations of GSI GEONET
stations 0759 and 3040 (about 3.3 km apart), 2005-04-02 00:00–01:00, 30 s, and
the broadcast ephemerides.  Copied from RTKLIB's test data
(https://github.com/tomojitakasu/RTKLIB, test/data/rinex, BSD 2-clause).
Used to validate the MAC engine's ambiguity resolution on real data.

`GMSD7_20121014.rtcm3`: real RTCM 3 stream of JAXA station GMSD (MSM7 for GPS, GLONASS,
QZSS, BeiDou, plus 1019/1020/1033), 2012-10-14 00:00, about 4 minutes.  `testglo.rtcm3`:
real RTCM 3 stream with 1004/1012/1005/1019/1020.  Both from RTKLIB's test data
(test/data/rcvraw, BSD 2-clause).

`pyrtcm_sample.rtcm3`: one epoch of MSM7 for GPS, GLONASS, Galileo, QZSS and BeiDou plus 1005,
1230 and others, from the pyrtcm test data (https://github.com/semuconsulting/pyrtcm,
tests/pygpsdata-RTCM3.log, BSD 3-clause).

`brdc1820.10n` (GPS broadcast ephemerides, 2010-07-01), `igs15904.sp3` (IGS final orbits
for the same day), `brdc0910.09g` (GLONASS broadcast, 2009-04-01) and `igl15253.sp3`
(IGS GLONASS final orbits): copied from RTKLIB's test data (test/data/rinex and
test/data/sp3, BSD 2-clause).  Used to check the broadcast orbit computations against
precise orbits.
