# Castor Inspector

Castor Inspector is a Windows (and Linux) program for observing and troubleshooting RTK base
stations.  It is a separate program in this repository (`castor_inspector/`); it shares the
GNSS code in `castor/gnss/` with the caster.

![Health](inspector_health.png)

## What it does

| | |
|---|---|
| **Inputs** | NTRIP 1.0 / 2.0 client with sourcetable browser and GGA for network mountpoints, raw TCP, serial port, or a recorded RTCM file (as fast as possible or paced) |
| **Decoding** | RTCM 3 MSM4–MSM7 for GPS, GLONASS, Galileo, BeiDou, QZSS, SBAS and NavIC, legacy 1001–1004 / 1009–1012, station messages 1005–1008 / 1033, broadcast ephemerides 1019 / 1020 / 1042 / 1044 / 1045 / 1046 |
| **Recording** | RINEX 3.04 observation and mixed navigation files (15 min / hourly / 6-hourly / daily, long file names) and raw RTCM, in a folder you choose |
| **Signal health** | Per band and per satellite: C/N0, mean C/N0 above 30°, lock time, cycle slips (receiver lock indicators plus a geometry-free phase test), half-cycle flags, code multipath MP1/MP2 (teqc-style), completeness against the satellites that should be visible, sky plot with obstructed sectors, epoch gaps, latency, message intervals, CRC errors |
| **Findings** | A plain-language list of problems with thresholds: weak signals, slips, multipath, missing satellites, gaps, high latency, few satellites |
| **Base position check (1)** | Averages autonomous point positions (dual-frequency, multi-GNSS) over hours and compares them with the coordinates the base broadcasts (1005/1006). It reports how far off they are (east/north/up, direction) and gives hints: datum mix-up, antenna height, wrong point |
| **Base position check (2)** | With a second stream from a station with trusted coordinates (a CORS or another base within about 30 km), a carrier-phase baseline with fixed ambiguities estimates the error of the base coordinates to centimetres (GPS L1/L2) |
| **Rover** | Connects to a NovAtel OEM7 receiver such as the SMART7 (serial or TCP), sets up its logs (BESTPOS, RTKPOS, BESTSATS, RXSTATUS, REFSTATION, GGA; nothing is saved on the receiver) and relays the corrections to it |
| **MAC vs single base** | Alternates the rover between two correction sources (e.g. your MAC network mountpoint and a single-base mountpoint) on a schedule. Each solution is tagged with the source. Per source it shows the fix rate, time to fix after each switch, mean offset, scatter and 95% errors against a control point (or against each other), differential age and the network messages received. All solutions are logged to CSV |
| **Report** | Export an HTML report of the current state |

![Sky](inspector_sky.png)
![Rover A/B](inspector_rover_ab.png)

## Install on Windows

Download the latest build from the repository's **Actions** tab → *Castor Inspector – Windows
build* → *Artifacts*.  Use `CastorInspector-<version>-setup.exe` (installer, no administrator
rights needed) or the zip (unzip anywhere and run `CastorInspector.exe`).

The build is unsigned, so Windows SmartScreen may warn the first time: choose *More info* →
*Run anyway*.

To build it yourself on Windows (Python 3.10 or newer):

```bat
pip install -e .[build]
python packaging\windows\make_icon.py
pyinstaller --noconfirm packaging\windows\castor_inspector.spec
```

The program is in `dist\CastorInspector\`.

## Run from source (Windows or Linux)

```bash
pip install -e .
castor-inspector
```

A text report of a recorded file, without the GUI:

```bash
castor-inspector-cli --report base.rtcm3 --date 2026-12-01 --rinex out/
```

## Using it

1. **Connect tab**: choose how the base's RTCM arrives.  For a caster, enter its address
   and press *Browse...* to pick the mountpoint from the sourcetable.  Tick RINEX and/or raw
   recording if you want files.  Optionally connect a reference station on the right.
2. **Health**: the findings list says what is wrong, if anything; the message table shows
   what the base sends and how often.
3. **Signals / Sky / Charts**: details per band, satellite and signal; where the sky is
   blocked; how things change over time.
4. **Base position check**: leave it running.  The point-position average needs at least
   10 minutes, and a few hours gives about 0.5 m.  The reference-station check converges in
   minutes on short baselines.
5. **Rover / A-B test**: connect the SMART7 (serial port and baud rate, or TCP), enter the
   receiver's own name for that port (COM1, COM2...), and one or two NTRIP mountpoints.
   For a fair test give a control point (known coordinates of the rover antenna, ellipsoidal
   height, same datum as your bases) and run for hours: MAC and single-base solutions are
   collected under the same sky.

### Things to know

* RTCM observation messages carry only the time of week, so for recorded files give the
  recording date (otherwise the file's date is used).
* Coordinates: broadcast orbits are WGS84/ITRF.  If your base coordinates are NAD83 (or
  another regional datum) the point-position check shows the datum difference (about 1–2 m in
  North America) as an offset; the text says so.  No antenna phase-centre model is applied
  (a few cm vertically).
* The rover setup sends `INTERFACEMODE <port> AUTO NOVATEL ON` so the port takes both commands
  and RTCM, plus `LOG` commands.  It never sends `SAVECONFIG`, `FRESET`, `RTKSOURCE` or
  `UNLOGALL`; a power cycle restores the receiver's saved setup.  OEM7 serial ports default to
  9600 bps; at that rate keep the log rate at 1 Hz.
* The NovAtel log formats come from NovAtel's open-source message database
  (`novatel/novatel_edie`), because the online OEM7 manual could not be reached when this was
  written.  The signal-mask bit layout of BESTPOS and the receiver-status texts are not
  verified against the manual.
