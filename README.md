# Castor – an easy NTRIP caster for Linux

Castor is an NTRIP caster with a desktop GUI.  It serves GNSS RTK corrections to
rovers from your own base stations, either one base per mountpoint or as a
network (iMAX, MAC or VRS).  It can also send corrections to radios and serial
equipment, for example near John Deere receivers.

The repository also contains **Castor Inspector**, a Windows/Linux program for RTK base
station troubleshooting: signal health, RINEX recording, base coordinate checks and
NovAtel SMART7 rover tests of MAC against single base.  See [docs/INSPECTOR.md](docs/INSPECTOR.md).

![Mountpoints](docs/mounts.png)
![Rovers](docs/rovers.png)
![MAC network](docs/mac.png)

## Features

| | |
|---|---|
| **Protocols** | NTRIP 1.0 and 2.0 for both bases (SOURCE / POST, chunked) and rovers (ICY / HTTP chunked); sourcetable; HTTP Basic auth |
| **Single base** | Base pushes to the caster, or the caster pulls from another caster, a TCP port (receiver, ser2net) or a local serial/USB receiver |
| **iMAX** | Each rover is served by the nearest online base of the network, based on its GGA position. Switching uses hysteresis and happens on RTCM frame boundaries. Fails over automatically when a base drops; optional maximum distance |
| **MAC (built-in)** | A network RTK engine after the published Master-Auxiliary Concept (Euler et al., ION GPS 2001). It fixes the carrier-phase ambiguities between your bases and sends each rover its nearest base plus the ionospheric and geometric correction differences of the surrounding bases (RTCM 1014–1017). GPS only |
| **MAC / VRS (external engine)** | Optionally, every rover gets its own connection to an external network processing engine. Its GGA is forwarded and the MAC or VRS stream is relayed back. If the engine is down, rovers fall back to the nearest base |
| **Legacy conversion** | Converts a base's MSM observations (GPS 1074–1077, GLONASS 1084–1087) into the legacy 1004/1012 messages that older receivers need, such as NavCom/John Deere Sapphire SF-3040/SF-3050 |
| **Message profiles** | Filter what each mountpoint/output sends (John Deere StarFire, RTCM 3 legacy, MSM only, custom list); add an RTCM 1033 descriptor if the base lacks one |
| **Outputs** | Push a base's corrections to a serial port (radio modem), a TCP host, a listening TCP port or another caster. Optionally pipe them through an external converter program first |
| **Operations** | Live status of bases (station ID, position from 1005/1006, data rate, message types) and rovers (position, fix, serving base, distance). Users have per-mountpoint access and connection limits. Changes apply live without dropping unaffected connections. Headless/systemd mode |

## Install (Ubuntu / Debian / Mint / Fedora …)

```bash
sudo apt install python3 python3-venv     # Fedora: sudo dnf install python3
```

```bash
./install.sh
```

Then open **Castor NTRIP Caster** from the applications menu (or run `castor`).
To use serial ports (radios, receivers), add yourself to the `dialout` group once:

```bash
sudo usermod -aG dialout $USER
```

Running from the source tree also works: `pip install PySide6 pyserial numpy`, then `python3 -m castor`.

## Quick start

1. **Add single base…** – give it a name (e.g. `FARM_N`) and a source password.
2. In your base receiver's *NTRIP server* settings, enter this computer's IP address, port 2101,
   mountpoint `FARM_N` and the password.  The row turns green, and the station's position
   is read from RTCM 1005/1006.
3. **Users → Add user…** creates the user name and password your rovers log in with.
4. Rovers connect to `IP:2101`, mountpoint `FARM_N`.  **Copy connection info** puts all of this on the clipboard.

For a network, add two or more single bases and then **Add network (iMAX / MAC / VRS)…** and
tick the bases.  Network rovers must send NMEA GGA, which is the *send position / VRS* option on most rovers.

The default config has the user `rover`/`rover` and the base `BASE1` with source password `changeme`.
Change them.

## Network modes

* **iMAX**: works out of the box.  The caster picks the nearest base for each rover and keeps it
  until the rover moves more than *“switch only if closer by”* km nearer to another base, the base
  goes offline, or the rover leaves the maximum distance.
* **MAC** works with the built-in engine (below), or with an external engine.
* **VRS** needs an external network processing engine (Leica GNSS Spider, Trimble Pivot,
  GNSMART, Alberding …).  Castor is the caster in front of that engine: it handles your users,
  opens one engine connection per rover, forwards the rover's GGA, relays the stream back and
  keeps rovers working on the nearest base if the engine fails.  Without an engine, VRS
  mountpoints behave like iMAX (nearest base), and the GUI says so.

### Built-in MAC engine

The engine follows the Master-Auxiliary Concept published by H.-J. Euler, C. R. Keenan,
B. E. Zebhauser and G. Wübbena, *Study of a Simplified Approach in Utilizing Information from
Permanent Reference Station Arrays*, ION GPS 2001, and the RTCM 3 network RTK messages built on it.

For every pair of bases up to *max baseline length* apart it:

1. decodes the bases' GPS code and carrier phase (MSM4–7 or 1004) and ephemerides (1019);
2. fixes the widelane ambiguities from the Melbourne-Wübbena combination;
3. runs a Kalman filter on the ionosphere-free combination (relative zenith troposphere,
   a check of the relative base coordinates, and float ambiguities) and fixes the narrowlane
   ambiguities with LAMBDA, accepting only a validated fix (ratio test, success rate,
   residual monitoring);
4. turns the fixed phase into the dispersive (ionosphere) and non-dispersive (troposphere,
   orbit) correction differences.

Each rover on the mountpoint gets its nearest base as the master (its full observation
stream) plus RTCM 1014 (auxiliary positions) and 1017 (combined correction differences) for
the nearest *auxiliary stations per rover* bases whose baseline is fixed.  The **MAC network**
tab shows every baseline: fixed satellites, residual RMS, relative troposphere and a
coordinate check.

Requirements and limitations:

* **Accurate base coordinates.**  The corrections are only as good as the bases' relative
  coordinates (1005/1006 or the mountpoint settings).  Use surveyed coordinates and pick
  *Survey-grade*; with *Approximate* the engine estimates the coordinate error but needs
  longer to fix.  A coordinate warning in the MAC tab means a base's position is wrong.
* Each base needs a **unique station ID** and must send **GPS L1 + L2** observations.
  GPS ephemerides (1019) must come from at least one base, or from another mountpoint
  selected as *GPS ephemeris source*.
* **GPS only.**  RTCM MAC messages exist only for GPS and GLONASS, and GLONASS
  inter-frequency biases between different receiver brands make its network ambiguity
  resolution unreliable.  The master stream still carries all constellations, so rovers
  keep using GLONASS, Galileo and BeiDou against the master.
* Rovers must send GGA and support RTCM 3 MAC (1014–1017).  Rovers that ignore those messages
  still work as on iMAX.
* After a start, each baseline needs a few minutes (longer for long baselines or approximate
  coordinates) before it delivers corrections.  Until then rovers get the master only.
* The engine was validated against simulated networks with known truth and against real
  GSI (Japan) reference-station data.  It has not yet been tested against a commercial rover
  in the field.  The RTCM sign convention of the correction differences is not publicly
  documented; it is kept in one constant (`CORRECTION_SIGN` in `castor/gnss/mac.py`).
  Check a real rover's fix before relying on it.

![MAC mountpoint settings](docs/dlg_mac.png)

## John Deere

* **StarFire 6000 / 7000** receivers with Deere's 3rd-party RTK / mRTK activation accept RTCM 3
  over NTRIP (through the display's or modem's NTRIP settings).  Connect them like any rover.
  Give their mountpoint the **John Deere StarFire (RTCM 3)** message profile, which keeps station,
  observation (1004/1012, MSM4/5/7), 1033 and 1230 messages and drops the rest.  If your base doesn't
  send 1033, fill in *Add RTCM 1033 if missing*.
* **Radios / bases**: *Outputs → Add John Deere output…* sends a base's filtered RTCM 3 stream
  to a serial port (e.g. a 450/900 MHz radio modem) or a TCP bridge.
* **Older receivers (MSM-only bases)**: receivers such as the NavCom/Deere Sapphire (SF-3040,
  SF-3050) only accept the legacy RTCM 3 observations 1001–1012, not MSM.  If your base sends only
  MSM, tick *Add legacy RTCM 1004/1012 for older receivers* on the base's mountpoint, and give
  those rovers (or their radio output) the **RTCM 3 legacy (1004/1012)** profile.  Castor converts
  every epoch, keeping the carrier phase continuous.  It skips a constellation the base already
  sends in legacy form.  GLONASS needs each satellite's frequency channel number, which MSM5/MSM7
  carry and MSM4/MSM6 don't: with MSM4/6, also enable GLONASS ephemerides (1020) on the base.
  GLONASS satellites are left out until their channel number is known.  The Mountpoints tab marks
  converted messages with `*`.
* **Network RTK**: the NavCom manuals list no support for the MAC (1014–1017) or VRS network
  messages, so serve these receivers from a single-base or iMAX mountpoint.
* **NTRIP settings on NavCom/Deere receivers** (`[NTRIPCONFIG]`): Basic and Digest
  authentication both work, because Castor answers with `WWW-Authenticate: Basic` and the receiver
  falls back.  For iMAX mountpoints set *NMEA GGA* to ON.  Don't give a mountpoint the sourcetable
  format `NCT`.  Receivers take that to mean Deere's StarFire caster and ignore the user name and
  password, so Castor refuses that setting.  For GLONASS fixes from a non-NavCom base, set
  `[3RDPARTYRTKGLONASS] ON,<brand of your base>`.
* **NCT**: Deere's own base-to-rover format (NCT: 0x5B/0x5C/0x5E, NCT62) is proprietary.  Even
  the receiver reference manuals don't give its layout, so Castor cannot generate it.  If you have a converter program that reads RTCM 3
  on stdin and writes NCT (or any other format) on stdout, set the output's format to
  *External converter* and enter its command.  Castor starts it, feeds it, restarts it if it
  crashes and sends its output.

Whether a particular Deere base or radio accepts corrections from outside equipment depends on
the model and its activations.  Check with your dealer.

## Headless / server use

```bash
castor --headless --config /etc/castor/config.json
```

`kill -HUP <pid>` (or `systemctl reload castor`) applies config changes without restarting.
`packaging/castor.service` is a ready-made systemd unit.  The config is plain JSON; the GUI
writes `~/.config/castor/config.json`.  Passwords that rovers or bases use to log in are
stored as PBKDF2 hashes.

### Web admin page

A server without a screen can be run from a browser instead of the desktop GUI: live status of
bases, networks, rovers and outputs, editing of mountpoints, users and outputs, and the log.

1. Set the page's password (asked for twice, not shown). It works at once:

   ```bash
   castor --config /etc/castor/config.json --set-admin-password
   ```

2. Start the caster with the page: `castor --headless --config /etc/castor/config.json --web-port 8080`
   (or set `CASTOR_WEB_PORT=8080`).
3. Open `http://SERVER:8080/` and sign in.

*Tested:* sign-in, wrong passwords (10 wrong in 5 minutes locks that address out for 5 minutes),
adding a network and a user, renaming a base without losing its password, and a broken
configuration being refused. Passwords are never sent to the browser. The page itself has no
HTTPS: put it behind a proxy that has (Caddy, nginx) before it leaves your own network.

### Docker

```bash
docker compose up -d --build
docker exec -it castor castor --config /data/config.json --set-admin-password
```

NTRIP is on port 2101 and the web page on 8080. The first start writes a default configuration
to the `castor-data` volume: rover login `rover`/`rover`, and mountpoint `BASE1` with source
password `changeme`. Change both in the web page. A serial receiver or radio only works if its
device is passed into the container (`devices:` in the compose file).

## Trying it without hardware

```bash
python3 tools/simulate_base.py --mount BASE1 --password changeme --lat 44.5 --lon -93.2
```

The simulator pushes a 1005 position and placeholder observation messages, so you can watch
mountpoints, iMAX switching and outputs work.

To try the MAC engine, create push mountpoints `MASTER`, `NORTH` and `EAST` with the same
source password and a MAC network with those three bases, then run:

```bash
python3 tools/simulate_network.py --password changeme --speed 20
```

It simulates three GPS reference stations 35–48 km apart, with realistic carrier phase,
ionosphere, troposphere, orbit errors, noise and cycle slips.  With `--speed 20` the
baselines fix within a minute.  The simulation covers 3 hours of GPS time (9 minutes at
`--speed 20`) and then stops.

## Development

```bash
pip install -e .[test]
```

```bash
pytest
```

The tests run a real caster on a free port with simulated bases, rovers, an engine and outputs.
The MAC tests check the engine's integers and corrections against simulation truth and against
real GPS data from GSI stations 0759 and 3040 (RINEX files from the RTKLIB test data, BSD-2).

Layout: `castor/rtcm3.py` (framing, CRC-24Q, 1005/1006/1033), `castor/server.py` (protocol,
mountpoints, network sessions), `castor/streams.py` (fan-out, filters), `castor/sources.py`,
`castor/outputs.py`, `castor/legacy.py` (MSM → 1004/1012), `castor/gui/`, `castor/macnet.py` (MAC mountpoints) and `castor/gnss/`
(ephemerides, observation decoding/encoding, geometry, LAMBDA, the MAC engine, simulator).
`castor_inspector/` is the Inspector (engine, quality, survey checks, NTRIP client, NovAtel
interface, Qt GUI); it uses `castor/gnss/msm.py`, `nav.py`, `rinex3.py`, `signals.py` and `gtime.py`.
