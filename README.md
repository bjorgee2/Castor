# Castor – an easy NTRIP caster for Linux

Castor is an NTRIP caster with a desktop GUI.  It serves GNSS RTK corrections to
rovers from your own base stations, either one base per mountpoint or as a
network (iMAX, MAC or VRS).  It can also send corrections to radios and serial
equipment, for example near John Deere receivers.

![Mountpoints](docs/mounts.png)
![Rovers](docs/rovers.png)

## Features

| | |
|---|---|
| **Protocols** | NTRIP 1.0 and 2.0 for both bases (SOURCE / POST, chunked) and rovers (ICY / HTTP chunked); sourcetable; HTTP Basic auth |
| **Single base** | Base pushes to the caster, or the caster pulls from another caster, a TCP port (receiver, ser2net) or a local serial/USB receiver |
| **iMAX** | Each rover is served by the nearest online base of the network, based on its GGA position. Switching uses hysteresis and happens on RTCM frame boundaries. Fails over automatically when a base drops; optional maximum distance |
| **MAC / VRS** | Every rover gets its own connection to a network processing engine. Its GGA is forwarded and the MAC (1014–1017) or VRS stream is relayed back. If the engine is down, rovers fall back to the nearest base |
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

Running from the source tree also works: `pip install PySide6 pyserial`, then `python3 -m castor`.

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
* **MAC and VRS** need a network processing engine.  Generating true MAC correction differences
  or a virtual base means solving the whole network's ambiguities and atmosphere in real time.
  That is the job of software such as Leica GNSS Spider, Trimble Pivot, GNSMART or Alberding.
  Castor is the caster in front of that engine: it handles your users, opens one engine
  connection per rover, forwards the rover's GGA, relays the stream back and keeps rovers working
  on the nearest base if the engine fails.  Without an engine configured, MAC/VRS mountpoints
  behave like iMAX (nearest base), and the GUI says so.

## John Deere

* **StarFire 6000 / 7000** receivers with Deere's 3rd-party RTK / mRTK activation accept RTCM 3
  over NTRIP (through the display's or modem's NTRIP settings).  Connect them like any rover.
  Give their mountpoint the **John Deere StarFire (RTCM 3)** message profile, which keeps station,
  observation (1004/1012, MSM4/5/7), 1033 and 1230 messages and drops the rest.  If your base doesn't
  send 1033, fill in *Add RTCM 1033 if missing*.
* **Radios / bases**: *Outputs → Add John Deere output…* sends a base's filtered RTCM 3 stream
  to a serial port (e.g. a 450/900 MHz radio modem) or a TCP bridge.
* **NCT**: Deere's own base-to-rover format (NCT) is proprietary and its specification is not
  published, so Castor cannot generate it.  If you have a converter program that reads RTCM 3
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

## Trying it without hardware

```bash
python3 tools/simulate_base.py --mount BASE1 --password changeme --lat 44.5 --lon -93.2
```

The simulator pushes a 1005 position and placeholder observation messages, so you can watch
mountpoints, iMAX switching and outputs work.

## Development

```bash
pip install -e .[test]
```

```bash
pytest
```

The tests run a real caster on a free port with simulated bases, rovers, an engine and outputs.

Layout: `castor/rtcm3.py` (framing, CRC-24Q, 1005/1006/1033), `castor/server.py` (protocol,
mountpoints, network sessions), `castor/streams.py` (fan-out, filters), `castor/sources.py`,
`castor/outputs.py`, `castor/gui/`.
