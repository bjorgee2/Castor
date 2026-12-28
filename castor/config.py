"""Configuration model, persisted as JSON (default ~/.config/castor/config.json)."""
from __future__ import annotations

import base64
import hashlib
import hmac
import json
import os
import secrets
from dataclasses import asdict, dataclass, field, fields
from pathlib import Path

DEFAULT_PATH = Path(os.environ.get("XDG_CONFIG_HOME", Path.home() / ".config")) / "castor" / "config.json"

# Mountpoint kinds -----------------------------------------------------------
SINGLE = "single"   # one reference station
IMAX = "imax"       # network: individualised master (nearest base per rover)
MAC = "mac"         # network: master-auxiliary concept (RTCM 1014-1017)
VRS = "vrs"         # network: virtual reference station
NETWORK_KINDS = (IMAX, MAC, VRS)
KIND_LABELS = {
    SINGLE: "Single base",
    IMAX: "Network – iMAX",
    MAC: "Network – MAC",
    VRS: "Network – VRS",
}

# Where a single-base stream comes from
SRC_PUSH = "push"          # base/NTRIP server pushes to us (SOURCE / POST)
SRC_NTRIP = "ntrip_pull"   # we pull from another caster
SRC_TCP = "tcp_pull"       # we connect to a raw TCP port (receiver, ser2net)
SRC_SERIAL = "serial"      # receiver on a local serial / USB port
SOURCE_LABELS = {
    SRC_PUSH: "Base pushes to caster (NTRIP server)",
    SRC_NTRIP: "Pull from another NTRIP caster",
    SRC_TCP: "Pull from TCP (receiver / ser2net)",
    SRC_SERIAL: "Local serial / USB receiver",
}

# Output kinds (corrections we send out actively)
OUT_SERIAL = "serial"
OUT_TCP_CLIENT = "tcp_client"
OUT_TCP_SERVER = "tcp_server"
OUT_NTRIP_PUSH = "ntrip_push"
OUTPUT_LABELS = {
    OUT_SERIAL: "Serial port (radio / receiver)",
    OUT_TCP_CLIENT: "Connect to TCP host",
    OUT_TCP_SERVER: "Listen on TCP port",
    OUT_NTRIP_PUSH: "Push to another NTRIP caster",
}

# Message profiles -----------------------------------------------------------
PROFILE_ALL = "all"
PROFILE_DEERE = "deere_rtcm3"
PROFILE_LEGACY = "rtcm3_legacy"
PROFILE_MSM = "rtcm3_msm"
PROFILE_CUSTOM = "custom"
PROFILES = {
    PROFILE_ALL: ("Pass everything", None),
    # StarFire 6000/7000 accept RTCM 3 (with the Deere 3rd-party RTK / mRTK
    # activation).  Keep station, legacy + MSM4/5/7 observation, descriptor and
    # GLONASS bias messages, drop everything else (ephemerides, SSR, ...).
    PROFILE_DEERE: ("John Deere StarFire (RTCM 3)",
                    {1004, 1005, 1006, 1008, 1012, 1033, 1230,
                     1074, 1075, 1077, 1084, 1085, 1087, 1094, 1095, 1097,
                     1124, 1125, 1127}),
    PROFILE_LEGACY: ("RTCM 3 legacy (1004/1012)", {1004, 1005, 1006, 1008, 1012, 1033, 1230}),
    PROFILE_MSM: ("RTCM 3 MSM only", {1005, 1006, 1008, 1033, 1230} |
                  {b + n for b in (1070, 1080, 1090, 1110, 1120) for n in range(1, 8)}),
    PROFILE_CUSTOM: ("Custom message list", None),
}

# Encoders for outputs
ENC_RTCM3 = "rtcm3"
ENC_EXTERNAL = "external"
ENCODER_LABELS = {
    ENC_RTCM3: "RTCM 3 (as received)",
    ENC_EXTERNAL: "External converter command (e.g. NCT translator)",
}


# Password hashing -----------------------------------------------------------
def hash_password(password: str) -> str:
    salt = secrets.token_bytes(12)
    digest = hashlib.pbkdf2_hmac("sha256", password.encode(), salt, 60_000)
    return "pbkdf2$60000$%s$%s" % (base64.b64encode(salt).decode(), digest.hex())


def verify_password(stored: str, password: str) -> bool:
    if not stored:
        return False
    if stored.startswith("pbkdf2$"):
        try:
            _, iters, salt, hexd = stored.split("$")
            digest = hashlib.pbkdf2_hmac("sha256", password.encode(),
                                         base64.b64decode(salt), int(iters))
            return hmac.compare_digest(digest.hex(), hexd)
        except ValueError:
            return False
    return hmac.compare_digest(stored, password)  # plain text (hand edited config)


# Data classes ---------------------------------------------------------------
@dataclass
class User:
    username: str
    password: str = ""            # pbkdf2 hash (or plain text if hand-edited)
    mounts: list[str] = field(default_factory=lambda: ["*"])
    enabled: bool = True
    max_connections: int = 0      # 0 = unlimited

    def may_access(self, mount: str) -> bool:
        return self.enabled and ("*" in self.mounts or mount in self.mounts)


@dataclass
class Mount:
    name: str
    kind: str = SINGLE
    description: str = ""
    enabled: bool = True
    require_auth: bool = True
    # sourcetable metadata
    format: str = "RTCM 3.3"
    format_details: str = ""
    nav_system: str = "GPS+GLO+GAL+BDS"
    country: str = "USA"
    network: str = ""
    # configured position (used if the stream carries no 1005/1006)
    latitude: float = 0.0
    longitude: float = 0.0
    height: float = 0.0
    # ---- single base: where the data comes from
    source: str = SRC_PUSH
    source_password: str = ""     # for SRC_PUSH (hashed)
    source_user: str = ""         # NTRIP v2 POST user name (optional)
    host: str = ""
    port: int = 2101
    remote_mount: str = ""
    remote_user: str = ""
    remote_password: str = ""     # plain: we must send it upstream
    serial_port: str = ""
    baudrate: int = 115200
    # ---- network mounts
    members: list[str] = field(default_factory=list)  # single-base mounts in the network
    max_distance_km: float = 0.0     # 0 = no limit
    switch_hysteresis_km: float = 5.0
    # built-in MAC engine (kind == MAC and no external engine)
    aux_count: int = 3               # auxiliary stations sent to each rover
    max_baseline_km: float = 100.0   # pairs of bases further apart are not processed
    coord_sigma_m: float = 0.5       # how well the bases' relative coordinates are known
    eph_source: str = ""             # extra mountpoint providing GPS ephemerides (1019)
    network_id: int = 1
    subnetwork_id: int = 0
    engine_host: str = ""            # external MAC/VRS processing engine (NTRIP)
    engine_port: int = 2101
    engine_mount: str = ""
    engine_user: str = ""
    engine_password: str = ""
    # ---- single base: add legacy 1004/1012 converted from MSM (for older receivers)
    legacy_obs: bool = False
    # ---- message profile applied to everything leaving this mount
    profile: str = PROFILE_ALL
    custom_messages: list[int] = field(default_factory=list)
    inject_1033: str = ""            # receiver/antenna descriptor if stream lacks 1033

    @property
    def is_network(self) -> bool:
        return self.kind in NETWORK_KINDS


@dataclass
class Output:
    name: str
    mount: str
    kind: str = OUT_SERIAL
    enabled: bool = True
    profile: str = PROFILE_DEERE
    custom_messages: list[int] = field(default_factory=list)
    encoder: str = ENC_RTCM3
    encoder_command: str = ""
    serial_port: str = "/dev/ttyUSB0"
    baudrate: int = 38400
    host: str = ""
    port: int = 2102
    remote_mount: str = ""
    remote_user: str = ""
    remote_password: str = ""
    note: str = ""


@dataclass
class Config:
    caster_name: str = "Castor NTRIP Caster"
    operator: str = ""
    country: str = "USA"
    listen_host: str = "0.0.0.0"
    port: int = 2101
    max_clients: int = 500
    log_file: str = ""
    admin_password: str = ""      # pbkdf2 hash for the web admin page (castor --set-admin-password)
    users: list[User] = field(default_factory=list)
    mounts: list[Mount] = field(default_factory=list)
    outputs: list[Output] = field(default_factory=list)

    # ------------------------------------------------------------------
    def mount(self, name: str) -> Mount | None:
        return next((m for m in self.mounts if m.name == name), None)

    def user(self, name: str) -> User | None:
        return next((u for u in self.users if u.username == name), None)

    def to_dict(self) -> dict:
        return asdict(self)

    @classmethod
    def from_dict(cls, data: dict) -> "Config":
        def build(dc, d):
            names = {f.name for f in fields(dc)}
            return dc(**{k: v for k, v in d.items() if k in names})

        cfg = build(cls, {k: v for k, v in data.items() if k not in ("users", "mounts", "outputs")})
        cfg.users = [build(User, u) for u in data.get("users", [])]
        cfg.mounts = [build(Mount, m) for m in data.get("mounts", [])]
        cfg.outputs = [build(Output, o) for o in data.get("outputs", [])]
        return cfg

    def save(self, path: Path | str = DEFAULT_PATH) -> None:
        path = Path(path)
        path.parent.mkdir(parents=True, exist_ok=True)
        tmp = path.with_suffix(".tmp")
        with open(os.open(tmp, os.O_WRONLY | os.O_CREAT | os.O_TRUNC, 0o600), "w") as fh:
            json.dump(self.to_dict(), fh, indent=2)
        os.replace(tmp, path)

    @classmethod
    def load(cls, path: Path | str = DEFAULT_PATH) -> "Config":
        path = Path(path)
        if not path.exists():
            return cls.default()
        with open(path) as fh:
            return cls.from_dict(json.load(fh))

    @classmethod
    def default(cls) -> "Config":
        return cls(
            users=[User("rover", hash_password("rover"))],
            mounts=[Mount("BASE1", description="My base station",
                          source_password=hash_password("changeme"))],
        )

    def validate(self) -> list[str]:
        problems = []
        names = [m.name for m in self.mounts]
        for n in set(names):
            if names.count(n) > 1:
                problems.append(f"Duplicate mountpoint name {n!r}")
        for m in self.mounts:
            if not m.name or not all(c.isalnum() or c in "-_." for c in m.name):
                problems.append(f"Mountpoint name {m.name!r}: use letters, digits, - _ .")
            if m.is_network:
                for member in m.members:
                    mm = self.mount(member)
                    if mm is None:
                        problems.append(f"{m.name}: member {member!r} does not exist")
                    elif mm.is_network:
                        problems.append(f"{m.name}: member {member!r} must be a single base")
                if not m.members and not m.engine_host:
                    problems.append(f"{m.name}: add member bases or a processing engine")
                if m.kind == MAC and not m.engine_host and len(m.members) < 2:
                    problems.append(f"{m.name}: the built-in MAC engine needs at least 2 bases")
                if m.eph_source and self.mount(m.eph_source) is None:
                    problems.append(f"{m.name}: ephemeris source {m.eph_source!r} does not exist")
            elif m.source == SRC_PUSH and not m.source_password:
                problems.append(f"{m.name}: set a source password for the base")
            elif m.source in (SRC_NTRIP, SRC_TCP) and not m.host:
                problems.append(f"{m.name}: host is required")
            elif m.source == SRC_SERIAL and not m.serial_port:
                problems.append(f"{m.name}: serial port is required")
            if m.format.strip().upper().startswith("NCT"):
                problems.append(f"{m.name}: sourcetable format 'NCT' makes NavCom/John Deere receivers "
                                "assume a StarFire caster and ignore your user name and password; "
                                "use e.g. 'RTCM 3.3'")
        for o in self.outputs:
            if self.mount(o.mount) is None:
                problems.append(f"Output {o.name}: mountpoint {o.mount!r} does not exist")
            elif self.mount(o.mount).is_network:
                problems.append(f"Output {o.name}: outputs need a single-base mountpoint")
            if o.encoder == ENC_EXTERNAL and not o.encoder_command:
                problems.append(f"Output {o.name}: converter command is empty")
        return problems


def allowed_messages(profile: str, custom: list[int]) -> set[int] | None:
    if profile == PROFILE_CUSTOM:
        return set(custom) or None
    return PROFILES.get(profile, PROFILES[PROFILE_ALL])[1]
