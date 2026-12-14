#!/usr/bin/env python3
"""
AEGIS offline bench test for the Dec 3 fixes (rover-fixes/pi-dec3).

Runs the REAL patched Python functions with fake hardware: no serial port,
no GPIO, no LiDAR, no camera, no OpenAI call, no motors. Safe to run on the
Pi with the rover powered, on a laptop, or anywhere with Python 3.10+ and
numpy (matplotlib is needed for the NavigationMap / autopilot tests).

Usage (from anywhere):
    python3 aegis_bench_test.py --root ~/aegis            # all tests
    python3 aegis_bench_test.py --root ~/aegis --quick    # skip the slow 3 s move
    python3 aegis_bench_test.py --root ~/aegis -k gate    # tests whose name has "gate"
    python3 aegis_bench_test.py --root ~/aegis --compile  # also compile the Mega
                                                          # firmware if arduino-cli exists

--root is the project folder that holds aegis.py, rover/, lidar/, utils/.
Exit code 0 = every test passed or was skipped, 1 = something failed.

What each group checks (section numbers match AEGIS_PI_CHANGES_GUIDE.md):
  markers      the patch is really applied (version tags in each file)       all
  encode       command byte encoding never corrupts op/dir bits              4
  firmware     STOP byte handling and TURN speed mapping (Python mirror)     1
  gate         forward/reverse MOVE ultrasonic gate, fake telemetry          9, 11a
  turn         turn stops on a valid ultrasonic < 20 cm, ignores 0 cm        9
  lidar        packet resync on noisy / dead synthetic streams               5
  geometry     raw->scene frame, body-edge distances per bearing             8, 11e
  corridor     near (0.6 m) and far (2.1 m) obstacles both reported          7
  shadow       Gemma forward corridor sees the box in front, not the wall    11d
  controller   disconnect resets held triggers                               3
  autopilot    mocked Luna: scan budget, post-turn scan, idle nudge/hold,    10, 11b, 11c
               latest scan kept in memory
"""

from __future__ import annotations

import argparse
import importlib
import json
import math
import os
import shutil
import subprocess
import sys
import tempfile
import time
import traceback
import types
from pathlib import Path
from unittest import mock

# ---------------------------------------------------------------------------
# Tiny test harness
# ---------------------------------------------------------------------------

RESULTS: list[tuple[str, str, str]] = []   # (name, PASS/FAIL/SKIP, detail)
TESTS = []


def test(name):
    def deco(fn):
        TESTS.append((name, fn))
        return fn
    return deco


class Skip(Exception):
    pass


def check(cond, msg):
    if not cond:
        raise AssertionError(msg)


# ---------------------------------------------------------------------------
# Hardware stubs (installed BEFORE importing any project module)
# ---------------------------------------------------------------------------

class _Stub(types.ModuleType):
    """A module whose every attribute is a MagicMock."""

    def __getattr__(self, item):
        if item.startswith("__"):
            raise AttributeError(item)
        value = mock.MagicMock(name=f"{self.__name__}.{item}")
        setattr(self, item, value)
        return value


def install_stubs():
    # Raspberry Pi / peripheral libraries. Always stubbed, even on the Pi,
    # so this test can never touch real GPIO, LEDs, the controller or camera.
    for name in ("board", "neopixel", "gpiozero", "evdev", "picamera2",
                 "picamera2.encoders", "picamera2.outputs", "pigpio",
                 "smbus2", "openai"):
        sys.modules[name] = _Stub(name)

    # Optional pure-Python libraries: use the real one if installed.
    for name in ("serial", "filelock"):
        try:
            importlib.import_module(name)
        except Exception:
            sys.modules[name] = _Stub(name)

    # lidar.scan builds a Scanner that drives the stepper and LiDAR, and
    # UART.py creates one at import time. Replace the whole module.
    fake_scan = types.ModuleType("lidar.scan")

    class Scanner:
        is_scanning = is_trimming = is_converting = is_saving = False
        scan_pct = 0

        def __init__(self, *a, **k):
            self.motor = types.SimpleNamespace(curr_angle=90.0)

    fake_scan.Scanner = Scanner
    sys.modules["lidar.scan"] = fake_scan

    # Camera module needs picamera2 hardware objects at import.
    sys.modules["rover.camera"] = _Stub("rover.camera")


class FakeSerial:
    """Collects bytes written by the code under test."""

    def __init__(self):
        self.writes: list[bytes] = []

    def write(self, data):
        if data is None:
            raise TypeError("serial.write(None): command encoder returned None")
        self.writes.append(bytes(data))
        return len(data)


def telemetry_source(left, center, right, rear, yaw_fn=None, age_s=0.0):
    """Returns a get_current_telemetry() that reports fixed ultrasonics."""

    def get():
        t = {
            "_rx_monotonic_s": time.monotonic() - age_s,
            "ultrasonics": {
                "left_cm": left, "center_cm": center,
                "right_cm": right, "rear_cm": rear,
            },
        }
        if yaw_fn is not None:
            t["imu"] = {"yaw_deg": yaw_fn()}
        return t

    return get


# ---------------------------------------------------------------------------
# markers: is the patch applied?
# ---------------------------------------------------------------------------

MARKERS = {
    "rover/UART.py": ["AEGIS_FORWARD_GATE_V2", "AEGIS_MOVE_REASONS_V1",
                      "AEGIS_TURN_CLEARANCE_V1"],
    "rover/autopilot.py": ["AEGIS_IDLE_RECOVERY_V1", "AEGIS_KEEP_LATEST_SCAN_V1",
                           "AEGIS_SCAN_BUDGET_V2", "AEGIS_SCAN_PAIRING_V1"],
    "rover/lidar_corridor.py": ["AEGIS_NEAR_DISTANCE_V1", "AEGIS_SIDE_BUMPER_V1"],
    "rover/aegis_corridor_geometry.py": ["AEGIS_FRAME_UNIFY_V1"],
    "rover/aegis_lidar_scene.py": ["AEGIS_FRAME_UNIFY_V1"],
    "rover/aegis_scan_package.py": ["AEGIS_SCAN_PAIRING_V1"],
    "rover/navigation_map.py": ["AEGIS_ROVER_GEOMETRY_V1"],
    "utils/rover_geometry.py": ["AEGIS_ROVER_GEOMETRY_V1"],
    "rover/controller.py": ["def reset_input_states"],
    "lidar/lidar.py": ["resynchronises on the real 0x54 header"],
    "rover/rover_mega/uart.cpp": ["if (spd_bits == 0)", "constrain("],
    "rover/rover_mega/rover_mega.ino": ["last_batt_sample_us", "Command-loss watchdog"],
    "rover/rover_mega/motors.cpp": ["pid_integrals"],
}


@test("markers: all 14 fixed files carry their fix tags")
def t_markers(root):
    missing = []
    for rel, needles in MARKERS.items():
        p = root / rel
        if not p.is_file():
            missing.append(f"{rel} (file missing)")
            continue
        text = p.read_text(errors="replace")
        for n in needles:
            if n not in text:
                missing.append(f"{rel}: {n}")
    check(not missing, "patch not fully applied:\n      " + "\n      ".join(missing))


# ---------------------------------------------------------------------------
# encode: generate_command (guide section 4)
# ---------------------------------------------------------------------------

@test("encode: command byte stays valid for bad speeds")
def t_encode(root):
    U = importlib.import_module("rover.UART")
    g = U.generate_command
    cases = [
        (("MOVE",), {"spd": 0.0}, 0x00),
        (("MOVE",), {"spd": 1.0}, 0x3F),
        (("MOVE",), {"spd": -1.0}, 0x7F),
        (("MOVE",), {"spd": 5.0}, 0x3F),            # clamped, op bit untouched
        (("MOVE",), {"spd": -5.0}, 0x7F),
        (("MOVE",), {"spd": float("nan")}, 0x00),
        (("MOVE",), {"spd": None}, 0x00),
        (("MOVE",), {"spd": "fast"}, 0x00),
        (("MOVE",), {}, 0x00),
        (("MOVE",), {"spd": -0.001}, 0x00),         # no dir bit when speed rounds to 0
        (("TURN",), {"turn_dir": "LEFT", "spd": 0.5}, 0x80 | 31),
        (("TURN",), {"turn_dir": "RIGHT", "spd": 0.5}, 0xC0 | 31),
        (("TURN",), {"turn_dir": "UP", "spd": 0.5}, 0x00),   # bad dir -> STOP
        (("JUMP",), {"spd": 0.5}, 0x00),                     # bad op -> STOP
    ]
    bad = []
    for args, kw, want in cases:
        got = g(*args, **kw)
        if not isinstance(got, (bytes, bytearray)) or len(got) != 1 or got[0] != want:
            bad.append(f"{args[0]} {kw} -> {got!r}, want 0x{want:02X}")
    check(not bad, "; ".join(bad))


# ---------------------------------------------------------------------------
# firmware: Python mirror of uart.cpp decode (guide section 1)
# ---------------------------------------------------------------------------

def _arduino_map(x, in_min, in_max, out_min, out_max):
    # Arduino's integer map(), C-style truncation toward zero.
    num = (x - in_min) * (out_max - out_min)
    den = (in_max - in_min)
    q = abs(num) // abs(den)
    q = q if (num >= 0) == (den > 0) else -q
    return q + out_min


@test("firmware: STOP byte and slow TURN never give full power")
def t_firmware(root):
    src = (root / "rover/rover_mega/uart.cpp").read_text(errors="replace")
    cfg = (root / "rover/rover_mega/config.h").read_text(errors="replace")

    def const(name):
        import re
        m = re.search(rf"\b{name}\s*=\s*(\d+)", cfg)
        check(m, f"{name} not found in config.h")
        return int(m.group(1))

    min_pw, max_pw = const("min_pw"), const("max_pw")
    min_rpm, max_rpm = const("min_rpm"), const("max_rpm")

    # The unconditional stop must come BEFORE the opcode switch.
    i_stop = src.find("if (spd_bits == 0)")
    i_switch = src.find("switch (opcode)")
    check(0 <= i_stop < i_switch, "speed-0 STOP is not checked before switch(opcode)")

    old_full_power, new_bad = [], []
    for spd in range(1, 64):
        raw = _arduino_map(spd * 4, min_pw, max_pw, min_rpm, max_rpm)
        if (raw & 0xFF) > max_rpm:           # what uint8_t wrap used to do
            old_full_power.append(spd)
        new = max(0, min(max_rpm, raw))      # constrain(..., 0, max_rpm)
        if not (0 <= new <= max_rpm):
            new_bad.append(spd)
    check(not new_bad, f"TURN rpm out of range for speeds {new_bad}")
    print(f"      (old firmware wrapped to near-full power for TURN speeds "
          f"{old_full_power[0]}..{old_full_power[-1]}; now 0 rpm = stop)"
          if old_full_power else "")


@test("firmware: compiles for the Mega (needs arduino-cli, --compile)")
def t_firmware_compile(root):
    if not ARGS.compile:
        raise Skip("pass --compile to run")
    cli = shutil.which("arduino-cli")
    if not cli:
        raise Skip("arduino-cli not installed")
    sketch = root / "rover/rover_mega"
    r = subprocess.run([cli, "compile", "--fqbn", "arduino:avr:mega", str(sketch)],
                       capture_output=True, text=True, timeout=600)
    check(r.returncode == 0, (r.stdout + r.stderr)[-1500:])


# ---------------------------------------------------------------------------
# gate: execute_supervised_movement (guide sections 9 and 11a)
# ---------------------------------------------------------------------------

GATE_CASES = [
    # name,                      L,    C,    R,    rear, spd,  dur, expect,      reason-substring
    ("all no-echo, 1 s",         0,    0,    0,    100,  0.4,  1.0, "completed", None),
    ("all no-echo, 3 s",         0,    0,    0,    100,  0.4,  3.0, "partial",   "no valid front ultrasonic"),
    ("only right valid 250",     0,    0,    250,  100,  0.4,  1.0, "completed", None),
    ("right 30, centre dead",    0,    0,    30,   100,  0.4,  1.0, "blocked",   "side clearance under 35"),
    ("left 80, centre dead",     80,   0,    200,  100,  0.4,  1.0, "completed", None),
    ("left 50, centre dead",     50,   0,    200,  100,  0.4,  1.0, "completed", None),
    ("left 30, centre dead",     30,   0,    200,  100,  0.4,  1.0, "blocked",   "side clearance under 35"),
    ("centre 30",                200,  30,   200,  100,  0.4,  1.0, "blocked",   "front ultrasonic obstacle"),
    ("all clear",                200,  200,  200,  100,  0.4,  1.0, "completed", None),
    ("reverse, rear no-echo",    200,  200,  200,  0,    -0.4, 1.0, "blocked",   "rear ultrasonic invalid"),
    ("reverse, rear 20",         200,  200,  200,  20,   -0.4, 1.0, "blocked",   "rear ultrasonic obstacle"),
    ("reverse, rear 150",        200,  200,  200,  150,  -0.4, 1.0, "completed", None),
]


def _run_gate(U, L, C, R, rear, spd, dur, age_s=0.0):
    ser = FakeSerial()
    cmd = U.generate_command("MOVE", spd=spd)
    U.emergency_stop = False
    U.autopilot_shutdown = False
    res = U.execute_supervised_movement(
        ser, cmd, {"op": "MOVE", "spd": spd},
        telemetry_source(L, C, R, rear, age_s=age_s), duration_s=dur)
    return res, ser


@test("gate: forward/reverse MOVE ultrasonic gate (11a table)")
def t_gate(root):
    U = importlib.import_module("rover.UART")
    bad = []
    for name, L, C, R, rear, spd, dur, expect, why in GATE_CASES:
        if ARGS.quick and dur > 2.0:
            continue
        res, ser = _run_gate(U, L, C, R, rear, spd, dur)
        reason = (res.get("stopped_by") or {}).get("reason", "")
        ok = res["status"] == expect and (why is None or why in reason)
        ok = ok and ser.writes and ser.writes[-1] == b"\x00"   # always ends with STOP
        print(f"      {'ok ' if ok else 'BAD'} {name:24s} -> {res['status']:9s} "
              f"{res['movement_duration_s']:.2f}s  {reason}")
        if not ok:
            bad.append(f"{name}: got {res['status']} / {reason!r}, want {expect} / {why!r}")
    check(not bad, "; ".join(bad))


@test("gate: stale telemetry (>1.6 s) blocks a MOVE")
def t_gate_stale(root):
    U = importlib.import_module("rover.UART")
    res, ser = _run_gate(U, 200, 200, 200, 100, 0.4, 1.0, age_s=2.0)
    check(res["status"] == "blocked", f"got {res}")
    check("stale" in res["stopped_by"]["reason"], f"got {res['stopped_by']}")
    check(ser.writes == [b"\x00"], f"wrote {ser.writes}, expected only STOP")


@test("gate: controller E-stop blocks a MOVE")
def t_gate_estop(root):
    U = importlib.import_module("rover.UART")
    U.emergency_stop = True
    try:
        ser = FakeSerial()
        res = U.execute_supervised_movement(
            ser, U.generate_command("MOVE", spd=0.4), {"op": "MOVE", "spd": 0.4},
            telemetry_source(200, 200, 200, 100), duration_s=1.0)
    finally:
        U.emergency_stop = False
    check(res["status"] == "blocked", f"got {res}")


# ---------------------------------------------------------------------------
# turn: execute_imu_turn clearance (guide section 9)
# ---------------------------------------------------------------------------

def _run_turn(U, L, C, R, rear, deg=30):
    yaw = {"v": 0.0}

    def yaw_fn():
        yaw["v"] += 3.0           # 3 deg per telemetry read, turning LEFT
        return yaw["v"]

    ser = FakeSerial()
    U.emergency_stop = False
    args = {"op": "TURN", "turn_dir": "LEFT", "spd": 0.7, "turn_degrees": deg}
    res = U.execute_imu_turn(ser, U.generate_command("TURN", turn_dir="LEFT", spd=0.7),
                             args, telemetry_source(L, C, R, rear, yaw_fn=yaw_fn), 2.0)
    return res, ser


@test("turn: stops on a valid ultrasonic under 20 cm")
def t_turn_close(root):
    U = importlib.import_module("rover.UART")
    # LEFT turn, object 15 cm on the LEFT (the side it turns into).
    res, ser = _run_turn(U, 15, 200, 200, 200)
    check("20 cm during turn" in str(res.get("reason")), f"got {res}")
    check(res.get("blocked_side") == "LEFT", f"blocked_side wrong: {res}")
    check(ser.writes[-1] == b"\x00", "turn did not end with STOP")


@test("turn: turning AWAY from a close side object is allowed")
def t_turn_away(root):
    U = importlib.import_module("rover.UART")
    # LEFT turn, steady 15 cm on the RIGHT: the escape turn completes.
    res, ser = _run_turn(U, 200, 200, 15, 200)
    check(res["status"] == "completed", f"escape turn blocked: {res}")
    check(res.get("blocked_side") is None, f"got {res}")
    # ...but it still stops if the right object gets closer.
    yaw = {"v": 0.0}
    right = {"v": 19.0}

    def yaw_fn():
        yaw["v"] += 3.0
        return yaw["v"]

    base = telemetry_source(200, 200, None, 200, yaw_fn=yaw_fn)

    def get():
        t = base()
        right["v"] -= 1.0
        t["ultrasonics"]["right_cm"] = right["v"]
        return t

    U.emergency_stop = False
    args = {"op": "TURN", "turn_dir": "LEFT", "spd": 0.7, "turn_degrees": 90}
    res = U.execute_imu_turn(FakeSerial(), U.generate_command("TURN", turn_dir="LEFT", spd=0.7),
                             args, get, 2.0)
    check(res.get("blocked_side") == "RIGHT", f"closing object did not stop the turn: {res}")


@test("turn: 0 cm (no echo) readings do not block a turn")
def t_turn_noecho(root):
    U = importlib.import_module("rover.UART")
    res, ser = _run_turn(U, 0, 0, 0, 0)
    check(res["status"] in ("completed", "partial"), f"got {res}")
    check("during turn" not in str(res.get("reason")), f"got {res}")
    check(ser.writes[-1] == b"\x00", "turn did not end with STOP")


# ---------------------------------------------------------------------------
# lidar: capture_packets resync (guide section 5)
# ---------------------------------------------------------------------------

def _make_packet(L, seq):
    p = bytearray(47)
    p[0], p[1] = 0x54, 0x2C
    p[2:4] = (3600).to_bytes(2, "little")
    p[4:6] = ((seq * 1000) % 36000).to_bytes(2, "little")
    for i in range(12):
        p[6 + 3 * i: 8 + 3 * i] = (1000 + i).to_bytes(2, "little")
        p[8 + 3 * i] = 200
    p[42:44] = ((seq * 1000 + 900) % 36000).to_bytes(2, "little")
    p[44:46] = (seq % 30000).to_bytes(2, "little")
    p[46] = L.validate_crc(bytes(p))
    return bytes(p)


class StreamSerial:
    def __init__(self, data: bytes, chunk=64):
        self.data, self.pos, self.chunk = data, 0, chunk

    def read(self, n):
        n = min(n, self.chunk)
        out = self.data[self.pos:self.pos + n]
        self.pos += len(out)
        return out


def _lidar():
    lidar_mod = importlib.import_module("lidar.lidar")
    L = object.__new__(lidar_mod.Lidar)
    L.name, L.max_packets, L.packet_size, L.start_byte = "STL27L", 245, 47, 0x54
    L.hit_rate_threshold = 0.80
    return L


@test("lidar: recovers every good packet from a noisy stream")
def t_lidar_noisy(root):
    import random
    rnd = random.Random(7)
    L = _lidar()
    good = [_make_packet(L, s) for s in range(60)]
    stream = bytearray()
    for i, pkt in enumerate(good):
        if i % 3 == 0:            # junk, including fake 0x54 headers
            stream += bytes(rnd.choice([0x54, rnd.randrange(256)]) for _ in range(rnd.randrange(1, 30)))
        if i % 10 == 5:           # one corrupted copy before the real one
            bad = bytearray(pkt); bad[20] ^= 0xFF; stream += bad
        stream += pkt
    L.serial = StreamSerial(bytes(stream))
    got = L.capture_packets(60)
    check(len(got) == 60, f"got {len(got)}/60 packets")
    check(got == good, "packets out of order or altered")
    for g in got:
        check(g[46] == L.validate_crc(g), "returned a packet with a bad CRC")


@test("lidar: dead stream returns within the time limit")
def t_lidar_dead(root):
    L = _lidar()
    L.serial = StreamSerial(b"")
    t0 = time.monotonic()
    got = L.capture_packets(245)
    dt = time.monotonic() - t0
    check(got == [] and dt < 2.5, f"returned {len(got)} packets after {dt:.2f}s")


# ---------------------------------------------------------------------------
# geometry: one front direction, one rover size (guide sections 8 and 11e)
# ---------------------------------------------------------------------------

@test("geometry: raw (+Y front) -> scene (+X front) and body edges")
def t_geometry(root):
    scene = importlib.import_module("rover.aegis_lidar_scene")
    corr = importlib.import_module("rover.lidar_corridor")
    G = importlib.import_module("utils.rover_geometry")
    x, y = scene.raw_to_scene_xy(0.0, 1.0)      # point 1 m in front (raw)
    check((x, y) == (1.0, -0.0) or (x, y) == (1.0, 0.0), f"front -> {(x, y)}")
    x, y = scene.raw_to_scene_xy(1.0, 0.0)      # point 1 m right (raw)
    check((x, y) == (0.0, -1.0), f"right -> {(x, y)}")

    half = G.ROVER_WIDTH_M / 2
    want = {0: G.LIDAR_TO_FRONT_M, 90: half, 270: half, 180: G.LIDAR_TO_REAR_M}
    for deg, w in want.items():
        got = corr._body_exit_m(deg)
        check(abs(got - w) < 1e-6, f"_body_exit_m({deg}) = {got:.3f}, want {w:.3f}")
    nav = (root / "rover/navigation_map.py").read_text()
    check("rover_geometry" in nav, "navigation_map.py does not use utils/rover_geometry.py")
    if not G.PHYSICALLY_VERIFIED:
        print("      note: rover dimensions are still PROVISIONAL (PHYSICALLY_VERIFIED=False)")


# ---------------------------------------------------------------------------
# corridor + shadow: synthetic clouds (guide sections 7 and 11d)
# ---------------------------------------------------------------------------

def _box(np, cx, cy, sx, sy, z0, z1, n):
    rng = np.random.default_rng(int(cx * 100 + cy * 10 + n))
    return np.column_stack([rng.uniform(cx - sx / 2, cx + sx / 2, n),
                            rng.uniform(cy - sy / 2, cy + sy / 2, n),
                            rng.uniform(z0, z1, n)])


def _cloud(np, floor_z=-0.45, box_front_m=0.6, wall_right_m=None, wall_front_m=2.1):
    """RAW frame: +Y front, +X right. Floor at floor_z (sensor frame)."""
    rng = np.random.default_rng(1)
    parts = [np.column_stack([rng.uniform(-2, 2, 6000), rng.uniform(-2, 3, 6000),
                              np.full(6000, floor_z) + rng.normal(0, 0.005, 6000)])]
    if box_front_m:
        # box face at box_front_m ahead, 0.3 m wide, 0.1..0.4 m above floor
        parts.append(_box(np, 0.0, box_front_m + 0.05, 0.3, 0.1,
                          floor_z + 0.10, floor_z + 0.40, 600))
    if wall_front_m:
        parts.append(_box(np, 0.0, wall_front_m + 0.02, 3.0, 0.04,
                          floor_z + 0.10, floor_z + 1.0, 3000))
    if wall_right_m:
        parts.append(_box(np, wall_right_m, 1.25, 0.04, 2.5,
                          floor_z + 0.10, floor_z + 1.0, 3000))
    pts = np.vstack(parts)
    return np.column_stack([pts, np.ones(len(pts))]).astype(np.float32)


@test("corridor: front reports near 0.6 m box AND far 2.1 m wall")
def t_corridor(root):
    try:
        import numpy as np
    except ImportError:
        raise Skip("numpy not installed")
    corr = importlib.import_module("rover.lidar_corridor")
    with tempfile.TemporaryDirectory() as d:
        d = Path(d)
        npz = d / "full_point_geometry.npz"
        np.savez(npz, points_xyz_intensity=_cloud(np), floor_z_sensor_frame=np.float32(-0.45))
        regions = d / "regions.json"
        regions.write_text(json.dumps({"directional_point_coverage_v1": {"directions": {}}}))
        rep = corr.assess_corridors(d / "cloud.pcd", regions, npz_file=npz)
    f = rep["directions"]["front"] if "directions" in rep else rep.get("corridors", rep).get("front")
    check(f is not None, f"no 'front' entry; keys {list(rep)}")
    near = f["near_field_nearest_excluding_scanner_core_m"]
    far = f["nearest_far_return_m"]
    nearest = f["nearest_any_qualifying_return_m"]
    print(f"      front: near={near} far={far} nearest={nearest} status={f['status']}")
    check(near is not None and 0.55 <= near <= 0.70, f"near = {near}, want ~0.6")
    check(far is not None and 2.0 <= far <= 2.2, f"far = {far}, want ~2.1")
    check(nearest == near, "nearest is not the near-field box")
    r = rep["directions"]["right"] if "directions" in rep else None
    if r is not None:
        check(abs(r["rover_edge_from_lidar_m"] - corr.ROVER_WIDTH_M / 2) < 0.01,
              f"right edge {r['rover_edge_from_lidar_m']}")


@test("shadow: Gemma forward corridor sees the box ahead, not the right wall")
def t_shadow(root):
    try:
        import numpy as np
    except ImportError:
        raise Skip("numpy not installed")
    geo = importlib.import_module("rover.aegis_corridor_geometry")
    with tempfile.TemporaryDirectory() as d:
        npz = Path(d) / "g.npz"
        np.savez(npz, points_xyz_intensity=_cloud(np, box_front_m=0.5, wall_right_m=1.3,
                                                  wall_front_m=None),
                 floor_z_sensor_frame=np.float32(-0.45))
        rep = geo.query_forward_corridor(str(npz))
    hits = []
    for band in rep["bands"]:
        for layer in band["layers"].values():
            for lane, cell in layer.items():
                if cell["points"]:
                    hits.append((band["forward_m"], lane, cell["nearest_xyz_m"]))
    check(hits, "forward corridor saw nothing (box missing)")
    first = min(h[2][0] for h in hits)
    print(f"      nearest forward return x={first:.2f} m; bands with hits: "
          f"{sorted(set(tuple(h[0]) for h in hits))}")
    check(0.45 <= first <= 0.6, f"nearest forward x = {first}, want ~0.5 (box)")
    check(all(h[0][0] < 1.0 for h in hits), "right wall leaked into the forward corridor")


# ---------------------------------------------------------------------------
# controller: disconnect resets inputs (guide section 3)
# ---------------------------------------------------------------------------

@test("controller: disconnect returns held trigger to 0")
def t_controller(root):
    C = importlib.import_module("rover.controller")
    C.input_states["BTN_RZ"] = 0.9
    C.input_states["BTN_TR"] = 1
    C.reset_input_states()
    check(C.input_states["BTN_RZ"] == 0.0 and C.input_states["BTN_TR"] == 0,
          f"after reset: {C.input_states}")

    # Simulate the listen() loop: one connection attempt that drops (OSError),
    # with a trigger held. The loop must reset inputs before retrying.
    C.input_states["BTN_RZ"] = 0.9
    calls = {"n": 0}

    def fake_path(dev_name):
        calls["n"] += 1
        if calls["n"] > 1:
            raise KeyboardInterrupt      # leave the infinite loop
        raise OSError("disconnected")

    with mock.patch.object(C, "get_event_path", fake_path), mock.patch.object(C, "sleep", lambda s: None):
        try:
            C.listen()
        except KeyboardInterrupt:
            pass
    check(C.input_states["BTN_RZ"] == 0.0, "held trigger survived a disconnect")


# ---------------------------------------------------------------------------
# autopilot: mocked Luna (guide sections 10, 11b, 11c)
# ---------------------------------------------------------------------------

def _call(name, args=None, cid=None):
    _call.n = getattr(_call, "n", 0) + 1
    fn = types.SimpleNamespace(name=name, arguments=json.dumps(args or {}))
    return types.SimpleNamespace(id=cid or f"call_{_call.n}", type="function", function=fn)


def _response(call):
    msg = types.SimpleNamespace(role="assistant", content=None, tool_calls=[call])
    return types.SimpleNamespace(choices=[types.SimpleNamespace(message=msg)])


def _autopilot(tmp):
    A = importlib.import_module("rover.autopilot")
    ap = A.Autopilot()
    ap.navigation_map_file = None
    ap._build_navigation_context = lambda telemetry: {"telemetry": "fake"}
    scans = {"real": 0, "deferred": 0}

    def fake_scan(call, scanner, ugv_cam, dump_folder, get_current_telemetry):
        st = ap.navigation_state
        if st.get("defer_next_scan_after_turn"):
            st["defer_next_scan_after_turn"] = False
            scans["deferred"] += 1
            ap.update_memory({"role": "tool", "tool_call_id": call.id,
                              "content": '{"status":"scan_postponed_after_turn"}'})
            return False
        scans["real"] += 1
        st["last_lidar_time"] = time.time()
        msg = {"role": "user", "content": f"LATEST COMPLETED LIDAR OBSERVATION #{scans['real']}"}
        ap.update_memory({"role": "tool", "tool_call_id": call.id, "content": '{"status":"ok"}'})
        ap.update_memory(msg)
        ap.latest_lidar_evidence_message = msg
        return True

    ap._handle_lidar_scan = fake_scan
    return A, ap, scans


def _decide(ap, script, tmp):
    """Run one decision cycle; Luna answers from `script` (list of tool names)."""
    queue = list(script)

    def model():
        name = queue.pop(0) if queue else "no_op"
        args = {"op": "MOVE", "spd": 0.4, "duration_s": 1.0} if name == "move_rover" else {}
        return _response(_call(name, args))

    ap._request_model_action = model
    with mock.patch.dict(sys.modules, {"rover.local_ai": types.SimpleNamespace(submit_shadow=lambda *a, **k: None)}):
        return ap.decide_actions({}, None, None, str(tmp), lambda: {})


@test("reuse: last scan re-measured from the current pose (frames)")
def t_reuse_scan(root):
    import numpy as np
    from rover import lidar_corridor as lc
    with tempfile.TemporaryDirectory() as tmp:
        # One box of points 2.0 m ahead of the scan pose (raw +Y front).
        xs, ys = np.meshgrid(np.linspace(-0.2, 0.2, 9), np.linspace(2.0, 2.1, 3))
        pts = np.stack([xs.ravel(), ys.ravel(), np.full(xs.size, 0.3),
                        np.zeros(xs.size)], axis=1).astype(np.float32)
        f = Path(tmp) / "full_point_geometry.npz"
        np.savez(f, points_xyz_intensity=pts, floor_z_sensor_frame=np.array([0.0]))
        near = lambda rows, b: next(r for r in rows if r["bearing_deg"] == b)["nearest_obstacle_m"]
        r = lc.travel_from_pose(f, 0, 0, 0)
        check(abs(near(r, 0) - 2.0) < 0.02, f"at scan pose front {near(r, 0)}, want 2.0")
        r = lc.travel_from_pose(f, 0.5, 0, 0)
        check(abs(near(r, 0) - 1.5) < 0.02, f"after 0.5 m forward front {near(r, 0)}, want 1.5")
        r = lc.travel_from_pose(f, 0, 0, 90)          # turned LEFT 90: box on the RIGHT
        check(near(r, 90) is not None and abs(near(r, 90) - 2.0) < 0.02 and near(r, 0) is None,
              f"after LEFT 90 right={near(r, 90)} front={near(r, 0)}, want right 2.0")
        r = lc.travel_from_pose(f, 0, 0, -90)         # turned RIGHT 90: box on the LEFT
        check(near(r, 270) is not None and abs(near(r, 270) - 2.0) < 0.02,
              f"after RIGHT 90 left={near(r, 270)}, want 2.0")
        r = lc.travel_from_pose(f, 0, 1.5, 0)         # moved 1.5 m left: box off the front strip
        check(near(r, 0) is None, f"after 1.5 m left the box still blocks the front ({near(r, 0)})")


@test("corridor: things BESIDE the rover do not block the front")
def t_beside_not_ahead(root):
    import numpy as np
    from rover import lidar_corridor as lc
    with tempfile.TemporaryDirectory() as tmp:
        # A cabinet face 0.52 m to the LEFT, level with the LiDAR (raw x<0),
        # like the Dec 14 13:41 scan. Plus a wall 2.0 m ahead.
        ys, zs = np.meshgrid(np.linspace(-0.05, 0.12, 8), np.linspace(0.2, 0.7, 6))
        side = np.stack([np.full(ys.size, -0.52), ys.ravel(), zs.ravel()], axis=1)
        xs = np.linspace(-0.4, 0.4, 17)
        wall = np.stack([xs, np.full(xs.size, 2.0), np.full(xs.size, 0.3)], axis=1)
        pts = np.concatenate([side, wall])
        pts = np.concatenate([pts, np.zeros((len(pts), 1))], axis=1).astype(np.float32)
        f = Path(tmp) / "full_point_geometry.npz"
        np.savez(f, points_xyz_intensity=pts, floor_z_sensor_frame=np.array([-0.55]))
        front = lc.travel_from_pose(f, 0, 0, 0)[0]
        check(abs(front["nearest_obstacle_m"] - 2.0) < 0.02,
              f"front nearest {front['nearest_obstacle_m']}, want 2.0 (side cabinet counted)")
        # The same cabinet 0.30 m AHEAD of the LiDAR in the margin still counts.
        ahead = side.copy(); ahead[:, 1] += 0.30; ahead[:, 0] = -0.45   # inside the side margin
        pts2 = np.concatenate([ahead, wall])
        pts2 = np.concatenate([pts2, np.zeros((len(pts2), 1))], axis=1).astype(np.float32)
        f2 = Path(tmp) / "b" / "full_point_geometry.npz"; f2.parent.mkdir()
        np.savez(f2, points_xyz_intensity=pts2, floor_z_sensor_frame=np.array([-0.55]))
        front2 = lc.travel_from_pose(f2, 0, 0, 0)[0]
        check(front2["nearest_obstacle_m"] is not None and front2["nearest_obstacle_m"] < 0.5,
              f"object ahead in the margin ignored: {front2['nearest_obstacle_m']}")


@test("telemetry: newest frame from memory, file written in batches")
def t_telemetry_memory(root):
    from utils import file_utils as fu
    with tempfile.TemporaryDirectory() as tmp:
        f = Path(tmp) / "tel.json"
        f.write_text(json.dumps({"telemetry": [{"n": 0}], "duration_s": 1, "videos": [], "scans": []}))
        fu.append_telemetry_batch(str(f), [{"n": 1}, {"n": 2}, {"n": 3}])
        d = json.loads(f.read_text())
        check([x["n"] for x in d["telemetry"]] == [0, 1, 2, 3] and d["duration_s"] == 4,
              f"batch append lost frames: {d}")
    U = importlib.import_module("rover.UART")
    frame = {"n": 9, "_rx_monotonic_s": time.monotonic()}
    old = U._LATEST_TEL
    try:
        U._LATEST_TEL = frame
        check(U.latest_telemetry_in_memory() is frame, "newest frame not served from memory")
    finally:
        U._LATEST_TEL = old


@test("autopilot: turn guard (scan first, no turning back)")
def t_turn_guard(root):
    try:
        import matplotlib  # noqa: F401
    except ImportError:
        raise Skip("matplotlib not installed")
    with tempfile.TemporaryDirectory() as tmp:
        A, ap, scans = _autopilot(tmp)
        st = ap.navigation_state
        call = lambda args: types.SimpleNamespace(
            id="g", function=types.SimpleNamespace(name="move_rover", arguments=json.dumps(args)))
        ap.scan_pose = (0.0, 0.0, 0.0)
        ap.latest_corridor_directions = {"front": {"provisional_travel_m": 0.28, "nearest_obstacle_m": 0.75}}
        st["last_lidar_time"] = time.time()
        st["scans_since_motion"] = 1
        # Same pose as the scan: a TURN is allowed.
        check(ap._turn_guard(call({"op": "TURN", "turn_dir": "LEFT", "turn_degrees": 30}), st) is None,
              "first TURN at the scan pose was refused")
        # After turning LEFT, turning RIGHT before a MOVE/scan is refused.
        st["last_turn_dir"] = "LEFT"
        r = ap._turn_guard(call({"op": "TURN", "turn_dir": "RIGHT", "turn_degrees": 30}), st)
        check(r and r["status"] == "no_turning_back", f"opposite TURN not refused: {r}")
        check(ap._turn_guard(call({"op": "TURN", "turn_dir": "LEFT", "turn_degrees": 15}), st) is None,
              "same-direction TURN was refused")
        check(ap._turn_guard(call({"op": "MOVE", "distance_m": 0.5}), st) is None, "MOVE was refused")
        # Moved off the scan strip and scan allowed: TURN -> scan_first.
        st["last_turn_dir"] = None
        ap.navigation_map.apply_move(duration_s=1.0, spd=0.5)
        st["scans_since_motion"] = 0
        ss = ap._since_last_scan()
        check(ss["needs_new_scan"] and not ss["boxed_in"], f"setup wrong: {ss}")
        r = ap._turn_guard(call({"op": "TURN", "turn_dir": "LEFT", "turn_degrees": 30}), st)
        check(r and r["status"] == "scan_first", f"stale TURN not refused: {r}")

        # AEGIS_TURN_AWAY_V1: a sensor-blocked RIGHT turn.
        st["scans_since_motion"] = 99
        st["last_lidar_time"] = time.time()
        ap.scan_pose = (ap.navigation_map.x_m, ap.navigation_map.y_m, ap.navigation_map.heading_deg)
        ap.add_tool_result("b", {
            "command": {"op": "TURN", "turn_dir": "RIGHT", "turn_degrees": 45},
            "status": "failed", "reason": "Ultrasonic right_cm 16 cm < 20 cm during turn",
            "actual_turn_degrees": 0.0, "blocked_side": "RIGHT", "movement_duration_s": 0.3})
        check(st.get("turn_blocked", {}).get("turn_dir") == "RIGHT", f"not recorded: {st.get('turn_blocked')}")
        r = ap._turn_guard(call({"op": "TURN", "turn_dir": "RIGHT", "turn_degrees": 45}), st)
        check(r and r["status"] == "turn_blocked" and "LEFT" in r["next_action"],
              f"repeat of blocked TURN not refused: {r}")
        check(ap._turn_guard(call({"op": "TURN", "turn_dir": "LEFT", "turn_degrees": 45}), st) is None,
              "escape TURN LEFT was refused")
        msg = json.loads(ap.memory[-1]["content"]) if hasattr(ap, "memory") else {}
        check(not msg or "next_action" in msg, f"Luna did not get next_action: {msg}")


@test("autopilot: scan budget, post-turn scan, idle nudge and hold")
def t_autopilot(root):
    try:
        import matplotlib  # noqa: F401  (NavigationMap needs it)
    except ImportError:
        raise Skip("matplotlib not installed")
    with tempfile.TemporaryDirectory() as tmp:
        A, ap, scans = _autopilot(tmp)
        st = ap.navigation_state

        # Cycle 1: scan, scan again (refused), then move.
        out = _decide(ap, ["scan_environment", "scan_environment", "move_rover"], tmp)
        check(scans["real"] == 1, f"cycle 1 ran {scans['real']} scans, want 1")
        check(out and out[0].function.name == "move_rover", "cycle 1 did not return the MOVE")
        refused = [m for m in ap.memory if isinstance(m, dict) and "scan_budget_reached" in str(m.get("content"))]
        check(len(refused) == 1, "second scan in the same cycle was not refused")

        # MOVE completes -> counters reset.
        ap.add_tool_result(out[0].id, {"status": "completed", "movement_duration_s": 1.0,
                                       "command": {"op": "MOVE", "spd": 0.4}})
        check(st["idle_cycles"] == 0 and st["scans_since_motion"] == 0, "MOVE did not reset idle counters")

        # AEGIS_NO_SCAN_DEFER_V1: after a TURN the first scan really runs
        # (no postponement), a second one is refused, MOVE goes through.
        ap.add_tool_result("t1", {"status": "completed", "actual_turn_degrees": 30,
                                  "movement_duration_s": 1.0,
                                  "command": {"op": "TURN", "turn_dir": "LEFT", "turn_degrees": 30}})
        before = scans["real"]
        out = _decide(ap, ["scan_environment", "scan_environment", "move_rover"], tmp)
        check(scans["deferred"] == 0, "post-turn scan was postponed (causes the turn loop)")
        check(scans["real"] == before + 1, "post-turn scan did not run")
        check(out and out[0].function.name == "move_rover", "post-turn MOVE did not go through")
        ap.add_tool_result(out[0].id, {"status": "completed", "movement_duration_s": 1.0,
                                       "command": {"op": "MOVE", "spd": 0.4}})

        # 11c: Luna keeps asking to scan / no_op from the same spot.
        before = scans["real"]
        nudged_at, hold_at = None, None
        model_calls = {"n": 0}
        for cycle in range(1, 11):
            ctx_before = len(ap.memory)
            out = _decide(ap, ["scan_environment", "no_op", "no_op"], tmp)
            new = ap.memory[ctx_before:]
            if nudged_at is None and any(isinstance(m, dict) and "idle_recovery" in str(m.get("content")) for m in new):
                nudged_at = cycle
            if st.get("idle_hold_until"):
                hold_at = cycle
                break
        check(scans["real"] == before + 1, f"{scans['real'] - before} scans from one spot, want 1")
        check(nudged_at == A.IDLE_NUDGE_CYCLES + 1, f"idle nudge on cycle {nudged_at}, want {A.IDLE_NUDGE_CYCLES + 1}")
        check(hold_at == A.IDLE_HOLD_CYCLES + 1, f"hold started on cycle {hold_at}, want {A.IDLE_HOLD_CYCLES + 1}")

        # During the hold Luna is not called.
        ap._request_model_action = lambda: (_ for _ in ()).throw(AssertionError("Luna called during hold"))
        check(ap.decide_actions({}, None, None, tmp, lambda: {}) == [], "hold did not return []")

        # After the hold, one fresh scan is allowed.
        st["idle_hold_until"] = time.time() - 1
        before = scans["real"]
        _decide(ap, ["scan_environment", "no_op", "no_op"], tmp)
        check(scans["real"] == before + 1, "no fresh scan allowed after the hold")
        print(f"      nudge on cycle {nudged_at}, hold after cycle {hold_at - 1}, fresh scan after hold: ok")


@test("autopilot: latest LiDAR observation survives memory trimming")
def t_memory(root):
    try:
        import matplotlib  # noqa: F401
    except ImportError:
        raise Skip("matplotlib not installed")
    with tempfile.TemporaryDirectory() as tmp:
        A, ap, scans = _autopilot(tmp)
        _decide(ap, ["scan_environment", "move_rover"], tmp)
        latest = ap.latest_lidar_evidence_message
        for i in range(3 * ap.memory_depth):
            ap.update_memory({"role": "user", "content": f"filler {i}"})
        check(len(ap.memory) <= ap.memory_depth, f"memory grew to {len(ap.memory)}")
        check(any(m is latest for m in ap.memory), "latest LiDAR observation was trimmed")
        check(ap.memory[0] is ap.context_msg, "system context was trimmed")


# ---------------------------------------------------------------------------
# motion / explore: AEGIS_MOTION_CALIBRATION_V1, AEGIS_SINCE_SCAN_V1,
# AEGIS_EXPLORE_PROMPT_V1 (Pi-side autopilot changes, Dec 14)
# ---------------------------------------------------------------------------

@test("motion: speed table, distance -> seconds, calibration file")
def t_motion(root):
    M = importlib.import_module("utils.rover_motion")
    with tempfile.TemporaryDirectory() as d:
        f = Path(d) / "cal.json"
        f.write_text(json.dumps({"cruise_spd": 0.5,
                                 "m_per_s_by_spd": {"0.3": 0.2, "0.5": 0.5, "0.7": 0.6}}))
        with mock.patch.object(M, "CALIBRATION_FILE", f):
            table, cal, cruise = M._load()
        check(cal and table[0.5] == 0.5 and cruise == 0.5, f"load -> {table}, {cal}, {cruise}")
        with mock.patch.object(M, "SPEED_TABLE", table):
            check(abs(M.m_per_s(0.4) - 0.35) < 1e-9, f"interp 0.4 -> {M.m_per_s(0.4)}")
            check(abs(M.m_per_s(-0.5) - 0.5) < 1e-9, "sign must be ignored")
            check(abs(M.m_per_s(0.15) - 0.1) < 1e-9, f"below table -> {M.m_per_s(0.15)}")
        bad = Path(d) / "bad.json"
        bad.write_text("{not json")
        with mock.patch.object(M, "CALIBRATION_FILE", bad):
            table, cal, _ = M._load()
        check(not cal and table == M._PROVISIONAL_TABLE, "bad file must fall back")
    secs = M.duration_for_distance(1.0)
    check(abs(secs * M.CRUISE_M_PER_S - 1.0) < 1e-6, f"1.0 m -> {secs} s")
    check(abs(M.duration_for_distance(50) * M.CRUISE_M_PER_S - M.MAX_MOVE_DISTANCE_M) < 1e-6,
          "distance not capped")
    print(f"      cruise spd {M.CRUISE_SPD} = {M.CRUISE_M_PER_S} m/s "
          f"({'tape-measured' if M.CALIBRATED else 'PROVISIONAL, run aegis_speed_calibration.py'})")


def _run_autopilot_loop(U, action_args, since=None):
    """Run give_controls_to_autopilot for one Luna action; capture the executor call."""
    seen = {}

    class FakeAP:
        def __init__(self):
            self.n = 0

        def decide_actions(self, *a, **k):
            self.n += 1
            if self.n > 1:
                U.autopilot_shutdown = True
                return []
            fn = types.SimpleNamespace(name="move_rover", arguments=json.dumps(action_args))
            return [types.SimpleNamespace(id="c1", function=fn)]

        def add_tool_result(self, cid, result):
            seen["result"] = result

        def _since_last_scan(self):
            if since is None:
                raise RuntimeError("no reuse in this test")
            return since

    def fake_move(serial_conn, command, args, get_current_telemetry, duration_s):
        seen.update(command=command, args=dict(args), duration_s=duration_s)
        return {"status": "completed", "movement_duration_s": duration_s}

    A = importlib.import_module("rover.autopilot")
    U.autopilot_shutdown = False
    U.emergency_stop = False
    try:
        with mock.patch.object(A, "Autopilot", FakeAP), \
             mock.patch.object(U, "execute_supervised_movement", fake_move), \
             mock.patch.object(U.file_utils, "get_latest_telemetry", lambda **k: {"ultrasonics": {}}), \
             mock.patch.object(U.time, "sleep", lambda s: None):
            U.give_controls_to_autopilot(FakeSerial(), "t.json", "/nonexistent", True, None)
    finally:
        U.autopilot_shutdown = False
    return seen


@test("explore: MOVE distance_m -> cruise speed and duration in the real loop")
def t_explore_executor(root):
    U = importlib.import_module("rover.UART")
    M = importlib.import_module("utils.rover_motion")
    cruise_byte = U.generate_command("MOVE", spd=M.CRUISE_SPD)
    rev_byte = U.generate_command("MOVE", spd=-M.CRUISE_SPD)

    s = _run_autopilot_loop(U, {"op": "MOVE", "spd": 1, "distance_m": 1.2})
    check(s.get("command") == cruise_byte, f"forward byte {s.get('command')!r}, want {cruise_byte!r}")
    check(abs(s["duration_s"] - 1.2 / M.CRUISE_M_PER_S) < 0.01, f"duration {s['duration_s']}")
    check(s["args"]["planned_distance_m"] == 1.2, f"planned {s['args']}")

    s = _run_autopilot_loop(U, {"op": "MOVE", "spd": 0.2, "distance_m": 0.5})   # old-style slow speed
    check(s.get("command") == cruise_byte, "slow spd from Luna was not replaced by cruise speed")

    s = _run_autopilot_loop(U, {"op": "MOVE", "spd": -1, "distance_m": 0.3})
    check(s.get("command") == rev_byte, "reverse direction lost")

    s = _run_autopilot_loop(U, {"op": "MOVE", "distance_m": 9.0})               # no spd, too far
    check(s.get("command") == cruise_byte, "missing spd must mean forward")
    check(abs(s["duration_s"] * M.CRUISE_M_PER_S - M.MAX_MOVE_DISTANCE_M) < 0.01, "distance not capped")

    s = _run_autopilot_loop(U, {"op": "MOVE", "spd": 0.5, "move_duration_s": 2.0})  # legacy field
    check(abs(s["duration_s"] - 2.0) < 1e-6, "legacy move_duration_s no longer honoured")

    # AEGIS_MEASURED_MOVE_CAP_V1
    src = {"source": "reuse"}
    s = _run_autopilot_loop(U, {"op": "MOVE", "spd": 1, "distance_m": 2.0},
                            since=dict(src, estimated_travel_left_m=0.5))
    check(abs(s["args"]["distance_m"] - 0.6) < 1e-6, f"not capped to measured+0.1: {s['args']}")
    s = _run_autopilot_loop(U, {"op": "MOVE", "spd": 1, "distance_m": 1.05},
                            since=dict(src, estimated_travel_left_m=0.0))
    check("command" not in s and s["result"]["status"] == "blocked", f"blind MOVE not blocked: {s}")
    s = _run_autopilot_loop(U, {"op": "MOVE", "spd": -1, "distance_m": 0.3},
                            since=dict(src, estimated_travel_left_m=0.0))
    check(s.get("command") == rev_byte, "reverse must not be capped by the forward measurement")


@test("explore: TURN then_move turns, re-measures and drives in ONE decision")
def t_turn_then_move(root):
    U = importlib.import_module("rover.UART")
    M = importlib.import_module("utils.rover_motion")
    A = importlib.import_module("rover.autopilot")

    def run(free_after_turn, turn_status="completed"):
        log = {"calls": [], "moves": []}

        class FakeAP:
            def __init__(self):
                self.n = 0
                self.heading = 0

            def decide_actions(self, *a, **k):
                self.n += 1
                if self.n > 1:
                    U.autopilot_shutdown = True
                    return []
                fn = types.SimpleNamespace(name="move_rover", arguments=json.dumps(
                    {"op": "TURN", "turn_dir": "LEFT", "turn_degrees": 120, "then_move": True}))
                return [types.SimpleNamespace(id="c1", function=fn)]

            def add_tool_result(self, cid, result, send_to_memory=True, record=True):
                log["calls"].append((cid, dict(result), send_to_memory, record))
                if record and (result.get("command") or {}).get("op") == "TURN":
                    self.heading = 120

            def _since_last_scan(self):
                # Free travel is only known once the turn has been recorded.
                return {"estimated_travel_left_m": free_after_turn if self.heading == 120 else 0.0}

        def fake_turn(serial_conn, command, args, get_current_telemetry, fallback_duration_s):
            log["turn_args"] = dict(args)
            return {"status": turn_status, "actual_turn_degrees": 118.0, "movement_duration_s": 9.0}

        def fake_move(serial_conn, command, args, get_current_telemetry, duration_s):
            log["moves"].append((command, dict(args), duration_s))
            return {"status": "completed", "movement_duration_s": duration_s}

        U.autopilot_shutdown = False
        U.emergency_stop = False
        try:
            with mock.patch.object(A, "Autopilot", FakeAP), \
                 mock.patch.object(U, "execute_imu_turn", fake_turn), \
                 mock.patch.object(U, "execute_supervised_movement", fake_move), \
                 mock.patch.object(U.file_utils, "get_latest_telemetry", lambda **k: {"ultrasonics": {}}), \
                 mock.patch.object(U.time, "sleep", lambda s: None):
                U.give_controls_to_autopilot(FakeSerial(), "t.json", "/nonexistent", True, None)
        finally:
            U.autopilot_shutdown = False
        return log

    log = run(2.4)
    check(log["turn_args"]["turn_degrees"] == 120, f"single 120 turn not allowed: {log['turn_args']}")
    check(len(log["moves"]) == 1, f"no MOVE after the turn: {log}")
    cmd, margs, dur = log["moves"][0]
    check(cmd == U.generate_command("MOVE", spd=M.CRUISE_SPD), "then-move not at cruise speed")
    check(margs["distance_m"] == 2.4 and abs(dur - 2.4 / M.CRUISE_M_PER_S) < 0.01, f"then-move {margs} {dur}")
    first, last = log["calls"][0], log["calls"][-1]
    check(first[1]["command"]["op"] == "TURN" and first[2] is False and first[3] is True,
          f"turn must be recorded silently first: {first}")
    check(last[1]["command"]["op"] == "MOVE" and last[2] is True and "after_turn" in last[1],
          f"one combined TURN+MOVE result for Luna: {last}")

    log = run(0.1)
    check(not log["moves"], "drove although the new heading had < 0.25 m")
    check("then_move_skipped" in log["calls"][-1][1] and log["calls"][-1][3] is False,
          f"skip not reported (or turn recorded twice): {log['calls']}")

    log = run(2.0, turn_status="partial")
    check(not log["moves"], "drove after a partial turn")


@test("explore: since_last_scan tracks travel left after MOVE and TURN")
def t_since_scan(root):
    try:
        import matplotlib  # noqa: F401
    except ImportError:
        raise Skip("matplotlib not installed")
    A = importlib.import_module("rover.autopilot")
    ap = A.Autopilot()
    ap.navigation_map_file = None
    check(ap._since_last_scan() is None, "no scan yet must give None")

    nm = ap.navigation_map
    ap.scan_pose = (nm.x_m, nm.y_m, nm.heading_deg)
    ap.latest_corridor_directions = {"front": {"provisional_travel_m": 2.0},
                                     "front_left": {"provisional_travel_m": 1.5},
                                     "left": {"provisional_travel_m": 0.1}}
    s = ap._since_last_scan()
    check(s["now_facing_scan_direction"] == "front" and s["estimated_travel_left_m"] == 2.0, f"{s}")
    saved_dirs = ap.latest_corridor_directions
    ap.latest_corridor_directions = {k: {"provisional_travel_m": 0.1} for k in saved_dirs}
    check(ap._since_last_scan()["boxed_in"] is True, "under 0.25 m everywhere at the scan point = boxed_in")
    ap.latest_corridor_directions = saved_dirs

    nm.apply_move(duration_s=1.0, spd=0.5)
    s = ap._since_last_scan()
    want = round(2.0 - nm.MOVE_MPS_AT_050, 2)
    check(abs(s["estimated_travel_left_m"] - want) < 0.02, f"after 1 s move: {s}, want ~{want}")

    nm.apply_turn(turn_dir="LEFT", turn_degrees=45)
    s = ap._since_last_scan()
    check(s["now_facing_scan_direction"] == "front_left", f"after LEFT 45: {s}")
    check(s["turned_left_deg"] == 45.0, f"{s}")

    # AEGIS_TURN_PLAN_V1: turn needed to face each direction, most travel first.
    plan = {o["direction"]: o["turn_to_face"] for o in s["directions_from_here"]}
    check(s["directions_from_here"][0]["direction"] == "front", f"sort: {s['directions_from_here']}")
    check(plan == {"front": "RIGHT 45", "front_left": "none (facing it)", "left": "LEFT 45"},
          f"turn plan {plan}")
    check(s["boxed_in"] is False and s["needs_new_scan"] is False, "front still has travel")

    # AEGIS_CORRIDOR_OFFSET_V1: after ~0.4 m forward, front_left/left were
    # measured on strips that no longer pass through the rover.
    trav = {o["direction"]: o["travel_m_from_here"] for o in s["directions_from_here"]}
    check(trav["front"] is not None and abs(trav["front"] - want) < 0.02, f"front {trav}")
    check(trav["front_left"] is None and trav["left"] is None, f"offset strips must be null: {trav}")

    saved_dirs = ap.latest_corridor_directions
    ap.latest_corridor_directions = {k: {"provisional_travel_m": 0.0} for k in saved_dirs}
    z = ap._since_last_scan()
    check(z["needs_new_scan"] is True and z["boxed_in"] is False,
          f"moved away from scan point: rescan, not boxed in: {z}")
    ap.latest_corridor_directions = saved_dirs

    nm.apply_turn(turn_dir="LEFT", turn_degrees=20)    # 65 deg: between directions
    s = ap._since_last_scan()
    check(s["estimated_travel_left_m"] is None and "note" in s, f"between directions: {s}")

    ctx = ap._build_navigation_context({"ultrasonics": {}})
    check("since_last_scan" in ctx["navigation_state"], "since_last_scan missing from Luna context")


@test("camera: empty or broken image is skipped, not sent to Luna")
def t_camera_check(root):
    try:
        import matplotlib  # noqa: F401
    except ImportError:
        raise Skip("matplotlib not installed")
    A = importlib.import_module("rover.autopilot")
    ap = A.Autopilot()
    with tempfile.TemporaryDirectory() as d:
        empty = Path(d) / "camera_empty.jpg"
        empty.write_bytes(b"")
        junk = Path(d) / "camera_junk.jpg"
        junk.write_bytes(b"hello" * 400)
        good = Path(d) / "camera_good.jpg"
        good.write_bytes(b"\xff\xd8\xff\xe0" + b"\x00" * 4000)
        for f in (empty, junk):
            n = len(ap.memory)
            ap.add_camera_observation(str(f))
            last = ap.memory[-1]
            check(len(ap.memory) == n + 1 and isinstance(last["content"], str)
                  and "Camera capture failed" in last["content"], f"{f.name} not skipped: {last}")
        ap.add_camera_observation(str(good))
        check(isinstance(ap.memory[-1]["content"], list), "valid JPEG was not added as an image")


@test("explore: prompt and move_rover tool match the executor")
def t_explore_prompt(root):
    A = importlib.import_module("rover.autopilot")
    M = importlib.import_module("utils.rover_motion")
    p = A.Autopilot.system_context
    for needle in ("FREE EXPLORATION", "FORWARD MOVEMENT RULE", "estimated_travel_left_m",
                   "distance_m", f"{M.CRUISE_M_PER_S:.2f} m/s"):
        check(needle in p, f"prompt missing {needle!r}")
    check("{" not in p and "}" not in p, "unformatted braces left in prompt")
    mv = next(t for t in A.Autopilot.aegis_tools if t["function"]["name"] == "move_rover")
    props = mv["function"]["parameters"]["properties"]
    check("distance_m" in props and "move_duration_s" not in props, f"tool props {list(props)}")
    check(props["turn_degrees"]["enum"] == list(range(15, 151, 15)), "turn enum")
    check(mv["function"]["parameters"]["required"] == ["op"], "only op should be required")
    print(f"      prompt is {len(p.splitlines())} lines")


# ---------------------------------------------------------------------------
# Main
# ---------------------------------------------------------------------------

ARGS = None


def main():
    global ARGS
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--root", default=".", help="project folder (holds aegis.py)")
    ap.add_argument("--quick", action="store_true", help="skip the 3 s blind-drive case")
    ap.add_argument("--compile", action="store_true", help="also compile the Mega sketch with arduino-cli")
    ap.add_argument("-k", default="", help="only run tests whose name contains this text")
    ARGS = ap.parse_args()

    root = Path(os.path.expanduser(ARGS.root)).resolve()
    if not (root / "rover" / "UART.py").is_file():
        sys.exit(f"--root {root} does not look like the AEGIS project (no rover/UART.py)")

    sys.path.insert(0, str(root))
    os.environ.setdefault("MPLBACKEND", "Agg")
    os.environ.setdefault("OPENAI_API_KEY", "bench-test-no-network")
    install_stubs()

    print(f"AEGIS bench test, project: {root}\n")
    t_start = time.time()
    for name, fn in TESTS:
        if ARGS.k and ARGS.k.lower() not in name.lower():
            continue
        print(f"- {name}")
        try:
            fn(root)
            RESULTS.append((name, "PASS", ""))
            print("  PASS")
        except Skip as s:
            RESULTS.append((name, "SKIP", str(s)))
            print(f"  SKIP ({s})")
        except AssertionError as e:
            RESULTS.append((name, "FAIL", str(e)))
            print(f"  FAIL: {e}")
        except Exception as e:
            RESULTS.append((name, "FAIL", f"{type(e).__name__}: {e}"))
            print(f"  ERROR: {type(e).__name__}: {e}")
            traceback.print_exc(limit=3)

    n = {k: sum(1 for r in RESULTS if r[1] == k) for k in ("PASS", "FAIL", "SKIP")}
    print(f"\n{n['PASS']} passed, {n['FAIL']} failed, {n['SKIP']} skipped "
          f"in {time.time() - t_start:.1f} s")
    if n["FAIL"]:
        print("\nFailed:")
        for name, status, detail in RESULTS:
            if status == "FAIL":
                print(f"  - {name}\n      {detail.splitlines()[0] if detail else ''}")
    print("\nThis does NOT replace the wheels-off-the-ground hardware checks in "
          "AEGIS_PI_CHANGES_GUIDE.md ('Bench test').")
    sys.exit(1 if n["FAIL"] else 0)


if __name__ == "__main__":
    main()
