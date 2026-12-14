# AEGIS rover fixes, checked against your Dec 3 Pi code

**Baseline:** `AEGIS_CURRENT_CODE_20261203_183018.zip`. All line numbers below are from that ZIP, before any change.
**Nothing here is on GitHub.**

Files in `rover-fixes/pi-dec3/`:
- `aegis_pi_fixes.patch`: every change below. Verified to apply cleanly to a fresh copy of the ZIP with `git apply`.
- `changed_files.zip`: the 14 changed files, already edited, in the same folder layout as the project. Copy them over the originals if that's easier.

## Pi-only option (no Mega reflash), recommended for now

The Mega works as it is, so you can apply only the Pi side:
- `aegis_pi_only.patch`: everything except `rover/rover_mega/` (sections 3–12).
- `pi_only_changed_files.zip`: the same 10 edited Pi files, ready to copy over the originals.

```bash
cd ~/aegis
cp -r . ../aegis_backup_$(date +%Y%m%d_%H%M)
git apply --check aegis_pi_only.patch && git apply aegis_pi_only.patch
```
Nothing on the Pi side depends on the firmware changes in sections 1–2. Verified: the Pi-only patch applies cleanly to a fresh copy of the Dec 3 ZIP, and the offline tests pass on the result.

## How to apply (on the Pi or your laptop)

```bash
cd ~/aegis                                   # your project folder
cp -r . ../aegis_backup_$(date +%Y%m%d_%H%M)  # backup first
git apply --check aegis_pi_fixes.patch && git apply aegis_pi_fixes.patch
# Then reflash the Mega (STOP fixes need it):
arduino-cli compile --fqbn arduino:avr:mega ./rover/rover_mega
arduino-cli upload -p /dev/ttyACM0 --fqbn arduino:avr:mega ./rover/rover_mega -v
```
(`git apply` also works in a folder that isn't a git repo.)

## Summary

| # | Problem | Files | Checked how |
|---|---|---|---|
| 1 | Stop byte left motors running; slow/zero TURN ran at full power | `uart.cpp`, `motors.cpp`, `motors.h` | Compiled for the Mega; PC simulation (table in section 1) |
| 2 | Watchdog could be skipped; battery never sampled | `rover_mega.ino` | Compiled |
| 3 | Controller disconnect left a trigger "held" | `controller.py` | Code review |
| 4 | Bad speed values corrupted the command byte; conflicting manual inputs | `UART.py` | Encoder edge-case test |
| 5 | LiDAR resync used 84 zero bytes; rejected packets lost; endless retry | `lidar.py` | Noisy and dead synthetic streams |
| 6 | Corridor used the newest files from any trip, not this scan's | `aegis_scan_package.py`, `autopilot.py`, `lidar_corridor.py`, `UART.py` | Code review |
| 7 | **0.7 m vs 2.1 m:** Luna only got the far distance | `lidar_corridor.py`, `autopilot.py` | Synthetic cloud test |
| 8 | Perception layers rotated 90° (+X front vs +Y front); two rover sizes | `aegis_lidar_scene.py`, new `utils/rover_geometry.py`, `lidar_corridor.py`, `navigation_map.py` | Synthetic cloud test |
| 9 | Vague MOVE blocks; telemetry up to 3 s old accepted; turns had no obstacle check | `UART.py` | Syntax check |
| 10 | Latest scan trimmed out of memory; up to 10 scans per decision | `autopilot.py` | Memory-trim unit test |
| 11 | **Rover not moving:** a missing ultrasonic echo blocked every forward MOVE; scan/no_op loops; a scan after a TURN was refused; Gemma shadow front; side corridor distances | `UART.py`, `autopilot.py`, `aegis_corridor_geometry.py`, `lidar_corridor.py` | Gate test with fake telemetry, mocked-Luna loop test, synthetic cloud |
| 12 | Luna's prompt/tools disagreed with the executor (turn angles, 2–4 s rule, 0 cm read as obstacle, "not movement authorization" wording) | `autopilot.py` | Prompt/tool load test, telemetry label test |

What your Pi code already fixed, so I left it alone: staggered ultrasonics with timeouts and the D50/A15 interrupts (`sensors.cpp`, `interrupts.cpp`), packet timestamps, stop-on-exception in `execute_supervised_movement`, and the forward gate that tolerates an invalid centre sensor.

---

## 1. Make STOP unconditional (firmware, highest priority)

**What I verified offline.** I compiled the original and the patched `uart.cpp` + `motors.cpp` on a PC with stubbed Arduino calls and fed the same command bytes to both:

| Command byte | Original PWM [LF,LR,RF,RR] | Patched PWM |
|---|---|---|
| MOVE fwd 40 | [136,0,136,0] | [136,0,136,0] |
| MOVE fwd 40 again | [160,0,160,0] | [160,0,160,0] |
| **MOVE speed 0 (the Pi's stop byte)** | **[99,0,99,0], still driving** | **[0,0,0,0]** |
| **TURN left speed 5** | **[0,546,546,0] = full power** | [0,0,0,0] |
| TURN right speed 32 | [127,0,0,127] | [127,0,0,127] |
| **TURN speed 0** | **[0,525,525,0] = full power** | [0,0,0,0] |

(`analogWrite` with a value above 255 on the Mega turns the pin fully on.) So the original firmware does not stop on the stop byte, and a gentle or zero TURN drives at full power. Normal-speed commands are unchanged.

### `rover/rover_mega/uart.cpp`, `uart_do_command()` (line 25), top of function

Before:
```cpp
  if (Serial1.available() < 1) return;
  const int cmd_byte = Serial1.read();
  const uint8_t cmd = uint8_t(cmd_byte != -1 ? cmd_byte : 0);
  const uint8_t opcode = cmd >> 7;        // 1 for TURN, 0 for MOVE
```
After:
```cpp
  if (Serial1.available() < 1) return;
  const int cmd_byte = Serial1.read();
  if (cmd_byte < 0) return;
  const uint8_t cmd = uint8_t(cmd_byte);
  const uint8_t opcode = cmd >> 7;        // 1 for TURN, 0 for MOVE
  const uint8_t spd_bits = cmd & 0x3F;

  // Speed 0 in either opcode is an unconditional stop. It never goes through PID.
  if (spd_bits == 0)
  {
    motors_stop();
    ugv_is_moving = false;
    last_move_time_us = micros();
    return;
  }
```

### `uart.cpp`, `case 1: // TURN` (line 67)

Before:
```cpp
      const uint8_t rpm = map((cmd & 0x3F)*4, min_pw, max_pw, min_rpm, max_rpm);
```
After (same scaling, but signed and clamped, so low speeds give 0 instead of wrapping to ~240):
```cpp
      const int16_t rpm = constrain(
          map(int16_t(spd_bits) * 4, min_pw, max_pw, min_rpm, max_rpm),
          0, max_rpm);
```
Also in `case 0: // MOVE` change `int16_t(cmd & 0x3F)` to `int16_t(spd_bits)`.

### `rover/rover_mega/motors.cpp`

At the top of `motors_move()` (`motors.cpp` line 77), right after `uint8_t* pattern = stop_pattern;`, add:
```cpp
  if (dir == move_dir::stop || rpm == 0)
  {
    motors_stop();
    return;
  }
```

Replace `void motors_stop() { motors_move(move_dir::stop, 0); }` with:
```cpp
void motors_stop()
{
  for (int i = 0; i < 4; i++) analogWrite(driver_pins[i], 0);
  motors_reset_pid();
}
```

Move the PID memory out of `motors_calculate_pid_rpms()` so STOP can clear it. Just above that function add:
```cpp
static float pid_integrals[6] = {0,0,0,0,0,0};
static float pid_diffs[6]     = {0,0,0,0,0,0};
static int16_t pid_last_target = 0;

void motors_reset_pid()
{
  for (int i = 0; i < 6; i++) { pid_integrals[i] = 0; pid_diffs[i] = 0; rpm_pid[i] = 0; }
  avg_rpm_pid[0] = 0; avg_rpm_pid[1] = 0;
  pid_last_target = 0;
}
```
and inside the function replace the three `static` lines (`integrals`, `diffs`, `last_target`) with:
```cpp
  float* integrals = pid_integrals;
  float* diffs     = pid_diffs;
  int16_t& last_target = pid_last_target;
```

### `rover/rover_mega/motors.h`
Add `void motors_reset_pid();` under `void motors_stop();`.

## 2. Command-loss watchdog and battery sampling (`rover_mega.ino`, `loop()`, lines 96–117)

Before:
```cpp
  if (now_us - last_power_sample_us >= power_sample_period_us) 
  {
    sensors_batt_tick(now_us);
    last_power_sample_us = now_us;
  }
  ...
    if (now_us - last_command_time_us > command_threshold_us) 
    { 
      uart_do_command();
    } 
    else if (ugv_is_moving 
          && (now_us - last_move_time_us > (3 * command_threshold_us))) 
    {
```
After:
```cpp
  if ((uint32_t(now_us) - last_batt_sample_us) >= power_sample_period_us) 
  {
    sensors_batt_tick(now_us);
    last_batt_sample_us = uint32_t(now_us);
  }
  ...
    if (now_us - last_command_time_us > command_threshold_us) 
    { 
      uart_do_command();
    } 

    // Runs every loop, not only between polls
    if (ugv_is_moving 
        && (micros() - last_move_time_us > (3 * command_threshold_us))) 
    {
```
Result: with no command byte for 150 ms the Mega stops, even if the loop is slow. The battery was never sampled before because it shared `last_power_sample_us` with the motor power tick. The Pi sends every 100 ms in manual mode, so normal driving is unaffected.

## 3. Controller disconnect (`rover/controller.py`, lines 43, 56, 104)

Add above `get_event_path()`:
```python
def reset_input_states() -> None:
    for key, value in input_states.items():
        input_states[key] = 0.0 if isinstance(value, float) else 0
```
In `listen()`: call `reset_input_states()` inside `except OSError:`, add an `except Exception` that also resets, and call it in `finally:` before `sleep(1)`. In `normalize_input()` clamp triggers:
```python
        return min(1.0, max(0.0, round(value * TRIG_NORMALIZER*BITDO_MULT, 3)))
```
Before this, a trigger held when the controller dropped stayed "held" forever.

## 4. Command encoding and manual driving (`rover/UART.py`), copy/paste by function

### `generate_command()` (line 539): replace everything between the docstring and `try:` with
```python
    spd = kwargs.get("spd", 0.0)
    try:
        spd = float(spd)
    except (TypeError, ValueError):
        spd = 0.0
    if not math.isfinite(spd):
        spd = 0.0
    spd = max(-1.0, min(1.0, spd))
    speed_bits = int(abs(spd) * 63)             # [0, 63], same truncation as before

    if op == "MOVE":
        command = 0 << 7
        command |= (spd < 0 and speed_bits > 0) << 6
        command |= speed_bits
    elif op == "TURN":
        turn_dir = kwargs.get("turn_dir")
        if turn_dir not in ("LEFT", "RIGHT"):
            print(f"[ERR] UART.py: Invalid turn_dir {turn_dir!r}, sending STOP.")
            return (0).to_bytes(1, "big")
        command = 1 << 7
        command |= (turn_dir == "RIGHT") << 6
        command |= speed_bits
    else:
        print(f"[ERR] UART.py: Unknown op {op!r}, sending STOP.")
        return (0).to_bytes(1, "big")
```
and make the `except OverflowError:` branch `return (0).to_bytes(1, "big")`. `import math` is already at the top of your UART.py. Speeds above 1.0 used to overflow into the direction/opcode bits, and an error returned `None`, so `serial_conn.write(None)` crashed the caller.

### `control_UGV()`: replace the five drive blocks, from "# Hold zero speed" (line 408) through the "RIGHT BUMPER + RIGHT TRIGGER" block with
```python
            rz = controller.input_states['BTN_RZ']
            lz = controller.input_states['BTN_Z']
            tl = controller.input_states['BTN_TL']
            tr = controller.input_states['BTN_TR']
            start = controller.input_states['BTN_START']

            drive_cmd = generate_command(op="MOVE", spd=0.0)
            if rz and not lz and not start and (tl and not tr):
                drive_cmd = generate_command(op="TURN", turn_dir="LEFT", spd=rz)
            elif rz and not lz and not start and (tr and not tl):
                drive_cmd = generate_command(op="TURN", turn_dir="RIGHT", spd=rz)
            elif rz and not lz and not tl and not tr:
                drive_cmd = generate_command(op="MOVE", spd=rz)
            elif lz and not rz and not tl and not tr:
                drive_cmd = generate_command(op="MOVE", spd=-lz)
            serial_conn.write(drive_cmd)
```
Same 8BitDo mappings; any ambiguous combination now sends STOP. Also add `serial_conn.write(generate_command(op="MOVE", spd=0.0))` as the first line inside the START+Y (LiDAR scan) block.

## 5. LiDAR packet capture (`lidar/lidar.py`, `capture_packets` line 78, `capture_ring` line 179)

Bugs fixed in `capture_packets()`:
- `for packet in range(0, packets)` with `packets += 1` never retried, so every rejected packet was silently lost.
- `read_until(bytes(self.start_byte))` waits for **84 zero bytes** (`bytes(0x54)`), not the 0x54 header.

`capture_packets()` now keeps a byte buffer, searches for the real `0x54` header, verifies CRC, slides one byte on a bad CRC and stops at a time limit. `capture_ring()` now tries at most 5 times (1 after two empty rings in a row) instead of `while True`, and prints a warning with the motor angle. Easiest is to take the whole function bodies from the patch or the branch. Tested offline: a noisy stream with fake headers gave 245/245 valid packets in order, and a dead LiDAR returns in 5 s instead of hanging.

---

## 6. Pair each scan with its own files (`aegis_scan_package.py`, `autopilot.py`, `UART.py`)

**Problem:** after a scan, `autopilot.py` (line 1458 onward) looked for the newest `geometry_regions.json` across **all trips**, and `lidar_corridor._geometry_file()` / `build_scan_package()` picked the newest `perception_*` folder in the trip. On a replay, or after a manual scan, an older cloud can get a newer scan's geometry.

### `rover/aegis_scan_package.py`, `build_scan_package()` (line 151)

Before:
```python
def build_scan_package(cloud_filename):
```
After:
```python
def build_scan_package(cloud_filename, perception_files=None):
```

Replace the "# Preserve the old perception layer." block (line 222, the `candidates = ... max(... st_mtime)` part) with:
```python
    # Preserve the perception layer OF THIS SCAN.
    perception_files = perception_files or {}
    source = None
    full_geometry = None

    png = perception_files.get("scene_perception_png")
    npz = perception_files.get("scene_full_geometry")
    if png and Path(png).is_file():
        source = Path(png)
    if npz and Path(npz).is_file():
        full_geometry = Path(npz)

    if source is None:
        # Fallback (manual replays): only folders written after this cloud.
        cloud_mtime = cloud.stat().st_mtime
        candidates = [
            p for p in trip.glob("perception_*/perception_layers.png")
            if p.stat().st_mtime >= cloud_mtime - 3
        ]
        if candidates:
            source = min(candidates, key=lambda p: p.stat().st_mtime)

    if full_geometry is None and source is not None:
        maybe = source.parent / "full_point_geometry.npz"
        if maybe.is_file():
            full_geometry = maybe

    evidence["full_geometry_file"] = str(full_geometry) if full_geometry else None

    if source is not None:
        # (the existing destination / copy2 / evidence["views"] lines stay)
```
In the `manifest` dict, add `"full_geometry_file": evidence["full_geometry_file"],` after `"geometry_json"`.

### `rover/autopilot.py`, `_handle_lidar_scan()`

Line 1353: pass the scan's own outputs:
```python
        evidence = build_scan_package(
            lidar_filename,
            perception_files=getattr(scanner, "last_visualizations", None)
        )
```
Line 1369, before → after:
```python
        self.latest_lidar_geometry_file = None
```
```python
        self.latest_lidar_geometry_file = evidence.get("full_geometry_file")
```
In the `AEGIS_NUMERICAL_CORRIDOR_V1` block (line 1458), replace everything from `region_files = list(` through the `if not cloud_file: raise ...` check with:
```python
            region_file = _CorridorPath(evidence["summary_file"])
            cloud_file = lidar_filename

            if not region_file.is_file():
                raise FileNotFoundError(f"Geometry report missing: {region_file}")
```
and call:
```python
            corridor = assess_corridors(
                cloud_file,
                region_file,
                npz_file=evidence.get("full_geometry_file")
            )
```

### `rover/UART.py`, manual START+Y scan (line 486)
```python
                        _aegis_package = build_scan_package(
                            _aegis_scan_file,
                            perception_files=getattr(scanner, "last_visualizations", None)
                        )
```

### `rover/lidar_corridor.py`, `assess_corridors()` (line 57)

Before:
```python
def assess_corridors(cloud_file, regions_file):

    npz_file = _geometry_file(cloud_file)
```
After:
```python
def assess_corridors(cloud_file, regions_file, npz_file=None):
    if npz_file and Path(npz_file).is_file():
        npz_file = Path(npz_file)
    else:
        npz_file = _geometry_file(cloud_file)
```

## 7. Give Luna the real nearest distance (the 0.7 m vs 2.1 m issue)

**Problem:** `lidar_corridor.py` splits returns at 0.70 m. `nearest_any_qualifying_return_m` only used the **far** returns, and Luna's compact summary (`autopilot.py` line 825) called that `far_obstacle_m`. So a box at 0.69 m and a wall at 2.1 m reached Luna as "obstacle 2.1 m" plus a bare near-return count. The travel distance was computed from 2.1 m too.

**Test:** a synthetic cloud with a box at 0.69 m and a wall at 2.1 m straight ahead.
- **Before:** obstacle 2.1 m, travel about 1.75 m, status `LIDAR_MEASUREMENTS_CONFIRMED`. The status means "close obstacle", so the report contradicted itself.
- **After:** nearest 0.69 m, near 0.69 m, far 2.1 m, travel 0.34 m.

### `rover/lidar_corridor.py`

Just before `near_low_count = int(...)` (line 229), add:
```python
        # Nearest close return that is NOT a suspected scanner-core echo.
        near_real_mask = near_mask & ~scanner_core_mask
        near_real_nearest = (
            round(float(np.min(along[near_real_mask])), 3)
            if np.any(near_real_mask) else None
        )
```
Replace `nearest = (min(candidates) if candidates else None)` (line 301) with:
```python
        far_nearest = (
            min(candidates)
            if candidates
            else None
        )

        all_candidates = [
            d for d in (far_nearest, near_real_nearest)
            if d is not None
        ]
        nearest = min(all_candidates) if all_candidates else None
```
In `results[name]`, after `"nearest_any_qualifying_return_m": nearest,` add:
```python
            "nearest_far_return_m": far_nearest,
            "near_field_nearest_excluding_scanner_core_m": near_real_nearest,
```

### `rover/autopilot.py`, compact corridor summary (line 823)

Before:
```python
                compact[name] = {
                    "far_obstacle_m": d.get(
                        "nearest_any_qualifying_return_m"
                    ),
```
After:
```python
                compact[name] = {
                    "nearest_obstacle_m": d.get("nearest_any_qualifying_return_m"),
                    "near_field_nearest_m": d.get(
                        "near_field_nearest_excluding_scanner_core_m"
                    ),
                    "far_obstacle_m": d.get("nearest_far_return_m"),
```
Add a `"distance_fields"` explanation next to `"interpretation"` that tells Luna to plan with `nearest_obstacle_m`. Also update the `[LIDAR HANDOFF]` print to show all three distances (line 880).

## 8. One front direction and one rover size

**Problem A:** `aegis_lidar_scene.py` treats **+X as front**, while the saved cloud, the corridor, the four renders, directional coverage and NavigationMap all use **+Y front, +X right**. So `perception_layers.png`, `angular_3d_ranges.json` and `query_sector()` were rotated 90°: their "front" was the rover's right side. **Test:** with the fix, a box at +Y appears at 0° (front) and a wall at +X appears at −90° (right).

### `rover/aegis_lidar_scene.py`

Above `def estimate_floor_z` (line 45), add:
```python
def raw_to_scene_xy(x, y):
    """Raw sensor (+Y front, +X right) -> scene (+X front, +Y left)."""
    return y, -x
```
Line 209, in `query_sector()`:
```python
    x,y,z=points[:,0],points[:,1],points[:,2]
    x,y=raw_to_scene_xy(x,y)  # angle_deg: 0 = front, +90 = left
```
Line 251, in `create_perception_outputs()`:
```python
    x, y, z = cloud[:, 0], cloud[:, 1], cloud[:, 2]
    x, y = raw_to_scene_xy(x, y)
```
Line 261: the NPZ keeps the **raw** points, which is what the corridor expects. Add a label:
```python
        np.savez_compressed(geom, points_xyz_intensity=cloud,
                            points_frame=np.array("raw: +Y front, +X right, +Z up"),
```

**Problem B:** `lidar_corridor.py` used width 0.762 m with the LiDAR 0.00 m from the front and 0.40 m from the rear. `navigation_map.py` (line 55) used 0.9144 m with 0.1524 m to the front and 0.6096 m to the rear.

### New file `utils/rover_geometry.py` (in `changed_files.zip`)
```python
ROVER_WIDTH_M = 0.762
LIDAR_TO_FRONT_M = 0.00
LIDAR_TO_REAR_M = 0.40
BODY_MASK_MARGIN_M = 0.05
PHYSICALLY_VERIFIED = False
```
**`lidar_corridor.py` line 12:** replace the three dimension constants with `from utils.rover_geometry import ROVER_WIDTH_M, LIDAR_TO_FRONT_M, LIDAR_TO_REAR_M, PHYSICALLY_VERIFIED`, and report `"physical_calibration_verified": PHYSICALLY_VERIFIED`.

**`navigation_map.py`:** add `from utils import rover_geometry as _RG` with the imports. Then replace lines 55–58 with:
```python
    FRONT_LIMIT = _RG.LIDAR_TO_FRONT_M + _RG.BODY_MASK_MARGIN_M
    REAR_LIMIT = _RG.LIDAR_TO_REAR_M + _RG.BODY_MASK_MARGIN_M
    LEFT_LIMIT = _RG.ROVER_WIDTH_M / 2 + _RG.BODY_MASK_MARGIN_M
    RIGHT_LIMIT = _RG.ROVER_WIDTH_M / 2 + _RG.BODY_MASK_MARGIN_M
```
I used the corridor's numbers because that code is newer ("front mount"). **These need a tape measure** (question 2 below). After that, edit only `rover_geometry.py`.

## 9. Clear MOVE/TURN results for Luna (`rover/UART.py`)

### `execute_supervised_movement()` (line 939)
- Telemetry older than **1.0 s** now stops a MOVE (it was 3.0 s at line 997). At about 0.4 m/s, 3 s is about 1.2 m driven blind, which is well past the 35 cm stop distance.
- Every stop now records **why**, and the result Luna gets includes:
```python
"stopped_by": {"reason": "front ultrasonic obstacle", "sensor": "center_cm",
               "reading_cm": 28.4, "threshold_cm": 35.0, "telemetry_age_s": 0.12}
```
Each `print("[SAFE] ..."); break` became `stop_because(reason, sensor=..., reading=..., threshold=..., age=...); break`. The helper is defined right after `REAR_STOP_CM`. At the end, before → after:
```python
    return {
        "status": status,
        "movement_duration_s": actual_s,
        "requested_duration_s": duration_s
    }
```
```python
    result = {
        "status": status,
        "movement_duration_s": actual_s,
        "requested_duration_s": duration_s
    }
    if stop_info:
        result["stopped_by"] = dict(stop_info)
    return result
```

### `execute_imu_turn()` (line 609)
- Line 733: `if emergency_stop:` becomes `if emergency_stop or autopilot_shutdown:`.
- After `YAW_LOSS_TIMEOUT_S = 2.0` (line 655), add `TURN_STOP_CM = 20.0`.
- After the stale-IMU check, stop the turn if any **valid** left, centre, right or rear ultrasonic reads under 20 cm. Invalid readings don't block a turn, otherwise every turn would fail. The reason is returned to Luna, for example `"Ultrasonic rear_cm 14 cm < 20 cm during turn"`.

## 10. Luna's scan memory and scan loop (`rover/autopilot.py`)

### `update_memory()` (line 2182)
The 50-message trim always removed `memory[1]`, which is often the **latest LiDAR observation**. After that, Luna had no geometry and asked for another 80 s scan. Now, if `memory[1]` is `self.latest_lidar_evidence_message`, it trims `memory[2]` instead. Tool calls and their results are still removed together. **Test:** after 20 messages with a depth of 6, the scan message is still in memory.

In the trim loop, replace `oldest = self.memory[1]` with:
```python
            protected = getattr(self, "latest_lidar_evidence_message", None)
            idx = 1
            if protected is not None and self.memory[1] is protected:
                if len(self.memory) <= 2:
                    break
                idx = 2

            oldest = self.memory[idx]
```
and change every `self.memory[1]` / `self.memory.pop(1)` / `len(self.memory) > 1` below it in the loop to use `idx`.

### `decide_actions()` (line 1913)
Allow **one** full scan per decision cycle. A second `scan_environment` request in the same cycle gets a `scan_budget_reached` result telling Luna to decide (move or no_op) from the scan it already has. After `MAX_TOOL_STEPS = 10` add:
```python
        MAX_SCANS_PER_CYCLE = 1
        scans_this_cycle = 0
```
and at the top of `if name == "scan_environment":`:
```python
                    if scans_this_cycle >= MAX_SCANS_PER_CYCLE:
                        self.update_memory({
                            "role": "tool",
                            "tool_call_id": call.id,
                            "content": json.dumps({
                                "status": "scan_budget_reached",
                                "reason": "A full LiDAR scan was already taken in this decision cycle from the same pose.",
                                "next_action": "Decide from the LATEST COMPLETED LIDAR OBSERVATION: choose move_rover or no_op."
                            })
                        })
                        continue
                    scans_this_cycle += 1
```

---

## 11. Getting the rover moving again (added after review, 2026-12-14)

These changes are on top of sections 1–10 and are already in `aegis_pi_fixes.patch` and `changed_files.zip`. Line numbers in this section are in the **patched** files.

### 11a. Forward MOVE was blocked whenever a side ultrasonic heard no echo (`rover/UART.py`, `execute_supervised_movement()`, line 956)

**Why the rover wouldn't move:** the Mega reports `0` cm when an HC-SR04 hears no echo. That happens in open space (nothing within 4 m) or when the sound bounces off an angled surface. The old gate stopped every forward MOVE if front-left **or** front-right was 0, so the rover refused to drive in exactly the open areas it should drive into. It also stopped if the centre sensor was invalid and either side read under 100 cm.

Before:
```python
                if not (valid_cm(left) and valid_cm(right)):
                    bad = "left_cm" if not valid_cm(left) else "right_cm"
                    stop_because("front side ultrasonic invalid (UNKNOWN)", ...)
                    break

                front_readings = [left, right]
                if valid_cm(center):
                    front_readings.append(center)
                else:
                    if min(left, right) < 100.0:
                        stop_because("center ultrasonic invalid and side clearance under 100 cm", ...)
                        break
```
After (constants near the top of the function):
```python
    NO_FRONT_ECHO_MAX_S = 2.0     # max drive time with NO valid front reading
    SIDE_ONLY_STOP_CM = 60.0      # was 100 cm
    no_front_echo_since = None
...
                named = {k: v for k, v in (("left_cm", left), ("center_cm", center),
                                           ("right_cm", right)) if valid_cm(v)}

                if not named:
                    if no_front_echo_since is None:
                        no_front_echo_since = time.time()
                    elif time.time() - no_front_echo_since > NO_FRONT_ECHO_MAX_S:
                        stop_because("no valid front ultrasonic for 2 s (UNKNOWN); "
                                     "LiDAR is the only front check", ...)
                        break
                else:
                    no_front_echo_since = None

                if "center_cm" not in named:
                    sides = {k: v for k, v in named.items() if k != "center_cm"}
                    if sides and min(sides.values()) < SIDE_ONLY_STOP_CM:
                        stop_because("center ultrasonic invalid and side clearance under 60 cm", ...)
                        break

                front_readings = list(named.values()) or [float("inf")]
                if min(front_readings) < FRONT_STOP_CM:   # 35 cm, unchanged
                    ...stop
```
What still stops the rover: any **valid** front reading under 35 cm, a valid side reading under 60 cm when the centre is invalid, stale telemetry, and the controller E-stop. Missing echoes no longer block, but they cap blind driving at 2 s (about 0.8 m at 0.4 m/s). Reverse is unchanged: it still needs a valid rear reading.

Test (the real function run with fake telemetry):

| Ultrasonics (L / C / R cm) | Previous patch | Now |
|---|---|---|
| 0 / 0 / 0, 1 s move | blocked | completed |
| 0 / 0 / 0, 3 s move | blocked | partial at 2.0 s, reason given |
| 0 / 0 / 250 | blocked | completed |
| 0 / 0 / 30 | blocked | blocked (side under 60) |
| 80 / 0 / 200 | blocked (side under 100) | completed |
| 50 / 0 / 200 | blocked | blocked |
| 200 / 30 / 200 | blocked | blocked (front obstacle) |

### 11b. A postponed scan after a TURN used up the one-scan limit (`rover/autopilot.py`)

`_handle_lidar_scan()` (line 1333) now returns `False` when it only postpones the first scan after a TURN, and `True` after a real scan (lines 1366, 1670). `decide_actions()` counts only real scans.

Before:
```python
                    scans_this_cycle += 1
                    self._handle_lidar_scan(call=call, ...)
                    continue
```
After (line 2102):
```python
                    scanned = self._handle_lidar_scan(call=call, ...)
                    if scanned:
                        scans_this_cycle += 1
                        state["scans_since_motion"] = state.get("scans_since_motion", 0) + 1
                    continue
```
Test: after a TURN, scan (postponed), then scan again, then move. Now the second request scans and the move goes through. Before, the second request was refused.

### 11c. Limit on scan / no_op loops across cycles (`rover/autopilot.py`)

New settings at the top of the file (line 21):
```python
MAX_SCANS_PER_POSE = 1        # full scans allowed before the rover moves again
SCAN_REFRESH_AFTER_S = 180.0  # ...unless the last scan is older than this
IDLE_NUDGE_CYCLES = 2         # stationary cycles before Luna is pushed to TURN
IDLE_HOLD_CYCLES = 8          # stationary cycles before a short hold
IDLE_HOLD_S = 30.0            # hold length; then one fresh scan is allowed
```
New state in `__init__` (line 785): `idle_cycles`, `scans_since_motion`, `idle_hold_until`.

How it works:
- `decide_actions()` (line 1925) counts cycles since the last completed MOVE or TURN.
- A scan request is refused when this spot was already scanned and that scan is less than 3 minutes old. Luna is told to use the scan it has: MOVE, or TURN toward the most open direction.
- From the 3rd still cycle on, Luna's context gets an `idle_recovery` note. It says that if no forward MOVE is supported, Luna should make a 30° in-place TURN toward the largest measured distance, and use no_op only for a real close hazard.
- After 8 still cycles, Luna isn't called for 30 s. Then the counters reset and one fresh scan is allowed.
- `add_tool_result()` (line 2257) resets everything when a MOVE or TURN completes (fully or partly).

Test with a mocked Luna: repeated scan requests from the same spot were refused across cycles, the nudge appeared on cycle 3, the hold started after 8 cycles and made no model call, and after the hold one scan ran. A completed MOVE reset the counters.

### 11d. Gemma shadow used the wrong front (`rover/aegis_corridor_geometry.py`, `query_forward_corridor()`)

Before:
```python
    x = points[:, 0]
    y = points[:, 1]
    z = points[:, 2]
```
After:
```python
    # AEGIS_FRAME_UNIFY_V1: the NPZ stores the RAW sensor frame
    # (+Y front, +X right). This report is +X forward, +Y left.
    points = np.array(points[:, :3], dtype=np.float32)
    points[:, 0], points[:, 1] = raw_to_scene_xy(
        points[:, 0].copy(), points[:, 1].copy()
    )

    x = points[:, 0]
    y = points[:, 1]
    z = points[:, 2]
```
Test: box 0.5 m in front plus wall 1.3 m to the right. Before, the shadow saw the right wall as "forward 1.0–1.5 m" and missed the box. Now it sees the box at 0.50 m forward, and `nearest_xyz_m` is in the same frame.

### 11e. Left/right corridors subtract half the rover width (`rover/lidar_corridor.py`)

Before (line ~349):
```python
        bumper = (
            LIDAR_TO_REAR_M
            if name == "back"
            else LIDAR_TO_FRONT_M
        )
```
After: a new `_body_exit_m(degrees)` (line 28) measures how far the rover body extends from the LiDAR in each direction, using `utils/rover_geometry.py`. The values are front 0, diagonals ahead 0, sides 0.381, rear diagonals 0.539, back 0.40.
```python
        bumper = _body_exit_m(degrees)
```
Each direction also reports `rover_edge_from_lidar_m`. Before, the left/right travel distances came out 0.381 m too long.

### 11f. Small text fix (`rover/autopilot.py`, `add_lidar_evidence()`)
The LiDAR prompt no longer says "the legacy navigation map uses +X front and the transform is not yet verified". It now says the scan-local maps and the perception image are drawn with the rover front up, which is true after section 8.

## 12. Luna's prompt and tools now match what the rover actually does (`rover/autopilot.py`)

Luna was told things the executor doesn't do, and it saw sensor values it misread. Each of these pushed it toward hesitating, scanning again, or picking no_op.

### 12a. Ultrasonic "0 cm" shown to Luna as "no_echo" (`summarize_telemetry()`)
Before: Luna got the raw values, so `"front_left_cm": 0` looked like an obstacle touching the rover.
```python
            "ultrasonic": {
                "front_left_cm": ultrasonics.get("left_cm"),
                ...
```
After: anything outside 2–400 cm becomes `"no_echo"` (the same validity window as UART.py), plus a one-line note.
```python
        def _reading(key):
            value = ultrasonics.get(key)
            try:
                d = float(value)
            except (TypeError, ValueError):
                return "no_echo"
            if d != d or not 2.0 <= d <= 400.0:
                return "no_echo"
            return round(d, 1)

        return {
            "ultrasonic": {
                "front_left_cm": _reading("left_cm"),
                ...
            },
            "ultrasonic_note": "no_echo = nothing reflected within 4 m or the sensor missed; UNKNOWN, not an obstacle.",
```

### 12b. Turn angles: 15 or 30 only
UART.py has always rounded turns to 15 or 30 (`allowed_turns = [15, 30]`), but the prompt and the tool offered 15–90. When Luna asked for 90°, it got 30° and then reasoned from the wrong heading.
- Tool `turn_degrees`: `"enum": [15, 30, 45, 60, 75, 90]` → `"enum": [15, 30]`
- Prompt section 10: "Available turn angles include: 15, 30, 45, 60, 75, and 90 degrees." → "Each TURN command rotates 15 or 30 degrees ... For a larger direction change, chain several TURN commands."

### 12c. New final prompt section "14. HOW YOUR COMMANDS ARE EXECUTED (AUTHORITATIVE)"
This goes at the end of `system_context`, where Luna gives it the most weight, and it says it overrides stricter wording earlier in the prompt. It covers:
- **Speed:** spd 0.5 is about 0.40 m/s (the value NavigationMap uses), so `move_duration_s = distance / 0.40`. TURN speed is fixed by the rover.
- **Forward movement rule:**
  - If front `provisional_travel_m` (stopping margin already subtracted) is at least 0.25 m, forward up to that distance is supported.
  - If no obstacle is within 4 m and at least 3 floor bins were seen, forward up to 2.0 m is supported.
  - Status labels like NOT_VERIFIED, UNKNOWN_* or `physically_verified=false` are not a reason for no_op on their own.
- **What the executor enforces for Luna:** 35 cm front stop, 60 cm side stop, 2 s cap with no echo, `stopped_by` reasons, reverse needs a valid rear reading.
- **Scans:** one per position, refused until a MOVE/TURN or 3 minutes have passed (matches section 11c).
- **When forward isn't supported:** prefer a 30° TURN toward the most open direction. Use no_op only for a person, a valid close ultrasonic reading, or a measured obstacle in every direction.

### 12d. Tool descriptions rewritten to match
- `scan_environment`: "Capture a full 360-degree LiDAR scan (about 80 s). Allowed once per rover position: further requests are refused until AEGIS completes a MOVE or TURN, or the last scan is over 3 minutes old. Reuse the latest scan whenever possible."
- `move_rover`: says MOVE stops itself on a close valid ultrasonic reading, and TURN is 15 or 30 degrees, measured by the IMU.
- `spd`: use 0.5 forward. Negative needs a valid rear ultrasonic. For TURN send 0.5.
- `move_duration_s`: removed "prefer supervised 2–4 second movements", which contradicted the prompt's "there is NO preferred two-second or four-second movement". It now says duration = distance / 0.40, with distance taken from `provisional_travel_m`.
- `no_op`: "Stay still this decision. Use only when no supported forward MOVE and no 15/30-degree TURN toward a more open direction exists, or for a credible immediate hazard. A TURN is usually better than no_op."

### 12e. LiDAR message wording
- The header of the saved LiDAR observation changed from "FRAME NOT YET CALIBRATED. NOT MOVEMENT AUTHORIZATION." to "(rover-relative at scan time). Apply the FORWARD MOVEMENT RULE from section 14."
- The corridor advisory's `interpretation` no longer says "Candidate travel distances are not verified safe movement distances ... Do not force motion into unknown space." It now explains that `provisional_travel_m` already includes the stopping margin and points to the rule.
- Each direction now also includes `floor_bins_observed`, which the open-space part of the rule needs.

Tests: the prompt and tools load, `turn_degrees` is [15, 30], and `summarize_telemetry` turns 0, 512 and None into `no_echo` and keeps 123.5. The idle/scan loop and move-gate tests from section 11 still pass.

## Bench test (wheels off the ground)

1. Reflash, then in manual mode squeeze and release the right trigger: wheels stop within about 0.2 s.
2. LB + a light right trigger: wheels must not jump to full speed.
3. Hold the trigger and switch the controller off: wheels stop.
4. Hold the trigger and unplug the Pi–Mega serial link: wheels stop within about 0.2 s.
5. START+Y scan: the console shows a normal point count, and `perception_layers.png` shows a box placed in front at the top or front of the image.
6. Luna mode: put a box about 0.6 m ahead and check the `[LIDAR HANDOFF]` line shows `near: ~0.6`.
