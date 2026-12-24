# AEGIS rover: future improvements roadmap

*Written 2026-12-14 from the Pi code in `AEGIS_CURRENT_CODE_20261203_183018.zip` plus the fixes in `rover-fixes/pi-dec3/`. Prices are rough US street prices from late 2026; check them before you buy.*

The order matters. Step 0 gets the rover moving with the fixes already written. Steps 1 and 2 make it safe and measurable. Everything after that makes it smarter.

---

## 0. Right now: apply the fixes and verify them (no cost)

1. Back up the project folder, then apply `rover-fixes/pi-dec3/aegis_pi_fixes.patch` (steps in `AEGIS_PI_CHANGES_GUIDE.md`).
2. Run the offline bench test **before reflashing or driving**:
   ```bash
   python3 aegis_bench_test.py --root ~/aegis
   ```
   It runs the real patched functions with fake hardware (no motors, serial, GPIO or OpenAI calls). It takes about 12 s. Checked here: **16 passed, 1 skipped** on the patched code. On the unpatched Dec 3 code, **13 tests fail**, so it really does detect whether each fix is in place.
3. Reflash the Mega, then do the six wheels-off-the-ground checks at the end of the changes guide.
4. Only then put it on the floor in Luna mode.

What the bench test covers: command byte encoding, firmware STOP/TURN mapping, the forward/reverse ultrasonic gate (the "won't move" bug), turn clearance, LiDAR packet resync, frame conversion and body edges, near + far obstacle distances, the Gemma shadow front, controller disconnect, and the mocked-Luna scan/idle loop.

---

## 1. Safety items found in the code (do these next)

| # | Finding | Where | Fix | Cost |
|---|---|---|---|---|
| 1.1 | **The Mega never checks ultrasonics itself.** `bool ok = true;` with the real check commented out, and `safe_dist_cm = -1` "Disabled for testing". If the Pi freezes mid-MOVE, only the 150 ms watchdog stops the rover. | `uart.cpp` MOVE case, `config.h:66` | Re-enable a last-resort stop on the Mega: a **valid** front reading (2–400 cm) under 20 cm stops a forward MOVE. Treat 0 cm as unknown, exactly like the Pi gate now does, or it will bring back the "won't move" bug. | $0 |
| 1.2 | **Battery telemetry is faked on the Pi.** `# TODO: Remove test override once real battery telemetry is validated.` Luna and the dashboard never see a real low battery. | `UART.py:217` | Measure the A14 divider with a multimeter, set the ratio in firmware, remove the override, and add a "low battery: return / stop" rule. | $0 |
| 1.3 | **Pi 5 undervoltage events** (dozens on Oct 20–21 in `AEGIS_Power_Diagnostics.txt`). Undervoltage throttles the CPU and can corrupt the SD card or reset USB/UART devices mid-drive. | power wiring | Give the Pi its own 5 V 5 A buck converter straight from the battery, with short thick wires, and no motor current through the same ground path. See 3.1. | ~$20–35 |
| 1.4 | **No physical E-stop that cuts motor power.** Every stop today is software (Pi → Mega → driver). | wiring | Latching mushroom switch + relay/contactor on motor power only (Pi and Mega stay on, so logs survive). Add a wireless key-fob relay for field tests. | ~$25–60 |
| 1.5 | **Rover dimensions are still provisional** (`PHYSICALLY_VERIFIED = False`, 0.762 m wide, LiDAR 0.00 m from front). Every corridor and clearance number depends on these. | `utils/rover_geometry.py` | 10 minutes with a tape measure, following the note at the bottom of that file. | $0 |

---

## 2. Measure what the rover really does

| # | Improvement | Why | Cost |
|---|---|---|---|
| 2.1 | **Wire and verify the 6 encoders** (A/B pins are still unknown). | The map uses `distance = 0.508 m/s × duration` and ignores speed (`navigation_map.py apply_move`). Real odometry makes the map, the MOVE distance and the PID all trustworthy. | $0 (already on motors) |
| 2.2 | **Calibrate speed → m/s** with encoders or a taped 3 m line, at 3–4 speed settings, on tile and on carpet. | Luna picks durations from distances. With the wrong m/s it over- or under-shoots every time. | $0 |
| 2.3 | **Real current/voltage monitoring**: INA228 (or INA226) on the main battery, and one on the Pi 5 V rail. | Shows exactly when motors pull the Pi rail down (cause of 1.3), gives true state-of-charge, and catches a stalled motor (current spike). I²C, Python and Arduino libraries exist. | ~$10–15 each |
| 2.4 | **Trip recorder**: every decision cycle, save telemetry, the scan file paths, Luna's tool call, and the MOVE/TURN result (including `stopped_by`) into one JSONL file per trip. | You can then replay any run offline (the repo already has `tests/AEGIS_luna_3d_replay.py`) and see why it stopped. Your own recordings are the best dataset you will ever have for this rover. | $0 |
| 2.5 | **Pi health in telemetry**: `vcgencmd get_throttled`, CPU temperature, free disk. | Undervoltage and overheating show up next to the event that caused them. | $0 |

---

## 3. Hardware add-ons

### 3.1 Power and wiring (highest value per dollar)
| Part | Purpose | Approx. price |
|---|---|---|
| 5 V 5 A buck converter for the Pi (e.g. Pololu D36V50F5, or a 5 A USB-C PD buck module) | Fixes undervoltage; the Pi 5 needs 5 A for full USB current | $20–35 |
| Main fuse + holder sized for the motors, plus a main power switch | Protects wiring and batteries | $10–20 |
| Latching E-stop mushroom switch + 30 A automotive relay | Hard motor cut (1.4) | $15–25 |
| Wireless 12 V relay key fob | Remote E-stop during field tests | $10–25 |
| Pi 5 Active Cooler | LiDAR processing + camera + Luna API on one Pi gets hot | ~$5 |
| XT60 connectors, ferrules, strain relief | Stops intermittent connections from vibration | $10–15 |

### 3.2 Drivetrain
- All 3 motors on each side share one driver (only 4 PWM pins). That works, but the driver carries 3 motor currents. Check its continuous rating against 3 × stall current. If it gets hot, a dual 20 A driver such as the Cytron MDD20A (~$30–40) is a common upgrade.
- A **limit switch on the LiDAR stepper** (~$2) so the sweep homes to a known angle at boot instead of assuming 90° = front.

### 3.3 Compute
| Part | What it adds | Approx. price |
|---|---|---|
| Raspberry Pi AI HAT+ 2 (Hailo-10H, 8 GB on-board RAM) | Runs small LLMs/VLMs and vision models locally. This is the path to taking the Gemma shadow coach off the CPU and to driving with no internet. | ~$130 |
| Raspberry Pi AI HAT+ (Hailo-8L 13 TOPS / Hailo-8 26 TOPS) | Vision only (YOLO detection, segmentation), cheaper | ~$70 / ~$110 |
| NVMe SSD + M.2 HAT (if no AI HAT) | Fast, reliable storage for point clouds instead of the SD card | ~$40–60 |

Note: the AI HATs and an NVMe HAT both use the Pi 5's single PCIe lane, so pick one unless you add a PCIe switch board.

---

## 4. Sensors

| Sensor | Problem it solves | Approx. price | Priority |
|---|---|---|---|
| **3 × VL53L5CX (or VL53L8CX) 8×8 ToF** on the front corners and centre | HC-SR04s miss angled surfaces and report 0 cm in open space, which caused the "won't move" bug. ToF gives 64 zones, 4 m range, works on angled surfaces, 15–60 Hz. I²C (needs an address change or an I²C mux). | ~$20–30 each | High |
| **Downward cliff sensors** (2 × VL53L1X or Sharp IR at the front corners) | Nothing today detects stairs or a curb drop. | ~$10–15 each | High if used indoors near stairs |
| **Bumper microswitches** on a front bumper bar | Last-resort contact sensing, wired to the Mega to stop motors directly | ~$5 | Medium |
| **Luxonis OAK-D Lite** depth camera | Stereo depth + on-board neural network (person/obstacle detection) with no Pi CPU cost. Gives a live front depth image between LiDAR sweeps. | ~$150 | Medium |
| **Continuous 3D LiDAR: Unitree L2** (360° × 90°, built-in IMU) | Ends the ~80 s stepper sweep: full 3D every fraction of a second, so the rover can scan *while* driving. Works with FAST-LIO style SLAM. | ~$420 | Stretch (biggest single upgrade) |
| Livox Mid-360 | Higher-end 3D LiDAR, very common in research SLAM | ~$750 | Stretch |
| GNSS: u-blox M10 module (outdoor) / ZED-F9P RTK kit (cm-level) | Outdoor waypoints and a ground-truth track | ~$25 / ~$250+ | Only for outdoor missions |

---

## 5. Software

### 5.1 Faster perception (no new hardware)
- **Front-sector quick scan.** A full 180° stepper sweep takes about 80 s. Add a `scan_front` mode that only sweeps ±45° around the front with coarser rings: roughly 15–25 s. Use the full sweep only after the rover has moved far or turned a lot. This is the biggest speed-up available without buying anything.
- **Reactive 2D ring while driving.** Park the stepper at a fixed tilt (level) during MOVE and read the STL27L as a normal 2D 360° scanner at 10 Hz. Stop if anything enters the swept path. That gives a real LiDAR safety check during motion, not just before it.
- **Voxel downsampling and a height-band occupancy grid** with numpy or Open3D, so Luna gets a compact grid instead of thousands of points (fewer tokens, faster replies).

### 5.2 Smarter driving
- **Deterministic local planner proposes, Luna chooses.** Compute 3–5 candidate actions from the corridor report (for example "forward 0.8 m", "turn left 30°") with a simple VFH or DWA-style check against rover width. Luna picks one, or says why not. This keeps the LLM for judgement and keeps geometry in code, where it can be tested.
- **Frontier exploration**: on the persistent map, mark the boundary between known-free and unknown cells, and steer toward the nearest reachable frontier. Exploration then has a clear target instead of "look around and decide".
- **Encoder + IMU odometry** (a small EKF, or `robot_localization` if you move to ROS 2) to replace timed dead-reckoning.
- **Scan matching** (ICP between consecutive scans with Open3D or KISS-ICP) to correct drift in the map pose.

### 5.3 Reliability and tooling
- **One config file** (YAML/TOML) for every tunable: stop distances, speeds, turn rates, scan budget, rover geometry. These are scattered as constants across `UART.py`, `autopilot.py` and `config.h` today.
- **systemd service** for `aegis.py` with automatic restart, plus log rotation, so a crash at school doesn't need a keyboard.
- **Keep the bench test in the project** (`tests/aegis_bench_test.py`) and run it before every drive. Add a test whenever a bug is fixed.
- **Clean up the `*.before_*` backup files** in the project once the patch is confirmed working (git history does this job better).
- **Secrets**: the repo is public. Keep `OPENAI_API_KEY` only in an environment file that is listed in `.gitignore`, and never in code.
- **Web dashboard** (`stream/web_viewer.py` already exists): add the live map, last LiDAR image, battery, `stopped_by` reason, and a big STOP button that sets `emergency_stop`.

### 5.4 Bigger steps (semester-scale)
- **ROS 2 Jazzy** on Ubuntu 24.04 (or the community Raspberry Pi OS builds): gives you `slam_toolbox` / Nav2 / `robot_localization` / RViz for free. The Mega protocol stays the same; you would write one bridge node. Several Pi 5 + Jazzy + Nav2 rover write-ups exist (links below). Worth it if the project continues after this year.
- **Fully local autopilot**: Gemma (or another small model) on the AI HAT+ 2 as the main driver, with the cloud model only for hard cases. No Wi-Fi dependency, no per-call cost.
- **Simulation**: a Gazebo or Isaac Sim model of AEGIS to test Luna's logic without the robot.

---

## 6. Resources

### Documentation
- LDROBOT STL27L datasheet and communication protocol (packet format the `lidar.py` parser follows): ldrobot.com product page / LDROBOT GitHub SDK
- Raspberry Pi 5 power supply and `vcgencmd get_throttled` bits: raspberrypi.com/documentation/computers/raspberry-pi.html
- Raspberry Pi AI HAT+ 2: [product page](https://raspberrypi.com/products/ai-hat-plus-2), [announcement](https://www.raspberrypi.com/news/introducing-the-raspberry-pi-ai-hat-plus-2-generative-ai-on-raspberry-pi-5/), [Tom's Hardware review](https://www.tomshardware.com/uk/raspberry-pi/raspberry-pi-ai-hat-plus-2-review)
- BNO085: Adafruit learning guide (rotation vector modes; game rotation vector has no magnetometer, so yaw is relative)
- VL53L5CX: [Pololu carrier](https://www.pololu.com/product/3417), [SparkFun Qwiic board](https://www.sparkfun.com/sparkfun-qwiic-tof-imager-vl53l5cx.html), [Adafruit board](https://www.adafruit.com/product/6503)
- Unitree L2: [product page](https://www.unitree.com/L2), [RobotShop listing](https://www.robotshop.com/products/unitree-4d-lidar-l2); Livox Mid-360: [STEMfinity listing](https://stemfinity.com/products/livox-mid360-lidar)
- ROS 2 on Raspberry Pi: [docs.ros.org guide](https://docs.ros.org/en/lyrical/How-To-Guides/Installing-on-Raspberry-Pi.html); example builds: [Rugged Rover Pi 5 + SLAM + Nav2](https://reeceholland.github.io/posts/rugged-rover-pi5-slam-nav2-update/), [Jazzy Nav2 SLAM on the Pi 5](https://groups.google.com/g/hbrobotics/c/Rrh5IJ3zsAU)

### Libraries
| Library | Use |
|---|---|
| numpy, scipy | Already used; scipy adds KD-trees and filters for point clouds |
| Open3D | Voxel downsampling, ICP scan matching, normals, point cloud viewing |
| KISS-ICP | Simple, robust LiDAR odometry (pip install) |
| pyserial, gpiozero, Adafruit CircuitPython (INA228, VL53L5CX via SparkFun/ST libs) | Sensors on the Pi |
| SparkFun VL53L5CX Arduino library | ToF on the Mega instead of the Pi |
| PlatformIO or arduino-cli | Command-line firmware builds and uploads from VS Code |
| pytest | Turn `aegis_bench_test.py` into a standard test suite |
| ROS 2: slam_toolbox, Nav2, robot_localization, FAST-LIO (for the L2) | Only if you move to ROS 2 |
| Hailo / picamera2 examples (hailo-rpi5-examples) | Object detection on the AI HAT |

### Datasets (for testing perception code offline)
- **Your own trips** (`stream/static/trips/...`): the most useful dataset by far. Start saving them on purpose with the trip recorder in 2.4.
- **TUM RGB-D** and **ScanNet**: indoor depth/RGB with ground truth, good for testing depth-camera code.
- **KITTI / SemanticKITTI**: outdoor LiDAR with labels, good for testing ground removal and obstacle clustering.
- **COCO**: pretrained detectors (people, chairs, bags) already work for "is there a person in front".

### Learning
- *Probabilistic Robotics* (Thrun, Burgard, Fox): localization, mapping, EKF.
- *Modern Robotics* (Lynch & Park): free online book and Coursera course; kinematics and motion planning.
- Nav2 documentation "concepts" pages: costmaps, planners and controllers explained clearly even if you never use ROS.

---

## 7. Suggested budget tiers

| Tier | Contents | Approx. total |
|---|---|---|
| **Under $100** | Pi buck converter, fuse + switch, E-stop + relay, active cooler, 2 × INA228, LiDAR limit switch, connectors | ~$90–110 |
| **Under $300** | Above + 3 × VL53L5CX + 2 cliff sensors + OAK-D Lite | ~$300–330 |
| **Stretch** | Above + Unitree L2 (continuous 3D) + AI HAT+ 2 (local AI) | ~$850–900 |

## 8. Suggested order of work

1. Apply patch → bench test → wheels-off checks → floor test. *(today)*
2. Measure rover dimensions; remove battery override; Mega-side 20 cm stop. *(1 session)*
3. Pi power buck + E-stop + INA228. *(parts + 1 session)*
4. Encoders wired + speed calibration + trip recorder. *(1–2 sessions)*
5. Front quick-scan mode + 2D ring while driving. *(2–3 sessions)*
6. ToF sensors and the planner-proposes / Luna-chooses loop.
7. Stretch: continuous 3D LiDAR, local AI, ROS 2.
