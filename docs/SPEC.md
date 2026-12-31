# SPEC v2 — locked v1 idea (specific)

This document replaces open-ended options with defaults. Deviating from a
locked item requires an ADR entry in `PLAN.md` Phase 0.

## 1. Product in one line

A sub-₹12,000 phone-brain mobile manipulator that learns **one** task by
imitation: *drive to a coloured cube on the floor, pick it up with the arm,
and drop it in a box beside the robot* — teleoperated first, autonomous
after LeRobot ACT training, running on the mounted phone with no
Raspberry Pi or laptop in the loop.

## 2. Hero task (the only v1 task)

1. Cube (5 cm, high-contrast colour) placed 40–80 cm in front of the robot,
   5 randomised positions, indoor room lighting.
2. Robot drives forward, stops itself via sonar at 15 cm from the cube,
   lowers the arm, closes the gripper, lifts.
3. Robot turns 90° toward the box, opens the gripper, task done.
4. **Success = cube inside the box.** Teleop gate: 8/10. Learned-policy
   gate: report honest count over 10 trials (target ≥5/10 for v1; iterate
   data, do not tune tricks, if below).

Everything else (person following, navigation, language instructions) is
out of scope for v1.

## 3. Locked v1 baseline configuration

| Item | Locked choice | Why |
|---|---|---|
| Controller | ESP32-S3-DevKitC-1 N16R8 (16 MB flash / 8 MB PSRAM) | Native USB + BLE 5 + PCNT encoders on one chip |
| Firmware | ESP-IDF + FreeRTOS, OpenBot ASCII protocol + arm extension (`PROTOCOL.md`) | Stock OpenBot app compatibility day-1 |
| Phone link | USB-CDC primary, BLE fallback, same protocol over both | Latency vs cable freedom |
| Phone | Android ≥10, ≥6 GB RAM, USB-host/OTG + BLE 5 (target model recorded in Phase 0) | Inference fps varies ~3× by SoC |
| Base drive | TB6612FNG + 2× 520 encoder gear motors (12 V, ~110 rpm class) + TT-style caster | Torque for phone+arm; encoders = odometry in dataset |
| Arm v1 | 4× MG996R + 1× MG90S gripper via PCA9685 (I²C), ~25 cm reach | ~₹1,400 total; lifts a 100–200 g cube |
| Arm v1.1 upgrade | 5× STS3215-C001 + gripper (SO-101 layout) | Same `a…` protocol; only change: joint feedback becomes real instead of estimated |
| Front sensing | HC-SR04 sonar + bumper switch | Sonar stop is a firmware rule, not app logic |
| Battery | 3S 2200 mAh Li-ion + BMS (drive rail) → 5–6 V buck (servos) → onboard 3.3 V (ESP) | Teleop target ≥45 min mixed use |
| Teleop | Bluetooth gamepad → phone (OpenBot Controller pattern) | Buttons: sticks = base+arm, R1 = record toggle, L1 = e-stop |
| Training | PC/Colab GPU, LeRobot ACT, exported to phone TFLite/ONNX | SmolVLA = PC-streamed experiment only |

## 4. Numeric requirements (v1 acceptance targets)

| # | Requirement | Target | Measured how |
|---|---|---|---|
| R1 | Command latency phone→ESP, USB | < 20 ms typical | timestamp echo in bench test (Phase 1) |
| R2 | Command latency phone→ESP, BLE | < 100 ms typical | same, BLE mode |
| R3 | Heartbeat watchdog stop | motors at 0 within 500 ms of last valid command | cable-pull / phone-kill test, every phase |
| R4 | ESP control rate | 50 Hz base+arm command execution, interpolated | firmware counter/log |
| R5 | Telemetry to phone | ≥20 Hz (v/w/s/j lines) | phone log timestamps |
| R6 | Camera capture for recording | 20–30 fps, 640×480 stored; model input crop 224×224 | dataset metadata |
| R7 | On-phone inference (ACT) | ≥5 Hz sustained 10 min, no thermal collapse | Phase 5 gate; else PC-inference fallback |
| R8 | Sonar safety stop | forward drive blocked < 15 cm, firmware-side | bench + drive test |
| R9 | Arm repeatability (teleop) | pick cube 8/10 from marked poses | Phase 3 gate |
| R10 | Battery | ≥45 min mixed teleop, graceful low-voltage slowdown (not sudden ESP reset) | timed run |
| R11 | Total v1 cost (excl. owned phone/PC) | ≤ ₹12,000 | BOM receipts |
| R12 | Dataset quality | 50 episodes, ≥5 cube positions × 10, synced timestamps ±1 frame | LeRobot visualiser spot-check |

## 5. Operating modes (state machine)

| Mode | Entered by | Motors/arm | Exit |
|---|---|---|---|
| `BOOT` | power-on | off, self-test LEDs | → `BENCH` or `FAULT` |
| `BENCH` | serial `f`/`c0,0` test, wheels-off flag in settings | simulated/low-risk | → `TELEOP` |
| `TELEOP` | phone connected, heartbeat OK | gamepad/sticks via phone | → `RECORD`, `AUTOPILOT`, `FAULT` |
| `RECORD` | Record toggle (gamepad R1 / app button) | teleop + episode logging starts | toggle again (save) / R1-long (discard) |
| `AUTOPILOT` | model loaded + Start in app | policy output, ESP safety layer still active | Stop, gamepad override, heartbeat loss → `TELEOP`/`FAULT` |
| `FAULT` | watchdog timeout, low voltage, bumper, invalid config | motors 0, arm holds pose, fault LED pattern | phone reconnect + explicit clear |

Mode is owned by the ESP (single source of truth); the app displays the
mode the ESP reports, never assumes it.

## 6. Dataset schema (LeRobotDataset v3, locked)

One episode = one hero-task attempt. Recording clock = phone monotonic
timestamps; ESP telemetry is stamped on arrival and interpolated.

| Feature | Shape | Contents |
|---|---|---|
| `observation.images.phone` | 640×480×3 video | rear camera, robot-mounted, looking forward-down |
| `observation.state` | 10 floats | `[j1..j4 (deg), grip (0–1), wheel_l (rpm), wheel_r (rpm), sonar_cm, battery_v, mode]` — v1 MG996R joints are *commanded* values (flagged in meta); v1.1 STS3215 joints are encoder feedback |
| `action` | 8 floats | `[base_l, base_r (−1…1 normalised PWM), j1..j4 (deg), grip (0–1)]` — single unified vector, LeKiwi/Mobile-ALOHA style |
| `timestamp`, `frame_index`, `episode_index`, `task` | standard | task text: `"pick the cube and put it in the box"` |

Rules: never record while in `FAULT`; discard-on-crash episodes (R1-long);
constant lighting/positions per batch of 10 so learning signal is clean
before adding variation.

## 7. Safety specification (firmware-enforced, tested each phase)

- Heartbeat: phone must send commands ≥10 Hz; 500 ms silence → `FAULT`.
- Speed ramp: PWM slew limit (no instant 0→255 jumps) + three speed caps
  (slow/normal/fast) mirroring OpenBot, fast disabled in `RECORD` v1.
- Sonar: forward component blocked below 15 cm unless speed = slow and
  override held in app (for the final pick approach only).
- Arm joint limits in degrees, stored in settings, clamped in `arm_ctrl`
  before any servo output — the app cannot command past them.
- Low voltage: warn at 10.2 V (3S), limit speed at 9.9 V, `FAULT` + park
  arm at 9.6 V — sized so the ESP never brownout-resets mid-drive.
- Physical e-stop on the chassis cuts the drive rail (not just a GPIO).

## 8. Out of scope for v1

SmolVLA/pi0 on-phone, outdoor driving, SLAM/GPS navigation, second arm,
voice control, Wi-Fi video streaming as the control path, training on the
phone or ESP32-S3.

## Device identity (firmware) vs application logic (Android)

The flashed firmware carries a persistent **device profile** (NVS):
body type (`bench|rover_only|rover_arm|arm_only`), fitted parts, joint
limits, battery cells/thresholds, motor inversions and runtime tunables
(heartbeat, speed cap, slews, sonar stop). It self-describes via the
`f` feature reply and `d` descriptor and accepts validated runtime
configuration via `g`/`k` (see `PROTOCOL.md`) — changing body or limits
needs no reflash. All application logic (missions, teleoperation,
recording, policies) lives in the Android app, which reads the profile
first and only offers capabilities the device actually has. The
firmware remains the safety authority: it clamps limits, enforces the
watchdog floor and refuses invalid configuration regardless of requests.
