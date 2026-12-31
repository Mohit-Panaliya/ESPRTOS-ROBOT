# CONTEXT — ESPRTOS-ROBOT (single source of truth, updated 31 Dec 2026)

Repo: https://github.com/Mohit-Panaliya/ESPRTOS-ROBOT
Live 3D demo (GitHub Pages): https://mohit-panaliya.github.io/ESPRTOS-ROBOT/
Local sim server: `python -m http.server 8765 --bind 127.0.0.1` in `simulation/`
→ http://127.0.0.1:8765/index.html (`?auto=1` autostarts the mission)

## Pitch (IDEA 2, concise)

**Title:** ESPRTOS: Realtime OS for ESP32-S3 + Android AI/ML over USB-C

**Concept:** A FreeRTOS-based realtime firmware for ESP32-S3. The ESP32
handles deterministic hardware (motor/servo PWM, encoders, sensors, GPIO)
with a firmware safety watchdog; an Android phone over USB-C (BLE fallback)
provides camera, UI, storage and AI/ML inference. The core is flashed once;
models, modes and parameters update at runtime without reflashing. Proven
on a simulated OpenBot-style rover + arm robot (LeRobot pipeline) before
any hardware purchase.

**Problem:** ESP32-class boards have the realtime GPIO interface but lack
RAM/CPU/storage for modern AI; phones have the compute/sensors but cannot
drive hardware safely in realtime. ESPRTOS splits the work and keeps the
robot safe even if the phone link dies.

**Benefits:** low cost (reuses an existing phone instead of Pi/Jetson),
fast iteration (runtime updates, no reflashing), real on-device ML,
firmware-enforced safety, reusable for robots/automation/labs/education,
open-source and simulation-proven before hardware spending.

## Architecture — who owns what

| Firmware (ESP32-S3) — device expert + safety | Android app — application logic owner |
|---|---|
| Persistent device profile in NVS: body type, fitted parts, joint limits, battery, tunables | Reads profile (`f` features, `d` descriptor, `g` config dump), adapts UI to fitted hardware |
| HAL drivers per `docs/PINOUT.md` (PWM, PCNT encoders, ADC, sonar, I²C servos) | Teleop UI/gamepad, mode/mission logic, arm IK/planning |
| 50 Hz execution, slew limiting, sonar interlock, joint clamping | Recording episodes → LeRobotDataset; policy inference (TFLite) on phone |
| 500 ms heartbeat watchdog (floor 250 ms), voltage faults — cannot be overridden by the app | Pushes runtime config (`k…`) — validated + persisted by firmware, no reflash |
| Telemetry: `v` battery, `w` wheel rpm, `s` sonar, `j` joints | Decides *what* to do; firmware decides what is *allowed* |

Transports are interchangeable by design: the core consumes a byte stream
(`esprtos_feed`), identical over USB-UART bridge (current `main.c`, UART0
@115200), native USB-CDC, BLE, or the host-sim socket/pipe. Protocol:
`docs/PROTOCOL.md` (v3 incl. device descriptor + `g`/`k` config).

## Status

### Done and proven in simulation
- Portable firmware core (`firmware/components/esprtos_core/`): OpenBot-
  compatible line protocol + arm extension, mode machine
  (BENCH/TELEOP/RECORD/AUTOPILOT/FAULT), watchdog, interlocks, slew,
  telemetry, device profile (body/parts/limits/battery) with
  `d`/`g`/`k` runtime configuration and persistence callbacks.
- Host virtual-environment proof (gcc in WSL2): **self-test 34/34**
  (`firmware/host_sim/proof_log.txt`) incl. descriptor, config
  set/persist across re-init, body switching, motor invert, errors.
- **Whole-mission sim SUCCESS** (`mission_log.txt`): separate phone
  process reads the descriptor, pushes 3S config, drives (odometry),
  aligns, IK arm pick, carry, drop-in-box — no reflash.
- Interactive web 3D sim (`simulation/index.html`, mirrored JS core,
  FK-tested IK 0.00 mm) + detailed Forma model (131 parts, GLB +
  renders in `simulation/assets/`). Deployed on GitHub Pages.
- ESP-IDF wrapper (`firmware/main/main.c`): FreeRTOS link/control tasks,
  UART transport, NVS profile load/save — written, **not yet compiled**
  (no ESP-IDF toolchain on the dev PC).
- Android reference client (`android/esprtos-client/EsprtosClient.kt`):
  protocol/descriptor/config library mirroring the proven C phone —
  **not yet compiled** (no Android SDK on the dev PC).

### Not yet done (gates, in order)
1. Install ESP-IDF (WSL2 or Windows) → `idf.py build` for esp32s3 green.
2. Buy bench kit (~₹1,200–1,800: ESP32-S3 N16R8 ₹525 eBhoot + cables/
   breadboard) → UART bench echo (`f`/`d`/`c…`) on real silicon.
3. HAL drivers (TB6612 PWM, PCNT encoders, ADC battery, HC-SR04,
   PCA9685) + native USB-CDC and BLE transports in `main.c`.
4. Android app: fork OpenBot Robot app + this client, add arm/record
   screens; verify stock-app base drive, then full mission on hardware.
5. Base parts (cumulative ~₹6.5–9k) → drive tests; arm
   (cheap MG996R total ~₹10–12k / STS3215 ~₹24–30k) → teleop pick test.
6. Record 50 real episodes → LeRobotDataset → train ACT (PC/Colab GPU)
   → deploy on-phone; gate ≥5 Hz sustained 10 min without throttling.

### Honest novelty note
Concept ingredients exist: OpenBot (phone-as-brain robots), LeKiwi /
Mobile ALOHA (LeRobot mobile manipulators). ESPRTOS's contribution is
the integration: single ESP32-S3, device-aware persistent profile,
runtime configuration without reflashing, phone-independent safety,
sub-₹12k India-built robot proven in sim first. See `docs/PRIOR_ART.md`.

## How to run the proofs

```bash
# WSL2 Ubuntu (gcc): in firmware/host_sim/
make run       # core self-test      -> proof_log.txt (34/34)
make mission   # phone<->fw mission  -> mission_log.txt (SUCCESS)

# Web sim: in simulation/
python -m http.server 8765 --bind 127.0.0.1
```

## Key docs

`docs/SPEC.md` (locked v1 + requirements R1–R12) · `docs/PROTOCOL.md`
(wire protocol) · `docs/PINOUT.md` · `docs/PLAN.md` (phases/gates) ·
`docs/ARCHITECTURE.md` · `docs/HARDWARE_BOM.md` (India prices, eBhoot
verified) · `docs/FEASIBILITY.md` · `docs/PRIOR_ART.md`
