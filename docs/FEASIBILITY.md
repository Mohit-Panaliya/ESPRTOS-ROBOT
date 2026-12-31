# Feasibility verdict — host virtual-environment proof (Phase 1a)

Date: 31 Dec 2026. Method: the portable firmware core
(`firmware/components/esprtos_core/`, the same C that targets ESP32-S3)
compiled with gcc 13.3 in WSL2 Ubuntu and driven by a scripted phone
against a virtual plant (`firmware/host_sim/`, 20 ms virtual ticks).

**Result: 34/34 checks passed, zero compiler warnings.**
Full transcript: `firmware/host_sim/proof_log.txt` (`make run` regenerates).

## Proven in simulation

- OpenBot-compatible protocol: feature reply, drive/arm/indicator/LED
  commands, telemetry intervals (v/w/s/j), error replies e1/e2/e3/e4.
- Mode machine: BENCH → TELEOP → RECORD → TELEOP, AUTOPILOT entry from
  TELEOP (same code path), explicit FAULT clear via `mteleop`.
- **Watchdog:** heartbeat silence >500 ms in TELEOP → FAULT, motors 0,
  TB6612 STBY off; drive commands rejected in FAULT.
- **Sonar interlock:** forward drive commands are still accepted but the
  shaped output goes to 0 below 15 cm; reverse remains allowed; drive
  resumes when the obstacle clears.
- Slew limiting on motors (1500 PWM/s) and arm joints (120°/s);
  `c0,0`/`mstop` park the robot through the ramp, not instantly.
- Arm joint clamping: out-of-range `a…` rejected (e3), pose unchanged.
- Battery thresholds: ≤9.6 V → FAULT; recovery requires voltage back +
  explicit `mteleop`.
- Deterministic timing: all behaviour driven by injected `now_ms`, so
  host results transfer tick-for-tick to the 50 Hz firmware loop.

## Not yet proven (needs toolchain and/or hardware)

1. **ESP-IDF compilation** of `firmware/main/` — no ESP-IDF toolchain on
   the dev PC yet. The wrapper uses only long-stable IDF APIs (UART
   driver, GPIO, FreeRTOS pinned tasks, esp_timer) and marks every
   pin-level driver as a TODO stub, but "written carefully" ≠ compiled.
2. **HAL drivers**: LEDC PWM, PCNT encoders, ADC battery, HC-SR04
   timing, PCA9685 I²C — stubs in `main.c`, per `PINOUT.md`.
3. **Transports**: Phase-1 UART0 bench link is the `link_task` as
   written; TinyUSB-CDC (native USB) and BLE GATT serial still to wire
   into the same `esprtos_feed()`.
4. Real timing on ESP32-S3 (task jitter, ISR latency) and all electrical
   behaviour (brownouts, servo noise, sonar vibration effects).

## Verdict

**Feasible to proceed.** The risky part — protocol/safety/control logic
and its timing behaviour — is proven deterministically before spending.
Remaining risk is ordinary firmware bring-up against datasheets, not
concept risk.

## Buy decision (phased, per user gate)

| Step | Buy | Cost | Unblocks |
|---|---|---|---|
| Now | ESP32-S3 N16R8 + 2 data cables + breadboard/jumpers/caps (eBhoot) | ~₹1,200–1,800 | Install ESP-IDF, compile `firmware/`, bench `f`/`c…` over UART0 (motors absent) |
| After IDF compile + bench echo pass | Phase-2 base parts (TB6612, 520s, battery, sonar…) | cumulative ~₹6,500–9,000 | HAL drivers, stock-app drive test |
| After base drives safely | Arm parts (MG996R path first) | cumulative ~₹10,000–12,000 | Phase 3 teleop pick test |

Do not buy arm servos or the full base until the Phase-1 bench gate
passes on real silicon.

## Whole-mission simulation (added 31 Dec 2026, `firmware/host_sim/mission_sim.c`)

Beyond the core self-test, a **whole closed-loop mission** is now proven
in simulation (`make mission`, log: `firmware/host_sim/mission_log.txt`):

- **Separate phone process** (fork) running the app-side state machine:
  handshake, odometry from `w` telemetry, drive control law, heading
  align, planar 2-link arm IK, hover→approach→close→lift→carry→drop.
- **Real byte-stream transport** between processes (Unix socketpair,
  stands in for USB-CDC; identical line protocol to BLE). The phone
  sees only protocol telemetry — no shared state with the plant.
- **Rover kinematics:** differential-drive pose (x, y, θ) from lagged
  motor PWM; sonar computed from geometry.
- **Arm FK + grasp physics:** shoulder/elbow/base-yaw FK, grasp when the
  closing gripper tip is within 4 cm of the cube, cube follows the tip,
  release inside the volunteered box footprint counts as success.
- **Result (twice, deterministic outcome):** cube grasped (tip 6 mm from
  cube centre), carried over the box, released inside it —
  `MISSION SUCCESS`, firmware exit 0, sim t≈11.9 s.

Documented simplifications: phone "camera" is a stub returning the
cube's initial relative pose (perfect detector); gripper rigid along
the forearm in FK; no wheel slip; transport is a socket, not USB/BLE
hardware; **no Android app or ESP32-S3 silicon involved yet**. The sim
proves the system architecture, control laws, protocol, and safety
logic end-to-end — hardware/IDF/Android gates remain as listed above.

## Device-profile proof (added 31 Dec 2026)

The self-test grew to **34/34** with device-profile checks: the
firmware self-describes (`d` descriptor: body/parts/joints/battery),
dumps runtime config (`g`), accepts validated sets (`k…`) that persist
across re-init via the store callbacks (NVS on target), rejects unknown
keys (`e5`) and out-of-range values (`e3`), switches body profile at
runtime (`kbody=` rover_only drops the arm feature and rejects `a…`
with `e4`; rover_arm restores it), and applies motor inversion at
runtime (`kinvl=1`). The mission phone now performs the Android-side
handshake for real: reads `d`, prints the device identity, and pushes
3S voltage/speed/sonar configuration before TELEOP — still
`MISSION SUCCESS` with no reflash. This is the firmware-knows-the-device
/ Android-owns-the-logic split, proven in the virtual environment; the
NVS-on-silicon and Android-app halves remain Phase-1/2 gates.
