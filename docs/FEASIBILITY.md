# Feasibility verdict — host virtual-environment proof (Phase 1a)

Date: 31 Dec 2026. Method: the portable firmware core
(`firmware/components/esprtos_core/`, the same C that targets ESP32-S3)
compiled with gcc 13.3 in WSL2 Ubuntu and driven by a scripted phone
against a virtual plant (`firmware/host_sim/`, 20 ms virtual ticks).

**Result: 24/24 checks passed, zero compiler warnings.**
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
