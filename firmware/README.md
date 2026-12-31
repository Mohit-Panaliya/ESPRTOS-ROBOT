# Firmware

Two faces of the same code:

| Face | Where | Status |
|---|---|---|
| Portable core (`components/esprtos_core/`) | C99, no OS deps | **Proven in host virtual environment: 24/24 self-test checks** (`host_sim/proof_log.txt`) |
| ESP-IDF wrapper (`main/main.c`) | FreeRTOS tasks around the core, HAL stubs at `PINOUT.md` points | Scaffold written; **ESP-IDF compile not yet verified** (no IDF toolchain on the dev PC — next gate after board purchase) |

## Host virtual-environment proof (no hardware needed)

Linux / WSL2 Ubuntu with gcc:

```bash
cd firmware/host_sim
./run_proof.sh            # builds with gcc, runs self-test, writes proof_log.txt
./esprtos_sim --interactive   # type PROTOCOL.md lines, watch [OUT ...] per line
```

The simulator runs the real core against a virtual plant (motor lag,
encoder-derived rpm, obstacle distance, scriptable battery) driven by a
scripted phone. Asserted: feature reply, telemetry streams, TELEOP/RECORD
modes, **sonar interlock <15 cm**, reverse/stop, arm slew + gripper,
out-of-range rejection, **watchdog FAULT <500 ms after heartbeat loss**,
FAULT command rejection + explicit clear, low-voltage FAULT + recovery,
protocol errors e1/e2/e3.

### Whole-mission simulation (phone process ⇄ socket ⇄ firmware+plant)

```bash
make mission   # Linux/WSL2: separate phone process over a socket byte
               # stream, rover kinematics + arm FK/grasp physics,
               # hero task drive->pick->drop-in-box. Log: mission_log.txt
```

Proven result: `MISSION SUCCESS cube in box` (firmware exit 0), run
twice with the same outcome. See `docs/FEASIBILITY.md` for the exact
scope and simplifications (vision stub, socket instead of USB/BLE
hardware, no Android/ESP32 silicon yet).

## ESP-IDF build (once toolchain/board available)

```bash
. $IDF_PATH/export.sh
idf.py set-target esp32s3
idf.py build flash monitor
```

Phase-1 transport is UART0 (serial monitor = phone substitute using
`docs/PROTOCOL.md` lines). TinyUSB-CDC (native USB) and BLE transports
replace/augment `link_task` next, feeding the same `esprtos_feed()`.
HAL bring-up order: STBY/track outputs → TB6612 PWM → PCNT encoders →
ADC battery → HC-SR04 → PCA9685 servos (see `main.c` TODOs).

The firmware is **device-aware**: a persistent profile (NVS via
`nvs_load`/`nvs_save` in `main.c`) stores body type, fitted parts, joint
limits and battery thresholds. The core self-describes it (`f` features
generated from the profile, `d` descriptor lines) and accepts validated
runtime configuration from the Android app (`g`/`k` protocol, persisted
on every accepted change) — see `docs/PROTOCOL.md` §v3. Application
logic lives in the Android app; the firmware validates and executes.
