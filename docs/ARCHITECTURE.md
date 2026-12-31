# Architecture

## Division of labour

| Layer | Hardware | Owns | Never owns |
|---|---|---|---|
| Brain | Smartphone (mounted) | Camera/IMU, UI, teleop recording, on-phone inference (TFLite) | Safety stops, PWM timing |
| Reflexes | ESP32-S3 (FreeRTOS) | Motor PWM, encoders, servos, sonar, battery, heartbeat watchdog | Camera ML, policy training |
| Training | PC / Colab GPU | LeRobot dataset conversion, ACT/SmolVLA training, model export | Realtime control |

Phone + BLE/USB are non-deterministic (app jitter, 30–100 ms BLE). The ESP
absorbs that: command smoothing/ramp limits locally, and a hard stop if the
heartbeat (OpenBot `h` command) times out.

## Firmware tasks (ESP-IDF FreeRTOS)

| Task | Core | Rate | Job |
|---|---|---|---|
| `motor_ctrl` | 0 (realtime) | cmd 50 Hz, PWM 20 kHz | differential drive, ramp/smoothing, encoder PID |
| `arm_ctrl` | 0 | 50 Hz | joint interpolation, limits, gripper |
| `sensors` | 1 | sonar 10 Hz, battery 5 Hz; encoders via PCNT hardware counters | median filter, voltage-divider average |
| `link_usb` / `link_ble` | 1 | event | parse phone commands, send telemetry |
| `safety` | 0, highest | watchdog timeout 250–500 ms | no heartbeat → motors 0, arm holds, LEDs fault |
| `logger/portal` | 1, lowest | — | settings portal, version, diagnostics |

No blocking `delay()` chains; tasks communicate via queues. Trivial-stack
trap on ESP32-S3: keep ISR work in the PCNT/encoder hardware, not in software
bit-banging loops.

## Protocol v1 (OpenBot-compatible ASCII lines + arm extension)

Existing OpenBot commands, kept for stock-app compatibility and Serial
Monitor debuggability:

- `c<left>,<right>` motor commands, each −255…255
- `i<left>,<right>` indicators (0/1), `l<front>,<back>` lights (0…255)
- `s<ms>` / `w<ms>` / `v<ms>` sonar / wheel / voltage report intervals
- `h<ms>` heartbeat timeout after which the robot stops
- `b<ms>` bumper reset time, `n<color>,<state>` status LEDs
- `f` feature query (reply like `fDIY:v:i:s:b:wf:wb:lf:lb:ls:`)

New for the arm (draft — lock in Phase 0):

- `a<j1>,<j2>,<j3>,<j4>,<grip>` normalised joint targets (e.g. −1000…1000)
- Feature reply gains `:arm:` so the app knows an arm is present
- Telemetry adds joint positions for LeRobot `observation.state`

Binary/protobuf only later, and only if measured latency/bandwidth demands it.

## Phone app strategy (two steps)

1. **Stock OpenBot Robot app, unmodified** — proves the ESP32-S3 base port.
2. **Fork (MIT)** only for arm controls, synced episode recording, and
   loading the trained model. Teleop via gamepad or second-phone
   Controller app.

## LeRobot pipeline

1. **Teleoperate** — gamepad / Controller app / on-screen sticks.
2. **Record** — forked app logs synchronised episodes → PC converter →
   LeRobotDataset v3 (`observation.images.*`, `observation.state`,
   `action` = base velocity + joint targets, timestamps). Optional HF Hub push.
3. **Train** — ACT first (lightweight, ~80M params, first recommendation in
   LeRobot docs). SmolVLA (450M) later, PC-streamed inference only.
4. **Deploy** — ACT → phone TFLite/ONNX via the app's model loader.
   Beware PyTorch→TFLite conversion of transformer ops; that conversion +
   on-phone fps is the Phase 5 benchmark gate, with PC inference as the
   documented fallback.

## Power rules

- Servos + drive motors NEVER from phone USB (500 mA class) or the ESP
  3.3 V regulator. Separate rails (drive pack, 5–7.4 V servo buck), common
  ground, fuse, bulk capacitors at drivers/servos.
- STS3215 7.4 V version: working range 4–7.4 V — a fully charged 2S pack
  (8.4 V) exceeds it; use a buck or the 12 V servo version on a 3S rail.
- Weak/AA batteries sag under motor stall and brownout-reset the ESP32;
  use a proper 3S Li-ion pack with BMS.

## Locked v2 details

Requirements/modes/dataset schema: `SPEC.md`. Exact wire protocol:
`PROTOCOL.md`. Exact ESP32-S3 pinout and power rails: `PINOUT.md`.
