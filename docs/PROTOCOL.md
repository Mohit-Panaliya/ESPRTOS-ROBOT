# PROTOCOL v2 — phone ⇄ ESP32-S3 line protocol (locked draft)

Transport-agnostic ASCII, one command per line, terminated by `\n`
(`\r\n` accepted). Max line length 64 chars; longer lines are discarded
with an `e2` reply. Unknown commands reply `e1`. The **same bytes** run
over USB-CDC and BLE (GATT serial-style characteristic), so a bench test
over USB validates the BLE path.

## Commands (phone → ESP)

| Line | Meaning | Range / example |
|---|---|---|
| `c<l>,<r>` | drive motors (OpenBot) | −255…255 each. `c128,128` forward half. `c0,0` stop |
| `a<j1>,<j2>,<j3>,<j4>,<g>` | arm joints + gripper (new) | joints in degrees ×10 (e.g. `450` = 45.0°), grip 0…1000 (0 open, 1000 closed). Example: `a0,450,-900,300,1000` |
| `i<l>,<r>` | indicators (OpenBot) | 0/1 each, flash 1 Hz in firmware |
| `l<f>,<b>` | front/back LEDs (OpenBot) | 0…255 brightness |
| `s<ms>` | sonar report interval | `s200` = report every 200 ms; `s0` stops |
| `w<ms>` | wheel-speed report interval | as above |
| `v<ms>` | battery report interval | as above; first reply also sends `vmin:9.6:vlow:10.2:vmax:12.6` |
| `j<ms>` | arm joint-state report interval (new) | `j100` = 10 Hz joint telemetry |
| `h<ms>` | heartbeat timeout (OpenBot) | `h500` = stop if no valid command for 500 ms. Set once per session |
| `b<ms>` | bumper reset time (OpenBot) | default 750 |
| `m<mode>` | mode request (new) | `mteleop`, `mrecord`, `mauto`, `mstop`. ESP replies with the mode it actually entered |
| `q` | query state (new) | replies one `t…` telemetry line immediately |
| `f` | feature query (OpenBot) | see reply below |

## Telemetry (ESP → phone)

| Line | Meaning | Example |
|---|---|---|
| `v<volts>` | battery voltage, 2 decimals | `v11.84` |
| `w<l>,<r>` | wheel speed rpm (front pair) | `w120,118` |
| `s<cm>` | free distance ahead | `s143` (300+ = no echo) |
| `j<j1>,<j2>,<j3>,<j4>,<g>,<src>` | joint state; `src` = `e` estimated (MG996R v1) or `f` feedback (STS3215 v1.1) | `j0,450,-900,300,1000,e` |
| `t<mode>,<hb_ms>,<fault>` | state line (new) | `tteleop,0,0` |
| `e<code>` | error: 1 unknown command, 2 line too long, 3 value out of range, 4 wrong mode | `e3` |
| `b<pos>` | bumper hit position (OpenBot codes below) | `bcf` centre-front |

Feature reply (`f`) for v1:
`fESPRTOS_V1:v:i:s:b:wf:wb:lf:j100:` — the stock OpenBot app tolerates the
extra token; our fork uses `j100:` to enable the arm UI.

## Rules

1. **Heartbeat first:** after connecting, the phone sends `h500`, then
   `c…`/`a…` at ≥10 Hz. Silence >500 ms → ESP enters `FAULT`, motors 0,
   arm holds last pose, fault LED pattern. Reconnect + `mteleop` clears.
2. **Arm commands are clamped** to per-joint degree limits in firmware
   before output; out-of-range input replies `e3` and is not applied.
3. **Sonar interlock:** while `sonar_cm < 15`, any `c` command with a
   forward component is reduced to 0 in firmware (reverse/turn allowed).
   The pick approach uses slow speed from ≥15 cm — no app override in v1.
4. **Slew limiting:** firmware ramps PWM toward `c`/`a` targets; jumps in
   input never jump on the motors/servos.
5. **Mode gating:** `a…` is accepted only in `TELEOP`/`RECORD`/`AUTOPILOT`;
   in `BENCH` it drives a simulated joint state (no servo pulses unless the
   wheels-off/arm-off bench flag is explicitly set in settings).
6. Commands are idempotent and order-independent except `m…`, which the
   ESP acknowledges with the resulting `t…` line.

## Device identity & runtime configuration (v3)

The flashed firmware **knows the device it is running on** (body type,
parts population, joint limits, battery) via a persistent device profile
(NVS on ESP-IDF). The Android app owns application logic; it reads the
profile, adapts to it, and pushes runtime configuration — no reflashing
for model/mode/parameter changes. The firmware validates every value
and enforces safety floors regardless of what the app requests.

- `f` — feature reply **generated from the profile** (only fitted parts
  are advertised), e.g. `fESPRTOS_V1:rover_arm:v:i:s:b:wf:lf:j100:` or
  `fESPRTOS_V1:rover_only:v:i:s:b:wf:lf:` (no `j100` without an arm).
- `d` — device descriptor, one line per field:
  `dname=`, `did=`, `dbody=` (`bench|rover_only|rover_arm|arm_only`),
  `dver=`, `dparts=` (e.g. `v,i,s,b,wf,lf,arm5,grip,encfb0`),
  `dbatt=3S`, `djoints=5`.
- `g` — dump all runtime config as `k<name>=<value>` lines;
  `g<key>` — one key. Unknown key → `e5`.
- `k<key>=<value>` — set + persist (acknowledged by echoing the line).
  Invalid value/range → `e3`, previous value kept. Keys:
  `hb` (250–5000 ms), `speedcap` (10–100 %), `mslew` (100–10000),
  `aslew` (50–5000), `sonarstop` (5–100 cm), `voltwarn|voltslow|voltfault`
  (deci-volts, must keep warn > slow > fault), `battcells` (1–6, resets
  the three voltage thresholds), `invl|invr|sonaren|bumperen|ledsen|indicatoren`
  (0/1), `j1min..j5max` (tenths of a degree; gripper max ≤1000),
  `body` (0–3: applies that body's parts/limits/battery defaults,
  preserving name/id and tunables), `reset=1` (factory defaults for the
  current body). Body-defining parts (arm, encoders) change only via
  `body`; safety-relevant toggles (sonar/bumper) may be disabled by the
  app but the watchdog floor (`hb` ≥250 ms) cannot be loosened away.

Error code `e5` = unknown config key (in addition to e1/e2/e3/e4 above).
