# PINOUT v2 — ESP32-S3-DevKitC-1 N16R8 (locked draft)

Rules used: never assign strapping pins (0, 3, 45, 46), native-USB pins
(19/20 — phone link), UART0 log/flash pins (43/44), or PSRAM/flash pins
(35–37, 26–32 — not broken out on WROOM-1 N16R8 anyway). Verify against
your exact board's silkscreen/schematic before wiring; Indian Type-C
clones differ from official DevKitC-1 in port arrangement.

## Assignments

| GPIO | Signal | Device / note |
|---|---|---|
| 19 / 20 | USB D− / D+ | **Reserved** — native USB to phone (TinyUSB CDC) |
| 43 / 44 | UART0 TX / RX | **Reserved** — flash + Serial Monitor logs |
| 5 | PWMA | TB6612FNG motor A PWM (LEDC, 20 kHz) |
| 6 / 7 | AIN1 / AIN2 | TB6612FNG motor A direction |
| 15 | PWMB | TB6612FNG motor B PWM (LEDC, 20 kHz) |
| 16 / 17 | BIN1 / BIN2 | TB6612FNG motor B direction |
| 4 | STBY | TB6612FNG standby (low = drivers off; also `FAULT`) |
| 38 / 39 | ENC_L_A / ENC_L_B | Left 520 encoder → PCNT unit 0 |
| 40 / 41 | ENC_R_A / ENC_R_B | Right 520 encoder → PCNT unit 1 |
| 10 | SONAR_TRIG | HC-SR04 trigger |
| 11 | SONAR_ECHO | HC-SR04 echo via 1 kΩ/2 kΩ divider (5 V → 3.3 V) |
| 8 | I2C_SDA | PCA9685 @ 0x40 (v1 arm) — also future Omega/I²C sensors |
| 9 | I2C_SCL | PCA9685 clock, 400 kHz |
| PCA9685 ch 0–3 | J1..J4 | MG996R arm joints base/shoulder/elbow/wrist |
| PCA9685 ch 4 | GRIP | MG90S gripper |
| PCA9685 ch 5 | (spare) | future wrist roll / camera tilt |
| 1 | ADC1_CH0 | Battery divider: 100 kΩ / 10 kΩ → 12.6 V ↦ 1.15 V, +100 nF to GND |
| 12 / 13 | LED_L / LED_R | Indicators, 220 Ω series |
| 14 | LED_FRONT | Front LED PWM (LEDC) |
| 18 | BUMPER | Front bumper switch to GND, internal pull-up |
| 21 | STS_TX (reserved v1.1) | Half-duplex UART2 TX for STS3215 bus (replaces PCA9685 use) |
| 42 | STS_RX (reserved v1.1) | STS3215 bus RX via Feetech bus board / level-safe wiring |
| 47 | BUZZER (optional) | Sonar beep / mode blips, active buzzer |
| 48 | RGB_LED | Onboard DevKitC-1 RGB LED — **verify on your board variant** |

## Power rails

```
3S 2200 mAh pack (11.1 V nom / 12.6 V full) ── fuse ── physical e-stop
 ├─ TB6612FNG VM (drive motors, 520 @ 12 V class)
 ├─ Buck 6 V (≥5 A) ── PCA9685 V+ ── MG996R/MG90S servos
 │                      (v1.1: buck/bus board 7.4 V for STS3215-7.4V,
 │                       or 12 V version direct from pack — choose ONE)
 └─ ESP32-S3 onboard 3.3 V (logic only — never servos/motors)
Common GND everywhere. Bulk caps: 470 µF at TB6612 VM, 470 µF at servo rail.
Phone powered/charged by its own battery; USB cable is data (+charge) only.
```

## Bench safety note

First power-up (Phase 1–2): wheels off the chassis or robot propped up,
servo arm unloaded/disconnected until `arm_ctrl` limits are verified
over USB `a…` commands in `BENCH` mode.
