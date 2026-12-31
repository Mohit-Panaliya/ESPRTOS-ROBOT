# ESPRTOS-ROBOT

ESP32-S3 FreeRTOS mobile manipulator: an OpenBot-style wheeled rover (bottom)
with a small robot arm (top), one ESP32-S3 controlling both, and a smartphone
mounted on the robot as its brain — with a Hugging Face LeRobot
record → train → deploy pipeline.

> **Live 3D simulation (GitHub Pages): https://mohit-panaliya.github.io/ESPRTOS-ROBOT/**
> Drive the rover, pose the arm, or press **Auto Mission** — no install needed.
> 📌 Full project context (status, architecture split, proofs, next steps): **[CONTEXT.md](CONTEXT.md)**
>
> Status: **Phase 1a — firmware core proven in host virtual environment**
> (34/34 checks, `firmware/host_sim/proof_log.txt`) **plus a whole-mission
> simulation**: separate phone process ⇄ socket transport ⇄
> firmware+rover/arm plant completes the hero task (drive→pick→drop in
> box, `MISSION SUCCESS`; see `docs/FEASIBILITY.md`). The firmware is
> **device-aware** (persistent NVS device profile, `d` descriptor,
> runtime `g`/`k` config from the phone — no reflashing); the **Android
> app owns application logic**. ESP-IDF wrapper
> scaffolded, not yet compiled
> (needs toolchain + bench board). No motors/arm bought yet — buy gate is
> the Phase-1 bench pass on real ESP32-S3.
> Prices checked 31 Dec 2026. See `docs/PLAN.md` for the phased roadmap.

## The specific idea (v2, locked — see `docs/SPEC.md`)

**Hero task (the only v1 task):** drive to a coloured cube 40–80 cm ahead,
stop at 15 cm (sonar), pick it up with the arm, turn 90°, drop it in a box.
Teleop gate 8/10; learned-policy gate ≥5/10 over 10 trials.

**Locked v1 baseline:** ESP32-S3 N16R8 + ESP-IDF/FreeRTOS · TB6612FNG +
2× 520 encoder motors · 4× MG996R + MG90S gripper via PCA9685 (STS3215 is
the v1.1 upgrade, same protocol) · HC-SR04 + bumper · 3S 2200 mAh pack ·
USB-CDC primary / BLE fallback · phone-recorded episodes → LeRobotDataset
v3 → ACT trained on PC/Colab → inference **on the phone** (≥5 Hz sustained
is the Phase-5 gate). Total target **≤ ₹12,000** excluding owned phone/PC.

Exact command set: `docs/PROTOCOL.md`. Exact wiring: `docs/PINOUT.md`.
Numeric requirements R1–R12, modes, and the dataset schema: `docs/SPEC.md`.

## Architecture at a glance

```
SMARTPHONE (brain, on robot)          PC (offline only)
- camera, IMU, display                 - LeRobot: record -> train -> deploy
- OpenBot app: drive, autopilot,       - GPU/Colab trains ACT/SmolVLA
  data recording                         - exports model back to phone
        |  USB-C CDC (primary)              ^ dataset files
        |  BLE (fallback, iPhone)           | (USB/Wi-Fi copy)
        v                                    |
ESP32-S3 (reflexes, FreeRTOS) ---------------+
- base motors, arm servos, encoders, sonar, battery, LEDs
- stops itself if the phone link dies (watchdog) - phone is NEVER trusted for safety
```

The "realtime OS" is not a new OS: ESP32-S3 already runs FreeRTOS under
ESP-IDF. The work is structuring firmware into pinned tasks with a safety
watchdog, and porting OpenBot's ESP32 firmware (which targets classic ESP32 /
Arduino Nano) to ESP32-S3.

## Key decisions

- **Robot:** differential rover base + arm (mobile manipulator, LeKiwi-style).
- **Link:** USB-C tether primary (lowest latency, charges phone), BLE fallback.
- **Inference:** on the **smartphone** for small/medium policies (ACT-class,
  action chunking lets a 5–10 Hz phone inference drive smooth 50 Hz ESP32
  execution). Not on ESP32-S3 (far too little RAM for LeRobot policies) and
  not PC-streamed by default (PC is for training; SmolVLA-class models use a
  PC-streaming fallback backend). Phase 5 gate: ACT must sustain ≥5 Hz for
  10 min on the target phone without thermal collapse, else PC inference.
- **Training:** always on PC/Colab GPU, never on phone/ESP32.
- **Novelty (honest):** the concept exists (OpenBot, LeKiwi, Mobile ALOHA,
  FriendBot, XIAO Robot Lab). The contribution here is the integration:
  single ESP32-S3 + stock OpenBot phone app extended to an arm + native
  LeRobotDataset recording from the phone, at Indian DIY cost. See
  `docs/PRIOR_ART.md`.

## Cost summary (India, phone/PC/gamepad assumed owned)

| Version | Total |
|---|---|
| Cheapest learning version (MG996R arm) | ~₹10,000–12,000 |
| Recommended version (STS3215 smart servos) | ~₹24,000–30,000 |

Spend in phases — see `docs/HARDWARE_BOM.md` (including what eBhoot.com does
and does not carry).

## Repo layout (planned)

```
docs/          PLAN, ARCHITECTURE, HARDWARE_BOM, PRIOR_ART
firmware/      ESP-IDF FreeRTOS firmware (Phase 1+)
android/       OpenBot app fork notes, then code (Phase 2+)
pc-lerobot/    dataset converter + training scripts (Phase 4+)
hardware/      wiring, pinout, BOM sources (Phase 0+)
```

## Safety rules

- Motors/servos are never powered from phone USB or the ESP 3.3 V rail.
  Separate battery rails, common ground, fuse, physical e-stop.
- ESP watchdog: no phone heartbeat within the timeout → motors 0, arm holds.
- 3S Li-ion packs only with BMS + correct 12.6 V charger. Never charge a
  multi-cell pack with a single-cell TP4056 module.
- Test with wheels off / arm unloaded first. A policy can drive into things;
  keep a gamepad override connected.

## Security

Never commit tokens, API keys, or Wi-Fi/server credentials. If a token is
ever shared in chat or committed, revoke it in GitHub → Settings →
Developer settings immediately. See `.gitignore`.

## References

- OpenBot: https://www.openbot.org/ (firmware + robot app; MIT)
- LeRobot: https://huggingface.co/docs/lerobot (Teleoperate → Record → Train → Deploy)
- LeKiwi (prior art, mobile manipulator): https://github.com/SIGRobotics-UIUC/LeKiwi
