# Plan — phased roadmap with exit gates

Rule: do not skip a gate. Each phase ends with a measurable exit criterion.

## Phase 0 — Docs (current)

- Architecture, protocol draft, pinout draft, BOM, safety rules, ADRs.
- Prior-art comparison (`PRIOR_ART.md`).
- **SPEC v2 locked** (`SPEC.md`, `PROTOCOL.md`, `PINOUT.md`): one hero task
  (pick cube → box), v1 baseline = MG996R/PCA9685 arm with STS3215 as the
  v1.1 upgrade on the same protocol, numeric requirements R1–R12.
- **Gate:** confirm the v1 baseline (or record an ADR changing it), phone
  model, budget ceiling (target ≤₹12,000), GPU availability, and
  3D-printer access.

## Phase 1 — Bench, no motors (~₹1,200–1,800 of parts)

> **Phase 1a (host virtual environment): DONE 31 Dec 2026** — portable
> core compiled with gcc (WSL2) and proven against a virtual plant:
> 24/24 checks (`firmware/host_sim/proof_log.txt`, verdict in
> `FEASIBILITY.md`). ESP-IDF wrapper scaffolded; IDF compile + HAL
> drivers remain for the bench-board step below. **Do not buy base/arm
> parts until the bench gate passes on real silicon.**

- ESP-IDF project: FreeRTOS tasks (see `ARCHITECTURE.md`), USB-CDC + BLE echo
  of OpenBot line protocol, fake telemetry, watchdog-stop demo.
- Native USB trap: with TinyUSB on GPIO19/20, that port stops being the
  log/flash port — flash + logs via the USB-UART port.
- **Gate:** phone app connects; `c128,128` moves only a simulated output;
  pulling the link stops everything within the watchdog timeout.

## Phase 2 — Base rover only (cumulative ~₹6,500–9,000)

- TB6612FNG driver, 2× 520 encoder motors, battery divider, HC-SR04,
  stock OpenBot Robot app unmodified (proves the ESP32-S3 port day-1),
  Controller app / gamepad teleop.
- **Gate:** 10 min driving, zero brownouts, auto-stop on cable pull/BLE loss.

## Phase 3 — Arm on bench (base locked, wheels off)

- 2-DOF → 4-DOF + gripper. Cheap path: MG996R PWM servos (open-loop, no
  feedback). Recommended path: STS3215 serial bus (real joint feedback =
  usable LeRobot `observation.state`), SO-101-style printed parts.
- **Gate:** gripper picks a cube 8/10 tries by teleop; joint limits enforced
  in firmware, not just in the app.

## Phase 4 — Combined teleop + LeRobot recording

- Forked phone app: arm controls + one-tap episode recording with one
  timestamp clock (camera frames + base commands + arm joints +
  encoders/sonar/battery).
- PC converter → LeRobotDataset v3 (Parquet + MP4), visualised in LeRobot.
  Unified action vector copied from LeKiwi/Mobile ALOHA practice:
  base velocity + joint positions in one policy output.
- **Gate:** 20–50 good episodes; dataset replays frame-by-frame correctly.

## Phase 5 — First learned policy

- Train ACT on PC/Colab GPU. Export/quantise to phone (TFLite/ONNX);
  hybrid backend: on-phone default, PC-streamed fallback for SmolVLA-class
  experiments. Human/gamepad override always wins; ESP watchdog below all.
- **Gate:** ACT sustains ≥5 Hz inference for 10 min on the target phone
  without thermal collapse, and completes one simple task (drive-to-object
  or pick cube) in supervised trials with an honest success count.

## Phase 6 — Polish

- Enclosure, cable strain relief, settings-only reflash (web portal pattern),
  power dashboard, spare-parts list.

## Open decisions (Phase 0)

1. Arm servos: MG996R budget path or STS3215 quality path? (biggest cost item)
2. Phone: model + Android version (USB-host/BLE behaviour and inference fps vary 3×).
3. Training compute: own NVIDIA GPU (VRAM?) or Colab/cloud rental?
4. Body: 3D-printer access, or print-service / ready kit?
5. Budget ceiling (drives motor size: TT motors are too weak for phone+arm;
   520 motors cost more).
