# Android app — logic owner

The **Android app owns all application logic**. The ESP32-S3 firmware
owns the device profile and safety (see `docs/ARCHITECTURE.md`
responsibility split). Flow at connect time:

1. App sends `f`, `d`, `g` → firmware replies with its feature list,
   device descriptor (body/parts/battery/joints) and runtime config.
2. App adapts its UI to the fitted hardware (e.g. hides arm controls
   when `dbody=rover_only`) and pushes configuration (`k…`: battery
   cells, speed cap, inversions, joint limits) — persisted in the
   firmware's NVS, no reflashing.
3. App runs the mission logic (teleop/gamepad, recording to
   LeRobotDataset, on-phone TFLite policy) and streams `c…`/`a…`
   commands at ≥10 Hz so the firmware heartbeat watchdog stays fed.
   The firmware validates/clamps everything and stops the robot itself
   if the link drops for >500 ms.

## Files

- `esprtos-client/EsprtosClient.kt` — transport-agnostic protocol client
  (descriptor/feature parsing, config push, drive/arm senders). Reference
  source: **not yet compiled** (no Android SDK on the dev PC). Its
  handshake/logic mirrors the proven C phone in
  `firmware/host_sim/mission_sim.c` (descriptor read → 3S config push →
  TELEOP → mission → `SUCCESS`), which is the executable specification.

## Building the real app (next step)

1. Create the app by **forking OpenBot's Robot app** (MIT,
   https://github.com/ob-f/OpenBot): its USB/BLE transports, gamepad
   handling, camera pipeline and data-collection screens already speak
   our base protocol (`c/i/l/s/w/v/f/h`).
2. Add this client + the arm extensions (`a…`, `j…`, `m…`, `d`, `g`, `k`)
   from `docs/PROTOCOL.md` v3, plus the recording screen that logs
   synchronised episodes (camera + `c`/`a` actions + `w/s/v/j` state).
3. Transports: stock OpenBot uses usb-serial-for-android (works with the
   DevKit USB-UART bridge path in `firmware/main/main.c`); native ESP32-S3
   USB-CDC needs a CDC-ACM driver class; BLE uses the same lines over a
   GATT serial characteristic. All three feed the identical firmware
   parser — proven byte-stream behaviour, different Android drivers.

Until the app exists, the C host phone and the web simulation
(`simulation/index.html`) are the reference Android-logic
implementations.
