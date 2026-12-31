# Interactive 3D simulation (web page)

A single-file Three.js page that mirrors the proven firmware core
(`firmware/host_sim`: 24/24 self-test + whole-mission SUCCESS) in the
browser: same protocol rules (500 ms watchdog, sonar interlock <15 cm,
slew limits), same kinematics constants, same 2-link IK and hero task.

## Run it

Needs internet once (Three.js from CDN), then any static server works:

```bash
python -m http.server 8765 --bind 127.0.0.1   # from this folder
# open http://127.0.0.1:8765/index.html
```

Or just open `index.html` from disk (file:// works with
`--allow-file-access-from-files` in some browsers). Add `?auto=1` to
auto-start the mission on load.

## Controls

- **Drive:** WASD / arrow keys or hold buttons; speed cap slider.
- **Arm:** joint sliders (yaw/shoulder/elbow/wrist/gripper) + pose
  buttons (Fold / Hover cube / Grasp pose / Carry to box, IK-computed).
- **Auto Mission:** the full hero task — drive to cube → align →
  hover → grasp → carry → drop in box — with a live checklist.
- **Kill phone link:** drops the heartbeat; after 500 ms the watchdog
  FAULTs exactly like the firmware (motors 0), Reconnect restores.
- **Cameras:** Orbit / Chase / Top / Phone-cam / Arm close-up.
- The phone screen on the rover is a live canvas (mode, sonar, battery,
  cube marker). Protocol log shows the `docs/PROTOCOL.md` lines.
- Opening the page with `?auto=1` autostarts the mission (used for the
  preview screenshot in `assets/page_preview.png`).

## Forma model assets

`assets/rover.glb` — the detailed Forma model (123 named parts:
chassis, lugged wheels, TB6612FNG / ESP32-S3 / PCA9685 boards, battery,
phone, sonar, 5-DOF arm, bin + cube) for any glTF viewer.
`assets/forma_rover_detail.png` / `forma_rover_side.png` — assembled
renders from the same model. Dimensions match this page.
