# Hardware / BOM (India, checked 31 Dec 2026)

Prices are indicative listings verified by web search on the date above.
Re-verify stock, GST, and shipping in-cart before paying. Assumes an Android
phone, PC, and gamepad already owned; add ₹8,000–20,000 for a spare phone,
or a few thousand per rented-GPU training run (₹0 on free Colab tier).

## Phase 0–1: bench (~₹1,200–1,800)

| Part | Price | Source / note |
|---|---|---|
| ESP32-S3-DevKitC-1 N16R8 | ₹525 | eBhoot (₹602–1,169 elsewhere). Verify photos: two USB ports, which is native-USB; official boards are Micro-B, Indian Type-C boards are clones |
| 2× USB data cables, breadboard, jumpers, caps | ~₹500–900 | Any data cable (charge-only cables fail); MB102 breadboard ₹52 at eBhoot |

## Phase 2: base (cumulative ~₹6,500–9,000)

| Part | Price | Note |
|---|---|---|
| 2× 520 gear motors with encoder + wheels/brackets | ~₹2,600–3,400 | ~₹1,330/motor listed in India. TT motors exist in cheap 2WD kits but are too weak for phone+arm |
| TB6612FNG motor driver | ₹136–209 | Not carried by eBhoot (they list L298N ~₹80); TB6612 is far more efficient |
| HC-SR04 ultrasonic | ₹62 | eBhoot listing; ₹56–99 across Indian stores |
| 3S 2200 mAh Li-ion pack (BMS) + 12.6 V charger | ~₹939 + ~₹500 | Robocraze listing. **Never** charge 3S with a TP4056 (single-cell) module |
| Chassis + phone mount | ~₹500–1,500 | 3D-print service or cardboard/acrylic prototype first |
| LEDs, wiring, e-stop switch, divider parts | ~₹500 | Battery sensing via voltage divider sized to the pack |

## Phase 3: arm — the decision (75% of total cost)

| Path | Parts | Add-on cost |
|---|---|---|
| Cheap (learning) | 4× MG996R @ ~₹300 (Robu/Robosap; eBhoot listing not found) + MG90S gripper ₹112 at eBhoot (₹95+GST via aggregator) + PCA9685 + 6 V buck + printed brackets | ~₹2,800–3,500. Open-loop: no position feedback, weak LeRobot data |
| Recommended | 6× Feetech STS3215 @ ₹2,200–2,700 (Fioparts ₹2,499, MG Super Labs ₹2,399, Evelta ~₹2,224–2,419) + SO-101-style printed parts + 7.4 V servo rail | ~₹17,000–21,000. Real joint feedback for `observation.state` |

## Totals

| Version | Total |
|---|---|
| Cheap learning version | ~₹10,000–12,000 |
| Recommended version | ~₹24,000–30,000 |
| + 10–15% contingency (burnt servo, cracked print, extra shipping) | budget it |

## eBhoot.com — verified 31 Dec 2026 (site blocks automated fetch; indexed pages + aggregator)

Confirmed carried: ESP32-S3 N16R8 ₹525 (in stock), HC-SR04 ₹62, MG90S
₹112 incl. GST, 2WD TT-motor kit ₹235 (prototype only — AA holder, weak
motors), breadboard ₹52, jumpers ₹120, L298N (~₹80, older listing).

Not found there (buy elsewhere): STS3215 servos, TB6612FNG, MG996R,
520 encoder motors, 3S packs/chargers, PCA9685, gamepad. Absence from
indexes is not proof — message the seller (Anand, Gujarat; helpline
+91 9016649359) with exact part names before ordering elsewhere.
Expect two orders / two shipping charges.

## Ready-made comparisons (for calibration, not the plan)

- OpenBot RTR-520 (ready robot, classic ESP32, BLE/USB): US$188 shipping
  included — plus an arm on top; verify India delivery/customs.
- LeKiwi route: base US$179 + SO-101 arm US$259–280 + Raspberry Pi 5
  ≈ US$550+ before shipping/duties — the cost this design undercuts by
  using a phone + ESP32-S3 instead of Pi + laptop.
- SO-101 servo kit import: US$249.90 + printed parts US$29.90 (Seeed),
  before shipping/duties; buying STS3215 in India is comparable.

## Wrong-buy traps

- Plain ESP32 / ESP32-C3 / ESP32-S2 boards ≠ ESP32-S3 (different USB/BLE/PWM).
- Charge-only USB cables; AA battery packs for a loaded robot.
- L298N for the final build (½ the battery becomes heat) — prototype only.
- Powering servos from the ESP 3.3 V rail or phone USB.
- TP4056 charging a multi-cell pack.
