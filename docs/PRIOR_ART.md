# Prior art — what already exists (honest novelty check, 31 Dec 2026)

The concept "phone-brain wheeled robot with an arm that learns from
demonstrations" is **not new**. Every ingredient exists; the contribution
of this project is the integration (single ESP32-S3 + stock OpenBot app
extended to an arm + native LeRobotDataset recording from the phone, at
Indian DIY cost). Do not claim invention of mobile manipulators or
phone-brain robots.

| Piece | Existing project | Brain / controller | Difference from this plan |
|---|---|---|---|
| Smartphone as robot brain, $50 wheeled body | **OpenBot** (Mueller & Koltun, ICRA 2021); RTR-TT US$128 / RTR-520 US$188 ready-made (heyBene) | Phone + Arduino Nano / classic ESP32 | No arm; no LeRobot; classic ESP32 not S3 |
| Rover base + SO-101 arm, LeRobot teleop/record/train | **LeKiwi** (SIGRobotics-UIUC + Hugging Face) | Raspberry Pi 5 + laptop streaming; all-STS3215 (3 base + 6 arm) | No phone, no OpenBot, no ESP32-S3; ~US$550+ route |
| Mobile manipulator learning (research) | **Mobile ALOHA** (Stanford, 2024) | Laptop on AgileX Tracer base, bimanual ViperX arms | Expensive (~US$7k base); not phone/ESP32 |
| OpenBot + ESP32 + phone brain + gripper | **FriendBot** (community) | Phone detector drives to object, claw closes | 1-DOF claw only; no LeRobotDataset/ACT loop |
| Phone-brain ESP32-S3 robot with servo arms | **XIAO Robot Lab / Spark** (community) | Spare Android phone + XIAO ESP32-S3 Plus, BLE | Desktop pet chassis; no LeRobot training loop |
| ESP32 rover + arm teleop | Many DIY GitHub projects | ESP32 + L298N + PCA9685, web dashboard | Remote-control only; no learning pipeline |

## What appears not to exist as a product (searched 31 Dec 2026)

All five together: single ESP32-S3 (not Pi 5/Jetson/laptop) + stock OpenBot
phone protocol/app extended to a multi-DOF arm + native LeRobotDataset
recording from the phone + ACT-class policy running on-phone. Absence in
search results is not proof of global non-existence.

## Borrowing strategy

- Copy LeKiwi's proven choices: SO-101-style arm, STS3215 servos, unified
  action vector (base velocity + joint positions), LeRobotDataset format.
- Copy OpenBot's proven choices: ASCII line protocol, phone app screens
  (Free Roam / Data Collection / Autopilot), heartbeat safety (`h` command).
- Benchmark target: same LeRobot mobile-manipulation loop as LeKiwi,
  phone instead of Pi+laptop; report cost, inference fps, latency, and
  task success rate against it.
