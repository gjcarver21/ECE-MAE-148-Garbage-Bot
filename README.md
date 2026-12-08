# Garbage Bot: Autonomous RTK-Guided Recyclable Bottle Collection Robot

**MAE 148 / ECE 148 Final Project**

Team 4 — Fall 2026

## Team Members

* **Gabriel Carver** — Department of Electrical and Computer Engineering
* **Efim Beliakov** — Department of Mechanical and Aerospace Engineering
* **Forrest Olsen** — Department of Mechanical and Aerospace Engineering
* **Sean Ruiz** — Department of Electrical and Computer Engineering

## Abstract

**Garbage Bot** is an autonomous 1/10-scale UCSD RoboCar engineered to patrol outdoor walkways, detect recyclable bottles and cans in real time, and physically collect them. The vehicle navigates a pre-recorded centimeter-accurate RTK GPS route using a Quectel LG69T GNSS receiver paired with Point One Polaris corrections, while an OAK-D-Lite RGB-D camera performs on-device object detection and stereo depth estimation.

When a recyclable bottle is detected within range, the mission state machine transitions from GPS waypoint following to closed-loop visual servoing, slows down to align the front-mounted claw, stops at a calibrated stereo-depth threshold (`455 mm`), and actuates a Raspberry Pi Pico 2 W servo grabber to secure the bottle. Throughout the run, the perception node serves a live MJPEG web dashboard displaying bounding boxes, millimeter depth, and estimated recycling redemption value calculated from live GPS-based regional pricing.

## What We Promised

### Must Have

* Autonomous RTK GPS waypoint navigation along a predefined route
* Real-time bottle detection and stereo depth estimation using the OAK-D-Lite camera
* Autonomous visual approach, calibrated stopping, and mechanical bottle pickup
* Safe, deterministic motor control without low-speed stall surges

### Nice to Have

* Live browser-based MJPEG camera stream with bounding boxes, depth, and earnings HUD
* GPS-based regional deposit and redemption value calculation (`region_pricing`)
* Multi-bottle pickup and loop continuation within a single autonomous run
* One-command deployment script for field runs

## Accomplishments

* **Full autonomous patrol and pickup:** Completed end-to-end RTK GPS navigation with real-time bottle detection, visual servoing approach, and mechanical claw capture.
* **Centimeter-level RTK positioning:** Achieved ~8–10 cm `RTKFloat` / `RTKFixed` accuracy by streaming Point One Polaris NTRIP corrections (`p1_runner`) over TCP port `12345` into ROS 2 Jazzy (`gps_node`).
* **On-device vision and live HUD:** Built a 6 FPS OAK-D-Lite perception pipeline (`oakd_bottle_node`) providing 2D bounding boxes, millimeter stereo depth, regional deposit pricing, and an optional browser stream on port `5000`.
* **Custom mechanical grabber:** Engineered a front-mounted claw driven by a Raspberry Pi Pico 2 W (`grabber_node`) triggered at a calibrated `455 mm` stereo-depth stopping threshold.
* **Zero-surge actuator safety:** Eliminated low-speed VESC RPM PID integral windup surges by migrating `vesc_twist_node` to a hard-clamped open-loop duty-cycle controller (`use_duty_cycle: True`, `duty_scale: 0.12`, `max_duty_cap: 0.08`).

## Results from the Final Run

| Metric | Result |
| ----- | ----- |
| **Navigation Mode** | RTK GPS waypoint following (`garbage_route.csv`, 56 waypoints) |
| **Positioning Accuracy** | `RTKFloat` / `RTKFixed` (~8–10 cm, `NavSatFix` `status: 2`) |
| **Vision Throughput** | 6 FPS on OAK-D-Lite with real-time stereo depth and MJPEG stream |
| **Approach Stop Distance** | Calibrated to `455 mm` (`grab_stop_mm`) |
| **Drivetrain Control** | Clamped open-loop duty cycle (`duty_scale: 0.12`, `max_duty_cap: 0.08`) |
| **Cruise / Approach Speed** | `0.32` cruise / `0.24` approach (`3.8%` / `2.9%` motor duty) |
| **Route Distance** | `[XX.X m]` |
| **Bottles Collected** | `[X / Y attempted]` |
| **Estimated Redemption Value** | `[$X.XX]` |

*Recorded RTK route and autonomous pickup sequence.*

## How It Works

```mermaid
flowchart LR
    GPS["Quectel LG69T + Polaris<br/>(Host Pi: p1_runner TCP :12345)"] --> GPSNode["gps_node<br/>(/fix)"]
    OAK["OAK-D-Lite RGB-D Camera"] --> Vision["oakd_bottle_node<br/>(YOLO + Stereo Depth + Pricing)"]
    GPSNode --> Vision
    Vision --> HUD["MJPEG Web HUD<br/>(:5000)"]
    GPSNode --> Mission["mission_node<br/>(State Machine)"]
    Vision --> Mission
    Route["garbage_route.csv<br/>(record_path)"] --> Mission
    Mission --> Grabber["grabber_node<br/>(Pico 2 W /dev/ttyACM1)"]
    Mission --> VESC["vesc_twist_node<br/>(Clamped Duty Cycle /dev/ttyACM0)"]
```

**Why we combine stereo depth with open-loop duty-cycle control.** Relying on GPS alone cannot align a 1/10-scale chassis to a single bottle within centimeter tolerances, while driving a sensorless brushless motor at low speeds in closed-loop `set_rpm` mode causes VESC Speed PID integral windup whenever the wheels meet turning friction. Switching `vesc_twist_node` to hard-clamped duty-cycle control delivers smooth, jitter-free crawling so `mission_node` can track the bottle visually and halt consistently at `455 mm` before closing the claw.

## Hardware

| Part | Notes |
| ----- | ----- |
| **Raspberry Pi 5** | Main onboard compute (Host Pi for RTK runner + Docker ROS 2 Jazzy stack) |
| **OAK-D-Lite** | RGB-D camera for real-time bottle detection and millimeter stereo depth |
| **Quectel LG69T + Point One Polaris** | RTK GNSS receiver and NTRIP correction service for centimeter fixes |
| **Flipsky VESC** | Brushless motor controller (`/dev/ttyACM0`) running clamped duty-cycle control |
| **Raspberry Pi Pico 2 W** | Dedicated serial microcontroller (`/dev/ttyACM1`) actuating the servo grabber |
| **Custom Front Claw** | 3D-printed / mechanical bottle-grabbing assembly powered by external servo supply |
| **1/10-Scale UCSD RoboCar Chassis** | Ackermann-steered electric RC platform |

## Software

| Package / Directory | What's in it |
| ----- | ----- |
| `garbage_mission/` | Core autonomous stack: RTK GPS bridge, route recorder, grabber interface, and mission state machine |
| `bottle_vision/` | OAK-D-Lite perception node, stereo depth extraction, GPS regional pricing, and MJPEG web server |
| `ucsd_robocar_actuator2_pkg/` | Patched VESC ROS 2 Twist driver and serial client with hard-clamped duty-cycle mode |
| `p1_runner/` | Host-side Point One Navigation runner (Conda `py37`) streaming Polaris RTK FusionEngine data over TCP |
| `garbage_route.csv` | Recorded centimeter-accurate RTK GPS waypoint file (`lat,lon`) |

### The main programs we wrote and modified

| File | Role |
| ----- | ----- |
| `garbage_mission/gps_node.py` | Connects to `p1_runner` on `127.0.0.1:12345` and publishes `sensor_msgs/NavSatFix` messages to `/fix` |
| `garbage_mission/record_path.py` | Records filtered high-accuracy RTK waypoints (`min_fix_status=2`) to `/home/projects/garbage_route.csv` |
| `garbage_mission/mission_node.py` | Autonomous state machine handling GPS waypoint following, visual servoing approach, stopping, and pickup |
| `garbage_mission/grabber_node.py` | Serial bridge controlling the Raspberry Pi Pico 2 W claw actuator |
| `bottle_vision/oakd_bottle_node.py` | Runs 6 FPS bottle detection with stereo depth, overlays HUD metrics, and serves the MJPEG stream on `:5000` |
| `bottle_vision/region_pricing.py` | Maps current GPS coordinates to local bottle/can redemption values |
| `ucsd_robocar_actuator2_pkg/vesc_twist_node.py` | Maps `/cmd_vel` to steering servo angles and hard-clamped open-loop motor duty cycle |
| `ucsd_robocar_actuator2_pkg/vesc_submodule/vesc_client.py` | Auto-discovers VESC `/dev/ttyACM*` ports and wraps serial commands (`set_duty_cycle`, `set_servo`) safely |

## Quickstart

The full autonomous stack runs across **one Host Pi terminal** and **five Docker ROS 2 Jazzy terminals**.

### 1. Host Pi (outside Docker) — Start Polaris RTK streaming

```bash
conda activate py37
cd /home/pi/quectel/p1_runner
python3 bin/runner.py --device-id <DEVICE_ID> --polaris <API_KEY> --device-port /dev/ttyUSB0 --tcp 12345
```

### 2. Docker Terminals — Launch ROS 2 nodes in order

**Terminal 1 — RTK GPS bridge:**

```bash
source /home/projects/ros2_ws/install/setup.bash
ros2 run garbage_mission gps_node
```

**Terminal 2 — OAK-D-Lite perception and live HUD stream:**

```bash
source /home/projects/ros2_ws/install/setup.bash
ros2 run bottle_vision oakd_bottle_node --ros-args -p enable_stream:=true
```

**Terminal 3 — Pico 2 W grabber controller (with external servo power on):**

```bash
source /home/projects/ros2_ws/install/setup.bash
ros2 run garbage_mission grabber_node
```

**Terminal 4 — VESC motor controller:**

```bash
source /home/projects/ros2_ws/install/setup.bash
ros2 launch ucsd_robocar_actuator2_pkg vesc_twist.launch.py
```

**Terminal 5 — Autonomous mission controller:**

```bash
source /home/projects/ros2_ws/install/setup.bash
ros2 run garbage_mission mission_node --ros-args \
  -p use_grabber:=true \
  -p cruise_speed:=0.32 \
  -p approach_speed:=0.24 \
  -p grab_stop_mm:=455
```

### 3. Live Camera Dashboard

Open a browser on the same network and navigate to:

```text
http://ucsdrobocar-148-04.local:5000
```

*(Or `http://<PI_IP>:5000` using `hostname -I` on the Host Pi.)*

## Challenges

**VESC Speed PID integral windup and throttle surges.** In the stock `vesc_twist_node` configuration using closed-loop `set_rpm`, low crawl speeds (`1450`–`1910` ERPM) on a sensorless brushless motor caused the wheels to stall on tight corners. While stalled for ~10 seconds, the VESC's internal Speed PID integrator wound up to maximum current and launched the car at full throttle the moment the rotor broke free. After ruling out USB disconnects and Pi under-voltage (`vcgencmd get_throttled` = `0x0`), we replaced `set_rpm` with a hard-clamped open-loop `set_duty_cycle` controller (`duty_scale: 0.12`, `max_duty_cap: 0.08`), completely eliminating stall surges and low-speed jitter.

**Calibrating open-loop duty cycle and stopping distance.** Switching from RPM to duty-cycle control initially spun the unloaded wheels too fast at `8.8%` duty, and early ground trials halted roughly `108 mm` short of the bottle. Introducing a dedicated `duty_scale` parameter (`0.12`) and tuning `grab_stop_mm` down from `555 mm` to `455 mm` alongside `cruise_speed:=0.32` and `approach_speed:=0.24` produced smooth, repeatable pickup alignment.

**Intermittent detection dropouts during visual approach.** Because YOLO detection runs at 6 FPS outdoors under varying lighting, brief single-frame dropouts during the final approach caused the vehicle to lose lock and steer off-line right before grabbing a stationary bottle. Stabilizing target lock across momentary missed frames is essential for consistent claw alignment.

**RTK GPS bridging and route recording.** Running `p1_runner` on the Host Pi while ROS 2 runs inside Docker requires explicit TCP port forwarding (`--tcp 12345`) and an active `gps_node` bridge to keep `/fix` populated. Additionally, ensuring only a single `record_path` instance runs at a time prevents accidental truncation of `garbage_route.csv`.

## Final Project Media

### Live Detection and Pickup Captures

### Final Presentation Slides

* [View slides on Google Slides](https://docs.google.com/presentation/d/1gKVNRfJh8Ovj6pmfD88cOPSe6D_nqLjwNndooeRkVkw/edit?usp=sharing)

### Demo Video

* [Watch on YouTube](Ihttps://www.youtube.com/watch?v=PAt_COVb504)

## Acknowledgements

Thank you to Professor Jack Silberman and the MAE 148 / ECE 148 teaching assistants for their guidance, hardware support, and feedback throughout the quarter.

## Contacts

* **Gabriel Carver** — Electrical and Computer Engineering | [Email](mailto:gcarver@ucsd.edu) | [GitHub](https://github.com/gjcarver21)
* **Efim Beliakov** — Mechanical and Aerospace Engineering | [Email](mailto:ebeliakov@ucsd.edu) | [GitHub](https://github.com/Forrest-Ol)
* **Forrest Olsen** — Mechanical and Aerospace Engineering | [Email](mailto:folsen@ucsd.edu) | [GitHub](https://github.com/ebeliakov)
* **Sean Ruiz** — Electrical and Computer Engineering | [Email](mailto:s4ruiz@ucsd.edu) | [GitHub](https://github.com/SeanKenRuiz)
