# Hospital Corridor Cleaning Robot

An **autonomous ESP32 mecanum robot** that maps a hospital corridor with a rotating ultrasonic
sensor, cleans it in back-and-forth strips with **side brushes and a vacuum**, steers around people
and equipment, and finishes with a **disinfectant mist** cycle.

> Robotic Technology and Applications (ETE436TC3) · Department of Engineering Technology,
> Faculty of Technology, University of Jaffna
> Team: R. Dheeban, H.P.K.K. Herath, M.I.M. Farvis, S. Sathooth, M.M.M. Rihab, T.M. Nawoda Yohan

<p align="center"><img src="images/robot_prototype.jpeg" width="380" alt="Robot prototype"></p>

## The problem

Hospital corridors are long, busy and full of germs. Cleaning them by hand takes a lot of staff time
and some areas get missed. This robot cleans and sanitises the corridor on its own, so staff can focus
on patients.

## How it works

![Subsystems](images/subsystems.png)

| Layer | What it does |
|---|---|
| **Perception** | HC-SR04 on a 28BYJ-48 stepper turns 360° (72 readings, every 5°). MPU-6050 gyro for heading |
| **Navigation** | Occupancy grid (100 × 100 cells, 5 cm each), boustrophedon coverage path, A* detours, VFH obstacle avoidance |
| **Motion** | 4 mecanum wheels, 2 × L298N, wheel encoders (160 ticks/rev), PI speed control per wheel, PID heading hold |
| **Cleaning** | 2 side brushes (L9110S) + vacuum blower (IRLZ44N MOSFET) |
| **Sanitation** | 1.7 MHz piezo mist maker on a relay, only when the robot is stopped |

![Block diagram](images/block_diagram.png)

### Two controllers

- **Arduino Nano – navigation brain** ([`nano_scanner.ino`](firmware/nano_scanner/nano_scanner.ino)):
  turns the ultrasonic sensor, sends the 72 readings to the ESP32, runs the **Vector Field Histogram**
  and sends a navigation command. Between scans it watches the front.
- **ESP32 – main controller** ([`esp32_main.ino`](firmware/esp32_main/esp32_main.ino)): FreeRTOS tasks
  for safety stop, motion, navigation, mapping, cleaning, mist, battery and telemetry, all run by one
  state machine.

### Navigation commands

| Command | Action |
|---|---|
| `8` | Forward |
| `0` | Stop |
| `6` | Right strafe |
| `4` | Left strafe |
| `9` | Rotate right |
| `7` | Rotate left |

The same commands work from the Serial Monitor for manual driving.

### State machine

`INIT → SCAN_ROOM → PLAN_PATH → CLEANING → SANITIZE → RETURN_DOCK → DOCKED`
with `OBSTACLE_STOP → AVOID → REPLAN` when something is too close, and `RETURN_DOCK` when the battery
is low or the dust bin is full.

### FreeRTOS tasks

| Task | Core | Priority | Period |
|---|---|---|---|
| SafetyMonitor | 1 | 10 | 20 ms |
| MotionControl | 1 | 8 | 50 ms |
| Navigate | 1 | 6 | 100 ms |
| Scan (Nano link) | 0 | 6 | 10 ms |
| MapUpdate | 0 | 4 | 250 ms |
| Cleaning | 0 | 3 | 200 ms |
| Sanitize | 0 | 2 | event |
| PowerMonitor | 0 | 2 | 5 s |
| Telemetry | 0 | 1 | 1 s |

### Dust collection

![Dust collection layout](images/dust_collection_layout.png)

Brushes sweep dirt inward → inlet → blower suction → HEPA pre-filter → sealed bin.
Vacuum runs at 100 % while cleaning a strip and 60 % while moving between strips (quieter).

## Wiring (ESP32)

| Part | Pins |
|---|---|
| Motors FL / FR / RL / RR (L298N IN pins) | 25-26 / 27-14 / 2-15 / 18-19 |
| Wheel encoders | 34, 35, 36, 39 |
| Side brushes (L9110S) | 13 (left), 4 (right) |
| Vacuum MOSFET gate | 23 |
| Mist relay | 5 |
| Battery divider (100k / 33k) | 32 |
| Bin-full IR sensor | 33 |
| MPU-6050 | SDA 21, SCL 22 |
| Nano link | RX 16 (via 1k/2k divider), TX 17 |
| Start button | 0 (BOOT) |

**Nano:** ULN2003 IN1-IN4 → D8-D11, HC-SR04 TRIG D3 / ECHO D2, home sensor D4, link to ESP32 on D6 (RX) / D7 (TX).

Power: 2 × 18650 (2S, 7.4 V) with a 2S BMS.

## Getting started

1. **ESP32:** Arduino IDE with the ESP32 board package **3.x**, board "ESP32 Dev Module". No extra libraries.
   Open `firmware/esp32_main/esp32_main.ino` and upload.
2. **Nano:** open `firmware/nano_scanner/nano_scanner.ino`, board "Arduino Nano", upload.
3. Put the robot at its start (dock) point, open the Serial Monitor (115200) and press **BOOT** or send `a`.
4. Tune `WHEEL_DIAM_CM`, `HALF_TRACK_CM`, `HALF_BASE_CM` and the PID values for your chassis.

> Status: the firmware is built from the design and code parts in the project proposal. It has not been
> fully tested on the robot yet — motor directions, PID gains and the VFH threshold need tuning on the
> real hardware.

## Files

| File | What it is |
|---|---|
| `firmware/esp32_main/esp32_main.ino` | ESP32 main controller |
| `firmware/nano_scanner/nano_scanner.ino` | Nano scanner + VFH |
| [`docs/Hospital_Cleaning_Robot_Proposal.pdf`](docs/Hospital_Cleaning_Robot_Proposal.pdf) | Full project proposal: design, algorithms, challenges, roadmap |
| `images/` | Robot photo and diagrams |

## Tech stack

ESP32 · Arduino Nano · Arduino C++ · FreeRTOS · Mecanum kinematics · Occupancy grid · A* · VFH

## Author

**Nawod Yohan** · Electronics & Automation
[LinkedIn](https://www.linkedin.com/in/nawod-yohan-mihiranga) · [Instagram](https://www.instagram.com/nawod.yohan/)
