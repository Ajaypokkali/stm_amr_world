# LiDAR-Free Autonomous Navigation Stack (`SNK_Space`)

> **Handoff Guide:** This branch contains the ROS 2 Jazzy + Gazebo Sim development stack for **GuideBot**, a LiDAR-free Autonomous Mobile Robot (AMR) built for the **2027 STMicroelectronics Innovation Fair**. Read this top-to-bottom to understand the architecture, what has been built and fixed so far, and the exact open issues you need to tackle next.

---

## 1. Project Concept & Target Hardware

The robot navigates dynamic university hallways (modeled on Academic Block 4) **without a LiDAR** and **without streaming onboard video off the robot**.

* **Global Layer (Offboard Server):** Overhead campus CCTV cameras act as an indoor GPS, tracking the robot's pose and running global path planning (Lazy Theta\* on a 2D floorplan costmap) to send a lightweight waypoint polyline to the robot.
* **Local Layer (Onboard Robot):** Runs perception and obstacle avoidance locally at real-time rates, using a 1D 39-sector polar radar (5° per sector) designed to be **1:1 portable to pure C** on an MCU.

### Target Embedded Hardware
| Component | Role |
| :--- | :--- |
| **STM32N6570-DK** | Main compute. Neural-ART NPU runs INT8 semantic segmentation (planned: `DeepLabV3-MobileNetV2`, 3 classes: floor / person / obstacle) at ~8–15 FPS; Arm Cortex-M55 runs the 20 Hz C navigation controller. |
| **B-CAMS-IMX** | Onboard sensor module: **Sony IMX335** RGB camera (87° HFoV), **VL53L5CX** 8×8 ToF sensor, and **ISM330DLC** 6-axis IMU. |
| **ESP32-S3** | Low-level motor/safety board: wheel encoders, motor PID, Wi-Fi comms, and an independent `< 0.32 m` physical emergency stop. |

---

## 2. System Architecture & Key Files

All active simulation scripts live in `benchmarks/`. The Gazebo world and robot URDF live in `src/`.

```text
[Overhead CCTV Cameras] ──► cctv_server_v2.py (+ grid_planner.py)
                                │  fuses /odom + /imu in blind zones
                                ├──► /cctv_pose, /blind_dist, TF (map -> odom)
                                └──► /planned_route (Lazy Theta* waypoints)

[Onboard RGB Camera (/bcams/image)] ──► vision_detector.py (yolo26n.onnx + floor mask)
                                           ├──► /vision_scan (d_soft, noisy, 87° FoV)
                                           └──► /detected_persons (dist, bearing JSON)

[Onboard ToF / Ultrasonic Ring] ──► ring_to_scan.py ──► /fused_scan (d_hard, 195° FoV)

[/cctv_pose + /planned_route + /fused_scan + /vision_scan + /detected_persons]
                                │
                                ▼
                     guide_fsm_v2.py ──► rpp_controller.py ──► /cmd_vel
```

### File Breakdown (`benchmarks/`)
| File | Responsibility |
| :--- | :--- |
| `run_uni_stack.sh` | One-command launcher for Gazebo, RViz2, bridge, CCTV server, vision, ToF ring, and controller. |
| `cctv_server_v2.py` | Tracks the robot via 18 simulated CCTV cameras, fuses `/odom` + `/imu` gyro in blind zones, slews pose corrections on re-entry, publishes `/cctv_pose` and `/blind_dist`, and calls `grid_planner.py`. |
| `grid_planner.py` | 2D Lazy Theta\* global planner on `floor_map.png` with static walls, CCTV-detected barricades, and a depth-based CCTV blind-spot `coverage_layer`. |
| `ring_to_scan.py` | Converts the robot's physical ToF/ultrasonic ring into a 195° front-arc `LaserScan` on `/fused_scan` (`d_hard`). |
| `vision_detector.py` | Simulates the STM32N6 NPU. Runs `models/yolo26n.onnx` for person detection (`/detected_persons`) and projects a noisy floor-boundary scan (`/vision_scan`, `d_soft`) using CIE Lab color distance + vertical Sobel edges. |
| `guide_fsm_v2.py` | 20 Hz ROS 2 control node. Subscribes to pose, route, scans, and person tracks (~0.5 s radial velocity window) and calls `RegulatedPurePursuit`. Supports `--ros-args -p use_vision_scan:=false` for ToF-only ablations. |
| `rpp_controller.py` | Pure scalar-math Regulated Pure Pursuit + 39-sector VFH-lite polar fusion (`d_hard` vs. `d_soft`), early lane bias, and wall-escape recovery. |
| `metrics_logger.py` | Logs run metrics (time, collisions/near-misses, stall time, path length) to CSV for benchmarking. |

---

## 3. How to Run the Simulation

### Prerequisites
* Ubuntu 24.04 + **ROS 2 Jazzy** + **Gazebo Sim**
* Python packages: `numpy`, `opencv-python`, `onnxruntime`, `cv_bridge`
* Note: `run_uni_stack.sh` and some scripts currently reference `~/guide_robot_ws`. Either clone/symlink this repo to `~/guide_robot_ws` or update the paths inside `run_uni_stack.sh`.

### Launch Commands

**Terminal 1 — Clean stray processes & launch full stack:**
```bash
pkill -9 -f "cctv_server|guide_fsm|ring_to_scan|vision_detector|gz sim|rviz2|metrics_logger" || true
~/guide_robot_ws/benchmarks/run_uni_stack.sh
```

**Terminal 2 — Metrics Logger (optional, for recording benchmarks):**
```bash
source /opt/ros/jazzy/setup.bash
python3 ~/guide_robot_ws/benchmarks/metrics_logger.py
```

**Terminal 3 — Live Blind-Zone Drift Monitor (optional):**
```bash
source /opt/ros/jazzy/setup.bash
ros2 topic echo /blind_dist
```

**Sending Goals:** Use **2D Goal Pose** in RViz2, or publish a named location to `/goal_place`.  
**Visual Debugging:** Watch `/bcams/detections_image` in RViz2 — green boxes show YOLO person detections with estimated distance (`m`) and bearing (`deg`), and the **cyan line** shows the detected floor-vision boundary feeding `/vision_scan`.

---

## 4. Iterative Improvements & Bugs Fixed So Far

1. **Stress World Setup:** Built a 13-actor stress world in Gazebo with moving NPCs, standing/chatting groups, and unmapped enlarged obstacles (Classroom 5 box, `stress_box_north`, `stress_box_west`). Intentionally kept `floor_map.png` un-updated so the global planner is blind to these boxes and the onboard stack must dodge them live.
2. **Split `d_hard` vs. `d_soft` Polar Fusion (`rpp_controller.py`):**
   * *Problem:* Relying only on short-range ToF caused late swerves at large boxes; letting noisy camera data trigger stops caused phantom braking.
   * *Fix:* Separated `/fused_scan` (`d_hard`, owns the `0.32 m` hard barrier stop and `ESCAPE_WALL`) from `/vision_scan` (`d_soft`, owns early VFH repulsion, smooth speed caps down to `0.45 * v_max`, and early lane commitment).
3. **Fixed Silent Pedestrian-Logic Bug (`vision_detector.py` → `guide_fsm_v2.py`):**
   * *Problem:* `vision_detector.py` published `bearing_rad` with no `dist`, while `guide_fsm_v2.py` read `p.get("dist", 9.9)` — so pedestrian logic never actually fired, and the robot deadlocked at chatting groups.
   * *Fix:* Added ground-plane foot-pixel distance projection in `vision_detector.py` and replaced the blanket `1.3 m` polite stop in `guide_fsm_v2.py` with a ~0.5 s radial velocity tracker (`DODGE_STATIC`, `DODGE_ONCOMING`, `OVERTAKE`, `TAIL`).
4. **Injected Realistic NPU Noise & Tightened Floor Mask (`vision_detector.py`):**
   * *Problem:* Initial HSV floor mask was too loose — the cyan boundary floated above gray wall seams and missed tan boxes.
   * *Fix:* Switched to an auto-calibrating CIE Lab floor distance (`lab_dist < 18.0`) + Sobel vertical edge seam (`grad_y > 18`), while injecting realistic STM32N6 INT8 noise (`±2.5 px` jitter, `5%` sector dropouts, `±12%` range noise beyond `2.5 m`).
5. **Localization Upgrade (`cctv_server_v2.py` & `grid_planner.py`):**
   * *Problem:* `cctv_server_v2.py` ignored `/imu` and relied purely on wheel-slip `/odom` yaw in CCTV blind zones (causing major drift in Open Hall), and snapped pose abruptly on CCTV re-entry.
   * *Fix:* Added `/imu` gyro yaw integration with incremental `/odom` displacement, added slew-rate limiting on CCTV re-acquisition (max `0.12 m` and `4°` per 20 Hz tick), published `/blind_dist`, and upgraded `coverage_layer` in `grid_planner.py` to a `cv2.distanceTransform` depth cost so the planner avoids long blind stretches.

---

## 5. Present Problems That Still Need to Be Fixed

These are the exact failure modes currently observed in Gazebo and the unfinished pieces of the stack:

### A. Local Decision-Making & Obstacle Avoidance (High Priority)
1. **Narrow-Gap Squeezing Around Standing Crowds:** `_pick_dodge_sign()` in `guide_fsm_v2.py` chooses left/right primarily from the person's bearing rather than measuring actual passable corridor width on each side. Near the 3 chatting NPCs, it sometimes forces the robot into a tight gap between the people and the wall instead of taking the wide open lane.
2. **Indecisive Ping-Ponging Near Boxes + Crossing NPCs:** Near large unmapped boxes, if the robot leans left and an NPC briefly crosses that gap, `ped_offset` flips sign and fights `_lane_bias`, causing left-right-left hesitation/oscillation. Needs proper gap-width scoring (passable valley finder in the 39-sector histogram) and stronger temporal commitment / hysteresis.
3. **Inconsistent Early Box Detection:** Depending on lighting/angle, the Lab floor-color heuristic in `vision_detector.py` still occasionally reacts late to tan boxes that sit close to the floor's color value. (Long-term on hardware, INT8 DeepLabV3 segmentation replaces this color heuristic; in sim, verify `/vision_scan` reliably detects all benchmark boxes.)

### B. Localization & Blind-Zone Robustness
4. **Open Hall Residual Drift:** Even with `/imu` gyro fusion, Open Hall has no CCTV coverage and no parallel corridor walls, so multi-run blind dead-reckoning still accumulates position drift. Planned fixes:
   * Wire `/blind_dist` into `guide_fsm_v2.py` + `rpp_controller.py` to enable **gated side-ToF corridor centering** (active only when `1.6 m < d_left + d_right < 4.2 m`, auto-disabled in Open Hall).
   * Implement **`LOST` safety mode** when `/blind_dist` exceeds a threshold (cap speed, refuse to report false map blockages).
   * Add **AprilTag `16h5` pose-reset anchors** in Open Hall / blind-zone exits for `< 5 cm` visual resets without extra CCTV cameras.
5. **Sensor & Latency Realism:** Inject realistic wheel-odom slip, gyro bias, and 150–300 ms CCTV delay in sim so we don't overtune to clean Gazebo physics.

### C. Global-Local Loop & Hardware Prep
6. **Two-Tier `/onboard_blocked` Reroute Loop:** Not wired yet. When a corridor is completely blocked inside a CCTV blind spot, the robot should verify blockage (2 s check + lateral peek + pose-confidence gate) and notify `cctv_server_v2.py` to stamp a temporary obstacle and replan.
7. **STM32N6 & ESP32-S3 Prep:**
   * Benchmark `256×256` INT8 `DeepLabV3-MobileNetV2` on **ST Edge AI Model Bench** (`STM32N6570-DK` target) to lock in FPS and SRAM before the physical board arrives.
   * Port the frozen control loop to standalone `.c/.h` files and verify against logged Gazebo streams.

---

## 6. Current Team Split (Next 2 Weeks)

To eliminate brittle `if/else` behavior without risking the competition timeline, we are running two parallel tracks behind the same frozen sensor/action interface (`39-sector d_soft/d_hard + is_person[39] + goal -> (v, w)` behind the `0.32 m` hard stop):

* **Track 1 (Your Focus — Rule-Based Stack + Shared Infrastructure):**
  * **Days 1–5:** Fix narrow-gap squeezing (valley/gap-width scoring instead of bearing-only dodge) and box/NPC ping-ponging in `rpp_controller.py` / `guide_fsm_v2.py`, and verify `/vision_scan` on all benchmark boxes.
  * **Days 6–14:** Wire `/blind_dist` (gated side-ToF centering + `LOST` mode), build the `/onboard_blocked` reroute loop, run the ST Edge AI Model Bench check, and prep ESP32-S3 motor/hard-stop firmware.
* **Track 2 (Sainidhi — 14-Day Time-Boxed RL Experiment):**
  * Build a fast 2D vectorized Gymnasium environment (`corridor_env.py`) matching our exact 39-sector polar format, train a PPO policy with 4-frame stacking, and benchmark it against Track 1 in Gazebo on Day 12–14. Whichever controller wins on the frozen metrics with zero added collisions/deadlocks goes on the robot.
