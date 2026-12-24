# stm_amr_world

Gazebo world of one floor of AB4 for the STM AMR project, built from the portrait walkthrough video.
Tested on **ROS 2 Jazzy + Gazebo Harmonic**.

![top view](docs/top_view.png)

## Run it

Needs **Ubuntu 24.04** (native or WSL2) with **ROS 2 Jazzy**.

**1. Install and build (once)**

```bash
sudo apt install -y git python3-colcon-common-extensions ros-jazzy-ros-gz ros-jazzy-rqt-image-view ros-jazzy-teleop-twist-keyboard
source /opt/ros/jazzy/setup.bash
mkdir -p ~/guide_robot_ws/src && cd ~/guide_robot_ws/src
git clone https://github.com/Ajaypokkali/stm_amr_world.git
cd ~/guide_robot_ws && colcon build --packages-select stm_amr_world
```

**2. Run (every time)**

```bash
source /opt/ros/jazzy/setup.bash
source ~/guide_robot_ws/install/setup.bash
ros2 run stm_amr_world drive
```

This one command starts Gazebo, spawns the robot and opens a CCTV window. `Ctrl+C` closes everything.
Use `ros2 run stm_amr_world drive 5` to open cam_5 instead of cam_2.

**3. Drive**

Easiest: the **Drive the robot** panel on the right side of Gazebo. One click keeps the robot moving until you press **Stop**.

Or click the terminal and use the keyboard:

| Key | Action |
|---|---|
| `i` / `,` | forward / back |
| `j` / `l` | turn left / right |
| `k`, or any other key | stop |

Arrow keys and WASD do not drive it in the terminal: they count as "any other key", so they stop the robot.

### Other commands

```bash
ros2 launch stm_amr_world world.launch.py                  # world and robot only
ros2 launch stm_amr_world world.launch.py headless:=true   # no Gazebo window
ros2 launch stm_amr_world world.launch.py robot:=false     # no robot
ros2 run rqt_image_view rqt_image_view /cctv/cam_3/image   # watch another camera
gz sim -r worlds/world_university.sdf                      # just the world, no ROS
```

Keep `labels/` and `meshes/` beside the `.sdf`: they hold the sign images and the walking person.

### If something goes wrong

| Problem | Fix |
|---|---|
| `Package 'stm_amr_world' not found` | Run `source ~/guide_robot_ws/install/setup.bash` in that terminal |
| Gazebo is black or crashes (common on WSL) | `export LIBGL_ALWAYS_SOFTWARE=1`, then run again |
| "Gazebo stalled while starting, trying again" | Wait; it restarts by itself |
| Robot stuck against a wall | Drive back for a second, then turn |

## CCTVs

18 ceiling cameras: `/cctv/cam_N/image` and `/cctv/cam_N/camera_info`, 10 Hz, 800 px wide. Cameras 14 to 18 watch the lifts.

| cam | Covers | x | y | z | roll | pitch | yaw |
|---|---|---|---|---|---|---|---|
| 1 | Rest room hall | -33.70 | 6.20 | 2.85 | 0 | 0.571 | -0.785 |
| 2 | Link corridor (robot spawn) | -25.00 | 2.00 | 2.85 | 0 | 0.531 | 0.000 |
| 3 | Corner of A and C, corridor A start | -8.00 | 2.00 | 2.85 | 0 | 0.528 | 0.000 |
| 4 | Corridor A, middle | 10.00 | 2.00 | 2.85 | 0 | 0.528 | 0.000 |
| 5 | Corridor A end, west lobby lifts | 28.00 | 2.00 | 2.85 | 0 | 0.525 | 0.000 |
| 6 | West lobby, along the courtyard | 39.60 | 3.00 | 2.85 | 0 | 0.359 | -1.571 |
| 7 | West lobby, locker side | 49.40 | -18.40 | 2.85 | 0 | 0.553 | 2.897 |
| 8 | Corridor B and the bend | 36.50 | -17.00 | 2.85 | 0 | 0.525 | 3.142 |
| 9 | Corridor C | 14.86 | -17.13 | 2.85 | 0 | 0.528 | 2.374 |
| 10 | Second wing, terrace | -25.97 | 0.35 | 2.85 | 0 | 0.535 | -1.745 |
| 11 | Second wing, glass and open hall | -28.75 | -15.41 | 2.85 | 0 | 0.531 | -1.745 |
| 12 | Second wing, middle | -31.70 | -32.15 | 2.85 | 0 | 0.528 | -1.745 |
| 13 | Second wing, faculty cabins | -34.83 | -49.88 | 2.85 | 0 | 0.523 | -1.745 |
| 14 | Lifts 1-2 | 7.20 | 9.70 | 2.85 | 0 | 0.716 | -2.356 |
| 15 | Lifts 7-8 | -34.65 | -4.52 | 2.85 | 0 | 0.716 | -0.960 |
| 16 | Lifts 9-10 | -42.01 | -46.28 | 2.85 | 0 | 0.716 | 0.611 |
| 17 | Lift 11, end of the wing | -40.70 | -69.35 | 2.85 | 0 | 0.700 | 2.356 |
| 18 | Lifts 5-6, back of the west block | 43.60 | -15.40 | 2.85 | 0 | 0.705 | 0.908 |

Metres and radians. Together they see about 91% of the corridor and lobby floor; about 8% is seen by two cameras.
A camera only renders while something is subscribed to it, so unused cameras cost nothing.
Far from a camera the robot's marker is only a few pixels tall. Colour detection may still work there; test ArUco range before relying on it.

![coverage](docs/cctv_coverage.png)

Rerun `python3 scripts/check_coverage.py` after moving a camera.

## Robot

`guide_bot` (copied from `corridor.sdf`, with speed limits added: 1 m/s and 2 rad/s, because a 5 m/s command flipped it over) spawns at **x=-20, y=2, yaw=0**, in view of cam_2 with a clear corridor ahead.
Turn it off with `robot:=false`, or move it with `x:= y:= yaw:=`.

## Glass

Two places: the glazed screen in the second wing, and one pane across a terrace opening off the link corridor.
Only the panes have visibility flag 2, so each simulated sensor can treat glass differently:

```xml
<!-- ToF that sees THROUGH glass: ignore flag 2 -->
<lidar> ... <visibility_mask>4294967293</visibility_mask></lidar>
<!-- Ultrasonic that DETECTS glass: leave the mask out -->
```

Tested 1 m from the screen: ultrasonic read 0.96 to 1.03 m on every ray; ToF read past the glass and hit only the metal frame.
Real ToF on glass is messier (partial and angled returns), so treat this as the worst case.

## People

Four walkers: laps of the courtyard ring, link corridor to corridor A, length of the second wing, and around the west lobby lifts.
Gazebo actors have no collision, so the robot can pass through them. Use distance to judge a hit, not contact.
Paths are the `walker(...)` lines in the generator.

## Using it with sim_bringup_pkg

Easiest: put this package next to it in `~/guide_robot_ws/src/` and launch this one.
If you copy the world into `sim_bringup_pkg` instead, copy `worlds/labels/` and `worlds/meshes/` too, and add both to `data_files` in `setup.py`.
CCTV topics changed from `/cctv_1/image` to `/cctv/cam_1/image`.

## Objects

Plants, chairs, tables, cartons and trolleys stand along the walls. A few things are left in the way on purpose, so the robot has to go around them: two cones (corridor B), a carton (corridor C), a trolley (west side of the ring) and a wet-floor sign (second wing, near the washroom).
They are fixed in place, and are added for testing, not copied from the video. Move or delete them in the `everyday objects` block of the generator.

## Lifts

Lifts are the way on and off the floor, so they are real openings: 11 of them.

| Lifts | Where | Video |
|---|---|---|
| 1, 2 | Lobby off corridor A | |
| 3, 4 | West block, front | 1:14 |
| 5, 6 | West block, back | 1:42 |
| 7, 8 | Second wing, first lobby, far wall | 3:20 |
| 9, 10 | Second wing, middle lobby, near wall | 4:06 |
| 11 | End of the second wing: a single lift on the back wall, beside the stairs | 4:36 |

Odd-numbered lifts are open, with a 1.7 m cabin the robot can drive into (1.2 m door). Even-numbered ones are closed.
Stairs are not modelled; a STAIRS sign marks where they are.

## What is real and what is estimated

- **Shape:** AB4's outline on the map, matched to the turns in the portrait video. A four-sided ring around the courtyard, plus the long second wing.
- **Read off signs in the video:** Advanced Networks Laboratory, Digital System Design Laboratory, room 413, Faculty Cabin (two), Gents Rest Room.
- **Washroom in the second wing:** the tiled opening at 4:11, just before the faculty cabins. No sign is readable in the video, so it does not say gents or ladies.
- **Guessed:** every other room name and all lift numbers.
- **Estimated:** all lengths, from the satellite view and walking time.
- **Corridors are 4 m wide on purpose**, so three people and the robot fit side by side.
- **Rooms are doors and labels only.** Doors are closed and there is nothing behind them.
- The terrace test pane and the CCTV positions are added, not from the video. The ceiling is left out so you can see in from above.

## How it was made

1. **Watch the video and note every turn,** with what is on the left and right.
2. **Check the shape on a map.** The video alone made the ring look like a triangle; the satellite view showed four sides.
3. **Describe each corridor in its own coordinates:** `(s, d)` = metres along it, metres to its left. In `scripts/generate_world.py`:
   ```python
   C = Frame(LA - LB, -DEPTH, 180 - SLANT)     # start x, y and heading in degrees
   door(C, 3.5, W, -90, 'CLASSROOM 4')         # 3.5 m along, on the left wall
   ```
4. **Turn it into SDF.** Every wall is a `<box>` with a `<collision>` (what the robot bumps into) and a `<visual>` (what cameras see).
5. **Bridge to ROS 2.** `config/bridge.yaml` maps Gazebo topics to ROS topics.

### Changing something

Edit `scripts/generate_world.py`, not the `.sdf`, then:

```bash
pip install matplotlib numpy
python3 scripts/generate_world.py
gz sdf -k worlds/world_university.sdf      # should print "Valid."
```

Rename a room: change its `door(...)` line. Change corridor width: edit `W`. Change the overall shape: edit `LINK`, `LA`, `DEPTH`, `SLANT` and `LE`. Move a CCTV: edit its `cctv(...)` line. The bridge file is regenerated too.

## Credits

`worlds/meshes/walk.dae` comes from [gazebo-classic](https://github.com/gazebosim/gazebo-classic) (Apache 2.0).
