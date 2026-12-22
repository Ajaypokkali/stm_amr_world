# stm_amr_world

Gazebo world of our college floor for the STM AMR project, built from the portrait walkthrough video.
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

13 ceiling cameras: `/cctv/cam_N/image` and `/cctv/cam_N/camera_info`, 10 Hz, 800 px wide, pitched down 30 to 33 degrees.

| cam | Covers | x | y | z | roll | pitch | yaw |
|---|---|---|---|---|---|---|---|
| 1 | Rest room hall | -29.70 | 4.70 | 2.85 | 0 | 0.582 | -0.908 |
| 2 | Link corridor, terrace side (robot spawn) | -22.00 | 1.40 | 2.85 | 0 | 0.528 | 0.000 |
| 3 | Corridor A, first half | -4.00 | 1.40 | 2.85 | 0 | 0.528 | 0.000 |
| 4 | Corridor A, second half | 14.00 | 1.40 | 2.85 | 0 | 0.528 | 0.000 |
| 5 | Corner lobby: lifts, labs | 33.40 | 2.50 | 2.85 | 0 | 0.563 | -0.663 |
| 6 | Corridor B, first half | 34.46 | -2.00 | 2.85 | 0 | 0.530 | -2.094 |
| 7 | Corridor B, second half, blind corner at Lab 5 | 25.71 | -17.15 | 2.85 | 0 | 0.530 | -2.094 |
| 8 | Corridor C, first half | 16.54 | -31.44 | 2.85 | 0 | 0.531 | 2.094 |
| 9 | Corridor C, second half | 8.04 | -16.72 | 2.85 | 0 | 0.535 | 2.094 |
| 10 | Second wing, terrace side | -20.96 | -1.13 | 2.85 | 0 | 0.535 | -1.047 |
| 11 | Second wing, glass screen and open hall | -12.96 | -14.99 | 2.85 | 0 | 0.535 | -1.047 |
| 12 | Second wing, middle lifts | -4.96 | -28.85 | 2.85 | 0 | 0.535 | -1.047 |
| 13 | Second wing, faculty cabins | 3.04 | -42.70 | 2.85 | 0 | 0.545 | -1.047 |

Metres and radians. Together they see about 93% of the corridor and lobby floor; about 1% is seen by two cameras.
The bridge is lazy and Gazebo only renders a camera someone is subscribed to, so unused cameras cost nothing.
Far away the robot gets small: at 11 m its 25 cm marker is about 25 px wide but only 4 to 5 px tall. Colour blobs still work there; test ArUco range before relying on it.

![coverage](docs/cctv_coverage.png)

Rerun `python3 scripts/check_coverage.py` after moving a camera. For a handover zone, move a camera back 1.5 to 2 m so it overlaps the previous one.

## Robot

`guide_bot` (copied unchanged from `corridor.sdf`) spawns at **x=-18, y=1.4, yaw=0**, in view of cam_2 with 18 m of clear corridor ahead.
Turn it off with `robot:=false`, or move it with `x:= y:= yaw:=`.

## Glass

Two places: the glazed screen in the second wing, and one pane across a terrace opening at x=-7.5 to -3.5.
Only the panes have visibility flag 2, so each simulated sensor can treat glass differently:

```xml
<!-- ToF that sees THROUGH glass: ignore flag 2 -->
<lidar> ... <visibility_mask>4294967293</visibility_mask></lidar>
<!-- Ultrasonic that DETECTS glass: leave the mask out -->
```

Tested 1 m from the screen: ultrasonic read 0.96 to 1.03 m on every ray; ToF read past the glass and hit only the metal frame.
Real ToF on glass is messier (partial and angled returns), so treat this as the worst case.

## People

Four walkers: laps of the courtyard, link corridor to corridor A, length of the second wing, and around the corner lobby lifts.
Gazebo actors have no collision, so the robot can pass through them. Use distance to judge a hit, not contact.
Paths are the `walker(...)` lines in the generator.

## Using it with sim_bringup_pkg

Easiest: put this package next to it in `~/guide_robot_ws/src/` and launch this one.
If you copy the world into `sim_bringup_pkg` instead, copy `worlds/labels/` and `worlds/meshes/` too, and add both to `data_files` in `setup.py`.
CCTV topics changed from `/cctv_1/image` to `/cctv/cam_1/image`.

## What is real and what is estimated

- **Read off signs in the video:** Advanced Networks Laboratory, Digital System Design Laboratory, room 413, Faculty Cabin (two), Gents Rest Room.
- **Guessed:** every other room name (`LAB 2`, `CLASSROOM 7`...). Their signs were unreadable or absent.
- **Estimated:** all dimensions. Corridor width is 2.8 m, ceiling 3.0 m, and the courtyard side is 34 m, judged from floor tiles and walking time. Corner angles are taken as 60 degrees.
- **Not in the video:** room interiors and depths, and the CCTV positions.
- **Glass:** the screen in the second wing is based on the partition at 3:27 to 3:36. The terrace pane is added for testing.
- The ceiling is left out so you can see in from above.
- Doors are left open so the robot can enter rooms.

## How it was made

1. **Watch the video and note every turn.** For each corridor, write down what is on the left and right, in order, with timestamps.
2. **Find the shape.** At 2:45 two corridors are visible from one spot, meeting at a sharp corner, so the courtyard is a triangle and not a rectangle.
3. **Estimate lengths.** Seconds walked x about 1.3 m/s, cross-checked against floor tiles.
4. **Describe each corridor in its own coordinates.** `(s, d)` = metres along the corridor, metres to its left. In `scripts/generate_world.py`:
   ```python
   A = Frame(0, 0, 0)        # origin x, y and heading in degrees
   room(A, 7, 14, +1, 7.5, [9], 'ADVANCED NETWORKS LAB')
   #    corridor, from, to, left side, depth, door positions, label
   ```
5. **Turn it into SDF.** Every wall is a `<box>` with a `<collision>` (what the robot bumps into) and a `<visual>` (what cameras and GPU lidar see).
6. **Add plugins.** `Physics`, `Sensors` (needed for cameras and lidar), `SceneBroadcaster` (needed for the GUI), `UserCommands` (needed to spawn robots).
7. **Bridge to ROS 2.** `config/bridge.yaml` maps Gazebo topics to ROS topics.

### Changing something

Edit `scripts/generate_world.py`, not the `.sdf`, then:

```bash
pip install matplotlib numpy
python3 scripts/generate_world.py
gz sdf -k worlds/world_university.sdf      # should print "Valid."
```

Rename a room: change its label text. Fix a length: change its `from`/`to` numbers. Move a CCTV: edit its `cctv(...)` line. The bridge file is regenerated too.

## Credits

`worlds/meshes/walk.dae` comes from [gazebo-classic](https://github.com/gazebosim/gazebo-classic) (Apache 2.0).
