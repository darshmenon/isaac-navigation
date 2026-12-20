# isaac-navigation

### Robot navigation in Isaac Sim 4.5 and MuJoCo · Nav2 · A* paths · realistic rooms

Two ways to get a small wheeled robot to drive to goals in a cluttered room, kept side by side:

- **Isaac Sim**: scripted Jetbot scenes that plan A* paths over the known obstacle grid (no Nav2).
- **MuJoCo + Nav2**: the real Nav2 stack (ROS 2 Humble) driving a simulated two-wheeled robot, on the CPU only.

Both use the same room and the same three goals, so the results can be compared. Ideas come from my [rosnav](https://github.com/darshmenon/rosnav) project.

<details>
<summary><b>Contents</b></summary>

- [1. Status](#1-status)
- [2. Install](#2-install)
- [3. Run it](#3-run-it): [Nav2 in MuJoCo](#31-nav2-in-mujoco), [Jetbot scenes in Isaac](#32-jetbot-scenes-in-isaac), [map view and furnished room](#33-map-view-and-furnished-room)
- [4. Results, read honestly](#4-results-read-honestly)
- [5. Limits and not done yet](#5-limits-and-not-done-yet)
- [6. Assets and licences](#6-assets-and-licences)
- [7. Structure](#7-structure)

</details>

---

<p align="center"><img src="docs/nav2_furnished_room.gif" alt="Nav2 driving a small robot to three goals in a furnished room, replayed from a pose log" width="70%"/></p>
<p align="center"><sub>Nav2 driving the robot to three goals in MuJoCo, replayed in a furnished room. Faster than real time; the green discs are the goals.</sub></p>

<p align="center"><img src="docs/nav2_map_view.gif" alt="Map view of the same run: walls, the driven trail and three goals turning green" width="50%"/></p>
<p align="center"><sub>The same run on the map. The blue line is where the robot drove, not the planned path.</sub></p>

## 1. Status

| Part | State |
|---|---|
| Nav2 in MuJoCo | Works: 3 of 3 goals in the best runs. Tuning-dependent, see section 4. |
| Map view of a run | Works. Draws the map, the driven trail and the goals from a pose log. |
| Furnished room render | Works. Furniture and a textured floor replace the plain boxes in the video only. |
| Jetbot A* navigation in Isaac | Reached all 3 goals in an earlier run. The robot is small in the frame; the newer view has not been re-run in full. |
| Jetbot fleet in Isaac | Written, no finished result. |
| Nav2 through Isaac's ROS 2 bridge | Not tried. |
| Moving obstacles with Nav2 | Written, does not work yet. |

## 2. Install

- Isaac part: Isaac Sim 4.5 (pip), one RTX GPU. Run the scripts with the Isaac Sim python.
- Nav2 part: ROS 2 Humble with `nav2_bringup`, plus `pip install mujoco numpy matplotlib pillow trimesh` and `ffmpeg`. No GPU needed; set `MUJOCO_GL=osmesa`.

## 3. Run it

### 3.1 Nav2 in MuJoCo

```bash
cd nav2_mujoco
./run_demo.sh RUN --frames    # builds the room and map, starts the bridge and Nav2, sends 3 goals
                              # writes room.xml, map.pgm, poses.csv, goals_result.json and a video into RUN
DYNAMIC=1 ./run_demo.sh RUN   # the two patrolling boxes (does not work yet)
```

`bridge.py` is a small ROS node: it publishes the clock, odometry, transforms and a laser scan from MuJoCo and takes velocity commands. `send_goals.py` sends the three goals. The settings are in `nav2_params.yaml`.

### 3.2 Jetbot scenes in Isaac

```bash
python isaac/jetbot_planned_nav.py --out out      # A* path to three goals
python isaac/jetbot_fleet_nav.py --out out        # three Jetbots at once
HERO_LOOK=room python isaac/jetbot_planned_nav.py --out out   # inside NVIDIA's room
```

`HERO_LOOK` picks the look: unset (Isaac's grid floor), `1`, `dark`, `outdoor`, or `room`, `warehouse`, `office` (indoor environments loaded at run time from NVIDIA's asset server). Only `room` has been checked so far.

### 3.3 Map view and furnished room

```bash
python3 nav2_mujoco/topdown_render.py RUN map_view.mp4     # occupancy map, robot, driven trail, goals
python3 nav2_mujoco/dress_room.py RUN                      # writes RUN/room_real.xml (furniture, floor, robot body)
MUJOCO_GL=osmesa python3 nav2_mujoco/replay_render.py --model RUN/room_real.xml --poses RUN/poses.csv --out OUT
```

The map view shows where the robot drove, not the path the planner chose. The furnished room is visual only: Nav2 and the laser scan still see plain boxes of the same footprint, so the same pose log replays on it.

### 3.4 Nav2, SLAM and visual odometry with Isaac's ROS 2 bridge (written, not run yet)

`isaac_ros2/` holds code for a Jetbot in Isaac Sim that publishes its own sensors over ROS 2: an RTX 2D lidar scan, an RGB-D camera, wheel odometry, the transform tree and the clock; it takes `cmd_vel` back. Around it:

| File | What it does |
|---|---|
| `nav_ros2_scene.py` | The Isaac scene and the ROS 2 bridge graph (scan, RGB-D, odometry, tf, clock, `cmd_vel`) |
| `run_nav_test.sh` | Starts SLAM Toolbox, Nav2, RTAB-Map and the visual odometry, then drives a 6 m loop of about 25 m |
| `send_route.py`, `make_nav2_params.py`, `slam_params.yaml` | Route goals and settings for Nav2 and SLAM |
| `vo_orb.py` | Visual odometry from the RGB-D images (ORB features and PnP) |
| `detect_cube.py` | Colour-based cube detection on the image (checked on a synthetic image only) |

**Status: none of this has run against Isaac yet.** Run it with ROS 2 Humble sourced and `RMW_IMPLEMENTATION=rmw_fastrtps_cpp`; results will be added here when it has.

## 4. Results, read honestly

One room, one robot, three goals, one run per row.

| Run | Goals reached (of 3) | Note |
|---|---|---|
| Default settings, tight inflation | 1 | Two goals failed ("plan of zero length", "failed to make progress"); the CPU was also busy |
| Looser inflation, CPU free | 3 (33.7, 58.3 and 75.3 simulated s) | |
| Same, with the video drawn live | 1 | Drawing frames slowed the simulation and broke Nav2's timing, so the video is now replayed from a pose log |
| Replayed video run | 3 (32.5, 57.7 and 75.1 simulated s) | the run in `media/` |
| Two patrolling boxes | 1, then 0 | Written, not working: the robot ended up at the wall next to a moving box |

Media in `media/`: `nav2_furnished_room.mp4` (the replayed run in the furnished room, 43 s), `nav2_topdown_map.mp4` (map view of the same run) and `nav2_mujoco_short.mp4` (the plain room). All are faster than real time and show the green goal discs.

### TidyBot: Nav2 to the table, then a scripted arm pick and place (MuJoCo)

<p align="center"><img src="docs/tidybot_nav2_pick_place.gif" alt="TidyBot base drives around a crate with Nav2, stops on the green mark, and the arm picks a red cube and places it on a table in MuJoCo" width="70%"/></p>

One saved run (`tidybot_nav2/`). Nav2 planned around a crate and the base reached its goal in 26.5 simulated seconds, stopping about 8 cm from the goal point. The arm then picked the cube and set it down at (0.992, 0.219), inside the 6 cm tolerance. Read it with care:

- After Nav2 stops, the bridge eases the base to the exact pick pose in 1.5 s. Without that trim the cube was not grasped, so the base trim is not Nav2.
- The base takes forward speed and turn rate, so Nav2 treats the holonomic base like a differential drive.
- The lidar is simulated and the odometry is the true simulator pose. The arm is a scripted inverse kinematics routine, with no learned policy.
- This is one clean run after many reruns, not a statistical sample. The default DWB local planner stalled, so it uses Regulated Pure Pursuit.

How far to trust it:

- Odometry is the simulator's true pose, and there is no localisation (the map to odom link is fixed).
- The Nav2 settings start from Humble's defaults, with a smaller robot radius, lower obstacle inflation, a longer progress allowance and a larger local window. They were tuned on this room, so they will not transfer as they are.
- The Isaac scenes are scripted: the A* planner knows the whole obstacle grid, so they say nothing about how Nav2 would do there.

## 5. Limits and not done yet

- Nav2 against Isaac's own ROS 2 bridge has not been tried.
- The moving-obstacle variant (`DYNAMIC=1`) does not work yet.
- The full-length Isaac runs inside the room are not done; only a short check of the room look.
- The robot body in the furnished render is a scaled stand-in; the simulated robot is the small 0.3 m one.
- Only the replayed video run reached 3 of 3 with a clip; there is one run per setting, not a benchmark.

## 6. Assets and licences

The code is MIT licensed (`LICENSE`). Every asset, its source and its licence is listed in [ASSETS.md](ASSETS.md).

- Furniture models and floor textures (used by `dress_room.py`): CC0 from [Poly Haven](https://polyhaven.com): Wooden Table 01, School Desk 01, Shelf 01, Metal Office Desk, Drawer Cabinet, Laminate Floor 02. Files are not stored here; `dress_room.py` reads them from `~/isaac_demos/scenes/`.
- Robot body in the render: MiR100 base mesh, BSD-3-Clause, Copyright (c) 2018 DFKI GmbH, from [DFKI-NI/mir_robot](https://github.com/DFKI-NI/mir_robot).
- Isaac rooms and the Jetbot are loaded at run time from NVIDIA's Isaac asset server under NVIDIA's own asset licence. They are not copied here.

![isaac-navigation architecture](docs/architecture.svg)

![Nav2 data flow](docs/nav2_dataflow.svg)

## 7. Structure

```
nav2_mujoco/   make_room.py  bridge.py  send_goals.py  run_demo.sh  nav2_params.yaml
               replay_render.py  topdown_render.py  dress_room.py
isaac/         jetbot_planned_nav.py  jetbot_fleet_nav.py  camera_rig.py  hero_look.py
media/         nav2_furnished_room.mp4  nav2_topdown_map.mp4  nav2_mujoco_short.mp4
```
