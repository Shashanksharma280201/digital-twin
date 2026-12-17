# Blender simulation: the DT-1 handheld scanner on a virtual construction site

The design is in [`docs/design/2026-10-18-blender-sim-design.md`](../docs/design/2026-10-18-blender-sim-design.md). The supporting research is in `research/08` and `research/09`.

```
sim/blender/            Blender 5.2 scripts: world (day1/day2), DT-1 device, walk, camera renders, result scene
sim/blender/addon/      DT Live add-on: shows the twin being built, live, from ROS 2
sim/dt_sim/             Python 3.10: LiDAR/IMU/camera simulation -> driver-native MCAP bags; evaluation vs ground truth
ros2_ws/src/dt_blender_bridge   ROS 2 node streaming pose + growing map + ground truth to Blender (TCP)
sim/run_demo.sh         the whole loop in one command
sim/run_room.sh         camera-layout test: furnished room, Mid-360 upright, 1 vs 2 cameras
```

## How the pieces talk
Blender uses Python 3.13 and can't import ROS 2 Humble's rclpy (Python 3.10). There is no maintained ROS 2↔Blender bridge (see `research/09`), so we built our own:

- **Sensor data, Blender to ROS:** files plus deterministic MCAP bags.
  1. Blender exports the world mesh, the operator trajectory, the device extrinsics (`rig_sim.yaml`) and rendered ZED frames.
  2. `dt_sim` ray-casts the LiDAR with Open3D/Embree at about 3.5M rays/s.
  3. `dt_sim` writes the **same topics the real drivers publish**: `/livox/lidar` CustomMsg or `/rslidar_points` XYZIRT, raw IMU in g, and ZED images.
  4. `ros2 bag play --clock` feeds them into the **unchanged** stack.
- **Live view, ROS to Blender:** `dt_blender_bridge` sends the estimated pose, the voxel map and the ground truth over a small TCP protocol. The `DT Live` add-on draws them in the viewport.

## Run it
```bash
# prerequisites: ROS 2 workspace built (dt_* + fast_lio), and a venv with the offline tools
pip install -e pipeline -e sim/dt_sim
DT_WS=$PWD/ros2_ws DT_VENV=$VIRTUAL_ENV ./sim/run_demo.sh --profile mid360          # or airy
DT_WS=$PWD/ros2_ws DT_VENV=$VIRTUAL_ENV ./sim/run_demo.sh --skip-blender --skip-bags --live   # watch it live in Blender
```

**Outputs** (in `~/dt_data/sim/demo_<profile>/`):

| File | What it shows |
|---|---|
| `device/hero_<profile>*.png` | The DT-1 product renders |
| `camera/left/*.png` | What the ZED 2i sees |
| `result_day1.png` | The reconstructed twin on the ground-truth site, coloured by error, with estimated (orange) and true (green) paths |
| `result_day2.png` | The change map from day 1 to day 2: green = added, red = removed |
| `eval_day1.json`, `eval_day2.json` | ATE, map error and completeness |
| `session_day2/products/diff/summary.json` | Change-detection clusters |

`eval_*.json` holds two map scores: `map` (aligned by the path alone) and `map_surface` (fitted to the true surfaces: shape error, completeness, scale, virtual tape measure). Use `map_surface` to judge a map.

## Repeated walks: one site map, updated after every run

The three machines (all on one computer for now): the handheld records, the GPU server post-processes,
any browser shows the twin.

1. **Record.** Cameras, LiDAR and IMU are recorded in one pass, as the device does: the Blender
   renderer and `dt_sim bag --follow-cameras HZ` run together, and the bag takes each camera frame
   as it is written (`record` stage in `run_revisit.sh` / `run_room.sh`).
2. **Process** the walk (`scripts/process_session.sh`).
3. **Update the site** (`sim/site_update.sh SITE RUN [--init FIRST_RUN] [--changes day2|day3]`):
   `dtp site add` merges the walk into the latest version and writes the next one (`SITE/v002`, ...),
   then builds that version's web tiles. Only changed tiles get new bytes.
4. **View** it: `python3 digital-twin-webapp/server/app.py --site SITE`. The page's "Site progress"
   card lists the runs. Pick a run to see the site after it, or replay its walk.

Every few runs (or overnight), add `--consolidate`. It fuses every walk so far into one mesh, textured from
the newest walk's camera images first and then the older walks' for what that walk missed, and saves it
as one more version. This is the "more detail every run" pass; `sim/site_eval.py SITE` scores each version
against the sim's true surface.

The house world has later states for testing: `DT_HOUSE_STATE=day2` and `day3` (`house.py`,
`DAY2_CHANGES` / `DAY3_CHANGES`).

Every house walk takes a new random route (`walk.py --route random`, the default). It starts at a random
spot, visits random places spread over both floors in a random order, turns on the spot at 4 to 6 random
stops, goes up and down the stairs, and ends where it started. Routes are planned on a free-space grid
of each floor, kept 0.4 m from walls and clear of anything lying on the floor, and checked for
collisions; a route that fails is redrawn. The seed and route are saved in `RUN/walk.json`. Use `--seed N`
to repeat a route and `--route tour` for the fixed `house.HOUSE_TOUR`.

```bash
sim/run_revisit.sh --state day2               # walk 2 on the changed site (new random route)
sim/site_update.sh ~/dt_data/sim/house/site ~/dt_data/sim/house_day2 --init ~/dt_data/sim/house --changes day2
sim/run_revisit.sh --state day3               # walk 3
sim/site_update.sh ~/dt_data/sim/house/site ~/dt_data/sim/house_day3 --changes day3
```

## Camera-layout test in a room
```bash
sim/run_room.sh                       # ~/dt_data/sim/room2cam
sim/run_room.sh --layouts "front left45,right45"
```
A furnished 7 x 5.5 m room (`blender/room.py`, detailed procedural textures) scanned on a 67 s walk
(two laps around the table) with the Mid-360 upright, as on the real rig, and three cameras: the ZED
in front and two modules turned 45 deg left and right (`gen_device.py --mount upright --side-cameras`).
All cameras are rendered on the same walk and go into one bag, each on its own topic (rig `cameras`
list). The LiDAR is processed once; texture and colour are then redone per layout with
`dtp texture/colorize --cameras ...`, so only the cameras differ. `render_views.py` renders 40
ground-truth views from random viewpoints, and `dt_sim colour-eval` scores each layout against them:
coverage (share of each view that got camera colour), PSNR and detail.

## Watch it live in Blender
```bash
ros2 run dt_blender_bridge dt_blender_bridge --ros-args -p rig_path:=<run>/rig_sim.yaml -p use_sim_time:=true
blender <run>/world/walk_preview_day1.blend -P sim/blender/addon/run_live.py -- --connect 127.0.0.1:5577
```
The **DT Live** sidebar tab (N panel) has Connect/Disconnect, Clear and a point-size setting.

On the real rig, run the bridge without `rig_path`. The map then shows in the SLAM frame.

## Known limits
- **Airy at 1× playback** starves FAST-LIO over default FastDDS on a laptop, because each canonical cloud is about 2 MB. Use `--rate 0.25`, or CycloneDDS with large buffers (this is what the Orin setup configures).
- **The Airy model** assumes 96 rings spaced evenly over 0–90°, and the IMU at the LiDAR origin.
- **Camera rendering** takes about 0.9 s per 720p frame on an RTX 4060. The demo renders at 5 Hz by default; use `--cam-rate`.
- **Sensor dimensions:** the LiDAR origin heights on the device and the ZED focal length (527 px at HD720) are nominal values.
