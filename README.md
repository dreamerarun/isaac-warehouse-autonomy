# Isaac Sim warehouse autonomy

A small warehouse "micro-world" built on **Isaac Sim 6.2** with pure Python + USD: two conveyor belts feed crates to a UR5 and a Franka, Nova Carters carry them to docks, forklifts put them on pallets, and three animated people walk their own looping routes between the racks while everything else keeps out of their way.

The cell stands on the open floor of NVIDIA's `full_warehouse` hall (racked aisles, 9 m ceiling, ceiling lamps, painted floor), marked out with yellow tape, and the whole plant is on **ROS 2 Jazzy**: every robot publishes odometry / tf / joint states, cameras stream as compressed images, a separate WMS node releases crates with orders, and a web dashboard (through rosbridge) shows and controls it.

Everything is driven by one simulation loop (`logic.py` -> `Sim.step()`), physics is real (articulations, rigid bodies, contacts), and every asset is measured off-screen before it is placed, so a centimetre-authored asset can never end up 100x too big or floating above the floor.

<p align="center"><img src="docs/media/01_cover_62.png" alt="Isaac Sim warehouse autonomy on Isaac Sim 6.2" width="100%"></p>

<p align="center"><img src="docs/media/warehouse_overview.gif" alt="One full cycle of the warehouse cell" width="80%"><br><em>One full cycle in real time: belts, both arms, carters, forklifts stacking, people walking.</em></p>

## Tested on

| Isaac Sim | Hardware | Notes |
| --- | --- | --- |
| **6.2** (pip) | DGX Spark / GB10, aarch64 | primary target; all videos below were recorded here; real time with `--gui` |
| 5.1 | RTX 4050 laptop (6 GB) | where the scene was first built; still supported |

## Requirements

- Isaac Sim 6.2 installed from pip into a virtual environment (or an Isaac Sim 5.1 `python.sh`)
- ROS 2 Jazzy (for the WMS node, rosbridge and any ROS 2 tooling)
- A NVIDIA RTX GPU. The scene is tuned for a 6 GB laptop GPU, and a GB10 runs it at real time

## Run it

`run.sh` finds the interpreter (Isaac Sim 6.x pip venv, or a 5.1 `python.sh`). On aarch64 (DGX Spark / GB10) it also preloads libgomp, which that platform needs.

```bash
# headless, 600 physics steps, no images
./run.sh --headless --steps 600

# full cycle
./run.sh --headless --steps 9000

# pick a specific install
ISAAC_PY=~/isaacsim/python.sh ./run.sh
```

Or call an interpreter directly:

```bash
# interactive GUI
./python.sh ~/warehouse/step3_autonomy.py

# headless, 600 physics steps, no images
./python.sh ~/warehouse/step3_autonomy.py --headless --steps 600
```

### Flags

| flag | meaning |
| --- | --- |
| `--steps N` | run N physics steps (0 = until the window is closed) |
| `--shots N` | save a viewport frame every N steps into `shots/` |
| `--track N` | cinematic follow-cam on person N (side tracking shot) |
| `--record DIR` | write a numbered PNG frame sequence of that shot |
| `--every N` | one recorded frame every N physics steps (2 = 30 fps) |
| `--view ex,ey,ez,tx,ty,tz` | fixed camera eye + target instead of the overview (e.g. `8.6,0.6,1.7,8.6,4.2,0.6` = side view of the F1 hand-off) |
| `--focal MM` | focal length of that fixed camera (default 9) |
| `--ros` | ROS 2 interface (see below) |
| `--orders` | belts release a crate only against an order on `/warehouse/orders` |
| `--realtime` | pace the simulation to wall-clock time |
| `--room` | the old plain 26 x 16 m shell instead of the warehouse building |

## Whole stack: ROS 2 + WMS + web dashboard

<p align="center"><img src="docs/media/02_architecture.png" alt="Architecture: Isaac Sim process, ROS 2 Jazzy, WMS node, rosbridge, dashboard" width="90%"></p>


```bash
./warehouse.sh start          # sim (headless, real time) + WMS + rosbridge :9090 + dashboard :8090
./warehouse.sh status
./warehouse.sh logs sim       # or wms | rosbridge | web
./warehouse.sh stop
./warehouse.sh start --gui    # Isaac Sim window on the local display as well
```

With `--gui` the window renders at 1280x720 with DLSS in performance mode, a frame every second physics step (30 fps), and the ROS overview camera reads its frames from the window instead of rendering the view twice: on a GB10 that keeps the cell at real time. `GUI_EVERY=3` (20 fps) buys more headroom on a slower GPU. Over SSH, point it at the desktop session:

```bash
DISPLAY=:1 XAUTHORITY=/run/user/1000/gdm/Xauthority ./warehouse.sh start --gui
```

Open `http://<host>:8090/` (the cell needs a few minutes to load its assets). Everything runs on ROS 2 Jazzy, `ROS_DOMAIN_ID=42` by default (`ROS_DOMAIN_ID=.. ./warehouse.sh start` to change), so any ROS 2 machine on the LAN with the same domain sees the topics (RViz: fixed frame `map`, add `/warehouse/markers`, `/map`, `/tf`).

<p align="center"><img src="docs/media/web_dashboard.gif" alt="Web dashboard over ROS 2" width="80%"><br><em>The web dashboard over rosbridge: live map, fleet, orders, cameras, e-stop and release.</em></p>

<p align="center"><img src="docs/media/03_crate_journey.png" alt="A crate's journey from order to shipped pallet" width="90%"></p>

### ROS 2 interface

| interface | type | what |
| --- | --- | --- |
| `/clock` | rosgraph_msgs/Clock | simulation time |
| `/tf`, `/tf_static` | tf2 | `map` -> `carter1..3/base_link`, `forklift1..2/base_link`, `ur5/base_link`, `franka/base_link`, people |
| `/carter{1,2,3}/odom`, `/forklift{1,2}/odom` | nav_msgs/Odometry | 30 Hz |
| `/forklift{1,2}/lift` | std_msgs/Float64 | fork height |
| `/ur5/joint_states`, `/franka/joint_states` | sensor_msgs/JointState | 30 Hz |
| `/warehouse/people`, `/warehouse/packages` | geometry_msgs/PoseArray | walkers + props, every crate |
| `/warehouse/markers` | visualization_msgs/MarkerArray | for RViz / Foxglove |
| `/map` | nav_msgs/OccupancyGrid (latched) | 0.1 m grid of the cell |
| `/warehouse/layout` | std_msgs/String JSON (latched) | belts, docks, pallets, obstacles |
| `/warehouse/state` | std_msgs/String JSON, 5 Hz | live state of every actor + KPIs |
| `/warehouse/events` | std_msgs/String | event log |
| `/warehouse/camera/{overview,follow}/compressed` | sensor_msgs/CompressedImage | 1280x720 jpeg, 4 Hz |
| `/warehouse/camera/follow_target` | std_msgs/String (in) | `C1`, `F2`, `ur5`, `person1`, `overview` ... |
| `/warehouse/orders` | std_msgs/String JSON (in) | `{"line": "A", "qty": 1}` releases crates |
| `/warehouse/pause`, `/warehouse/resume` | std_srvs/Trigger | freeze / continue the physics |
| `/warehouse/estop` | std_srvs/SetBool | machines and conveyors stop, people keep walking |
| `/wms/status` | std_msgs/String JSON | orders queued -> released -> on carter -> delivered, throughput |
| `/wms/new_order`, `/wms/config` | std_msgs/String JSON (in) | manual orders; `{"auto": true, "period_s": 45}` |

Try it from a terminal:

```bash
source /opt/ros/jazzy/setup.bash && export ROS_DOMAIN_ID=42

ros2 topic echo /wms/status
ros2 topic hz /carter1/odom
ros2 topic pub --once /warehouse/camera/follow_target std_msgs/msg/String "{data: 'F2'}"
ros2 service call /warehouse/estop std_srvs/srv/SetBool "{data: true}"
```

`tools/ros_smoke.py` checks all of it against the running cell (rates, orders, e-stop, pause):

```bash
source /opt/ros/jazzy/setup.bash && ROS_DOMAIN_ID=42 python3 tools/ros_smoke.py
```

`CARTER_DIAG=10 ./run.sh --headless ...` prints every carter's and walker's position and state every 10 s (how the people/carter gridlocks below were found). Full pallets (3 crates high) are shipped and replaced, so the cell can run indefinitely.

## People

<p align="center"><img src="docs/media/person_walk.gif" alt="Retargeted walker, feet planted" width="70%"><br><em>Retargeted walk clip, feet planted, tracking shot.</em></p>

The characters are NVIDIA SimReady `RL_BoneRoot` assets. Each one gets the Isaac in-place walk clip retargeted onto its own skeleton at build time (`omni.anim.retarget.core`), and the retargeted clip is measured, not assumed:

- **stride and cadence** - `_stride_probe()` walks the baked joint chain and measures how far each foot travels horizontally over the cycle. The clips are 1.333 s long with a 1.67-1.83 m stride, i.e. a natural 1.25-1.37 m/s. Each person is driven at `stride / cycle`, so the feet stay planted instead of sliding.
- **heading** - the rigs walk along their local **-Y**, the planner heading is +X, so the visuals are rotated by `PERSON_YAW_OFFSET_DEG = 90`. Without it they crab-walked sideways.
- **independent animation sources** - all characters share one omni-timeline playhead, so each one gets its own phase-shifted copy of the clip (`_phase_clip`). Otherwise they step in lockstep.
- **blocked legs** - while a person is blocked by a carter or another walker it switches its animation source to an averaged *standing* pose (`_stand_clip`), so it no longer walks in place.

`sim.time` pins the playhead to simulated time every frame (`people.step`), which keeps the gait locked to ground speed even when rendering and physics run at different rates.

## Gallery

| | |
| --- | --- |
| <img src="docs/media/arm_pick_place.gif" alt="UR5 pick and place"> | <img src="docs/media/forklift_handoff.gif" alt="Forklift hand-off"> |
| **UR5 pick and place** - suction pick from the belt onto a Nova Carter | **Forklift hand-off** - forks under the crate on the carter, then onto the pallet |
| <img src="docs/media/still_warehouse_overview.jpg" alt="Overview"> | <img src="docs/media/still_web_dashboard.jpg" alt="Dashboard"> |
| **Overview** - the cell on NVIDIA's `full_warehouse` hall | **Dashboard** - live map, fleet, orders and cameras |
| <img src="docs/media/isaac_sim_gui.gif" alt="Isaac Sim GUI"> | <img src="docs/media/still_forklift_handoff.jpg" alt="Forklift still"> |
| **Isaac Sim 6.2 GUI** - started with `./warehouse.sh start --gui` | **Forklift** - stacking on the pallet |

## Videos

Click a picture to play the clip (all recorded on a DGX Spark / GB10 with Isaac Sim 6.2).

| | |
| --- | --- |
| [![overview](videos/posters/warehouse_overview.jpg)](videos/warehouse_overview.mp4) | [![dashboard](videos/posters/web_dashboard.jpg)](videos/web_dashboard.mp4) |
| **Overview** - one full cycle (150 s, real time): belts, both arms, carters, forklifts stacking, people walking | **Web dashboard** over ROS 2: live map, fleet, orders, cameras, e-stop and release |
| [![arm](videos/posters/arm_pick_place.jpg)](videos/arm_pick_place.mp4) | [![forklift](videos/posters/forklift_handoff.jpg)](videos/forklift_handoff.mp4) |
| **UR5 pick and place** - suction pick from the belt onto a Nova Carter | **Forklift hand-off** - forks under the crate on the carter, then onto the pallet |
| [![person](videos/posters/person_walk.jpg)](videos/person_walk.mp4) | [![gui](videos/posters/isaac_sim_gui.jpg)](videos/isaac_sim_gui.mp4) |
| **Walker** - retargeted walk clip, feet planted, tracking shot | **Isaac Sim GUI** - the stack started with `./warehouse.sh start --gui` |

How they were made (seed 0, so the events land at the same times):

```bash
R="./run.sh --headless"
$R --steps 9000 --record /tmp/ov --every 3                                   # overview, 20 fps
$R --steps 3360 --record /tmp/arm --record-from 30 --every 2 \
   --view=-4.0,1.6,2.3,-6.4,4.3,0.9 --focal 16                               # arm, 30 fps
$R --steps 8800 --record /tmp/fork --record-from 110 --every 2 \
   --view=8.6,0.6,1.7,8.6,4.2,0.6 --focal 11                                 # forklift
$R --steps 2700 --track 0 --record /tmp/person --record-from 25 --every 2   # walker
ffmpeg -framerate 30 -pattern_type glob -i "/tmp/arm/*.png" \
       -c:v libx264 -pix_fmt yuv420p -crf 21 videos/arm_pick_place.mp4      # same for the others
```

The GUI clip is a screen capture of the Isaac Sim window (`ffmpeg -f x11grab`), the dashboard clip a Playwright browser recording.

## Dressing and lighting

`scene.py` lights the room with a 4x3 grid of ceiling fixtures (each a `RectLight` plus a visible emissive diffuser panel) and a low-intensity dome for ambient fill, so no corner of the floor is black. `statics.py` stacks pallets, plastic crates and cartons in the four corners, along the east wall and along the bare north/south wall stretches west of the rack rows. Every proposed spot is checked against the keep-out rectangles (belts, docks, forklift strips, carter parking) and the footprints already placed, and is skipped if it would intrude on a lane; every stack that is placed also registers its own footprint, so the navigation grid routes people and robots around it.

## Layout

```
config.py            every dimension, speed, asset path and tuning constant
scene.py             room shell, lights, conveyors
statics.py           racks, cartons, columns (measured and registered as obstacles)
assets.py            asset measuring/placing helpers (units, footprint, floor)
nav.py               occupancy grid + unicycle Mobile model
people.py            characters, retargeting, stride measurement, walk animation
logic.py             Sim: belts, arms, carters, forklifts, traffic arbitration
hw_isaac.py          hardware abstraction for the two arms
usd_kin.py           arm kinematics + collision filtering
step3_autonomy.py    builds the scene and runs the loop (CLI above)
ros_bridge.py        ROS 2 node /warehouse_sim inside the Isaac Sim process (topics, services, cameras)
wms_node.py          ROS 2 WMS node: auto/manual orders, tracks each order to the pallet
warehouse.sh         starts/stops sim + WMS + rosbridge + web dashboard
web/                 dashboard (static; roslib over rosbridge)
tools/ros_smoke.py   end-to-end ROS 2 check
check_*.py, test_*.py, debug_retarget.py, inspect_*.py   asset/retarget probes used during bring-up
```

## Traffic between people and robots

People and props have right of way; robots yield. Three gridlocks showed up only in 20-minute runs and are fixed:

- a walker that ended a route inside an obstacle's comfort margin was refused every step and re-planned forever - it now keeps its route, finishes turning, and may cross the margin (never the obstacle) after 1.5 s;
- a carter inside a person's clearance ring had its speed zeroed every frame, even when backing away, while the person waited for the carter - carters may now move away, only closing in is refused;
- the roamer carter (C3) gave up a must-reach goal and fell through to a blind straight drive - must-reach goals are never abandoned; and two walkers meeting head-on now pass shoulder to shoulder.

## Known limitations

- The omni timeline is shared, so a person switches to a static standing pose when blocked rather than blending into it; the pose change is a hard cut, not a cross-fade.
- `MAX_RACKS` is deliberately small: the scene is tuned for a 6 GB laptop GPU (RTX 4050).

## Isaac Sim 6.2 notes

> **TODO (Arun):** add what actually changed in the 6.2 port, for example the new launch/pip install steps, API or extension renames you had to fix, and any behaviour differences versus 5.1. I only know what the public README says, so I did not invent any.
