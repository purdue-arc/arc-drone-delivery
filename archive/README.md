# Archive

Retired code, kept so the team can read how earlier versions worked.

**Nothing in this folder is built, launched or maintained.** The
`COLCON_IGNORE` file here keeps colcon from building any of it. Do not copy
code out of here into the flight stack without reading why it was retired
below. Several of these pieces are unsafe to run next to the current mission.

## How this folder is organized

It mirrors the repo root: code that belonged to the flight software is under
`flight_software/` (old ROS packages in `flight_software/packages/`), and code
that belonged to the simulation is under `simulation/`.

Each project appears **once**, in its latest version. Earlier versions of the
same project are in git history, not in a second folder. To see them:

```bash
git log --oneline -- archive/flight_software/path_planning   # every version, newest first
git show <commit>:archive/flight_software/path_planning/      # list that version's files
```

| Project | What it was | Replaced by |
|---|---|---|
| [`flight_software/packages/arc_landing/`](flight_software/packages/arc_landing/) | Landing state machine on MAVROS | `vision_landing`'s `mission_controller` |
| [`flight_software/packages/vision_landing_prototypes/`](flight_software/packages/vision_landing_prototypes/) | Early `vision_landing` nodes | `zed_apriltag_node`, `mission_controller` |
| [`flight_software/packages/simple_odometry/`](flight_software/packages/simple_odometry/) | PX4 position to TF | `drone_nav` |
| [`flight_software/path_planning/`](flight_software/path_planning/) | A*, D* and Dijkstra grid planners | Nav2's planner (`drone_nav`) |
| [`flight_software/avoidance_viz/`](flight_software/avoidance_viz/) | GUI for visualizing a D* path | — |
| [`flight_software/realsense_obstacle_avoidance/`](flight_software/realsense_obstacle_avoidance/) | Obstacle detection from a RealSense camera | The Livox Mid-360 lidar |
| [`flight_software/octree_generator/`](flight_software/octree_generator/) | 3D octree map from OpenStreetMap data | — |
| [`simulation/drone_delivery_sim/`](simulation/drone_delivery_sim/) | Manual Gazebo Harmonic + Nav2 workflow | `make up-sitl` |

The original repositories are listed in the root `README.md` under
"Monorepo Migration Notes".

---

## Flight software

### `packages/arc_landing/`

The original landing state machine and landing-target bridge, built on
**MAVROS**.

- **Retired:** 2026-08-31, when the team moved PX4 ↔ ROS 2 communication to
  uXRCE-DDS end-to-end. See `arc_landing/DEPRECATED.md`.
- **Replaced by:** `vision_landing`'s `mission_controller` (mission logic) and
  `zed_apriltag_streaming` (tag detection).
- **Why it can't just be built again:** it depends on `mavros_msgs`, which is
  no longer installed in the `arc-drone:jazzy` Docker image.

### `packages/vision_landing_prototypes/`

Early nodes from the `vision_landing` package. They were never part of the
build, and each one conflicts with a node the mission relies on.

| File | Replaced by | Why it's unsafe |
|---|---|---|
| `apriltag_detector.cpp` | `zed_apriltag_streaming`'s `zed_apriltag_node` | A second publisher of `/landing_target_pose`. Its hardcoded camera intrinsics (fx=fy=525, cy=240) are wrong for the sim camera (fx=fy=205.5, cy=180) by 2.56x, which corrupts every range estimate. |
| `landing_controller.cpp` | `mission_controller` | Publishes camera-frame positions straight to `/fmu/in/trajectory_setpoint`: the wrong frame, and it fights `mission_controller` for control of the aircraft. |
| `pose_estimator.cpp` | `zed_apriltag_node` | A second publisher of `/landing_target_pose`, fed by a `/tag_detections` topic that nothing publishes. |

### `packages/simple_odometry/`

An early ROS 2 package that turned PX4's position into a TF transform
(`px4_odom_tf.launch.py`).

- **Replaced by:** `drone_nav`, which publishes the odometry and TF tree the
  mission actually uses.
- **Why it isn't built:** it was never part of the Docker build, and running it
  next to `drone_nav` would put two publishers on the same transform.

### `path_planning/`

The team's A*, D* and Dijkstra grid planners, with a maze generator and tests.
Build with `make`.

- **Replaced by:** Nav2's planner (`drone_nav`, and `vision_landing`'s
  `nav2_path_bridge`) does flight route planning.
- **Versions:** this is the second version, a refactor with one header per
  module. The first version (a flat folder around one `header.hh`) is in git
  history at this same path. Its `tests/benchmark.cpp`, a timing comparison of
  the planners, was not carried into the refactor.

### `avoidance_viz/`

A Pygame GUI for drawing a grid and visualizing a D* path through it.

- **Does not run.** `gui.py` imports `find_path` from a `dstar` Python module
  that doesn't exist in this repo (and never did after the monorepo merge).
- `dstar/` is a copy of the first version of `path_planning/` (above), with a
  `main.cpp` added; most files are identical to it.

### `realsense_obstacle_avoidance/`

Obstacle detection from an Intel RealSense depth camera. C++, Visual Studio,
Windows. `old_python_code/` is the first, Python version.

To build it you need the [librealsense](https://github.com/IntelRealSense/librealsense)
SDK built locally: the project file links `realsense2d.lib` from
`C:\git\librealsense\build\Debug\` on the original author's machine. Its
`resources/output/` folder, where it writes results, is not in the repo.

- **Replaced by:** the RealSense was evaluated and rejected (about 1 m
  effective range); the aircraft uses a Livox Mid-360 lidar.

### `octree_generator/`

Builds a 3D octree map from a mesh exported from OpenStreetMap (`export.osm`),
and views it. Python, Open3D. GPL-3.0 licensed (see its `LICENSE`).

- **Not used.** `test.py` reads its mesh from a hardcoded path on the original
  author's machine; change `MESH_LOCATION` before running.

---

## Simulation

### `drone_delivery_sim/`

The older, manual simulation workflow from the
[DroneDeliverySim](https://github.com/Ymz2006/DroneDeliverySim) import
(March 2026): Gazebo Harmonic, Nav2 and SLAM Toolbox on ROS 2 Humble, started
by hand in six or seven terminals.

| File | What it was |
|---|---|
| `default.sdf`, `model.sdf` | The Gazebo Harmonic world and drone model. |
| `config/*.yaml` | Nav2 and SLAM Toolbox parameters. They differ from the live `flight_software/packages/drone_nav/config/` in hundreds of lines; use those instead. |
| `README.md` | The old `navigation-stack/README.md`, with the manual launch steps. |

- **Replaced by:** the Docker setup (`make up-sitl`) on Gazebo Classic. A new
  Gazebo Harmonic setup is in progress in PR #5.
- **Why it can't just be run:** it targets ROS 2 Humble, and it relies on
  `simple_odometry` (above) and on `px4_offboard`, which now lives in
  `simulation/packages/`.
