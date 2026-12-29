# PX4-Autopilot — obtaining it, and which version

`simulation/PX4-Autopilot/` is a **git submodule**, pinned to the PX4 commit
recorded below. It is a ~4 GB upstream tree (larger with build output), so a
plain `git clone` of this repo does not download it: only machines that run
the simulation need it.

It used to be a git submodule at `navigation-stack/DD_Nav_WS/PX4-Autopilot`
(in the navigation repo, before this monorepo), then a plain, gitignored clone
at `navigation-stack/PX4-Autopilot/` and `simulation/PX4-Autopilot/`, with the
version written down here by hand. A submodule records the version in git
instead, so everyone gets the same one.

## Getting it

```bash
# from the repo root
git submodule update --init --recursive simulation/PX4-Autopilot
```

To move to a different PX4 commit, check it out inside
`simulation/PX4-Autopilot/`, verify it (see below), then commit the
submodule change in this repo and update the table below.

SITL, Gazebo Classic:

```bash
export GAZEBO_MODEL_PATH=$GAZEBO_MODEL_PATH:$(pwd)/../apriltag_models/models
PX4_SITL_WORLD=apriltag_landing PX4_HOME_ALT=5 \
  make px4_sitl gazebo-classic_typhoon_h480
```

SITL, Gazebo Harmonic (see [`simulation/gz/README.md`](../gz/README.md)):

```bash
make px4_sitl                                   # once, from PX4-Autopilot/
../gz/run_sitl.sh apriltag_landing              # or purdue_campus
```

## Which version — and why it matters more than it looks

The mission controller subscribes to PX4 telemetry by topic name. PX4 v1.16
introduced versioned message *definitions* (`msg/versioned/`), and depending on
the release the `uxrce_dds_client` may publish them under a versioned *topic*
name (`/fmu/out/vehicle_status_v2`) or the plain one
(`/fmu/out/vehicle_status`).

Getting this wrong is not a crash. The controller simply never receives status,
position or battery, sits in preflight forever reporting no telemetry, and the
aircraft never arms — which looks exactly like a dead DDS link.

**The version in use publishes a MIXED set**, and this is the single easiest
thing to get wrong here. The `uxrce_dds_client` appends a version suffix at
runtime to exactly those messages that have a definition in `msg/versioned/`,
and leaves the rest bare:

```
/fmu/out/vehicle_status_v2             versioned
/fmu/out/vehicle_local_position_v1     versioned
/fmu/out/battery_status_v1             versioned
/fmu/out/vehicle_land_detected         bare
/fmu/out/vehicle_global_position       bare
/fmu/out/gimbal_device_attitude_status bare
```

`src/modules/uxrce_dds_client/dds_topics.yaml` lists the **base** names and is
not what appears on the wire. Reading it alone will convince you every topic
should be unqualified; the mission will then sit in preflight forever, which
looks exactly like a dead DDS link. Verify empirically, always:

```bash
ros2 topic list | grep fmu/out
```

### Recording the version you build against

The submodule pins the commit. Record here why it is that commit, so the next
person knows what was verified:

```bash
cd simulation/PX4-Autopilot
git describe --tags --always
git rev-parse HEAD
```

| Field | Value |
|---|---|
| Tag / release | none: `main` at 2026-03-17, for the Gazebo Harmonic SITL (recorded 2026-10-03). No release matches `px4_msgs`: v1.16.2 and v1.17.0 publish `VehicleStatus` v1, v1.18 publishes v4, and the vendored `px4_msgs` is v2. This is the newest commit at which every message the mission uses matches the vendored `px4_msgs` field for field (except `SensorGps`, see `px4_msgs/PX4_SYNC.md`). The tree the Classic flights used was never recorded. |
| Commit | `09cb22f7996362a58aef3426b57dda8b67151cd9` (pinned by the submodule) |
| Publishes versioned topic names | **mixed** — see above (verified against running SITL) |
| `px4_msgs` in this repo matches its message definitions | yes (verified byte-for-byte for the messages the mission uses) |

### Checking against the actual aircraft

The Pixhawk may not run the same build as your SITL tree. Before flying:

```bash
make check-px4-topics MODE=hw
```

If the aircraft's topic names disagree with the configured ones, override all
four `PX4_*_TOPIC` variables in `flight_software/docker/.env`. Override all four together — a
partial override produces the same silent stall as no override at all.

## Required PX4 parameters

See `flight_software/config/px4/` for the parameters this software stack depends on (gimbal
routing, winch AUX outputs, uXRCE-DDS transport, geofence, offboard-loss
behaviour) and the bench tests they imply.
