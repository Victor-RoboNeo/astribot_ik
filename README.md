# Astribot Simulation

> [MINK whole-body teleoperation](#mink-whole-body-teleoperation) · [Pico setup (中文)](README_TELEOP.md) · [Controller rules](teleop/COORDINATED.md)

[中文文档 / Chinese](README_zh.md)

**A unified robot simulation platform** built on top of **MuJoCo** and **Genesis**. This project provides a common abstraction layer that lets you switch seamlessly between the two simulators with a consistent API, intended as a research tool for Astribot users.

<p align="center">
  <img src="docs/system.png" alt="Astribot Simulation System" width="600">
</p>

---

## Demo

<p align="center">
  <b>MuJoCo Simulation</b><br>
  <img src="docs/mujoco.gif" alt="MuJoCo Demo" width="400">
</p>

---

## Features

- **Dual-backend environments**: switch between **MuJoCo** and **Genesis** with the single `--backend` CLI flag.
- **Two robot models**: `astribot_s1` and `astribot_t1`.
- **Photorealistic rendering**: high-fidelity meshes with texture maps and PBR materials
  (OBJ / DAE / STL); scenes include ground reflectance, multiple light sources and
  configurable cameras. The Genesis backend supports GPU rasterized rendering and can
  output RGB / depth / point clouds.
- **Zero-force drag (Zero-G)**: `mode=3` torque control matches the real robot's chain --
  the torque command is passed straight through, plus dynamics feed-forward, plus a small
  damping term (kp=0). When the SDK sends all-zero torques the arm holds its pose, so it
  can be dragged by hand for teaching.
- **Dynamics feed-forward compensation**: `M(q)*qdd + C(q,qd)*qd + g(q)`, all computed from
  the measured feedback state, configurable term by term.
- **Scenes decoupled from robot descriptions**: scenes live on their own under
  `astribot_scenes/` and reference the robot model in `astribot_descriptions/` through
  MJCF's native `<include>`; the model files contain no scene content. Adding a scene means
  creating one directory, dropping in two MJCF files and changing a single `scene:` config
  line -- **no edits to the robot description files or to any code**, and no impact on
  other scenes or robots.
- **Pairs with the Astribot SDK**: the simulation reuses the real robot's ROS topics,
  message types and joint naming. Setting `ASTRIBOT_ON_SIMULATION_MODE=1` on the SDK side
  is all it takes to point the same control code at the simulation instead of hardware,
  with **no changes to application logic**; the SDK's `examples/` run against the
  simulation as-is. Messages published by the simulation carry a `frame_id="simulation"`
  marker, and if a real robot is detected publishing state in the same ROS domain, the
  simulation disables itself to avoid both writing at once.
- **ROS / ROS2 integration**: supports both ROS1 and ROS2 interfaces, bridging simulation and hardware.
- **Plug-and-play robot models**: supports **URDF** and **MJCF** formats.
- **Config-driven**: per-robot YAML, with shared parameters centralized in `config/simulation.yaml`.
- **Real-time first**: publishes only control-related topics (joint states + chassis IMU), RTF around 1.0.

---

## System Requirements

- **OS:** Ubuntu 20.04 / 22.04 LTS
- **Middleware:** ROS Noetic (20.04) / ROS2 Humble (22.04)
- **Python:** 3.10 or 3.11 (prepared by the install script inside a Conda environment)
- **Physics engine versions:**

  | Backend | Package | Required version | Notes |
  | ---- | ---- | -------- | ---- |
  | MuJoCo | `mujoco` | **>= 3.5.0** | Async rendering needs `state_only` (3.3.4+); verified on 3.11.0 |
  | Genesis | `genesis-world` | **>= 1.2.0, < 2.0.0** | The MJCF loading API in 1.0 / 0.2.x is incompatible; verified on 1.2.3 |

| Hardware / Software | MuJoCo (minimum)              | Genesis / dual-backend (recommended) |
| ------------------- | ----------------------------- | ------------------------------------ |
| CPU                 | 4+ cores                      | Intel i5-14600F or higher            |
| RAM                 | 8 GB                          | 16 GB or more                        |
| GPU                 | Not required (CPU-only works) | NVIDIA RTX 2080 Ti or higher         |
| GPU driver          | --                            | NVIDIA driver >= 535                 |
| CUDA                | --                            | >= 12.0                              |
| Disk                | 5 GB                          | 15 GB or more (includes torch/CUDA)  |

> **Note:** the MuJoCo backend runs on CPU alone; the **Genesis backend requires an NVIDIA GPU** (it uses CUDA/Taichi internally). If you only use MuJoCo, the GPU-related rows can be ignored.

---

## Installation

Run `scripts/install.sh` on the host machine (or inside a container) to set up the base simulator, including its Conda environment and ROS messages. For T1 whole-body teleoperation, also install the [MINK and Pico dependencies](#mink-ik-and-pico-teleoperation-dependencies).

### Prerequisites

Install ROS first. Source ROS **before** running the install script so it can build the ROS messages:

```bash
# Ubuntu 22.04 (ROS2 Humble)
source /opt/ros/humble/setup.bash

# or Ubuntu 20.04 (ROS1 Noetic)
source /opt/ros/noetic/setup.bash
```

### One-shot Install

```bash
git clone git@github.com:Victor-RoboNeo/astribot_ik.git
cd astribot_ik

# The script installs Miniconda if Conda is missing.
bash scripts/install.sh
```

`install.sh` performs, in order:

1. Checks system / Python / GPU / CUDA
2. **Downloads and installs Miniconda if no Conda is detected**
3. Creates the Conda environment **`astribot_simulation`** (Python 3.11; override with `ASTRIBOT_SIMU_PY_VERSION=3.10`)
4. Installs dependencies: numpy / mujoco / genesis-world / gymnasium / torch(+CUDA) / opencv / transforms3d, etc.
5. **Builds `astribot_msgs`** (cmake/make on ROS1, colcon on ROS2)
6. Installs this project in editable mode

### MINK IK and Pico Teleoperation Dependencies

The tested setup for T1 MuJoCo with the Astribot SDK and Pico is **Ubuntu 22.04 x86_64, ROS 2 Humble, and Python 3.10**. After cloning this repository, run these commands from its root. Use the Python 3.10 command below in place of the default install command above.

```bash
source /opt/ros/humble/setup.bash
ASTRIBOT_SIMU_PY_VERSION=3.10 bash scripts/install.sh
conda activate astribot_simulation
export PIP_CONSTRAINT="$PWD/teleop/constraints-tested.txt"
bash scripts/install_mink_teleop.sh
bash scripts/install_xrobotoolkit_collect.sh
bash scripts/install_sdk_collect.sh /path/to/astribot-sdk-wheels
```

`install.sh` reuses an existing Conda environment. If `astribot_simulation` already uses Python 3.11, set `ASTRIBOT_SIMU_CONDA_ENV=astribot_simulation_mink` when running `install.sh` and activate that environment instead. If `.tmp/mink-teleop-venv` was made with another Python version, recreate it with the Python 3.10 environment active.

- **Core IK:** `mink==1.3.0`, `daqp==0.11.0`, `mujoco==3.17.0`, `qpsolvers==4.13.0`, `numpy==1.26.4`, `scipy==1.15.3`, and `PyYAML>=6.0`. The MINK installer creates `.tmp/mink-teleop-venv` from the active Python. Its [requirements](teleop/requirements.txt) and the [tested constraints](teleop/constraints-tested.txt) specify the packages and versions used here.
- **Pico input and recording:** the collection installers add the pinned XRoboToolkit sample code, `xrobotoolkit-sdk==1.1.0`, and recording dependencies such as `h5py`, OpenCV, `imageio`, and `imageio-ffmpeg`. Supply the three Astribot SDK 3.4.8, Link, and Deps `cp310` Linux x86_64 wheels expected by [`install_sdk_collect.sh`](scripts/install_sdk_collect.sh), plus XRoboToolkit PC Service and the Pico client. See the [SDK setup notes](teleop/SDK_COLLECTION.md#环境) for details.

### Verifying the Install

```bash
conda activate astribot_simulation
source /opt/ros/humble/setup.bash
source env.sh
bash scripts/verify_env.sh
```

All green, exit code 0. The script validates key package versions, that the project imports, that all 4 `robot x backend` config combinations parse correctly, and launches MuJoCo and Genesis separately as a startup smoke test (Genesis in its own process, headless). Add `--no-launch` if you only want the version checks without the launch smoke test.

---

## Quick Start

```bash
# 1. Activate the environment (in every new terminal)
conda activate astribot_simulation
source /opt/ros/humble/setup.bash      # /opt/ros/noetic/setup.bash on ROS1

# 2. Set the project environment variables (exports ASTRIBOT_SIMU_ROOT / ROBOT_TYPE / PYTHONPATH)
source env.sh                          # T1 by default; or --robot s1

# 3. Launch
python3 astribot_simulation.py astribot_t1
```

> You do **not** need to run `scripts/build.sh` separately -- `install.sh` already built the ROS messages. You only need to rebuild after you **modify a `.msg/.srv/.action` under `astribot_msgs/`**, or after a `git clean` removed the generated artifacts:
>
> ```bash
> bash scripts/build.sh
> ```
>
> Launching without building yields `ImportError: cannot import name 'RawRequest' from 'astribot_msgs.srv'`.

### Choosing the Robot and Backend

```bash
python3 astribot_simulation.py astribot_t1                      # T1 + MuJoCo (default backend)
python3 astribot_simulation.py astribot_s1                      # S1 + MuJoCo
python3 astribot_simulation.py astribot_t1 --backend genesis     # T1 + Genesis
python3 astribot_simulation.py astribot_s1 --backend genesis     # S1 + Genesis
```

When the robot is omitted it falls back to the `$ROBOT_TYPE` environment variable (exported by `env.sh --robot`). The CLI argument takes precedence, so switching robots does not require re-sourcing:

```bash
source env.sh                                 # ROBOT_TYPE=T1
python3 astribot_simulation.py astribot_s1    # switch straight to S1
```

Press **Backspace** during simulation to reset the robot state.

### Published Topics and Real-time Factor

This release **publishes only control-related topics**: per-component joint states
(`/astribot_*/joint_space_states`) and the chassis IMU (`/astribot_whole_body/chassis_imu`).
Cameras, LiDAR, the LiDAR-integrated IMU and force/torque sensors are **not supported** --
see [Sensors](#sensors) below.

This is a deliberate trade to prioritize the real-time factor: measured RTF for S1 + MuJoCo
is around 0.99 (sim time 1:1 with wall clock). The simulation also throttles the human-view
window to about 17Hz and sleeps back to 1:1 when it runs faster than real time, so sim time
never races ahead of the wall clock and desynchronizes from VR teleoperation or the real robot.

Available runtime environment variables:

| Environment variable          | Effect                                             |
| ----------------------------- | -------------------------------------------------- |
| `ASTRIBOT_PACE_REALTIME=0`  | Disable the real-time pacing lock (run as fast as possible offline) |
| `ASTRIBOT_HUMAN_RENDER_HZ`  | Set the human-view window frame rate (default about 17Hz) |
| `ASTRIBOT_MUJOCO_PASSIVE=0` | Fall back to synchronous rendering on MuJoCo       |
| `ASTRIBOT_RTF_REPORT_SEC`   | RTF report interval in seconds (default 10, `0` disables) |
| `ASTRIBOT_DEBUG=1`          | Enable DEBUG-level logging                         |

---

## MINK Whole-Body Teleoperation

Use the `coordinated` profile to control both arms, the torso, and the mobile base in the T1 MuJoCo simulator. The profile uses the native URDF joint limits and locks torso yaw. The base turns when both end-effector targets orbit the chassis. Wrist rotation in place does not trigger base yaw. When the primary IK step leaves feasible joint freedom, the solver prefers a posture closer to SDK Home while preserving end-effector tracking and the assigned body motion. This profile is for simulation only.

### Launch the Simulator and Teleoperation

After installing the [MINK and Pico dependencies](#mink-ik-and-pico-teleoperation-dependencies), run both commands from the repository root on the same machine. Use the same `ASTRIBOT_COLLECT_SIM_DOMAIN` in both terminals (`87` by default).

**Terminal 1: Start the T1 physics simulation.** Run it in a graphical session. The robot starts at the SDK Home pose.

```bash
ASTRIBOT_COLLECT_SIM_DOMAIN=87 ASTRIBOT_MUJOCO_PASSIVE=1 bash scripts/run_sdk_simulation.sh
```

Start XRoboToolkit PC Service, connect the Pico, and enable **Controller** and **Send** in the headset. Turn off **Switch w/ A Button** so the controller can use **A** to calibrate. See the [Pico USB and input setup](README_TELEOP.md#跑官方仿真和-pico-遥操作). To verify the connection before starting teleoperation, run `bash scripts/check_xr_input.sh --wait 30 --duration 10`.

**Terminal 2: Start the MINK controller.** It connects to the running simulator and opens a separate MuJoCo viewer for SDK feedback.

```bash
ASTRIBOT_COLLECT_SIM_DOMAIN=87 bash scripts/run_coordinated_teleop.sh
```

| Pico control | Action |
| --- | --- |
| **A** | Calibrate the controller and robot poses for tracking. |
| **Left / right Grip** | Hold to track that hand. Release to keep that hand's end-effector target fixed in world coordinates. |
| **B** | Stop tracking and brake the base, then return the arms and torso to SDK Home. Press **A** again after the return. |
| **Y** | Start recording; press again to save. |
| **X** | Discard the current recording. |

### Set Teleoperation Parameters

Append these options to `scripts/run_coordinated_teleop.sh`. The values below are the wrapper's defaults.

| Option | Default | Effect |
| --- | --- | --- |
| `--scale` | `0.5` | Translation scale. A 10 cm hand movement requests a 5 cm end-effector movement. |
| `--hz` | `30` | Control loop frequency in Hz. |
| `--xr-startup-timeout` | `3600` | Seconds to wait for valid XR input and released A/B/X/Y buttons before acquiring control. |
| `--output` | A new session directory under `datasets/xrobotoolkit/sdk_simulation/` | Choose a session directory that does not already exist. |
| `--motion-config` | [`teleop/config/coordinated.json`](teleop/config/coordinated.json) | Load a JSON object with motion parameters. Omitted keys use the controller's built-in defaults. |

| Motion parameter | Default | How to tune it |
| --- | --- | --- |
| `base_translation_min_m` | `0.04` m | Minimum planar travel for shared two-hand translation. Raise it to reduce base response to small shared movements. |
| `fast_speed_enter_m_s` / `fast_speed_exit_m_s` | `0.18` / `0.10` m/s | Enter and leave fast planar assistance. The motion also has to meet direction, travel, and duration checks. Keep the exit speed below the entry speed. |
| `fast_base_share` / `fast_torso_share` | `0.55` / `0.25` | Shares of fast translation requested from the base and torso before the solver applies its limits. |
| `arm_assist_start` | `0.90` | Begin reach assistance near 90% of the arm's directional workspace, subject to measured reach and confirmation checks. See the [motion rules](teleop/COORDINATED.md#动作分配规则) before adjusting this threshold. |
| `common_distance_threshold_m` / `common_jerk_threshold_m_s3` | `0.12` m / `1.5` m/s³ | Let the base assist when the hands move in different directions but share enough planar travel or jerk. The shared travel gate still applies. |

For example, raise the shared translation threshold from 4 cm to 6 cm. Save a partial configuration and use it when starting or restarting the controller in terminal 2:

```bash
mkdir -p .tmp
cat > .tmp/coordinated-local.json <<'JSON'
{
  "base_translation_min_m": 0.06
}
JSON
ASTRIBOT_COLLECT_SIM_DOMAIN=87 bash scripts/run_coordinated_teleop.sh \
  --motion-config .tmp/coordinated-local.json \
  --output .tmp/coordinated_session
```

Use a fresh `--output` path for each session. See the [controller rules](teleop/COORDINATED.md) for separate speed, reach, rotation, and balance behavior.

---

## Detailed Usage

### Building the ROS Messages (first run, or after cleaning `astribot_msgs/`)

The custom service / action types under `astribot_msgs/` are generated at build time from the
`*.srv` / `*.action` files. The generated artifacts land in `astribot_msgs/install/` and are
**not committed to the repository**. If you skip this step, launching `astribot_simulation.py` shows:

```
ImportError: cannot import name 'RawRequest' from 'astribot_msgs.srv' (unknown location)
```

You only need to build once per clone (or again after adding new message types, switching ROS
version, or `git clean`-ing `astribot_msgs/{build,install,log}/`):

```bash
# The ROS environment and the conda environment must be activated first
source /opt/ros/humble/setup.bash             # or /opt/ros/noetic/setup.bash for ROS1
conda activate astribot_simulation

# build.sh symlinks the correct CMakeLists / package.xml for the current ROS version,
# then runs colcon build (ROS2) or cmake/make (ROS1)
bash scripts/build.sh
```

**`install.sh` already includes this step**, so a fresh install needs no manual build. You only need it after modifying message definitions or cleaning.

### Config File Lookup Order

Each `(robot_type, backend)` pair maps to one yaml under `config/astribot_<robot>/`:

| Backend     | YAML file    | Notes                                                                     |
| ----------- | ------------ | ------------------------------------------------------------------------- |
| `mujoco`  | `sim.yaml` | The single source of truth                                                |
| `genesis` | `sim.yaml` | The same file; per-backend differences live in `backend_overrides.<backend>` |

Both backends share the same per-robot `sim.yaml`; there are no longer separate per-backend files.

---

## Project Structure

```
astribot_simulation/
├── astribot_simulation.py         # Main entry point
├── env.sh                         # Environment activation (ROS / ASTRIBOT_SIMU_ROOT / ROBOT_TYPE)
├── pyproject.toml                 # Project metadata / version
├── requirements.txt               # Python dependencies
│
├── src/
│   ├── astribot_envs/             # Per-backend environment wrappers
│   │   ├── astribot_base_env.py       # Abstract base class (inherits gym.Env)
│   │   ├── astribot_mujoco_env.py     # MuJoCo backend
│   │   ├── astribot_genesis_env.py    # Genesis backend
│   │   ├── astribot_envs_factory.py   # Factory: loads config, builds the gym env
│   │   └── simulation_constants.py    # Timing derivation and constants
│   │
│   ├── simu_utils/                # Common utilities
│   │   ├── simu_common_tools.py       # Poses, point clouds, logging
│   │   ├── robot_ros_interface.py     # ROS1/ROS2 transceiver
│   │   ├── chassis_kinematics.py      # Omni-wheel kinematics and chassis controller stubs
│   │   ├── config_loader.py           # Six-layer config merge
│   │   ├── sim_config.py              # Config dataclasses (schema)
│   │   └── sensor_scheduler.py        # Sim-time-driven sensor sampling
│   │
│   └── sim_assets_tools/          # Mesh / texture processing tools
│
├── config/                        # YAML configs (see below)
├── astribot_scenes/               # Scene MJCF (s1 / t1)
├── astribot_descriptions/         # Bundled robot models and meshes
├── astribot_msgs/                 # Custom ROS messages / services / actions
├── scripts/                       # Install, build and verify scripts
└── docs/                          # Images and diagrams
```

---

## Architecture

`astribot_simulation` uses a factory pattern to support multiple backends, keeping cohesion high and coupling low.

### Class Diagram

<p align="center">
  <img src="docs/class_diagram.png" alt="Astribot Simulation Class Diagram" width="900">
</p>

### Design Notes

- **Unified API**: every backend environment inherits `AstribotBaseEnv` and is compatible with `gym.Env`.
- **Factory dispatch**: `AstribotEnvsFactory` dynamically loads the backend from the `simulator_type` derived from `--backend`.
- **Sim-to-real bridge**: `MultiRobotRosInterface` keeps simulation state strictly aligned with the ROS messages, making deployment to hardware seamless.

> **About the other backends:** environment modules for ManiSkill and Isaac Lab are still in the tree, but they are **immature and disabled in this release** -- they are neither installed nor exposed. `--backend` only accepts `mujoco` and `genesis`.

---

## Configuration Files

### File Layout

```
config/
├── simulation.yaml            # Shared: robot-independent physics/display/ROS/controller defaults
├── astribot_s1/
│   ├── sim.yaml               # S1 robot config
│   └── sensor_calib.json      # Camera intrinsics/extrinsics (optional, not enabled in this release)
└── astribot_t1/
    └── sim.yaml               # T1 robot config
```

The config has two layers, deep-merged at load time: the shared layer holds robot-independent
defaults, and the per-robot layer carries only what is specific to that robot (joint tables,
chassis geometry, scene). Each field's meaning, allowed values and range are also written as
**English comments** inside the yaml, so you can read them straight from the file.

### Shared Config (`config/simulation.yaml`)

| Field                         | Meaning                                                     |
| ----------------------------- | ----------------------------------------------------------- |
| `physics.physics_hz`        | Physics step rate (default 200). **The single frequency source**; `dt = 1/physics_hz` |
| `physics.control_hz`        | Control rate (default 50). `frame_skip = physics_hz / control_hz` is derived from it |
| `physics.gravity`           | Gravity vector, default `[0, 0, -9.81]`                   |
| `display.mode`              | `human` (GUI window) / `rgb_array` (off-screen) / `''` (no rendering) |
| `display.width/height/fps`  | Window resolution and refresh rate                          |
| `ros.domain_id`             | `ROS_DOMAIN_ID`; must match the SDK side to communicate   |
| `ros.qos_depth`             | ROS2 QoS queue depth                                        |
| `controller_config`         | **Global defaults** for controller gains and dynamics compensation, see below |
| `imu_topic` / `lid_topic` / `chassis_imu_topic` | Sensor topic names (placeholder fields, see the Sensors section) |
| `sensor_frequencies`        | Per-sensor sampling rates (placeholder fields)              |

> **Only change these two fields for timing**: `physics_hz` and `control_hz` are the single
> source of truth. `frame_skip` and `dt` are both derived by `resolve_timing()` and shared by
> the two backends -- do not hardcode them anywhere else.

### Per-robot Config (`config/<robot>/sim.yaml`)

| Field                     | Meaning                                                           |
| ------------------------- | ----------------------------------------------------------------- |
| `robot_type`            | Robot identifier (`s1` / `t1`), matching the directory name   |
| `robot_name`            | ROS topic prefix, default `astribot_whole_body`                  |
| `scene`                 | Scene name, resolved to `astribot_scenes/<robot>/<scene>/scene.xml` |
| `simulator_type`        | Backend class (`Mujoco` / `Genesis`), normally overridden by `--backend` |
| `chassis_type`          | Chassis type: `omni` (omni-directional wheels)                  |
| `chassis_fixed`         | `true` locks the chassis pose; more stable when only tuning the arms |
| `omni.*`                | Chassis wheel geometry: `wheel_radius`, `half_wheelbase`, `half_track`, etc. |
| `robot_list`            | Component list; determines which ROS topic groups are published    |
| `joint_names_list`      | **Joint names grouped by component**; the order must map 1:1 onto the MJCF actuator order |
| `vel_compensation_list` | Whether velocity feed-forward is enabled per component             |
| `controller_config`     | Gains and compensation for this robot (overrides the shared layer) |
| `object_names`          | Free-floating scene objects whose poses are published              |
| `backend_overrides`     | Override any of the fields above per backend, see below             |

> **The `joint_names_list` order is a hard constraint**: it maps one-to-one onto the MJCF
> actuator order, chassis first. A misordered list writes commands to the wrong joints.

Merge priority (low to high):

```
SimConfig defaults < simulation.yaml < per-robot sim.yaml < backend_overrides.<backend> < environment variables
```

`backend_overrides` lives in the per-robot `sim.yaml` and lists only the fields that differ from the default for that backend. For example on S1: MuJoCo uses `chassis_model: dynamic` (real roller physics) and raises `control_hz` to 100; Genesis uses `chassis_model: kinematic` (virtual joints, avoiding instability from high-speed roller contacts).

The scene is not a CLI argument; it comes from the `scene` field in the per-robot `sim.yaml` and resolves to `astribot_scenes/<robot>/<scene>/scene[_kinematic].xml`.

### Controller Config (`controller_config`)

Three-level priority: `per_joint` > `per_component.default_gains` > `default_gains`.

```yaml
controller_config:
  default_gains:                    # Global fallback
    position: {kp: 100.0, kd: 10.0}
    torque:   {kp: 0.0,   kd: 0.1}

  per_joint:                        # Exact per-joint config (highest priority)
    astribot_arm_right_joint_1:
      position: {kp: 100.0, kd: 10.0}   # mode=1
      torque:   {kp: 0.0,   kd: 2.0}    # mode=3, kp must be 0

  dynamics_compensation:
    enabled: true
    modes: [1, 2, 3]                # Which control modes get compensation
    components:
      gravity: true                 # g(q)
      coriolis: true                # C(q,qd)*qd
      inertia: false                # M(q)*qdd (off by default, see the Joint Space Command section)
      friction: false               # Not implemented (the model has no Coulomb friction)
```

| Field               | Meaning                                                              |
| ------------------- | -------------------------------------------------------------------- |
| `position.kp`     | Position gain -> MuJoCo `gainprm[0]`; also sets `biasprm[1] = -kp` |
| `position.kd`     | Velocity damping -> absolute value of MuJoCo `biasprm[2]`. **Should match the MJCF** |
| `torque.kp`       | Position gain for mode=3, **must be 0** (real-robot semantics)    |
| `torque.kd`       | Small damping for mode=3, **must be configured per joint** (it differs per joint on the real robot) |
| `modes`           | Modes in which compensation applies; a mode not listed gets no feed-forward |
| `components.*`    | Individual switches for the three dynamics terms                     |

> **`position.kd` is velocity damping, not the position feedback coefficient.** The three
> MJCF `biasprm` slots are, in order: bias, position feedback (`-kp`), velocity damping
> (`-kd`). Historically kd was filled with the kp value, inflating damping by 10x; it is now
> aligned with the real MJCF values.

> ### About the sensor fields (important)
>
> `camera_names` and `sensor_names` in the per-robot `sim.yaml`, and `sensor_frequencies`,
> `imu_topic`, `lid_topic` in `simulation.yaml`, are all **placeholder fields kept only to
> keep the schema stable**.
>
> **This release does not support cameras or LiDAR.** These fields being empty or at their
> defaults does not mean "fill them in and it will work". The corresponding code paths are
> not sufficiently validated, so **do not modify these fields to try to enable sensors** --
> that leads to unpredictable simulation behaviour. The only sensor that actually works is
> the chassis IMU (`astribot_chassis_base_imu_gyro` in `sensor_names`).
>
> Sensor support will be provided properly in a later release.

---

## Sensors

> **This release does not support sensors.** The simulation paths for cameras, LiDAR, the
> LiDAR-integrated IMU and force/torque sensors are not mature, so they are **uniformly
> disabled** in the release, with no switch to turn them on (`--profile` has been removed
> from the CLI). Please do not try to enable them by editing the config -- those code paths
> are not sufficiently validated and may make the simulation unstable or the data untrustworthy.

| Sensor                  | MuJoCo            | Genesis           |
| ----------------------- | ----------------- | ----------------- |
| Camera RGB              | Not supported     | Not supported     |
| Camera depth            | Not supported     | Not supported     |
| Camera point cloud      | Not supported     | Not supported     |
| LiDAR point cloud       | Not supported     | Not supported     |
| LiDAR-integrated IMU    | Not supported     | Not supported     |
| Force / torque sensor   | Not supported     | Not supported     |
| **Chassis IMU**   | **Supported** | **Supported** |

**The only usable sensor topic** is the chassis IMU:

- `/astribot_whole_body/chassis_imu` -- `std_msgs/Float64MultiArray`, 9 values
  (rpy, angular velocity, linear acceleration), semantically aligned with the real robot, 200Hz by default.

The `camera_names: []` and `sensor_names: [...]` fields in the per-robot `sim.yaml` are kept as **schema placeholders**; please leave them as they are. Camera and LiDAR support will come in a later release.

## Joint Space Command

To control the joints directly, the robot exposes joint-space command topics (e.g. `/astribot_arm_left/joint_space_command`). The meaning of the command depends on the control mode:

| `mode` | Control mode | Command dimension | Meaning | Feed-forward |
| ------ | ------------ | ----------------- | ------- | ------------ |
| `1` | Position control | 7-14 | **First 7 values**: target joint positions; **last 7 values**: target joint velocities (velocity feed-forward) | Yes |
| `2` | Velocity control | 7 | Target velocity per joint | Yes |
| `3` | Torque control (zero-force drag / Zero-G) | 7 | **Additional** torque per joint, usually all zeros | Yes |

### Dynamics Feed-forward Compensation

All three modes add a dynamics feed-forward term, controlled by `controller_config.dynamics_compensation`:

```
compensation = M(q)*qdd + C(q, qd)*qd + g(q)
```

Every term is computed from the **measured feedback state** `q, qd, qdd` (matching the real
robot's middle layer; no desired acceleration is used). Terms can be toggled individually via
`components`: `gravity` and `coriolis` are on by default, `inertia` is off by default (`qdd`
is a noisy second-order signal that couples with the controller output within the same step;
enabling it measurably slows convergence).

### Torque Control (mode=3) and Zero-force Drag

On the real robot, zero-force drag works like this: the torque command from the SDK is
**passed straight through**, the middle layer adds the dynamics feed-forward, and a small
damping term is applied (desired velocity zero, **position gain kp = 0**):

```
joint torque = torque command + dynamics compensation - kd * qd
```

The simulation implements the same chain, so when the SDK sends all-zero torques the arm
**holds its current pose** instead of dropping -- that is zero-force drag: push the arm and it
moves along, release it and it stays where you left it.

The damping `kd` is configured **per joint** through the `torque` section of `controller_config` (`kp` must be 0):

```yaml
astribot_arm_right_joint_1:
  position: {kp: 100.0, kd: 10.0}   # mode=1
  torque:   {kp: 0.0,   kd: 2.0}    # mode=3: kp must be 0
```

> **Note:** the current `torque.kd` values are empirical, chosen to match the real robot's
> order of magnitude but **not calibrated for feel**, so the zero-force drag damping does not
> match the real robot exactly. The control chain semantics are aligned, but sim-to-real
> force-control accuracy is not guaranteed.

**Tip:** when using the **Astribot SDK** you generally do not need to worry about these details -- refer to the SDK documentation. When sending joint commands directly, make sure the command dimension matches the control mode.

---

## Scene Files (`astribot_scenes/`)

The `astribot_scenes/` directory holds MuJoCo MJCF scene definitions organized by robot model and environment type. Each scene contains the ground, walls, lighting and optional props (such as a table).

### Directory Layout

```
astribot_scenes/
├── s1/                    # S1 robot scenes
│   ├── floor/                 # Empty floor (basic testing)
│   ├── table/                 # Room with a table (manipulation tasks)
│   └── warehouse/             # Warehouse environment (SLAM verification)
└── t1/                    # T1 robot scenes
    ├── floor/
    ├── table/
    └── warehouse/
```

### Scene Variants

Each scene directory contains two MJCF files:

- **`scene.xml`** -- the full scene with a **dynamic chassis** (real wheels, roller contacts, full physics)
- **`scene_kinematic.xml`** -- the **kinematic chassis** scene (virtual joints, visual-only wheels, faster and more stable)

The active variant is selected via `backend_overrides.mujoco.chassis_model` in `config/<robot>/sim.yaml`:

```yaml
backend_overrides:
  mujoco:
    chassis_model: dynamic      # uses scene.xml
    # chassis_model: kinematic  # uses scene_kinematic.xml
```

### Available Scenes

|          Robot | Scene         | Description                             |
| -------------: | ------------- | --------------------------------------- |
| **s1** | `floor`     | Empty flat ground, good for basic mobility and arm testing |
|                | `table`     | 3-wall room + table, for manipulation and SLAM verification |
|                | `warehouse` | 30x30m warehouse-style layout with perimeter walls and obstacles, for SLAM patrol verification |
| **t1** | `floor`     | Empty flat ground                       |
|                | `table`     | Room with a table                       |
|                | `warehouse` | Same layout as s1, with the t1 robot model |

### Scene Selection

The scene is selected via the `scene` parameter in `config/<robot>/sim.yaml`:

```yaml
scene: floor      # default: empty floor
# scene: table    # room with a table
# scene: warehouse # warehouse environment (supported on both s1 and t1)
```

The scene MJCF is included into the robot's top-level MJCF like this:

```xml
<include file="../../astribot_scenes/<robot>/<scene>/scene.xml"/>
```

### Adding a Custom Scene

To create a new scene:

1. Create a directory under `astribot_scenes/<robot>/<scene_name>/`
2. Add `scene.xml` and `scene_kinematic.xml` (copy an existing scene as a template)
3. Adjust the ground, walls, props and lighting as needed
4. Update `config/<robot>/sim.yaml` to reference your scene

---

## Bundled Robot Descriptions and ROS Messages

[`astribot_descriptions/`](astribot_descriptions/) contains the S1 and T1 URDF, MJCF, meshes, and textures. [`astribot_msgs/`](astribot_msgs/) contains the ROS message and service definitions. A normal clone includes these files and all mesh contents. See [upstream sources and revisions](VENDORED_SOURCES.md) before updating these directories.

---

## Scripts

The release ships only three scripts:

| Script                    | Purpose                                                                        |
| ------------------------- | ------------------------------------------------------------------------------ |
| `scripts/install.sh`    | **Full install**: Miniconda (if missing) + Conda environment + all dependencies + ROS message build |
| `scripts/build.sh`      | **Rebuild `astribot_msgs` on its own**, only needed after changing message definitions |
| `scripts/verify_env.sh` | **Environment self-check**: version validation + config parsing + dual-backend launch smoke test |

> Miniconda is installed automatically by `install.sh`; the installer is no longer shipped with the repository.

---

## Documentation

- Environment wrappers: [`src/astribot_envs/`](src/astribot_envs/)
- Config examples: [`config/astribot_s1/`](config/astribot_s1/), [`config/astribot_t1/`](config/astribot_t1/)
- Utility modules: [`src/simu_utils/`](src/simu_utils/)

---

## Troubleshooting

| Symptom                                          | Cause and fix                                                                        |
| ------------------------------------------------ | ------------------------------------------------------------------------------------ |
| `ImportError: cannot import name 'RawRequest'` | ROS messages not built -> `bash scripts/build.sh`                                 |
| MuJoCo reports missing mesh files / model fails to load | Check that `astribot_descriptions/` is present and that your scene points to the bundled model. |
| `ModuleNotFoundError: rclpy`                   | Wrong activation order -> `conda activate` first, then `source /opt/ros/.../setup.bash` |
| Genesis reports `no valid context` / fails to start | No GPU or no display -> set `ASTRIBOT_GENESIS_HEADLESS=1`, or use `--backend mujoco` |
| RTF noticeably below 1.0                         | Lower the window frame rate with `ASTRIBOT_HUMAN_RENDER_HZ`, or close the GUI window (`display.mode: ''`) |
| Robot state looks wrong, topic data is garbled   | Multiple simulation processes may be competing for the same topics -> `pkill -f astribot_simulation.py` and restart a single instance |

---

## Contributing

Issues and pull requests are welcome. Please make sure `bash scripts/verify_env.sh` passes before submitting.

---

## License

BSD 3-Clause License, see [LICENSE](LICENSE).

---

## Acknowledgements

Thanks to the [MuJoCo](https://mujoco.org/) and [Genesis](https://genesis-world.readthedocs.io/) teams.
