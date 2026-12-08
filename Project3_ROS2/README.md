# MuSHR Project 3 — ROS 2 autonomous navigation

Project 3 is the ROS 2 integration stage of the MuSHR robotics series. It runs a simulated MuSHR Nano in MuJoCo and connects stamped sensors, state estimation, obstacle perception, path planning, and model predictive control (MPC) through ROS 2 Jazzy. The Linux-compatible MuSHR computational core is bundled with this checkout.

## Architecture

```mermaid
flowchart LR
    B["MuJoCo bridge · physical Nano"] -->|"Stamped ROS sensors and clock"| L["Raw odometry · EKF · RGB · rolling occupancy"]
    L -->|"Estimates, detections and map"| A["Autonomy · shared circuit planner and Clarabel MPC"]
    A -->|"AckermannDriveStamped on /drive"| B
    B -->|"LiDAR and applied actuator feedback"| A
    B -->|"Physics snapshots and actuator audit"| E["Offline MuJoCo replay and plots"]
    B -->|"Sensors, clock and static TF"| R["rosbag2 MCAP and evaluator CDR"]
    L -->|"ROS estimates and perception"| R
    A -->|"Plans, predictions and safety status"| R
    R --> E
```

- **`mushr_mujoco_bridge`** owns 10 ms physics steps, stamped IMU, joint, LiDAR and RGB acquisitions, static sensor TF, and final actuation. It validates Ackermann commands and enforces the 350 ms command watchdog.
- **`mushr_localization`** runs ROS adapters for raw wheel/IMU odometry, surveyed-wall LiDAR corrections, EKF estimation, a rolling occupancy grid, and RGB obstacle detections. Raw odometry publishes `odom → base_link`, and the localizer publishes `map → odom`.
- **`mushr_autonomy`** checks observation freshness, selects the active route, and sends MPC commands using ROS observations and applied actuator feedback. Enabled autonomy is the single publisher authorized to drive the vehicle. The evaluator alone uses the optional ground-truth pose to score a run.

The ROS packages handle transport, timing, frame transforms, launch configuration, and command authority. The bundled core supplies the Nano model, sensor simulation, estimation and perception algorithms, circuit geometry, planning, and MPC.

## Repository structure

```text
.
├── src/
│   ├── mushr_mujoco_bridge/
│   │   ├── mushr_mujoco_bridge/    # Physics, sensors, and actuator interface
│   │   ├── launch/
│   │   └── config/
│   ├── mushr_localization/
│   │   ├── mushr_localization/     # Odometry, EKF, occupancy, and RGB nodes
│   │   ├── launch/
│   │   └── config/
│   └── mushr_autonomy/
│       ├── mushr_autonomy/         # ROS planning and MPC adapter
│       ├── launch/
│       └── config/
├── dependencies/
│   └── mushr_core_linux/
│       ├── src/
│       │   └── mushr_projects/     # Reusable algorithms and standalone CLI
│       ├── configs/               # Circuit and experiment definitions
│       ├── third_party/
│       │   └── mpc_python/         # Vendored MPC, model, and meshes
│       └── requirements-linux-py312.txt
├── scripts/
│   ├── setup_runtime.bash
│   ├── bridge_env.bash
│   └── milestone_g/               # Demo, bag, evaluation, plots, and video
├── docs/
│   └── DEMONSTRATION.md
└── results/
    └── autonomous_navigation_demo/
        └── full_circuit_three_obstacles/
            ├── simulation_recording/
            ├── ros2_recording/
            ├── replay/
            ├── performance_plots/
            └── autonomous_navigation_replay.mp4
```

## Operating modes

| Mode | What it runs |
| --- | --- |
| Bridge only | MuJoCo plant, ROS sensors, and a stamped Ackermann command interface |
| Localization pipeline | Bridge plus wheel/IMU odometry, EKF, occupancy, RGB, and TF |
| Autonomy shadow mode | Planning and MPC candidates with drive publication disabled |
| Enabled autonomy launch | Closed-loop tracking, obstacle avoidance, and terminal stopping on the default 12 m circuit sector with one obstacle |
| Recorded smoke and full lap | Nine simulated seconds on the full-circuit reference, or a complete 44 m circuit mission |

The bundled Python core also exposes standalone `track` and `navigate` commands. Its tracking scenarios and Pure Pursuit option belong to that CLI. The ROS demo wrapper exposes `smoke` and `lap`.

## Setup on Ubuntu 24.04 or VS Code Remote WSL

Configure the Jazzy APT repository, then install the system packages. [ROS Jazzy Ubuntu instructions](https://github.com/ros2/ros2_documentation/blob/jazzy/source/Installation/Ubuntu-Install-Debs.rst)

```bash
sudo apt update
sudo apt install ros-jazzy-ros-base ros-dev-tools python3-venv \
  libegl1 libegl-mesa0 libgl1-mesa-dri ros-jazzy-ackermann-msgs \
  ros-jazzy-vision-msgs ros-jazzy-rosbag2 ros-jazzy-rosbag2-storage-mcap
```

From the Project 3 checkout root, install the runtime once. This creates a Python 3.12 environment with the pinned dependencies and builds the three ROS packages with system Colcon. The runtime directory is external to the checkout. Use a separate directory for each independently installed checkout.

```bash
export MUSHR_RUNTIME_DIR="$HOME/.local/share/mushr-project3"
bash scripts/setup_runtime.bash
```

In subsequent Bash terminals, enter the checkout root and activate the existing runtime. The activation script sources Jazzy and the Project 3 overlay. It uses `$MUSHR_RUNTIME_DIR/venv/bin/python` for simulation unless you explicitly set `MUSHR_SIM_PYTHON` to an installed interpreter. ROS CLI commands use system Python. The runtime also stores Colcon build and install files, logs, and caches.

```bash
export MUSHR_RUNTIME_DIR="$HOME/.local/share/mushr-project3"
source scripts/bridge_env.bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST FASTDDS_BUILTIN_TRANSPORTS=UDPv4
ros2 pkg executables mushr_autonomy
ros2 bag list storage
```

## Run Project 3

Choose one command at a time after activation. When observing a live run from another terminal, activate the runtime there and use the same ROS domain.

```bash
# Plant and sensors
ROS_DOMAIN_ID=60 ros2 launch mushr_mujoco_bridge bridge.launch.py

# Plant, localization, and perception
ROS_DOMAIN_ID=60 ros2 launch mushr_localization pipeline.launch.py

# Autonomy shadow mode
ROS_DOMAIN_ID=60 ros2 launch mushr_autonomy autonomy.launch.py

# Enabled 12 m navigation sector
ROS_DOMAIN_ID=60 ros2 launch mushr_autonomy autonomy.launch.py enabled:=true

# Short recorded smoke
ROS_DOMAIN_ID=61 scripts/milestone_g/demo.sh smoke 29 1

# Recorded 44 m laps, seed 11
ROS_DOMAIN_ID=62 scripts/milestone_g/demo.sh lap 11 2
ROS_DOMAIN_ID=62 scripts/milestone_g/demo.sh lap 11 3
```

The bundled CLI also runs a standalone tracking disturbance scenario and standalone circuit navigation.

```bash
"$MUSHR_SIM_PYTHON" -m mushr_projects track --scenario disturbance --controller mpc
"$MUSHR_SIM_PYTHON" -m mushr_projects navigate --circuit technical_v1 --seed 11 --obstacles 3
```

## Record, inspect, and replay

`demo.sh` starts and finalizes MCAP recording and saves the evaluator’s ROS observations, MuJoCo physics states, mission metrics, and logs. Both smoke and lap use `$MUSHR_RUNTIME_DIR/outputs/` when `MUSHR_OUTPUT_DIR` is unset. The wrapper creates the directories it needs and adds a numbered suffix when a scenario directory already exists. An explicit fourth argument must be a new directory below the output root.

To save a future demonstration alongside the retained runs, select the repository's results directory explicitly. The dry run previews the next available path.

```bash
export MUSHR_OUTPUT_DIR="$PWD/results/autonomous_navigation_demo"
scripts/milestone_g/demo.sh --dry-run lap 11 3
ROS_DOMAIN_ID=62 scripts/milestone_g/demo.sh lap 11 3
```

The direct evaluator defaults to a unique directory under `$MUSHR_OUTPUT_DIR/runs/` after activation. The separate `bag.sh` helper takes an explicit bag path. Replay preparation, plotting, and rendering use sibling output paths by default and accept explicit destinations.

To inspect the retained three-obstacle run, use the commands below. Set `run` to the path printed by the wrapper to inspect a new run instead.

```bash
run="$PWD/results/autonomous_navigation_demo/full_circuit_three_obstacles"
recording="$run/$(cat "$run/recording_path.txt")"
bag="$run/ros2_recording"

cat "$recording/mission_results.json"
scripts/milestone_g/bag.sh info "$bag"
"$MUSHR_SIM_PYTHON" scripts/milestone_g/check_bag.py info "$bag"
```

For ROS playback, run `scripts/milestone_g/bag.sh play "$bag"`. It uses inspection domain 89 by default, publishes under `/mushr/inspection`, and excludes `/drive`.

To reconstruct a video and generate plots from the recorded states, use a fresh output directory. The offline renderer restores the saved MuJoCo states without stepping physics.

```bash
work="$(mktemp -d)"
export MUJOCO_GL=egl LIBGL_ALWAYS_SOFTWARE=1 LP_NUM_THREADS=2
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1

"$MUSHR_SIM_PYTHON" scripts/milestone_g/evidence.py prepare "$recording" "$work/replay" &&
"$MUSHR_SIM_PYTHON" scripts/milestone_g/plots.py "$recording" "$work/replay" "$work/performance_plots" &&
"$MUSHR_SIM_PYTHON" scripts/milestone_g/evidence.py render --software "$work/replay" &&
"$MUSHR_SIM_PYTHON" scripts/milestone_g/check_video.py \
  "$work/replay" "$work/autonomous_navigation_replay.mp4"
```

[Recording guide](docs/DEMONSTRATION.md#inspect-the-recording-and-ros-bag) · [Live diagnostics](docs/DEMONSTRATION.md#live-diagnostics) · [Workspace layout](docs/DEMONSTRATION.md#run-layout) · [Bridge guide](src/mushr_mujoco_bridge/README.md) · [Localization guide](src/mushr_localization/README.md) · [Autonomy guide](src/mushr_autonomy/README.md)

## Recorded results

### Technical V1 full circuit · seed 11 · three obstacles

The mission completed successfully with two recorded bypass and rejoin episodes. The planner logged bypasses at 13.1 and 56.3 simulated seconds and rejoins at 30.5 and 72.9 seconds. [Mission results and events](results/autonomous_navigation_demo/full_circuit_three_obstacles/simulation_recording/mission_results.json)

| Metric | Recorded result |
| --- | ---: |
| Ordered route progress | 44.00 / 44.00 m |
| Time to finish | 83.62 simulated s |
| Physical contacts | 0 |
| Minimum obstacle / barrier clearance | 0.297 / 0.361 m |
| Physical cross-track RMSE | 0.246 m |
| Raw odometry / EKF planar RMSE | 42.37 / 7.84 mm |
| Final position error | 4.59 mm |
| Peak physical speed in the final measured second | 0.00372 m/s |

Planar localization RMSE compares timestamp-aligned estimates to the evaluator’s physical pose. The run logged 445 accepted surveyed-wall updates. The evaluator captured 8,950 physics states, 434 LiDAR scans, and 434 RGB images. The separate MCAP contains 21,643 messages. The replay timeline has 5,370 frames at 60 FPS, matching the sample count and 1280 × 720 dimensions in the MP4 container. [Replay inventory](results/autonomous_navigation_demo/full_circuit_three_obstacles/replay/inventory.json) · [Bag metadata](results/autonomous_navigation_demo/full_circuit_three_obstacles/ros2_recording/metadata.yaml) · [Replay timeline](results/autonomous_navigation_demo/full_circuit_three_obstacles/autonomous_navigation_replay.timeline.json)

![Technical V1 circuit with the planned and actual trajectories from the three-obstacle ROS lap](results/autonomous_navigation_demo/full_circuit_three_obstacles/performance_plots/planned_vs_actual_trajectory.png)

[Replay MP4](results/autonomous_navigation_demo/full_circuit_three_obstacles/autonomous_navigation_replay.mp4) · [Tracking plot](results/autonomous_navigation_demo/full_circuit_three_obstacles/performance_plots/trajectory_tracking.png) · [EKF plot](results/autonomous_navigation_demo/full_circuit_three_obstacles/performance_plots/ekf_localization.png) · [Controller timing](results/autonomous_navigation_demo/full_circuit_three_obstacles/performance_plots/controller_timing.png) · [Diagnostics PDF](results/autonomous_navigation_demo/full_circuit_three_obstacles/performance_plots/diagnostics.pdf) · [ROS MCAP](results/autonomous_navigation_demo/full_circuit_three_obstacles/ros2_recording/ros2_recording_0.mcap)

### Timing on WSL2

The evaluator observed 86.62 simulated seconds over 183.67 wall seconds from mission release, about 0.47× real time. MPC solve time was 34.72 ms at p95 and command publish-to-receipt time was 2.16 ms at p95, both in wall time. Controller state age was 120 ms at p95 in simulation time. The run logged five late solves, one missed controller slot, and eight watchdog activations. [Timing metrics](results/autonomous_navigation_demo/full_circuit_three_obstacles/simulation_recording/mission_results.json)

## Third-party code and assets

The Nano model, meshes, trajectory utilities, and vendored MPC come from the pinned `mpc_python` snapshot under its upstream MIT license. The bundled core credits PythonRobotics for Pure Pursuit and the cubic path connection. [Third-party notices](dependencies/mushr_core_linux/THIRD_PARTY_NOTICES.md) · [Vendored MIT license](dependencies/mushr_core_linux/third_party/mpc_python/LICENSE) · [Vendored checksums](dependencies/mushr_core_linux/third_party/mpc_python.sha256)
