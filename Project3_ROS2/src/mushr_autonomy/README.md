# MuSHR autonomy on ROS 2

The `autonomy` node adapts the standalone `CircuitMission` to ROS observations. The same mission object owns route selection, progress, the active reference, the original Clarabel MPC, and the original corridor and terminal checks. The controller consumes the in-process reference with its speed and curvature profile. The ROS plan and horizon topics expose that reference for inspection. One node owns the drive publisher.

## Launch modes

From the workspace root with the Milestone C/D dependencies installed:

```bash
source .vscode/ros-jazzy.bash
colcon build --packages-select mushr_mujoco_bridge mushr_localization mushr_autonomy --symlink-install
source scripts/bridge_env.bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST FASTDDS_BUILTIN_TRANSPORTS=UDPv4
```

| Mode | Launch |
| --- | --- |
| Manual bridge | `ros2 launch mushr_mujoco_bridge bridge.launch.py` |
| Localization and perception | `ros2 launch mushr_localization pipeline.launch.py` |
| Autonomy shadow mode | `ros2 launch mushr_autonomy autonomy.launch.py` |
| Physical closed loop in MuJoCo | `ros2 launch mushr_autonomy autonomy.launch.py enabled:=true` |

Shadow mode computes plans and MPC candidates while the vehicle remains at rest. The enabled launch uses the existing 12 m technical circuit sector with one obstacle. `config`, `localization_config`, and `bridge_config` accept alternate YAML files. Keep the surveyed circuit, sector start and length consistent across all three. The tested configuration uses the default frame names, aligned scan cadence and a wall-time factor of 0.50. The sector endpoint is the mission goal. Explicitly enabling the autonomy launch gives it the `/drive` authority. The manual command examples apply to the other launch modes.

## Interfaces

| Interface | Message and use |
| --- | --- |
| `/odometry/filtered`, `/wheel/odometry` | `nav_msgs/Odometry` at a common measurement stamp in map and odom |
| `/joint_states`, `/imu/data`, `/imu/velocity` | Stamped native ROS observations for bounded forward projection |
| `/map`, `/perception/lidar/occupied_cells`, `/scan` | OccupancyGrid, PointCloud2 and LaserScan at a common scan stamp. The adapter checks cloud/grid agreement and uses the static LiDAR transform. |
| `/perception/camera/detections` | `vision_msgs/Detection2DArray` original red-object detection used by the mission speed guard |
| `/mushr/bridge/diagnostics` | Prior actuator-boundary speed target used for the next command conversion |
| `/mushr/autonomy/plan`, `/prediction`, `/reference_horizon` under the same prefix | `nav_msgs/Path` active route, MPC predicted poses and reference horizon |
| `/mushr/autonomy/goal` | `geometry_msgs/PoseStamped` surveyed goal in map |
| `/mushr/autonomy/status`, `/mushr/autonomy/events` | `DiagnosticArray` solver, navigation and safety status, timings, replanning and rejoin events |
| `/drive` | `AckermannDriveStamped`, command authority when enabled |

The autonomy launch uses reliable sensor streams. Goal and active route retain the latest sample with transient-local QoS. MPC paths and diagnostics are reliable volatile. The drive uses reliable volatile keep-last 1. TF ownership stays with the bridge, raw odometry and localizer.

## Timing and safety

The filtered state represents the source observation timestamp. This launch sets the localizer reorder window to 100 ms while leaving the standalone EKF and the localization-only profile intact. The controller requires a matched raw/filtered observation at most 300 ms old in simulation time, recent native inputs, current paired occupancy/scan data, and actuator feedback from the previous control boundary. It projects the corrected state forward with the existing Ackermann transition model, using timestamped accelerometer and steering inputs. It also advances the independent raw pose with the existing measured-twist integrator for the corridor check. The projection produces a current estimate without adding observations to the EKF. The scan-based near-field guard uses the scan-time pose and the projected current pose.

The control period is 100 ms in simulation time. The nominal decision starts 20 ms into the cycle for the next actuator boundary. A steady clock bounds stalled streams and solver work. The bridge's watchdog checks both simulation and steady age with its existing 350 ms setting. A playback or simulation stall also pauses the application of physics steps.

MPC returns acceleration and virtual front-wheel steering. The adapter requests the previous applied drive target plus acceleration times 0.1 s, clamped to the original speed limit. The Ackermann acceleration field carries the magnitude limit. The bridge still maps speed to wheel-tendon control, applies rate limits and provides the final actuation. The autonomy profile treats a zero-speed request as a physical halt at the actuator boundary. The mission's obstacle, corridor, solver and terminal checks take precedence. Missing, stale, invalid or late data command a stop. A solver fault latches until the next epoch. Missing commands age out in the bridge watchdog. The bridge also checks that the graph has exactly one expected publisher on the drive topic before accepting commands and at each control boundary.

The gate relies on the isolated ROS graph and node identity as reported by Jazzy. Keep one autonomy launch per ROS domain. Diagnostics expose missed ticks and measured timing. Trace files can be enabled using `trace_path` on autonomy and `trace_dir` on the localizer. The bridge audit correlates receive and apply by command stamp. Diagnostic truth is enabled only in the verification process.

## Development verification

Run the package checks from a separate workspace following the [external regression guide](../../../MuSHR_Project3_archive/functional-cleanup-2026-12-04/development/README.md).

## Full circuit

The full-circuit profile applies `full_circuit: true` to the bridge, localizer and autonomy node. This selects the original closed reference and closed-course obstacle policy. The three YAML files must agree. From the workspace root with `scripts/bridge_env.bash` sourced and localhost DDS configured as above, run:

```bash
ROS_DOMAIN_ID=50 "$MUSHR_SIM_PYTHON" scripts/milestone_g/evaluate_mission.py smoke
ROS_DOMAIN_ID=51 "$MUSHR_SIM_PYTHON" scripts/milestone_g/evaluate_mission.py lap --seed 11 --obstacles 2
```

The harness writes the launch command and configs, timing logs, and replay-compatible physics under `$MUSHR_OUTPUT_DIR/runs/`. The combined demo puts this evidence in the run’s `simulation_recording/` directory. `ros_cdr/manifest.json` maps streams to message types. Each record has a little-endian `uint64` monotonic arrival time in nanoseconds and `uint32` payload size, followed by ROS CDR bytes. Raw ROS sensor and trajectory streams are stored separately from evaluation-only physical truth. Recompute metrics offline with `scripts/milestone_g/evaluate_mission.py reanalyze --recording DIRECTORY`.
