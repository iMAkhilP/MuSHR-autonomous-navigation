# MuSHR MuJoCo bridge

The `mushr_mujoco_bridge` package runs one `bridge` executable. It uses the standalone Nano plant and instrument drivers. The launch file runs the bridge executable with the reusable core Python 3.12 venv and keeps Colcon and the ROS CLI on Ubuntu's system Python.

## Build and launch in WSL

Complete the [external runtime setup](../../README.md#setup-on-ubuntu-2404-or-vs-code-remote-wsl), then activate and launch from the Project 3 checkout.

```bash
source scripts/bridge_env.bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 launch mushr_mujoco_bridge bridge.launch.py
```

The launch default uses headless software EGL and an open-ended simulation. Copy `config/bridge.yaml` and pass `config:=/absolute/path/to/bridge.yaml` to change startup parameters. Positive `duration_s` ends the run at that simulated duration and must align with 0.01 s. The circuit uses the requested sector to locate the spawn and obstacles. The barriers still describe the full circuit, and the sector boundary imposes no driving policy. Set `circuit: ""` and `obstacles: 0` for the open plant. Each sensor, the clock and static TF can be toggled independently. Use the same `ROS_DOMAIN_ID` and discovery range in both terminals. Consumers of the bridge clock should set `use_sim_time: true` and use the same clock topic.

`startup_delay_s` allows DDS discovery before the first tick. `scan_phase_ticks` changes the acquisition phase within the 5 Hz LiDAR cycle and defaults to zero. Neither setting changes the physics timestep or sensor cadence.

Use the launch argument `reliable_sensors:=true` for reliable streaming. The default uses SensorDataQoS. The first joint, IMU, velocity and scan messages of each epoch are also retained on `/mushr/initial/` with reliable transient-local QoS for surveyed localization startup.

In another terminal, with the bridge running:

```bash
source scripts/bridge_env.bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 topic list -t
ros2 topic info /scan --verbose
ros2 topic echo --once /imu/data --qos-reliability best_effort
ros2 topic echo --once /tf_static --qos-durability transient_local
timeout -s INT 3s ros2 topic pub --use-sim-time -r 20 /drive \
  ackermann_msgs/msg/AckermannDriveStamped \
  '{header: auto, drive: {speed: 0.4, steering_angle: 0.10}}'
ros2 service call /mushr/bridge/reset std_srvs/srv/Trigger '{}'
```

The command publisher stamps in simulation time. Give it a fresh stamp for each message. Target speed is signed in m/s and steering is the virtual front-wheel angle in radians. A positive acceleration or steering-velocity field tightens the corresponding magnitude limit. Zero leaves the plant limit in effect. The bridge rejects a nonzero jerk limit because the actuator API does not expose a jerk constraint. A blank frame or the configured rear-axle `base_link` is accepted. Missing, invalid and stale input leaves the drive halted.

The autonomy profile sets `command_authority_node` and `halt_on_zero_speed`. That profile requires a sole expected publisher and applies the physical halt path for a zero-speed command. The manual profile keeps the standard velocity-target behavior.

## Timing and frames

The bridge owns physics and commands on a single executor. A steady timer paces one 0.01 s MuJoCo step per callback. The integer simulation tick schedules all sensors. Slower rendering can reduce wall-clock throughput. Sensor timestamps and physics intervals stay in simulation time. The 10 Hz actuator boundary uses the latest eligible command. A watchdog also checks expiry each physics tick using both the simulation stamp and steady receive age. Reset clears the command, restores the spawn pose and seeded sensor sequence, and starts a new plant epoch while the published clock remains monotonic.

`base_link` is the horizontal rear-axle origin at chassis-origin height, with x forward, y left and z up. The static children are `imu_link`, `lidar_link` and `camera_optical_frame`. The bridge derives their extrinsics from the model and sensor configuration. Camera optical axes are x right, y down, z forward. The TF tree contains only these three static transforms. The default `$MUSHR_OUTPUT_DIR/bridge/run_*/` directory contains separate `received.jsonl` and `applied.jsonl` audits, including evaluation-only physical speed.

| Topic or service | Interface | Simulated rate or access |
| --- | --- | --- |
| `/clock` | `rosgraph_msgs/msg/Clock` | 100 Hz, best effort, volatile, depth 1 |
| `/joint_states` | `sensor_msgs/msg/JointState` | 10 Hz, SensorDataQoS |
| `/imu/data` | `sensor_msgs/msg/Imu` | 10 Hz, SensorDataQoS |
| `/imu/velocity` | `geometry_msgs/msg/Vector3Stamped` | 10 Hz, SensorDataQoS, native IMU-site body velocity |
| `/scan` | `sensor_msgs/msg/LaserScan` | 5 Hz, SensorDataQoS |
| `/points` | `sensor_msgs/msg/PointCloud2` | 1 Hz, SensorDataQoS |
| `/camera/image_raw`, `/camera/camera_info` | `sensor_msgs/msg/Image`, `sensor_msgs/msg/CameraInfo` | 5 Hz, SensorDataQoS |
| `/tf_static` | `tf2_msgs/msg/TFMessage` | Reliable, transient local, depth 1 |
| `/drive` | `ackermann_msgs/msg/AckermannDriveStamped` | Reliable, volatile, depth 1 |
| `/mushr/bridge/diagnostics` | `diagnostic_msgs/msg/DiagnosticArray` | 10 Hz, reliable, volatile, depth 10 |
| `/mushr/bridge/reset` | `std_srvs/srv/Trigger` | ROS service QoS |
| `/mushr/wheel_radius`, `/mushr/sensor_epoch` | `std_msgs/msg/Float64`, `std_msgs/msg/UInt64` | Reliable, transient local, depth 1 |
| `/mushr/evaluation/physical_pose` | `geometry_msgs/msg/PoseStamped` | Optional evaluation-only interface, off by default |

Vision publishes raw noisy RGB and calibrated ideal-pinhole intrinsics. The IMU publishes angular velocity and specific force with the configured measurement variances and flags orientation unavailable. The scan publishes all original planar rays. Finite values are valid returns, positive infinity denotes a free ray, and NaN denotes an invalid reading or dropout. Rays within each scan are acquired simultaneously. The cloud contains all valid returns from the four-elevation native scan in the LiDAR frame.

## Development verification

Run the package checks from a separate workspace following the [external regression guide](../../../MuSHR_Project3_archive/functional-cleanup-2026-12-04/development/README.md).

