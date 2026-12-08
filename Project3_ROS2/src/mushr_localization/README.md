# MuSHR sensor processing in ROS 2

The adapters reuse the standalone rear-axle odometry, EKF, wall matcher, rolling grid and RGB detector. They consume stamped ROS observations.

| Node | Inputs | Outputs |
| --- | --- | --- |
| `wheel_odometry` | Exact stamp match of joint states, IMU and modeled IMU-site body velocity. Latched wheel radius and sensor epoch. | `/wheel/odometry` (`nav_msgs/Odometry`) and `odom → base_link` |
| `localization` | Same native sample, actual `/scan`, static LiDAR TF, raw odometry and surveyed launch/circuit configuration | `/odometry/filtered` (`nav_msgs/Odometry`), `map → odom`, `/map` (`nav_msgs/OccupancyGrid`), and `/perception/lidar/occupied_cells` (`sensor_msgs/PointCloud2`) |
| `rgb_perception` | Exact stamp match of `/camera/image_raw` and `/camera/camera_info` | `/perception/camera/detections` (`vision_msgs/Detection2DArray`) |

The bridge publishes `/imu/velocity` as `geometry_msgs/Vector3Stamped`, in m/s in the modeled IMU frame. The wheel radius is published on `/mushr/wheel_radius` as a transient-local `std_msgs/Float64`. A transient-local `std_msgs/UInt64` on `/mushr/sensor_epoch` records the new simulation epoch in nanoseconds when the bridge resets. Acquisition cadence and sensor noise are inherited from the standalone drivers.

The bridge retains one reliable transient-local copy of the first acquired joint, IMU, velocity and scan message under `/mushr/initial/`. The adapters use those original stamps and suppress duplicate copies of a live sample. The snapshot protects surveyed startup and does not add sensor acquisitions.

## Launch

Complete the [external runtime setup](../../README.md#setup-on-ubuntu-2404-or-vs-code-remote-wsl), then activate and launch from the Project 3 checkout.

```bash
source scripts/bridge_env.bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4
ros2 launch mushr_localization pipeline.launch.py
```

The launch accepts `config:=/path/to/pipeline.yaml` and `bridge_config:=/path/to/bridge.yaml`. Keep the circuit, sector start and sensor frame prefix consistent in both files. The combined launch waits for the sensor subscriptions before it starts the bridge. Use `with_bridge:=false` with an existing bridge and reset it to the surveyed spawn once the adapters are ready. The default topics match the bridge. For independently launched components, use standard ROS remappings to pair custom topic names. To move the vehicle, use the short simulation-clock-stamped Ackermann command in the [bridge guide](../mushr_mujoco_bridge/README.md).

```bash
ros2 topic echo --once /wheel/odometry
ros2 topic echo --once /odometry/filtered
ros2 topic echo --once /perception/camera/detections
ros2 topic echo --once /mushr/localization/diagnostics
ros2 run tf2_ros tf2_echo map base_link
```

In an independently configured graph, run a single adapter with `ros2 run --prefix "$MUSHR_SIM_PYTHON" mushr_localization wheel_odometry --ros-args -p use_sim_time:=true`. The other executable names are `localization` and `rgb_perception`.

## Frame ownership and data semantics

- `wheel_odometry` integrates the original midpoint measured-twist equation. It owns `odom → base_link` and keeps its pose independent of wall corrections. The raw pose begins at the odom origin. Both twists are expressed at the rear axle, with the original 0.153 m IMU lever-arm correction. The planar pose/twist blocks carry the existing uncertainty model. Diagonal `1e6` entries explicitly mark unestimated z/roll/pitch and their twist axes for consumers of the 6×6 matrices.
- `localization` initializes at the configured surveyed sector start. The surveyed wall faces come from the same technical-circuit definition and inner barrier edges that the simulator uses to construct the course. The `map` frame uses those surveyed coordinates. The EKF applies velocity, wheel and gyro corrections, then surveyed-wall corrections through the existing observable-subspace and innovation gates.
- The localizer owns `map → odom`, formed from estimated map pose times inverse raw odom pose. The bridge owns `base_link → sensor frames`. Geometry lookup uses static LiDAR TF. The ground-truth pose publisher is an opt-in evaluation interface on the bridge.
- The 0.08 m rolling occupancy grid uses estimated pose and the original evidence updates. Values are −1 unknown, 0 observed below the occupancy threshold and 100 occupied. The occupied-cell cloud contains grid centers at z=0 in `map`, including observed wall cells.
- The RGB detector emits red-obstacle candidate pixel boxes with the same header as the paired calibrated RGB image. The original detector supplies neither class confidence nor 3D pose, so the hypothesis array is empty. Image and camera-info validation preserves the native optical geometry.

## Synchronization and QoS

The combined launch uses reliable, volatile sensor streams with keep-last 50 on both ends. The bridge-only launch retains best-effort SensorDataQoS. If connecting to that default bridge with `with_bridge:=false`, set `reliable_sensors:=false` on the pipeline launch. Initial samples, wheel radius and epoch use reliable transient-local QoS. Odometry, grid, occupied cells, detections and diagnostics use reliable volatile QoS. The standard TF2 broadcasters own dynamic and static TF transport.

The native adapter joins three simultaneous observations by exact acquisition stamp. RGB joins image and calibration the same way. Nodes commit queued events in stamp order using a simulation-clock watermark. Raw/RGB allow 100 ms of reordering and localization allows 300 ms. Reliable subscriptions also wait for stream progress, bounded by a three-simulation-second stall limit. At a shared stamp the EKF applies native corrections before scan matching. Between native samples it predicts to the scan stamp using the most recent measured IMU/steer input. TF has a separate three-second pairing window. If raw odometry is delayed, the filtered estimate can publish while TF waits for an exact or bracketing raw pose. Only the raw pose used for TF is interpolated.

Late, duplicate, malformed and incomplete inputs are counted. After the configurable maximum native gap (default 300 ms), the adapters wait for a new epoch. The localizer also waits for a new epoch if it misses the first native sample at the surveyed spawn. Reset clears pending old events and reinitializes the estimator/map at the surveyed pose while preserving raw odom continuity. When a finite bridge run stops publishing clock, the uncommitted reordering tail remains buffered. The last confirmed transform can therefore lag the final simulation sample.

## Development verification

Run the package checks from a separate workspace following the [external regression guide](../../../MuSHR_Project3_archive/functional-cleanup-2026-12-04/development/README.md).

