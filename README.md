# MuSHR tracking and autonomous navigation

## Overview

Project 1 establishes the MuSHR Nano simulation and trajectory-control foundation. It runs model predictive control (MPC) and Pure Pursuit against the physical MuJoCo plant. Project 2 reuses that plant and control interface, adding simulated sensors, state estimation, local planning, obstacle avoidance, and autonomous navigation. Both projects share the `mushr_projects` Python package.

Project 3 brings the MuJoCo MuSHR Nano into ROS 2 Jazzy, connecting sensor and actuator interfaces, localization, perception, planning, and closed-loop autonomous navigation. Projects 1 and 2 run as standalone Python/MuJoCo applications on Windows without ROS 2.

## Features and implementation

- **Physical simulation.** The bundled MuSHR Nano model runs at a fixed 10 ms timestep. Steering and wheel actuation, chassis motion, and contact are evaluated in MuJoCo. The circuit uses collision-enabled barriers and a default driving width of 2.10 m.
- **Trajectory control.** The local adapter prepares rear-axle state and reference horizons, tunes the **bundled `mpc_python` CVXPY MPC**, and handles signed braking on solver failure. Pure Pursuit provides a comparison controller. Project 1 includes one-shot solver failure and a lateral chassis-force experiment.
- **Sensor-based navigation.** Project 2 fuses simulated wheel, inertial, and body-velocity observations with LiDAR localization in an EKF. On the circuit it registers LiDAR to surveyed wall faces, updates a rolling occupancy map, plans around obstructions, and rejoins the route. Red-object RGB detections can reduce speed. Physical pose is retained for evaluation.
- **Recording and replay.** Recordings retain physical states, requested and applied controls, planning overlays, and sensor observations where applicable. Offline tools render the recorded motion and reconstruct a LiDAR point cloud in the estimated map frame.

## Software architecture

| Package | Responsibility |
|---|---|
| `applications/` | Standalone tracking, navigation, and circuit mission orchestration |
| `circuits/` | Track geometry, reference construction, and ordered circuit progress |
| `control/` | MPC integration, Pure Pursuit, and rear-axle reference generation |
| `navigation/` | Sensor acquisition, EKF, wall registration, occupancy, planning, and mission supervision |
| `simulation/` | Vehicle model loading, fixed stepping, actuator limits, contact, and clearance |
| `visualization/` | Recording, offline replay, top-down plots, and LiDAR reconstruction |
| `configs/` and `_vendor/` | Packaged scenario settings, model XML and meshes, and credited upstream MPC and trajectory code |

## Demonstration results

### Project 1 — Vehicle Simulation and Trajectory Tracking

All five simulation experiments met the configured terminal criteria. Cross-track error uses the lateral component of the displacement from the closest point on the recorded reference segments to the physical rear axle at each 100 ms observation. Terminal errors use the final physical position and wrapped chassis heading relative to the reference endpoint.

| Experiment | Simulated duration | Cross-track RMSE / peak absolute error | Terminal position / heading error |
|---|---:|---:|---:|
| [Spline MPC](results/project1/spline-mpc/) | 11.50 s | 2.70 / 4.89 mm | 32.78 mm / 0.79° |
| [Lateral offset, MPC](results/project1/offset-mpc/) | 9.20 s | 98.36 / 250.00 mm | 30.08 mm / 0.005° |
| [Lateral offset, Pure Pursuit](results/project1/offset-pursuit/) | 10.70 s | 89.92 / 250.00 mm | 1.41 mm / 0.077° |
| [One-shot solver failure](results/project1/solver-failure/) | 9.40 s | 0.0044 / 0.0095 mm | 30.77 mm / 0.001° |
| [Lateral disturbance](results/project1/disturbance/) | 10.80 s | 0.117 / 0.469 mm | 3.73 mm / 0.007° |

The offset runs shared a 0.25 m initial lateral offset, which set the peak error in both. MPC met the stopping criteria 1.50 s sooner. Pure Pursuit had lower cross-track RMSE and ended closer to the goal in this pair of runs.

At 2.00 s the injected solver exception produced a `−1.50 m/s²` braking request. Speed fell from 0.697 m/s to 0.670 m/s by the next control update at 2.10 s, when the recorded solver status returned to `ok`. In the disturbance run, the physical trace recorded the 8 N lateral force for 30 physics steps over `[2.00, 2.30)` s. The largest sampled lateral deviation was 0.469 mm at 2.30 s.

![Simulated MuSHR rear axle tracking a spline reference under MPC](results/project1/spline-mpc/trajectory.png)

*The simulated MuSHR follows the spline reference under MPC control.*

[Spline MPC replay](results/project1/spline-mpc/replay.mp4) · [Replay timeline](results/project1/spline-mpc/replay.timeline.json) · 1280 × 720, 60 FPS, 691 frames

### Project 2 — Autonomous Navigation and State Estimation

The autonomous navigation system completed one full lap of Technical Racing Circuit V1 with seed 11 and three obstacles. The results below come from the recorded simulation data.

| Measure | Result |
|---|---:|
| Circuit reference / ordered physical progress | 44.000 m / 43.996 m |
| Completed laps / simulated duration | 1 / 81.10 s |
| Obstacle or barrier contacts / minimum clearance | 0 / 0.297 m |
| Terminal signed speed / physical stop hold | −0.00164 m/s / 1.20 s |
| Centerline cross-track RMSE / maximum absolute error | 0.248 m / 0.549 m |
| Obstacle bypasses / route rejoins | 2 / 2 |
| EKF / raw dead-reckoning planar position RMSE | 4.287 mm / 65.407 mm |
| Physics states / planar LiDAR scans / RGB frames | 8,111 / 406 / 406 |

Maximum absolute centerline error comes from the recorded motion samples. Position RMSE compares each estimate with the physical rear-axle XY position over 812 aligned samples.

Clearance is the minimum MuJoCo geometry distance between a vehicle collider and any modeled obstacle or circuit barrier, sampled during the run. The obstacle and barrier minima were 0.297 m and 0.362 m respectively. The two bypasses began at 12.8 s and 53.8 s, with rejoins at 29.8 s and 70.8 s. Centerline error includes the intentional departures during bypasses.

![Technical Racing Circuit V1 with obstacles, physical and estimated rear-axle trajectories, local bypasses, and rejoin markers](results/project2/full_lap_3_obstacles/trajectory.png)

[Mission metrics](results/project2/full_lap_3_obstacles/metrics.json) · [Motion CSV](results/project2/full_lap_3_obstacles/motion.csv) · [Localization updates](results/project2/full_lap_3_obstacles/localization.json) · [LiDAR preview](results/project2/full_lap_3_obstacles/lidar_point_cloud.png) · [Point cloud PLY](results/project2/full_lap_3_obstacles/lidar_point_cloud.ply) · [Recording directory](results/project2/full_lap_3_obstacles/)

[Full-lap replay](results/project2/full_lap_3_obstacles/autonomous_navigation_replay.mp4) · [Replay timeline](results/project2/full_lap_3_obstacles/autonomous_navigation_replay.timeline.json) · 1280 × 720, 60 FPS, 4,867 frames

### Project 3 — ROS 2 Autonomous Navigation

The ROS 2 Jazzy stack connects the MuJoCo MuSHR Nano to stamped sensor topics and an Ackermann actuator interface. It combines wheel/IMU odometry with LiDAR-corrected EKF localization, detects obstacles, and uses local planning and MPC to navigate the circuit and stop at the finish. The demonstration saves ROS messages in an MCAP bag and MuJoCo states for offline replay.

The recorded demonstration completed the Technical V1 full circuit with seed 11 and three obstacles.

| Metric | Recorded result |
|---|---:|
| Ordered route progress | 44.00 / 44.00 m |
| Time to finish | 83.62 simulated s |
| Physical contacts | 0 |
| EKF planar RMSE | 7.84 mm |
| Final position error | 4.59 mm |

![Planned and actual trajectories from the three-obstacle ROS 2 lap](Project3_ROS2/results/autonomous_navigation_demo/full_circuit_three_obstacles/performance_plots/planned_vs_actual_trajectory.png)

[Project 3 README](Project3_ROS2/README.md) · [Demonstration guide](Project3_ROS2/docs/DEMONSTRATION.md) · [ROS 2 full-lap replay](Project3_ROS2/results/autonomous_navigation_demo/full_circuit_three_obstacles/autonomous_navigation_replay.mp4)

## Installation

Projects 1 and 2 use the `mushr-mpc` Conda environment on Windows. Project 3 runs in its dedicated ROS 2 Jazzy environment on Ubuntu 24.04, including under WSL2. The Windows checkout stores the ROS 2 workspace, and Project 3 executes from the Ubuntu environment. [Project 3 setup and execution](Project3_ROS2/README.md)

Use Windows PowerShell with Conda initialized. Run the following from the repository root. [Environment specification](environment.yml) · [Windows dependency pins](requirements-win-py311.txt) · [Package metadata](pyproject.toml)

```powershell
conda env create -f environment.yml
conda activate mushr-mpc
```

For a standard installation, run `python -m pip install --no-deps .`. For an editable installation that imports directly from this checkout, run `python -m pip install --no-deps -e .`. Choose one installation mode. The Conda environment supplies the dependencies, and the package includes its project-specific resources. In an existing environment with the editable installation already present, activate it and proceed to the commands below.

```powershell
python -m pip check
python -B -c "from mushr_projects.resources import ROOT; print(ROOT)"
```

For the editable workflow, the printed path should resolve to this checkout’s `src/mushr_projects`. Offscreen RGB capture and replay require a working Windows OpenGL driver.

## Project 1 execution

From the repository root with `mushr-mpc` activated and the editable package available, run the following in PowerShell. The two lateral-offset runs use the same straight reference and 0.25 m initial offset. The one-shot MPC exception occurs at 2.00 simulated seconds and exercises bounded signed braking and subsequent recovery. The disturbance applies an 8 N world-frame lateral chassis force from 2.00 s up to 2.30 s, using Pure Pursuit in this demonstration.

Set a fresh output directory, then run each scenario you want to record.

```powershell
$out = "results\project1\$(Get-Date -Format 'yyyyMMdd-HHmmss-fff')"

python -B -m mushr_projects track --scenario spline --controller mpc --record "$out\spline-mpc"
python -B -m mushr_projects track --scenario lateral_offset --controller mpc --record "$out\offset-mpc"
python -B -m mushr_projects track --scenario lateral_offset --controller pure_pursuit --record "$out\offset-pursuit"
python -B -m mushr_projects track --scenario solver_failure --controller mpc --record "$out\solver-failure"
python -B -m mushr_projects track --scenario disturbance --controller pure_pursuit --record "$out\disturbance"
```

Each capture retains `trajectory.npz`, `metadata.json`, and `overlays.json`. The CLI summary and metadata report run status and fault events. The physical trace contains requested commands, applied controls, and chassis wrench.

To render a selected run, use its recording directory.

```powershell
$run = "$out\spline-mpc"
python -B -m mushr_projects plot $run "$run\trajectory.png"
python -B -m mushr_projects replay $run "$run\replay.mp4" --fps 60 --nearest
```

## Project 2 execution

From the same activated PowerShell session, record one lap with the same seed and obstacle count as the demonstration. The timestamp gives each new recording a distinct path.

```powershell
$stamp = Get-Date -Format 'yyyyMMdd-HHmmss-fff'
$lap = "results\project2\technical-v1-seed11-3obs-$stamp"
python -B -m mushr_projects navigate --circuit technical_v1 --seed 11 --laps 1 --obstacles 3 --record $lap
Get-Content -Raw -LiteralPath "$lap\metrics.json" | ConvertFrom-Json
```

A shorter run uses `--sector 0 12 --obstacles 1` in place of `--laps 1 --obstacles 3` and a fresh output directory. Both circuit commands retain the metrics, motion CSV, physical trajectory, route revisions, localization diagnostics, odometry and EKF telemetry, and sensor recordings.

## Replay, plotting and LiDAR reconstruction

Run these against the recording directory in `$lap`. They read the recording and write the requested media alongside it.

```powershell
python -B -m mushr_projects plot $lap "$lap\trajectory.png"
python -B -m mushr_projects replay $lap "$lap\replay.mp4" --fps 60 --nearest
python -B -m mushr_projects reconstruct $lap "$lap\lidar_point_cloud.ply" --voxel 0.06 --preview "$lap\lidar_point_cloud.png"
```

Replay restores saved physics states and evaluates forward kinematics without rerunning the simulation. The recording keeps 10 ms physics snapshots, with separate timestamps for controller requests, odometry, EKF and sensor observations. At 60 FPS, `--nearest` uses the closest recorded state. `--interpolate` displays intermediate poses. MP4 output is 1280 × 720 by default, with a timeline sidecar that records frame times and selected state times. The `--interactive` option opens the native viewer for recorded samples.

## Repository structure

```text
MuSHR/
├── src/
│   └── mushr_projects/
│       ├── applications/          # CLI workflows
│       ├── circuits/              # Track geometry and progress
│       ├── configs/               # Circuit and experiment settings
│       ├── control/               # Controllers and reference generation
│       ├── navigation/            # Estimation, mapping and planning
│       ├── simulation/            # MuJoCo plant and contacts
│       ├── visualization/         # Recording, plots and replay
│       ├── _vendor/
│       │   ├── mushr/             # Vehicle model, meshes and BSD notice
│       │   └── mpc_python/        # MPC, trajectory utilities and MIT notice
│       ├── __main__.py            # Package entry point
│       └── resources.py           # Package resource loader
├── results/
│   ├── project1/                  # Tracking and fault-response recordings
│   └── project2/                  # Full-lap recording and figures
├── Project3_ROS2/
│   ├── src/                       # ROS 2 packages
│   ├── dependencies/              # Bundled Linux-compatible core
│   ├── scripts/                   # Runtime and demonstration tools
│   ├── docs/                      # Demonstration guide
│   ├── results/                   # ROS 2 demonstration evidence
│   └── README.md                  # Project 3 documentation
├── README.md
├── environment.yml                # Conda environment specification
├── requirements-win-py311.txt     # Windows dependency pins
├── pyproject.toml                 # Python package metadata
└── THIRD_PARTY_NOTICES.md         # Third-party attribution and licenses
```

## Acknowledgments and licensing

The physical model and meshes come from MuSHR. The MPC implementation and trajectory utilities come from Marcello Carfagno’s `mpc_python`. The local Pure Pursuit and path-connection implementations draw on PythonRobotics examples. The applicable third-party notices and licenses are listed separately. The original project code currently has no public license. [Third-party notices](THIRD_PARTY_NOTICES.md)

