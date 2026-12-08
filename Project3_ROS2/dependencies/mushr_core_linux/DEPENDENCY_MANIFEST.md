# Linux-compatible MuSHR core for Project 3

This bundle preserves the validated Ubuntu implementation of the Projects 1 and 2 package `mushr-projects`. Both this revision and the older Windows implementation report version `0.1.0`. Use the source fingerprint below to identify this revision. It covers the exact source, configuration, vendor and packaging bytes. All payload files retain their original relative paths.

Compared with the older Windows source, this revision provides a raw RGB acquisition method and separately importable RGB detector, shared wheel/IMU dead reckoning and EKF observation helpers, surveyed-wall correction, mission inputs for externally estimated state and integrity, portable replay, and Python 3.12 packaging. The original model and vendored MPC revision is `4cd28c49f97eb0aaba5224dd353c0c8c1b711275`.

## Consumers

| Project 3 consumer | Core paths and interfaces |
| --- | --- |
| `mushr_mujoco_bridge` | `simulation/` provides `Plant`, actuation, model and circuit geometry. `navigation/sensing.py` provides native, LiDAR and raw RGB acquisition. `applications/autonomy.py`, `circuits/` and the JSON configs provide scenes and schedules. `visualization/capture.py` records physics snapshots. |
| `mushr_localization` | `navigation/estimation.py` provides `DeadReckoning`, `Filter` and `observe_native`. `navigation/wall_matching.py` provides surveyed wall correction. `navigation/circuit.py` and `navigation/observations.py` provide the occupancy and observation interfaces. `navigation/perception.py` provides the RGB detector. |
| `mushr_autonomy` | `circuits/`, `navigation/circuit.py`, `navigation/mission.py` and `navigation/planning.py` provide the path and mission, including external state and integrity inputs. `control/` and the vendored `cvxpy_mpc` source provide the controller and MPC. |
| Demonstration, numerical evaluation and ROS regression checks | `applications/tracking.py` supplies reference error metrics. `visualization/` provides the shared capture, reconstruction and replay API. The CLI and its companion app modules preserve the portable core verification and standalone commands. |
| Model, integrity and packaging | `third_party/` contains the pinned MPC code, YAML, Nano XML, its included XML and three meshes. `resources.py` resolves the external root and verifies vendor bytes. `pyproject.toml` and the two requirements files provide the Python 3.12 package and dependency specification. `COLCON_IGNORE` keeps the core outside ROS package discovery. |

The included `THIRD_PARTY_NOTICES.md` preserves PythonRobotics attribution and its MIT notice. `third_party/mpc_python/LICENSE` retains the upstream MPC and model license. `third_party/mpc_python.sha256` preserves the validated vendor integrity manifest.

## Restore and install on Ubuntu 24.04 or WSL2

Restore the complete Project 3 directory to a Linux filesystem. Keep this bundle at `dependencies/mushr_core_linux` beneath the Project 3 root. The Project 3 activation script sets the resource root to this bundle and uses the external simulation Python.

Install Jazzy, system Colcon, the Ackermann and vision message packages, rosbag2 with MCAP, `python3-venv` and the EGL/Mesa libraries from the [Project 3 installation guide](../../README.md#setup-on-ubuntu-2404-or-vs-code-remote-wsl). The Python dependency pins are in [requirements-linux-py312.txt](requirements-linux-py312.txt). They include MuJoCo core, GLFW, PyOpenGL, NumPy, SciPy, CVXPY, Clarabel, OSQP, headless OpenCV, PyYAML, Pillow and Matplotlib, plus their transitive dependencies and build tooling.

From the restored Project 3 root, run `bash scripts/setup_runtime.bash` and then `source scripts/bridge_env.bash`. The external installer verifies `SHA256SUMS`, installs the core wheel into the venv and builds the three ROS packages. Model and configuration resources are resolved from this verified source bundle. If restoring from a filesystem that dropped Unix modes, use `chmod +x scripts/milestone_g/{demo,bag}.sh` before running the [demonstration guide](../../docs/DEMONSTRATION.md).

## Exact transfer inventory

Source revision: `sha256:5465c249557f61c12a9b182f2a184f7fb9428052e3280dad99fd3368ab7eea0c` (SHA-256 of the sorted [payload checksum list](SHA256SUMS)).

The transfer contains **50 files**. The 48 original payload files total **10,436,259 bytes**. This document and `SHA256SUMS` are transfer metadata.

| Relative path | Bytes | SHA-256 |
| --- | ---: | --- |
| `.gitattributes` | 33 | `2de505af6b20bdb6cb6a40f59dc3e3d5d8960aab118d4253625a3eaec9c0dd8a` |
| `.gitignore` | 41 | `84d93a3f983e3528b01def38f85d5b64ca2392b64629ecc0c19ab93aa1187b92` |
| `COLCON_IGNORE` | 0 | `e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855` |
| `THIRD_PARTY_NOTICES.md` | 1,926 | `85f08920c5605d3a463bb8f00df4354e1a295874720d03cd4b60488f8a9fbbcd` |
| `configs/circuits/technical_v1.json` | 28 | `72c7b7b6f5e90d5d48a2cf6750f51e8dfdf65a10f0b5d361dfb481ce6fda25d2` |
| `configs/project1/experiments.json` | 688 | `cd79c91975efb5281e0350c2119aca635a9180688aac25fae3c10d7ef9e3965b` |
| `configs/project2/navigation.json` | 1,030 | `bf98b0e8d20c6f04f144b1ccb8a5a8a5bacf22d32785791ea5b5356e2021bc67` |
| `pyproject.toml` | 534 | `5cc0f57f8a31f17cd1afb1c7ae16df5b343f2544c49e4a657ab290e620c7e0bd` |
| `requirements-linux-py312.in` | 213 | `1a7fa65dc9e56382de8db3a0dfbf02b9190a8402f04660cfb6afed35e5e302f8` |
| `requirements-linux-py312.txt` | 477 | `1a53b572630ccc8002609b4300ed2d2e4f91fba4e64561af0f58b48e7d0658c0` |
| `src/mushr_projects/__main__.py` | 3,836 | `6c8e724c062a106a3ae8d1db681a5d2dfea01bac555f760b13ec8861bfff0b85` |
| `src/mushr_projects/applications/autonomy.py` | 7,116 | `f142605c07163d0eb9afb6978caae3625a7040e91921a46eacd6ab2d21937163` |
| `src/mushr_projects/applications/circuit.py` | 7,881 | `d940793ef617f2f4dff4ab27f6e377e2aca847563a6fc83a6c625f97993f5f9e` |
| `src/mushr_projects/applications/tracking.py` | 4,382 | `1e61089525ea4fb455638e26963ae633366271be22b91a823c512007690ebaf0` |
| `src/mushr_projects/circuits/__init__.py` | 5,127 | `3702f193ef303bcb24a67b99133e5f24a1cad312fd0e7162977b2eedfdd820e5` |
| `src/mushr_projects/circuits/technical.py` | 7,315 | `657c0c06ebad02fef5238f8be373bc6b9c95722d506b9a8ce5fcc6408f4f9672` |
| `src/mushr_projects/control/__init__.py` | 93 | `dadc9700bd42621360149fd7a327cbeff72b06e11731d9430f302cc9653f783a` |
| `src/mushr_projects/control/controller.py` | 4,964 | `d343c0e751519fce30393666ce9dafe357b5e8fd7f1b5cf55353743e746bfaa6` |
| `src/mushr_projects/control/reference.py` | 4,823 | `f259cfd04f59f97f7c9a4480689d681d6975d721425963508d5d16ac9c99827f` |
| `src/mushr_projects/navigation/circuit.py` | 13,794 | `e22ea8c9b27ff3ed4818a61f5685f4393ca5342f9643f580d58fd46e91004f92` |
| `src/mushr_projects/navigation/estimation.py` | 4,583 | `bf89c56b23e6e3c8584b634634eab41f78c889df7f1d466590c2fca6c8fb921d` |
| `src/mushr_projects/navigation/mission.py` | 5,521 | `f4d0ede16ba9e19fe2feac06320e84050abc3159e9ebfae02651ac6472905148` |
| `src/mushr_projects/navigation/observations.py` | 799 | `448bb458a15889dfbccfa898e450cd9942c39063eab8213f67f7900db777d711` |
| `src/mushr_projects/navigation/perception.py` | 691 | `57b22f952b69e813d716c558f3407a832353cebc8773feeebfffedd7099322ef` |
| `src/mushr_projects/navigation/planning.py` | 4,449 | `898b046060fcf700039fc2377e57537884d4f10d4a13aef3b73557dc1f5b920b` |
| `src/mushr_projects/navigation/sensing.py` | 5,672 | `b93d4ef93e7b59c85b3a0cb994cd7c34afdb46130f5c9ec94a776b374a19846e` |
| `src/mushr_projects/navigation/wall_matching.py` | 4,645 | `91ba45417b513efcb1fad897752d7c89526c95128463772ed85f453050340a66` |
| `src/mushr_projects/resources.py` | 1,307 | `2733204eb813b17fe2f8e66ab82c4e0f5c8ad84d101711f42b5d3a61662e63bf` |
| `src/mushr_projects/simulation/__init__.py` | 9,544 | `62d081ed7968379952953a6ece8267ec2997cd97acde36b4db0ebfb6d0e56d28` |
| `src/mushr_projects/simulation/barriers.py` | 2,539 | `1364cd33bdc3fa25fe8d40e4e9d720d3fc330f874b54637166e60fef7bd7020b` |
| `src/mushr_projects/visualization/capture.py` | 7,744 | `a99d2a6c701ed2f41a3a7552c12a82d92f7244707ae207c07cb6809c08f7a64a` |
| `src/mushr_projects/visualization/cli.py` | 3,695 | `f51e197d7bcbd0ed68d8388dcccd8a79c6cd7389ca5d86eea9b4a99d9a218d48` |
| `src/mushr_projects/visualization/hud.py` | 6,511 | `73e47f6491c31d914d860ea57a6f27edf01d972ae3738ba39cab0bb3c7f504a3` |
| `src/mushr_projects/visualization/overlays.py` | 3,836 | `98db1cbb10daeb40ea0e881f44af6ca5ab2e63b20446a7c196d3679af71ed214` |
| `src/mushr_projects/visualization/reconstruction.py` | 5,084 | `b715bb60ff1d3a854b415f796651ac167ed1c902f52d74b4158ce745fe591b7c` |
| `src/mushr_projects/visualization/replay.py` | 18,912 | `10edb85762432115ae9df7481adfb0b70d19cb10053b8c3677ff179d0afdb1aa` |
| `src/mushr_projects/visualization/topdown.py` | 4,546 | `c505d061d99d24cc205d1f591d5dc3fcb38e74234ea0d094c99dc281e11a7fd9` |
| `third_party/mpc_python.sha256` | 1,270 | `bb79a9905fe0a2c19537c497c4d3d975a691a395aa48f84fc703354333ceda32` |
| `third_party/mpc_python/LICENSE` | 1,087 | `0acbd0567ea96e14d961badac20738e02e811d603b7386bb06cc826585b62815` |
| `third_party/mpc_python/mpc_python/config/mpc.yaml` | 1,747 | `abe88e518bdad6b26c629473678c73cdb4d8438928aca8b5286a5ceddbb0974b` |
| `third_party/mpc_python/mpc_python/cvxpy_mpc/__init__.py` | 28 | `8c8bded0cca171b15a9821cd3a797cb44af253ca4904cfd7a5bfa9082ae682fb` |
| `third_party/mpc_python/mpc_python/cvxpy_mpc/cvxpy_mpc.py` | 21,966 | `cff44979497754d670ecf9eee252c16ebb162ea5261eb4e8636c335dccdd0905` |
| `third_party/mpc_python/mpc_python/cvxpy_mpc/utils.py` | 11,951 | `4240cd44cc30224b5a831373e8aaea6a5a9d71541ae363183a291fdbbe474dd5` |
| `third_party/mpc_python/mpc_python/models/mushr/cars/base_car/buddy.xml` | 4,411 | `72daaa90bb2a47a6e647144669e53a6d1571fe9f80f00573fb1f9c50416b0091` |
| `third_party/mpc_python/mpc_python/models/mushr/cars/meshes/mushr_base_nano.stl` | 9,995,734 | `249282dff5b81bdffb6d67edd30aa2a78b0ccee5085c6a495d21a65b16201d79` |
| `third_party/mpc_python/mpc_python/models/mushr/cars/meshes/mushr_wheel.stl` | 118,684 | `772e0ea11c531d9d837d7ffada4e37573fa601d6c91e0513011703ffa3376eaf` |
| `third_party/mpc_python/mpc_python/models/mushr/cars/meshes/mushr_ydlidar.stl` | 123,884 | `e2008c40790d3072ed2a8228547ee21a343c9f79096b6aa3ed005ec924a9b363` |
| `third_party/mpc_python/mpc_python/models/mushr/mush_nano.xml` | 1,118 | `0c7dbc694325f10b3ad6d6f8f8b4786160f3a501807d2f0c5414a4af2ac4f8a4` |
| `SHA256SUMS` | 5,177 | `5465c249557f61c12a9b182f2a184f7fb9428052e3280dad99fd3368ab7eea0c` |
| `DEPENDENCY_MANIFEST.md` | 11,365 | Transfer inventory |

Original transfer size: **10,452,801 bytes**.
