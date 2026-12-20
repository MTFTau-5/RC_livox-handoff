# RC_livox-handoff

**RC_lixvo: Small-field LiDAR mapping and relocalization**

[中文 README / Chinese documentation](README.zh-CN.md)

RC_lixvo is a ROS 2 Jazzy project for Livox MID-360 online mapping and map-based relocalization. It combines the official FAST-LIO2 frontend, an optional 15-state ESKF, BTC + Scan Context++ place recognition, geometric verification, and a GTSAM iSAM2 Pose3 backend. The repository also includes a keyboard-driven MuJoCo + RViz2 simulator and the RC 2027 field assets needed to reproduce the demo.

- **Default input:** MID-360 point cloud and built-in IMU. The backend can run directly from existing FAST-LIO2 output.
- **Optional fusion:** External M-G365 IMU and three-wheel odometry, both disabled by default.
- **Main outputs:** Local and global poses, an online map cloud, reusable map snapshots, and the `map → odom` correction.
- **Handoff guide:** [handoff/README.md](handoff/README.md).
- **Detailed field experiment:** [docs/field45.md](docs/field45.md).
- **Full Chinese documentation:** [README.zh-CN.md](README.zh-CN.md).

## Current repository structure

```text
RC_livox-handoff/
├── .vscode/                 # VS Code build and editor settings
├── build/                   # Local binaries and run outputs, Git-ignored
├── config/                  # SLAM, MID-360 and RViz2 configuration
├── docs/                    # Field experiment report, CSV files and figures
├── handoff/
│   ├── README.md            # Setup and reproduction guide
│   └── assets/              # RC 2027 field meshes and MID-360 scan pattern
├── include/lixvo/           # Core SLAM public headers
├── launch/                  # ROS 2 launch files
├── src/                     # Frontend adapter, fusion, descriptors, graph and storage
├── tests/                   # C++/Python tests and field replay tools
├── third_party/             # FAST-LIO2, BTC, Scan Context++ and Livox interfaces
├── tools/                   # Build, map export and keyboard simulator
├── CMakeLists.txt           # C++17 / ROS 2 build definition
├── package.xml              # ROS 2 package manifest
├── README.md                # English overview
├── README.zh-CN.md          # Full Chinese documentation
├── README (2).md            # Original design notes
└── THIRD_PARTY.md           # Upstream versions, licenses and local changes
```

The tracked repository contains source code, documents, tests and simulation assets. Generated `build*/` directories, `*.map` snapshots and runtime logs are excluded by `.gitignore`.

## License model

The original RC_lixvo code, configuration, tests and documentation use the BSD-3-Clause License in [LICENSE](LICENSE). This is a mixed-license repository. Vendored or adapted third-party components keep their own licenses and are listed in [THIRD_PARTY.md](THIRD_PARTY.md).

The navigation default builds BTC and Scan Context++ so it matches the current tested pipeline. BTC has no identified upstream license in the pinned tree, and the Scan Context++ adaptation is CC BY-NC-SA 4.0. Preserve the notices and obtain the required permissions before redistributing or commercializing a build that includes them. A legacy-only build is available with `-DWITH_RESTRICTED_DESCRIPTORS=OFF`.

## Simulation result

**2026-12-19 — Online mapping from an empty map with ESKF, without wheel odometry**

Selected run: `build/drive/20261219_181437_658425/run_07_east`. The trajectory covers 234.495 s, with 196.47 m reported by the backend at the end of the run. The final full snapshot contains **450 nodes, 825 factors and 49 accepted loop closures**. A validated `run_07_east.stable.map` was also generated.

The following metrics compare all valid output samples with simulation ground truth, grouped by the `source` column in `run_07_east.csv`.

| Output | Samples | Planar RMSE | Maximum planar error | Height RMSE | Yaw RMSE |
| --- | ---: | ---: | ---: | ---: | ---: |
| Local ESKF | 46,820 | 4.29 cm | 16.47 cm | 2.28 cm | 0.251° |
| Global iSAM2 | 46,620 | 6.63 cm | 20.70 cm | 1.67 cm | 0.515° |

This is a simulation result. Raw CSV files, maps and logs remain in the local run directory and are not included in the source commit. The current test suite passes **4/4 tests** with `ctest --test-dir build --output-on-failure`.

## Quick start

The verified environment is Ubuntu 24.04, ROS 2 Jazzy, Python 3.12, GTSAM 4.2, PCL, Eigen3, TBB and Boost.Serialization. See the [handoff guide](handoff/README.md) for full dependencies and simulator instructions.

```sh
git clone https://github.com/MTFTau-5/RC_livox-handoff.git
cd RC_livox-handoff
source /opt/ros/jazzy/setup.bash
python3 -m pip install mujoco glfw numpy
bash tools/build_frontend.sh
cmake -S . -B build -DWITH_ROS2=ON -DPython3_EXECUTABLE=/usr/bin/python3 \
  -DCMAKE_INSTALL_PREFIX="$PWD/build/install" -DCMAKE_BUILD_TYPE=Release
cmake --build build -j4
cmake --install build
source build/frontend/install/setup.bash
source build/install/share/rc_lixvo/local_setup.bash
ctest --test-dir build --output-on-failure
```

Start keyboard simulation from an empty map:

```sh
bash tools/drive.sh --root "$PWD/handoff/assets" --map online --fusion eskf
```

Start with a configured Livox ROS 2 driver:

```sh
ros2 launch rc_lixvo indoor.launch.py save_path:="$PWD/arena.map"
```

## Architecture

```text
MID-360 point cloud + built-in IMU
                    ↓
          Official FAST-LIO2 frontend
                    ↓
     Deskewed cloud + local odometry
                    ↓
 Optional ESKF for external IMU and wheel data
                    ↓
 Sliding windows + BTC + SC++ + geometric checks
                    ↓
          GTSAM iSAM2 Pose3 graph
                    ↓
 Global pose + map cloud + map → odom correction
```

## Documentation and validation scope

- [Chinese README](README.zh-CN.md): complete build, runtime, interface, parameter and testing documentation.
- [Handoff guide](handoff/README.md): clean setup, keyboard controls, snapshots and reproduction commands.
- [MID-360 45° field experiment](docs/field45.md): mapping and relocalization routes, error tables and reproducibility details.
- [Original design notes](README%20%282%29.md) and [third-party notices](THIRD_PARTY.md).

Current results cover synthetic replay, local ROS 2 message tests and simulation. Robot rosbags, sensor extrinsic calibration, chassis geometry, hardware ground truth and latency on the target 7840HS platform still require on-robot validation.
