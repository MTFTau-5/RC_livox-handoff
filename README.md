# RC_livox-handoff

**RC_lixvo: Small-field LiDAR mapping and relocalization**

[中文 README / Chinese documentation](README.zh-CN.md)

RC_lixvo is a ROS 2 Jazzy project for Livox MID-360 online mapping and map-based relocalization. It combines the official FAST-LIO2 frontend, an optional 15-state ESKF with a parallel fixed-lag GTSAM IMU preintegration smoother, BTC + Scan Context++ place recognition, geometric verification, and a GTSAM iSAM2 Pose3 backend. The repository also includes a keyboard-driven MuJoCo + RViz2 simulator and the RC 2027 field assets needed to reproduce the demo.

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

## Latest simulation result

**2026-12-22 — Empty-map online mapping with ESKF, Local Opt and global iSAM2, without wheel odometry**

Run `build/drive/20261222_203924_477435/run_01_east`. The simulated drive lasted **185.895 s** and covered **183.22 m** according to the mapping log. The saved full graph has **374 nodes, 642 factors and 27 accepted loop closures**. Full and stable map snapshots were saved.

The tables report every valid telemetry sample against MuJoCo ground truth. Minimum, maximum, mean and median values use absolute errors. `run_01_east.csv`, the SVG plot, maps and ROS log are kept in the local run directory, which Git ignores.

| Output | Samples | XY min | XY max | XY mean | XY median | XY RMSE |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Local ESKF | 37,100 | 0.23 cm | 11.63 cm | 5.38 cm | 5.13 cm | 5.87 cm |
| Local Opt | 37,060 | 0.26 cm | 11.63 cm | 5.38 cm | 5.13 cm | 5.87 cm |
| Global iSAM2 | 36,900 | 0.06 cm | 12.88 cm | **4.97 cm** | **4.58 cm** | **5.49 cm** |

| Output | Height min | Height max | Height mean | Height median | Height RMSE |
| --- | ---: | ---: | ---: | ---: | ---: |
| Local ESKF | 0.00 cm | 6.12 cm | 1.84 cm | 1.32 cm | 2.41 cm |
| Local Opt | 0.00 cm | 6.12 cm | 1.84 cm | 1.32 cm | 2.41 cm |
| Global iSAM2 | 0.00 cm | 10.46 cm | 3.03 cm | 2.34 cm | 4.01 cm |

| Output | Yaw min | Yaw max | Yaw mean | Yaw median | Yaw RMSE |
| --- | ---: | ---: | ---: | ---: | ---: |
| Local ESKF | 0.000° | 0.450° | 0.136° | 0.126° | 0.156° |
| Local Opt | 0.000° | 0.448° | 0.135° | 0.125° | 0.155° |
| Global iSAM2 | 0.000° | 0.868° | 0.271° | 0.241° | 0.324° |

Telemetry remained at 5 ms intervals through the final sample. Results are from simulation and do not establish hardware accuracy. Run `ctest --test-dir build --output-on-failure` to check the code and drive model.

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

Load a saved graph snapshot and relocalize:

```sh
bash tools/drive.sh --map "$PWD/build/drive/20261222_195406_018516/run_02_east.map" --start east
bash tools/drive.sh --check-relocalization \
  --map "$PWD/build/drive/20261222_195406_018516/run_02_east.map" \
  --start east --fusion eskf --global-odom local_opt
```

Snapshots named `run_XX_<zone>.map` provide their recording zone automatically. Use `--map-start <zone>` for renamed snapshots. `--blind` omits the coarse odometry prior. The automated check verifies a cross-session loop and reports global trajectory errors. The saved `run_02_east.map` passed from the same east spawn with global output at 2.30 s, 3.7 cm XY RMSE, 5.5 cm maximum XY error, 0.33° maximum yaw error and 1.4 cm maximum height error. The aligned graph is saved per run and does not replace the input snapshot.

The yellow MuJoCo heading arrow is display-only ground truth. Its pose now updates at each 5 ms simulation step while a LiDAR sweep is being generated, instead of waiting for the full sweep and then interpolating behind it.

Run `bash tools/drive.sh --root "$PWD/handoff/assets" --check-contact` for a headless braking and turning test near the fence. It starts with an empty map, uses the simulated G365 without wheel encoders, and feeds Local Opt poses to the global graph. All three outputs must stay within 0.30 m of the simulated XY position. The CSV, SVG and graph snapshot are saved under `build/drive/`.

After changing the vendored FAST-LIO2 sources, rebuild with `bash tools/build_frontend.sh`. The indoor profile limits the fifth plane neighbour to 0.30 m for a 0.15 m map voxel. After a scan dropout, IMU propagation continues until a scan has at least 50 downsampled points. Check these settings on recorded sensor data before switching environments.

When a run ends or you press `R` to start another run, the driver writes an SVG beside that run's CSV. It overlays ground truth, local odometry, global optimization and `local_opt` when available, with XY, yaw and height error plots. To compare the global graph driven by the fixed-lag smoother, use `--fusion eskf --global-odom local_opt`. ESKF remains available in `/lixvo/odom`, while the global graph consumes Local Opt poses.

Start with a configured Livox ROS 2 driver:

```sh
ros2 launch rc_lixvo indoor.launch.py save_path:="$PWD/arena.map"
```

## Optional registration and monitoring

The driving simulator enables all five switches in `config/indoor.yaml`. Each can be overridden independently at startup. This example starts without a map or wheel encoders. ESKF and Local Opt both publish, and the graph consumes Local Opt poses.

```bash
bash tools/drive.sh --map online --fusion eskf --global-odom local_opt \
  --local-icp-regularization --btc-coarse-registration --frontend-health \
  --btc-adaptive-corners --btc-post-icp-inliers
```

| Driver switch | ROS 2 parameter | Effect |
|---|---|---|
| `--local-icp-regularization` | `local_icp_regularization` | Uses `D(C + I)D` for new local ICP edges during online mapping. `C` is the normalized covariance and `D` contains the original standard deviations. Cross terms are preserved. Reloading snapshots leaves stored edges unchanged. |
| `--btc-coarse-registration` | `btc_coarse_registration` | Retries failed registrations using gravity-leveled BTC corner pairs to estimate yaw and translation independently. Retains spatial retrieval, reciprocal ICP, motion and heading gates, two-window confirmation and deduplication. Blind starts use the original pipeline until an alignment exists. Requires BTC features. |
| `--btc-adaptive-corners` | `btc_adaptive_corners` | Keeps strong native BTC corners. Below `min(24, keys)`, adds maxima from a horizontal projection through the sensor, then weaker native plane maxima. Enforces `btc_nms_m` spacing on additions. |
| `--btc-post-icp-inliers` | `btc_post_icp_inliers` | Recounts one-to-one corner matches at both final ICP poses. The smaller inlier fraction contributes a bounded ranking bonus when both directions have distributed support. Prior-only starts retain strict geometry gates. Graph noise stays unchanged. |
| `--frontend-health` | `frontend_health` | Publishes `diagnostic_msgs/msg/DiagnosticArray` on `/lixvo/frontend_health` at 5 Hz and on tracking transitions. Reports timing, rejected updates, pre-correction ESKF innovations and window geometry, without changing fusion or graph weights. |

Use `--no-btc-adaptive-corners --no-btc-post-icp-inliers` to restore the original extraction and scoring. The ROS 2 launch file enables these two options by default and disables the other three. For example, use `ros2 launch rc_lixvo indoor.launch.py external_imu:=true global_odom_source:=local_opt frontend_health:=true`. To inspect the simulator from a ROS 2 shell, use `ROS_DOMAIN_ID="${LIXVO_SIM_DOMAIN:-117}" ros2 topic echo /lixvo/frontend_health`.

The default strong threshold is six occupied bins. Reserves may use up to two fewer bins, down to four. Thresholds already at or below four stay unchanged. The 50-bit descriptors and default caps of 80 corners and 240 triangles are unchanged. Loading an existing map preserves historical descriptors and track indices. Only live windows get new corners until the map is rebuilt. `key_corners` and `key_triangles` report the new keyframe counts or `-1` when no keyframe was added.

`LOOP_SUCCESS` reports forward/reverse `seed_inliers` and `btc_post` counts. `btc_post=-1/-1` means recounting is disabled. Final matches require distance below 18 cm and Dice ≥ `min_dice` (default 0.60). `btc_distributed=1` requires both directions to have at least four pairs, at least 12% of the smaller set, and adequate spread along two axes in both frames. These matches depend on the ICP solution and cannot establish independent BTC localization. `keys` and `triangles` show historical/current counts.

`FRONTEND_HEALTH` logs tracking transitions. Three consecutive faults or one second without updates trigger `LOST`. Five healthy updates clear the warning. Geometry warnings are independent of tracking. Pausing the simulator can trigger a timeout. `BTC_COARSE` reports attempts, generated seeds, proposals and confirmations. `confirmed=1` means at least one of the two windows used recovery. Count accepted loops using `LOOP_SUCCESS`.

Run `build/lixvo_coarse_replay survey.map [more.map ...] > build/btc_replay.csv` to compare recovery on single-session BTC snapshots. The tool reconstructs the eligible map prefix without vocabulary votes, offsets the initial pose by 1 m along X and 10° in yaw, and tries two non-overlapping windows within four seconds. Errors measure agreement with previously accepted loops. This selected sample cannot establish field accuracy or false-positive rates.

## Architecture

```text
MID-360 point cloud + built-in IMU
                    ↓
          Official FAST-LIO2 frontend
                    ↓
     Deskewed cloud + local odometry
            ├── FAST-LIO2 pose + optional M-G365 IMU
            │                  ↓
            │         15-state ESKF → /lixvo/odom
            │                  ├── Local ICP and BTC + SC++ loop verification
            │                  │                  ↓
            │                  │           GTSAM iSAM2 global graph
            │                  └── 2 s IMU preintegration + Schur marginalization
            │                                     ↓
            │                             /lixvo/local_opt
            └─────────────────────────────────────┘
                                  ↓
                       Global pose + map cloud
```

## Documentation and validation scope

- [Chinese README](README.zh-CN.md): complete build, runtime, interface, parameter and testing documentation.
- [Handoff guide](handoff/README.md): clean setup, keyboard controls, snapshots and reproduction commands.
- [MID-360 45° field experiment](docs/field45.md): mapping and relocalization routes, error tables and reproducibility details.
- [Original design notes](README%20%282%29.md) and [third-party notices](THIRD_PARTY.md).

Current results cover synthetic replay, local ROS 2 message tests and simulation. Robot rosbags, sensor extrinsic calibration, chassis geometry, hardware ground truth and latency on the target 7840HS platform still require on-robot validation.

With external IMU fusion enabled, `/lixvo/local_opt` is a parallel fixed-lag smoother. It estimates Pose3, velocity and IMU bias using raw external IMU preintegration and robust FAST-LIO pose factors. It marginalizes expired states with a linearized Schur complement that retains the joint pose, velocity and bias covariance. `/lixvo/odom` remains the ESKF output. Set `global_odom_source` to `local_opt` to feed smoother poses into local ICP and the global graph. The default is `eskf`.
