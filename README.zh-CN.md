# RC_livox-handoff

**rc-lio-graph 小场地建图与重定位**

[English README](README.md)

本项目面向 ROS 2 Jazzy、Livox MID-360 的小场地在线建图与基于先验地图的重定位。系统由官方 FAST-LIO2 前端、可选 15 状态 ESKF、并行固定时滞 IMU 预积分优化器、BTC + Scan Context++ 场景检索、几何验证和 GTSAM iSAM2 Pose3 后端组成，并附带 MuJoCo + RViz2 键盘仿真及 RC 2027 场地资源。

- **默认输入**：MID-360 点云与雷达内置 IMU；已有 FAST-LIO2 输出时可只运行后端。
- **默认融合**：外置 M-G365 IMU 配合 ESKF，并行运行 Local Opt，全局图默认接入 Local Opt。三轮码盘默认关闭。
- **主要输出**：局部与全局位姿、在线点云、可保存和重新加载的地图、`map → odom` 修正。
- **交接指南**：[handoff/README.md](handoff/README.md)。
- **场地实验详情**：[docs/field45.md](docs/field45.md)。

## 当前项目结构

```text
RC_livox-handoff/
├── .vscode/                 # VS Code build and editor settings / 构建与编辑器配置
├── build/                   # Local binaries and run outputs, Git-ignored / 本地产物，不上传
├── config/                  # SLAM, MID-360 and RViz2 configuration / 参数配置
├── docs/                    # Field experiment report, CSV and figures / 实验报告与图表
├── handoff/
│   ├── README.md            # Setup and reproduction guide / 交接与复现指南
│   └── assets/              # RC 2027 field meshes and MID-360 scan pattern / 仿真资源
├── include/lixvo/           # Core SLAM public headers / 核心算法头文件
├── launch/                  # ROS 2 launch files / ROS 2 启动入口
├── src/                     # Frontend adapter, fusion, descriptors, graph and storage / 核心实现
├── tests/                   # C++/Python tests and field replay tools / 测试与回放工具
├── third_party/             # FAST-LIO2, BTC, Scan Context++ and Livox interfaces / 第三方源码
├── tools/                   # Build, map export and keyboard simulator / 构建、地图与仿真工具
├── CMakeLists.txt           # C++17 / ROS 2 构建定义
├── package.xml              # ROS 2 包清单
├── README.md                # 英文项目说明
├── README.zh-CN.md          # 完整中文说明
├── README (2).md            # 原始设计文档
└── THIRD_PARTY.md           # 第三方版本、许可和改动
```

仓库提交包含源码、文档、测试与仿真资源；`build*/`、地图快照和运行日志等本地产物由 `.gitignore` 排除。

## 许可证模型

本项目原创的 rc-lio-graph 源码、配置、测试和文档使用根目录 [LICENSE](LICENSE) 中的 BSD-3-Clause。仓库是混合许可证发布，收录或改编的第三方组件仍使用各自上游许可证，详情见 [THIRD_PARTY.md](THIRD_PARTY.md) 和 `LICENSES/`。

导航项目默认构建 BTC 和 Scan Context++，与当前测试流程保持一致。BTC 固定版本没有找到上游许可证，SC++ 适配版本采用 CC BY-NC-SA 4.0。分发或商业使用包含这些模块的版本前，应保留第三方声明并取得必要授权。只需要 legacy 特征时，可使用 `-DWITH_RESTRICTED_DESCRIPTORS=OFF`。

## 最近一次仿真结果

**2026-12-22，空图在线建图 + ESKF、Local Opt 和全局 iSAM2，无码盘**

运行目录为 `build/drive/20261222_203924_477435/run_01_east`。仿真驾驶持续 **185.895 s**，后端记录里程 **183.22 m**。退出时保存了 **374 个节点、642 个因子和 27 条成功回环**，并写出完整地图与稳定地图快照。

下表使用 `run_01_east.csv` 中全部有效输出，相对 MuJoCo 真值计算。最小、最大、平均和中位数均使用绝对误差，RMSE 为均方根误差。

| 输出 | 样本数 | 平面最小 | 平面最大 | 平面平均 | 平面中位数 | 平面 RMSE |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Local ESKF / 局部里程计 | 37,100 | 0.23 cm | 11.63 cm | 5.38 cm | 5.13 cm | 5.87 cm |
| Local Opt / 固定时滞优化 | 37,060 | 0.26 cm | 11.63 cm | 5.38 cm | 5.13 cm | 5.87 cm |
| Global iSAM2 / 全局优化 | 36,900 | 0.06 cm | 12.88 cm | **4.97 cm** | **4.58 cm** | **5.49 cm** |

| 输出 | 高度最小 | 高度最大 | 高度平均 | 高度中位数 | 高度 RMSE |
| --- | ---: | ---: | ---: | ---: | ---: |
| Local ESKF / 局部里程计 | 0.00 cm | 6.12 cm | 1.84 cm | 1.32 cm | 2.41 cm |
| Local Opt / 固定时滞优化 | 0.00 cm | 6.12 cm | 1.84 cm | 1.32 cm | 2.41 cm |
| Global iSAM2 / 全局优化 | 0.00 cm | 10.46 cm | 3.03 cm | 2.34 cm | 4.01 cm |

| 输出 | 航向最小 | 航向最大 | 航向平均 | 航向中位数 | 航向 RMSE |
| --- | ---: | ---: | ---: | ---: | ---: |
| Local ESKF / 局部里程计 | 0.000° | 0.450° | 0.136° | 0.126° | 0.156° |
| Local Opt / 固定时滞优化 | 0.000° | 0.448° | 0.135° | 0.125° | 0.155° |
| Global iSAM2 / 全局优化 | 0.000° | 0.868° | 0.271° | 0.241° | 0.324° |

末尾 CSV 输出保持 5 ms 采样间隔。CSV、SVG、地图和 ROS 日志保留在本机的 `build/drive/` 运行目录中，该目录由 Git 忽略。以上是仿真指标，不能代表实机精度。运行 `ctest --test-dir build --output-on-failure` 检查代码和底盘运动模型。

## 快速开始

已验证环境为 Ubuntu 24.04、ROS 2 Jazzy、Python 3.12、GTSAM 4.2、PCL、Eigen3、TBB 和 Boost.Serialization。完整依赖与仿真说明见[交接指南](handoff/README.md)。

```sh
git clone https://github.com/MTFTau-5/RC_livox-handoff.git
cd RC_livox-handoff
source /opt/ros/jazzy/setup.bash
python3 -m pip install mujoco glfw numpy
bash tools/build_frontend.sh
cmake -S . -B build -DWITH_ROS2=ON -DWITH_RESTRICTED_DESCRIPTORS=ON \
  -DPython3_EXECUTABLE=/usr/bin/python3 \
  -DCMAKE_INSTALL_PREFIX="$PWD/build/install" -DCMAKE_BUILD_TYPE=Release
cmake --build build -j4
cmake --install build
source build/frontend/install/setup.bash
source build/install/share/rc-lio-graph/local_setup.bash
ctest --test-dir build --output-on-failure
```

从空图启动键盘仿真 / Start keyboard simulation from an empty map：

```sh
bash tools/drive.sh --root "$PWD/handoff/assets" --map online --fusion eskf
```

运行 `bash tools/drive.sh --root "$PWD/handoff/assets" --check-contact` 可在无界面模式下测试围墙附近的刹车和转向。测试从空图起步，使用模拟 G365，不接码盘，全局图采用 Local Opt 位姿。三路输出的平面误差都应在 0.30 m 以内。CSV、SVG 和图快照保存在 `build/drive/`。

修改仓库中的 FAST-LIO2 源码后，运行 `bash tools/build_frontend.sh` 重新编译前端。室内配置使用 0.15 m 地图体素，拟合平面时第五个邻点最远为 0.30 m。断帧后继续用 IMU 传播，直到降采样点数达到 50 才恢复激光更新。更换场地或接入实机后，需用实测数据复核这两个参数。

实机启动 / Start with a configured Livox ROS 2 driver：

```sh
ros2 launch rc-lio-graph indoor.launch.py save_path:="$PWD/arena.map"
```

## 局部 ICP、回环恢复与前端诊断

运行 `bash tools/drive.sh --map online` 即默认使用 ESKF 融合和 Local Opt 图输入。需要关闭外置 IMU 融合时使用 `--fusion lio`，脚本会自动选择发布 FAST-LIO2 位姿的 `eskf` 输出路径。

七个开关在启动时独立读取。驾驶脚本使用的 `config/indoor.yaml` 默认全部开启。以下命令从空图起步，使用模拟 G365，不接码盘。ESKF 继续发布 `/lixvo/odom`，Local Opt 继续发布 `/lixvo/local_opt` 并向全局图提供位姿。

```bash
bash tools/drive.sh --map online --fusion eskf --global-odom local_opt \
  --local-icp-regularization --btc-coarse-registration --frontend-health \
  --btc-adaptive-corners --btc-post-icp-inliers \
  --loop-adaptive-covariance --loop-long-baseline-guard
```

| 驾驶参数 | ROS 2 参数 | 作用 |
|---|---|---|
| `--local-icp-regularization` | `local_icp_regularization` | 仅对在线建图中新生成的局部 ICP 边使用 `D(C + I)D`。`C` 为归一化协方差，`D` 为原有标准差对角阵。保留旋转与平移耦合，限制强方向权重。里程计边和回环边保持原权重。快照直接保存处理后的协方差，重载时不会重复加 `I`。 |
| `--btc-coarse-registration` | `btc_coarse_registration` | 常规配准没有合格结果时，用横滚和俯仰调平 BTC 角点，由角点对独立估计平移和偏航。保留 SC++ 检索、空间筛选、双向 ICP、航向和运动门限、跨窗口确认与去重。完全盲启动在首次对齐前仍使用原有流程，避免对称场地中缺少航向参考的假回环。legacy 特征不支持此项。 |
| `--btc-adaptive-corners` | `btc_adaptive_corners` | 保留达到 `btc_min_occupied` 的原生角点。少于 `min(24, keys)` 时，优先补充经过传感器原点的水平投影角点，再从原有投影面补充弱角点。补充点沿用 `btc_nms_m` 最小间距。 |
| `--btc-post-icp-inliers` | `btc_post_icp_inliers` | 正反向 ICP 分别收敛后，按最终位姿进行一对一角点匹配。仅双向分布达标时，按较小的内点比例给候选加分。保留先验初值的严格几何检查。 |
| `--loop-adaptive-covariance` | `loop_adaptive_covariance` | 双向 BTC 内点分布不足时，降低新回环的水平平移和偏航权重。legacy 特征跳过此项。 |
| `--loop-long-baseline-guard` | `loop_long_baseline_guard` | 水平基线超过 2 m 且偏航与横向位移相关系数绝对值超过 0.90 时，降低垂直于基线的水平平移和偏航权重。 |
| `--frontend-health` | `frontend_health` | 在 `/lixvo/frontend_health` 发布 `diagnostic_msgs/msg/DiagnosticArray`，每秒 5 次并在跟踪状态改变时即时发布。仅诊断，保持 ESKF、Local Opt 和全局图的更新逻辑。 |

驾驶脚本加 `--no-btc-adaptive-corners --no-btc-post-icp-inliers` 可恢复原来的提取和计分方法。ROS 2 launch 同样默认开启这七项、外置 IMU 融合和 Local Opt 图输入。加载旧地图时保留历史角点与三角形索引，新参数用于实时窗口与配准。重建地图后，历史帧与查询帧都能使用补充角点。

默认强角点门限为 6 层。自适应模式最多下调 2 层收集候选，最低降至 4 层，用户已设为 4 或更低时保持原值。保留原有的 50 位 BTC 编码、80 个角点和 240 个三角形上限。`key_corners` 和 `key_triangles` 输出本次新增关键帧的统计，非关键帧记为 `-1`。

`LOOP_SUCCESS` 中 `seed_inliers` 和 `btc_post` 按正向/反向分别给出初值内点和最终内点。`btc_post=-1/-1` 表示未启用重算。重算要求角点距离小于 18 cm 且 Dice ≥ `min_dice`，默认 0.60。`btc_distributed=1` 要求两个方向都至少有 4 对内点，覆盖较小角点集的 12% 以上，并且两端的角点都有足够的二维分布。收敛后的对应依赖 ICP 位姿，即使数量较多，也不能据此认定 BTC 独立完成了定位。`keys` 与 `triangles` 按历史帧/当前帧排列。

### 回环权重与对照实验

在驾驶命令末尾加 `--no-loop-adaptive-covariance --no-loop-long-baseline-guard` 可保留原有图权重，单独去掉其中一个参数即可测试对应算法。下方 ROS 2 launch 命令显式打开两个开关。

只有通过双窗口确认和去重的新回环才调整协方差。调整量在当前帧的 GTSAM Pose3 切空间内计算，使用里程计的重力方向区分水平与竖直。保留原协方差中的旋转与平移交叉项。高度、横滚和俯仰的边际方差不加噪，图优化后这些方向的误差仍可能改变。快照保存调整后的矩阵，重载和重建不会重复调整。

- `support_var_add` 是弱角点支持带来的归一化方差增量。`btc_distributed=0` 时取 `2 − min(n, 4) / 4`，`n` 为正反向最终内点数的较小值。分布达标时增量为零。关闭内点重算后，仅当初值计数为 `0/0` 时加 1。
- `baseline_xy_m` 为两帧原点的水平间距，`yaw_lateral_corr` 来自调整前的 ICP 协方差。`direction_var_add` 等于 `3 × clamp((间距 − 2) / 2) × clamp((|相关系数| − 0.90) / 0.10)`，两个 `clamp` 都限制在 `[0, 1]`。沿基线方向不加此项。两个增量在偏航方向相加，`sigma_xyz`、`sigma_rot` 仍显示原始标称尺度。阈值为室内仿真的初值，实车应重新验证。

```bash
ros2 launch rc-lio-graph indoor.launch.py external_imu:=true global_odom_source:=local_opt \
  local_icp_regularization:=true btc_coarse_registration:=true frontend_health:=true \
  loop_adaptive_covariance:=true loop_long_baseline_guard:=true
```

在已加载 ROS 2 环境的另一个终端查看仿真诊断。自定义了 `LIXVO_SIM_DOMAIN` 时请使用相同的域。

```bash
ROS_DOMAIN_ID="${LIXVO_SIM_DOMAIN:-117}" ros2 topic echo /lixvo/frontend_health
```

- `lixvo/FAST-LIO2` 在激光位姿的时间戳读取 ESKF 更新前的预测。位置创新超过 0.20 m、旋转创新超过 0.12 rad、推算速度超过 8 m/s 或角速度超过 6 rad/s、帧间隔超过 0.30 s、时间戳倒退或重复、无效位姿及拒收都会触发 `DEGRADED`。连续 3 次异常或 1 s 无更新进入 `LOST`，启动等待限时为 3 s。连续 5 次正常后恢复 `OK`。`unhealthy_s` 给出异常持续时间。未接外置 IMU 时创新显示 `n/a`。暂停仿真也可能触发超时。
- `lixvo/window_geometry` 对窗口平面法向累积 `Σ nnᵀ`。少于 10 个有效平面体素时报告 `SPARSE`，最小与最大特征值之比低于 0.01 时报告 `DEGENERATE`。`weak_body_x/y/z` 给出车体系中一个约束最弱的平移方向。几何退化与跟踪故障分开报告，阈值需用实车数据校准。
- 日志中 `BTC_COARSE` 的 `attempts` 和 `seeds` 表示本窗口尝试的目标数和成功生成的初值数。`proposed=1` 表示有合格提议。`confirmed=1` 表示最终入图回环的两个确认窗口中至少一个使用了粗配准。回环总数仍以 `LOOP_SUCCESS` 为准。

### 用历史快照复测 BTC

```bash
build/lixvo_coarse_replay build/drive/20261222_203924_477435/run_01_east.map > build/btc_replay.csv
```

工具可一次传入多份单场次 BTC 快照。对每条已保存的回环，只用当时满足时间排除条件的历史节点重建地图，关闭词袋投票。给参考位姿加入 X 方向 1 m 和偏航 10° 的误差，再用当前窗口及 4 s 内首个不共享扫描的后续关键帧尝试重定位。`enabled=0/1` 分别为关闭和开启粗配准，`aligned` 表示是否确认，`error_m` 和 `error_deg` 是相对保存回环的三维平移和旋转差异。样本来自历史成功回环，不能据此外推实车成功率或误配率。

## 当前架构

```text
MID-360 point cloud + built-in IMU / 点云与内置 IMU
                    ↓
       Official FAST-LIO2 / 官方前端
                    ↓
     Deskewed cloud + local odometry / 去畸变点云与局部里程计
                    ├── FAST-LIO2 pose + optional M-G365 IMU
                    │                   ↓
                    │       15-state ESKF / 15 状态 ESKF
                    │         ├── /lixvo/odom → Local ICP + BTC + SC++
                    │         │                          ↓
                    │         │                   GTSAM iSAM2 全局图
                    │         └── 2 s IMU preintegration + Schur marginalization
                    │                              ↓
                    │                     /lixvo/local_opt
                    └──────────────────────────────┘
                                   ↓
                       Global pose + map cloud
```

## 详细文档

原始设计保留在 [README (2).md](README%20%282%29.md)。当前结果来自合成回放、本机 ROS 2 收发测试和仿真；实机录包、传感器外参、底盘几何、真值与目标 7840HS 时延数据仍需实机验证。第三方版本、许可和改动见 [THIRD_PARTY.md](THIRD_PARTY.md)。

### 场地测试与实现说明

```text
MID-360 原始点云 + 内置 IMU → 官方 FAST-LIO2 → 去畸变点云和局部里程计
                                                   ↓ 安装旋转补偿
                             /lixvo/odom ← 车体轴向位姿和点云
                                                   ↓ 运动补偿与滑窗积分，保留窗末里程计
         里程计预测 → SC++ 邻域检索 → BTC 与里程计初值 → 点到平面配准与两次独立确认
                                                   ↓
                         /lixvo/global ← GTSAM iSAM2 位姿图与 map → odom
```

使用 `~/lidar_and_robot` 的 RC 2027 场地 XML、网格和 MID-360 扫描模式，从零仿真建图。车头沿运动切线绕中央高台，雷达前上倾 45°。单向地图有 2/4 条路线完成重定位，双向地图两次测试合计 8/8，单圈最大平面误差达到 30.6 cm。详见[绕行轨迹、误差图和复现步骤](docs/field45.md)。

## 在当前工作区启动

下列命令在项目根目录、zsh 下执行。当前工作区已经构建，重建方式见后文。bash 用户将 `.zsh` 替换为 `.bash`。

```sh
source /opt/ros/jazzy/setup.zsh
source build/frontend/install/setup.zsh
source build/install/share/rc-lio-graph/local_setup.zsh
ros2 launch rc-lio-graph indoor.launch.py save_path:="$PWD/arena.map"
```

- 实机需在独立终端启动已配置好 IP、时间同步和 CustomMsg 输出的 Livox ROS 2 驱动。当前机器使用官方消息定义构建了离线接口包，只支持收发和回放，不连接雷达。驱动终端应加载完整驱动的环境，避免离线同名包覆盖它。
- 原始包回放时在启动命令加 `use_sim_time:=true`，另开终端加载相同环境并运行 `ros2 bag play <包目录> --clock`。如果录包已有 `/Odometry` 和 `/cloud_registered_body`，加 `frontend:=false` 避免双发布。每次回放时间归零时重新启动节点。
- 默认启用外置 IMU，需接入已标定的 M-G365。不使用外置 IMU 时加 `external_imu:=false global_odom_source:=eskf`。码盘可保持 `use_wheels: false`。实测前确认方向、单位、时间戳及重力约定，建议静止起步。
- 无设备、无录包时，直接执行下一节的合成测试。测试会自己启动节点。

### 构建与测试

本机构建使用 C++17、CMake、Eigen3、GTSAM 4.2、TBB、Boost.Serialization、Python 3.12、ROS 2 Jazzy、colcon、PCL、pcl_conversions 与 tf2_ros。脚本按 Ubuntu 24.04 x86_64 的 Python 开发库路径编写。系统 GTSAM 的 CMake 导出引用了缺失的 `libCppUnitLite.a`，本项目直接查找头文件与 `libgtsam`。

```sh
source /opt/ros/jazzy/setup.zsh
bash tools/build_frontend.sh
cmake -S . -B build -DWITH_ROS2=ON -DWITH_RESTRICTED_DESCRIPTORS=ON \
  -DPython3_EXECUTABLE=/usr/bin/python3 \
  -DCMAKE_INSTALL_PREFIX="$PWD/build/install" -DCMAKE_BUILD_TYPE=Release
cmake --build build -j4
cmake --install build
source build/frontend/install/setup.zsh
source build/install/share/rc-lio-graph/local_setup.zsh
ctest --test-dir build --output-on-failure
build/lixvo_windows
/usr/bin/python3 tests/ros_smoke.py build/lixvo_node
/usr/bin/python3 tests/raw_smoke.py
```

只编译算法库、命令行工具和 C++ 测试时可用 `cmake -S . -B build-core -DWITH_ROS2=OFF` 和 `cmake --build build-core -j4`。修改 `config/` 或 `launch/` 后重新执行 `cmake --install build`，launch 读取安装目录中的配置。直接调试后端可运行 `build/lixvo_node --ros-args --params-file config/indoor.yaml`。

BTC 与 SC++ 参考源码仍放在 `third_party/`，默认构建会编译它们，算法库需要 PCL 的 common 和 kdtree。若要使用不含这两个模块的 legacy 构建，可设置 `-DWITH_RESTRICTED_DESCRIPTORS=OFF`。默认运行时无需 MATLAB、Octave、ROS 1 或 Ceres。可选的 `python3 tools/fetch_descriptors.py` 会联网检查固定提交的 Git 文件哈希并补齐缺少的文件。上游版本、许可和改动见 [THIRD_PARTY.md](THIRD_PARTY.md)。

默认构建会生成 `build/btc/btc_core.h` 和 `build/btc/btc_core.cpp`，`#include "btc_core.h"` 引用的是本项目的 BTC 适配头文件。若使用 `-DWITH_RESTRICTED_DESCRIPTORS=OFF`，则不会生成该文件，节点必须设置 `legacy_features: true`。VS Code 默认读取 `build/compile_commands.json`，若使用其他构建目录，请同步修改 `.vscode/c_cpp_properties.json` 的 `compileCommands` 路径。

### 保存与跨运行定位

```sh
ros2 service call /lixvo/save std_srvs/srv/Trigger '{}'
# 等待节点日志显示 saved 后再导出或退出
build/lixvo_map export arena.map arena.ply
# 结束旧进程后，启动新会话并使用另一个输出文件
ros2 launch rc-lio-graph indoor.launch.py load_map:="$PWD/arena.map" save_path:="$PWD/arena_v2.map"
```

保存服务返回排队结果，后台线程按一致版本写临时文件并重命名。地图含会话与节点、局部点云、支持帧时间、特征、稳定观测、词典、窗口与匹配配置、因子及优化位姿。导出按各节点优化位姿变换点云，再体素合并。加载时复用文件中的窗口和特征配置，重建检索键和倒排索引。使用 Boost 二进制格式，只加载可信、架构及序列化版本兼容的文件。设备驱动、外参、滤波参数需与录包另行归档。

**启用新特征请新建地图**。默认构建使用 `legacy_features: false`，节点启用 `BTC z50 + Scan Context++`。使用 `-DWITH_RESTRICTED_DESCRIPTORS=OFF` 的 legacy 构建时必须设置 `legacy_features: true`。读取 `LIXVO1-body-r4z16` 旧地图会自动沿用旧提取器，重新保存为 `LIXVO2-body-scBTC` 容器时仍保留旧模式。新旧词典分别标记为 `LIXVO2-BTC-z50`、`LIXVO1-r4z16`，不能混用。切换编码后如需 BoW，请用对应模式的地图重新训练。

首次加载旧地图时，局部里程计继续输出。两次独立子图验证通过后，撤销本次运行的临时先验，用跨会话相对位姿因子接入旧图。之后继续优化旧图和新节点。未对齐前不发布全局定位，也不能通过保存服务写出混合地图。旧地图若有漂移，定位会继承所匹配区域的误差。

### 在对称场地用里程计辅助重定位

后端直接使用 `/Odometry` 经安装角补偿后的位姿。启用外部 IMU 时使用 ESKF 融合位姿。`Windows::push` 将位姿插值到每个子图的末端，`Slam::process` 读取 `s.odom`，不需要再订阅自己发布的 `/lixvo/odom`。

每个窗口计算 `T_map_body_pred = T_map_odom × T_odom_body(t_end)`。加载地图时可在 `config/indoor.yaml` 中设置 `map_from_odom_xyyaw_deg`，三个浮点数表示 **odom 原点在 map 中的 x、y（米）和偏航角（度）**。如果里程计与建图坐标系重合，填 `[0.0, 0.0, 0.0]`。如果 FAST-LIO2 重新从零起步，需提供大致起点和朝向。没有这项信息时保持注释，首次定位使用全图检索。下面是仿真红侧的示例，实车要换成实际变换。

```sh
build/lixvo_node --ros-args --params-file config/indoor.yaml \
  -p load_map:="$PWD/build/field/ring45_both/ros_reference.map" \
  -p 'map_from_odom_xyyaw_deg:=[-3.75,9.10,-90.0]'
```

1. 在 SC++ 排序前，按预测坐标筛选旧地图节点。检索半径取 `relocalization_radius_m` 加地图保存的 `max_path_m`，默认合计 3 m。
2. 将预测位姿变换进候选节点坐标系，作为 BTC 之外的点到平面 ICP 初值。初值仍须通过重叠率、退化、残差和高度一致性检查。
3. 对配准得到的当前位姿检查平面距离与航向，默认允许 1.5 m 和 45°，由 `relocalization_radius_m` 和 `relocalization_yaw_deg` 控制。坡道的高度和俯仰由 3D 配准估计。超限时继续搜索，初值本身不会触发全局输出。
4. 首次双窗口确认后，使用 GTSAM 最新优化的 `map → odom` 和实时里程计预测后续跨会话匹配。粗初值不写入地图，也不作为独立测量重复加入位姿图。如果初始坐标有误或漂移超过门限，可能一直无法重定位。

## 数据接口与坐标约定

| 接口 | 类型 | 约定 |
| --- | --- | --- |
| `/livox/lidar`、`/livox/imu` | `livox_ros_driver2/msg/CustomMsg`、`sensor_msgs/msg/Imu` | 输入官方 FAST-LIO2，使用逐点时间戳与内置 IMU |
| `/Odometry` | `nav_msgs/msg/Odometry` | `camera_init` 下的 `body`，与点云帧末时间精确配对 |
| `/cloud_registered_body` | `sensor_msgs/msg/PointCloud2` | 已去畸变的 `body` 点云，连续小端 FLOAT32 XYZ。不可直接替换成世界系 `/cloud_registered` |
| `/mg365/imu` | `sensor_msgs/msg/Imu` | 可选，rad/s、m/s²，静止且水平时机体 z 轴比力约 +9.80665 |
| `/wheel_states` | `sensor_msgs/msg/JointState` | 可选，`velocity` 恰好 3 项，按配置行顺序给原始角速度 rad/s |
| `/lixvo/odom`、`/lixvo/local_opt`、`/lixvo/global` | `nav_msgs/msg/Odometry` | 分别发布 ESKF 局部位姿、固定时滞 IMU 预积分优化位姿和 GTSAM 全局位姿。`local_opt` 当前只发布优化位姿，其余话题速度字段沿用 ESKF 传播值，协方差字段未填充 |
| `/tf` | `map → odom → lixvo_body` | `lixvo_body` 与 FAST-LIO2 的 `body` 同一参考点，使用单独名称避免 TF 多父节点 |

`config/indoor.yaml` 按 RC 模型将 `lio_mount_rpy_deg` 设为 `[45.0, 0.0, 90.0]`。依次填写横滚、俯仰、偏航，旋转矩阵为 `Rz Ry Rx`，将 FAST-LIO2 的 IMU 轴向转到车体轴向。假设底盘水平起步，点云和相对位姿都做转换，参考点仍在 IMU。底盘中心另需平移外参。已调平且与车体轴向一致的输入应设为 `[0.0, 0.0, 0.0]`。改变坐标约定后请重新建图。雷达与内置 IMU 间的外参留在前端独立配置。

`imu_to_body` 是行优先的 3×3 旋转矩阵。默认单位阵只适用于轴向一致、参考点重合的情况。当前外层 ESKF 假设局部坐标系 z 轴向上、初速度为零。IMU 安装存在明显杆臂时需先将加速度补偿到机体参考点。ESKF 使用位置、速度、姿态、陀螺和加计偏置共 15 维误差状态，保留约 2 s 历史，按观测时间插入并重放后续 IMU 和观测。超过 100 ms 的 IMU 间断会触发重新初始化。当前噪声是初始估计，需用实测创新和轨迹校准。

启用外置 IMU 时还会并行发布 `/lixvo/local_opt`。它在约 2 秒固定时滞窗口中联合优化位姿、速度和 IMU 零偏。相邻 FAST-LIO 时刻之间使用外置 IMU 原始样本构造 Combined IMU 预积分因子，FAST-LIO 位姿因子使用 Huber 鲁棒核。旧状态通过线性化因子图的 Schur 补消元，生成保留位姿、速度和零偏完整联合协方差的边缘先验。ESKF 始终通过 `/lixvo/odom` 发布。随项目提供的 YAML、launch 和驾驶脚本默认使用 `global_odom_source=local_opt`，局部 ICP 与全局 GTSAM 图都使用固定时滞优化位姿。直接启动节点且不加载参数文件时仍回退为 `eskf`。驾驶仿真可运行 `bash tools/drive.sh --map online --fusion eskf --global-odom local_opt`，CSV 中仍同时记录 `local`、`local_opt` 和 `global`，可用于比较两种全局图输入。`local_opt` 话题只输出优化位姿，速度和零偏仅保留在优化状态中。预积分噪声仍需根据 M-G365 实测数据校准。

将来需要三轮码盘时，在 `config/indoor.yaml` 中设置 `use_wheels: true` 并开启外层 IMU。提供 `wheel_radii` 三项半径（米）、`wheel_sigma` 轮缘线速度标准差（m/s）和 `wheel_geometry` 九项行优先数据。测量轮位于机体 `(x,y)`，滚动方向为 `a`，对应行是 `[cos(a), sin(a), x*sin(a)-y*cos(a)]`。三行乘以 `[vx,vy,wz]` 得轮缘速度，允许横移。启动时检查满秩和条件数。只接受已落入 IMU 历史范围的轮速。未提供硬件几何时保持关闭。

## 窗口与特征的取舍

### 点云积累

保留 0.9 s 最大宽度、0.3 s 步长，使用共享缓存和纳秒时间戳，窗口左闭右开。10 Hz 匀速时通常每窗 9 帧，相邻窗口共享 6 帧。首张等待 0.9 s，随后约 3.33 Hz。按帧末时间归窗，边界处在相邻位姿间插值。每帧按 `T_odom_body(end)^-1 * T_odom_body(frame)` 变换，避免重复去畸变或重复应用雷达外参。默认 7 cm 体素。

从末端向前累加实际路径和转角，超过 1.5 m 或 1.05 rad 时截掉旧帧，剩余不足两帧则跳过。超过 180 ms 未收到配对帧便清空历史并重新预热。改变雷达频率时应一起调整 `max_gap_ms`。运动截断只能限制误差积累，动态目标仍可能留下重影。

`tests/windows.cpp` 用 400 个格点、每帧约 20% 随机可见、10 Hz、持续 3 s、沿 x 注入 0.08 m/s 漂移、1 cm 测试体素，对比时间覆盖与误差。下表是合成数据中格点覆盖和点到最近真值格点的均方根误差。没有模拟真实扫描分布、遮挡或 FAST-LIO2 漂移。

| 速度 | 窗口上限 | 实际平均帧数 | 覆盖 | RMS |
| --- | --- | --- | --- | --- |
| 0.6 m/s | 0.3 s | 3 | 49.4% | 17.3 mm |
| 0.6 m/s | 0.6 s | 6 | 74.1% | 30.8 mm |
| 0.6 m/s | 0.9 s | 9 | 86.8% | 45.0 mm |
| 0.6 m/s | 1.2 s | 12 | 93.2% | 58.7 mm |
| 3.0 m/s | 0.9 s 固定 | 9 | 86.8% | 45.0 mm |
| 3.0 m/s | 0.9 s 按路程截断 | 4 | 59.3% | 21.8 mm |

0.9 s 以后的覆盖增益在这组假设下变小。快速运动时用覆盖换取较小的拼接误差，需要同时观察关键点数和定位成功率。0.3 s 是后台调度预算，未证明为最优步长。前端里程计不等待子图完成。

### 检索、特征和后端

- `src/btc_adapter.cpp` 对子图做横滚和俯仰补偿，保留 13 m 内的有限点。调用官方 `BtcDescManager::GenerateBtcDescs` 完成平面提取与合并、投影、二值描述、非极大值抑制和三角形构建。室内默认使用最多 5 个投影平面，分辨率 0.20 m，平面法向距离从 −1 到 4 m 按 0.10 m 编为 50 位，至少 6 个占据层。抑制半径 0.35 m，最多 80 个角点，每点取 10 个其他近邻，边长 0.45 至 7 m，按质量保留最多 240 个三角形。角点转回子图局部坐标。
- `roi: true` 在官方非极大值抑制后，从至多三倍预算的角点中将最多 75% 的名额优先给 SC++ 极坐标高度变化明显的不同网格，余量按全局角点强度补齐。`roi: false` 关闭这一步。平坦场地可能缺少足够角点。
- `src/scan_context.cpp` 移植期刊版极坐标 PC 与笛卡尔 CC 描述子。室内配置采用 12 m 范围、0.15 m 体素、12×48 PC 和 24×24 CC。`sc_height_m` 是加到调平后 z 值上的高度，初值 1.9 m，需按实际 `body` 原点离地高度校准。`sc_copies: 3` 生成原点和左右平移 1 m 的 PC，并为 CC 增加反向视图。设为 1 关闭增强，设为 7 加入四个对角视图。
- `src/slam.cpp` 将当前子图的原始视图与历史增强视图比较。PC 和 CC 分开按行均值键精确检索，`sc_count_key: true` 可改用非零数目。每路默认选 10 个不同节点，按列均值估计循环位移，在邻域内按共同非空列的余弦距离精排。`sc_search_ratio: 1.0` 启用全列搜索。合并时取同一节点最佳相似度，叠加可选 BoW 分数，交给几何验证的候选最多 5 个。检索键遍历耗时随历史节点数增长。
- `src/registration.cpp` 检查边长、六种顶点排列与 Dice 相似度。至少两个三角形达成共识后补充独立角点，要求至少 6 个内点。对最多三组不同位姿执行鲁棒点到平面迭代、重叠、残差与退化检查。利用配准后共视 CC 高度冲突剔除错误解，对支持程度相近的冲突位姿拒绝入图。当过半点落在中位高度上下 12 cm 内时，带外点也要达到重叠率门限。同会话回环会按累计路程限制位姿突变，跨会话初定位允许未知起点。连续一致的错误对称匹配仍可能误通过。
- `src/slam.cpp` 只用支持帧不重叠的观测提升稳定性，使用同版全局位姿检查三顶点空间重合，优先保留不同区域的代表，上限 5000。三角形和点云保持节点局部坐标。稳定库用于可选 BoW 排序，几何验证使用候选节点的完整限额特征。无词典时仍可运行高度网格检索。用独立训练录包生成地图后，执行 `build/lixvo_map train training.map words.txt`，在新建图的配置中设置 `vocabulary` 为绝对路径。词典冻结后才更新去重词频和倒排表。
- `src/graph.cpp` 使用 GTSAM iSAM2、Pose3 先验和 BetweenFactor。关键帧门限为 0.45 m、0.35 rad 或至少 3 s 且位移大于 8 cm。同会话排除近期 8 s，要求两次无共享帧的几何确认，回环加入 Huber 核并限频。后端仅使用局部里程计相对运动与验证后的回环。`Slam::removeLoop` 支持撤销不造成会话失去锚点的回环。`map → odom` 由同一节点的全局与局部位姿计算，不回灌滤波器。
- `src/node.cpp` 在后台处理点云、特征、图和存盘。配对帧队列上限 12，过载时丢最老待处理扫描。日志的 `backend` 仅测量子图形成后的处理耗时。保存会占用后台工作线程。关键帧点云和图仍随运行增长，5000 个特征的限制不约束整图内存。

### 验证范围与上游来源

- `tests/descriptors.cpp` 验证 BTC 稀疏输入、邻居不足、高度边界、三角形顶点与对边关系，并将位运算 Dice 和官方 `binary_similarity` 对照。SC++ 使用 `tests/reference/sc_expected.txt` 中的 540 个参考值，覆盖 7 张 PC、正反 CC、均值与计数键、列键、局部与全列对齐的距离及方向。可在项目根目录运行 `octave-cli -qfH tests/reference/generate.m`，再运行 `ctest --test-dir build -R descriptor_reference --output-on-failure`。参考点已按体素分离，测试替身只提供点云接口，未验证 MATLAB 工具箱的体素合并行为。
- `tests/test.cpp` 覆盖边界、补偿、断流、延迟重放、轮系秩、单平面退化、静止去重、图回环撤销、持久化及跨会话对齐。加入 1 cm 高斯噪声和约 20% 随机丢点的合成房间中，ROI 开关各通过 4/4 组重访。样本量不足以确定 ROI 优势。下一轮实测应比较反向行驶、快速旋转、人员遮挡、重复墙体下的召回、误回环和 P95 时延。
- `tests/ros_smoke.py` 以合成 FAST-LIO2 输出测试两种无码盘模式、存盘和 PLY 导出。`tests/raw_smoke.py` 从合成 Livox CustomMsg 与内置 IMU 启动完整 launch，在本机 32 帧静止输入中得到 28 条局部位姿、18 条全局位姿和 7 张子图。该静止测试未产生历史回环，回环由上述 C++ 测试单独验证。
- `third_party/FAST_LIO` 来自 `hku-mars/FAST_LIO` 的 ROS2 提交 `cc3c9e8b1469b33b8072764d6db2348ed6dc597f`，`ikd-Tree` 提交 `e2e3f4e9d3b95a9e66b1ba83dc98d4a05ed8a3c4`。`tools/fetch_fastlio.py` 可下载并校验，省略演示媒体。构建脚本仅在构建副本中改用 C++17，并将未直接使用的 `pcl_ros` 构建依赖换为 `tf2_ros`。`mid360_indoor.yaml` 以官方配置为基础，表面与地图滤波改为 0.15 m，关闭前端累积 PCD 与地图发布。雷达外参沿用官方初值，需核对实际设备。
- `third_party/livox_interfaces/msg` 来自 `Livox-SDK/livox_ros_driver2` 提交 `21445540f0d100dc86a7e6df312dd70bbdb4afdf`，保留官方许可。接口包的构建文件由本项目提供。项目自身的 `package.xml` 维护者及许可字段待项目所有人填写。

### 键盘驾驶 MuJoCo 与 RViz2 联动仿真

当前工作区提供桌面实时仿真。运行下面命令会打开 MuJoCo 和 RViz2 两个窗口，并加载双向绕场地图。需要本机图形桌面、已构建的 ROS 2 前端和 `~/lidar_and_robot` 场地资源。

```sh
bash tools/drive.sh
```

点击 MuJoCo 窗口，等待 2 秒仿真时间的 IMU 初始化完成。显示 `READY` 后，点按方向键会执行至少一个控制周期，按住可连续驾驶，松开后逐渐减速。首次驾驶前仿真时间停在 2.0 秒。

MuJoCo 右上角 `LOOP SUCCESS` 统计本轮新加入位姿图的有效回环，包括与旧地图建立的跨会话约束。`Last` 显示最近一次的历史节点与当前节点。按 `R` 或 `1` 至 `6` 会清零，终端和 `build/drive/<时间戳>/session.log` 同步输出 `LOOP_SUCCESS`。同一窗口内各轮日志用 `--- run_XX_起点 ... ---` 分隔。

黄色车头箭头显示 MuJoCo 真值位姿。现在每个 5 ms 仿真步都会更新显示，不再等整帧点云生成完再插值追赶。此真值只用于界面显示，不进入 FAST-LIO2、ESKF 或图优化。

使用 `bash tools/drive.sh --map online` 从空图开始驾驶。RViz2 的 `/drive/reference` 此时显示 `/lixvo/map_cloud` 转换到场地坐标后的点云。仿真真值仅用于显示和评分。正常退出或重置会将本轮地图保存在轨迹 CSV 旁的同名 `.map` 文件中，通过独立回访等稳定性检查后另存 `.stable.map`。下一轮空图模式仍从头建图。运行 `bash tools/drive.sh --map online --check` 可自动完成东侧短距离往返，检查回环计数。

#### 使用已保存地图重定位

可直接把在线建图保存的快照传给 `--map`。默认根据文件名 `run_XX_<起点>.map` 读取建图起点，并用当前仿真的起点构造粗略 `map_from_odom` 先验。MuJoCo 右上角会显示 `RELOCALIZING`，成功对齐后显示 `RELOCALIZED`，终端记录 `RELOCALIZATION_SUCCESS`。重定位后的图写到本轮目录的 `.aligned.map`，原始地图保持不变。

```sh
# 加载地图并打开键盘仿真
bash tools/drive.sh --map "$PWD/build/drive/20261222_195406_018516/run_02_east.map" --start east

# 无窗口自动检查重定位和全局误差
bash tools/drive.sh --check-relocalization \
  --map "$PWD/build/drive/20261222_195406_018516/run_02_east.map" \
  --start east --fusion eskf --global-odom local_opt
```

若快照被重命名，添加 `--map-start east` 指明记录起点。`--blind` 会省略粗略里程计先验，用于检查全图检索。自动检查会验证跨会话回环，并统计全局轨迹误差。

对 `build/drive/20261222_195406_018516/run_02_east.map` 的实测自动检查成功，记录到 `RELOCALIZATION_SUCCESS map_node=1 live_node=330`，全局首次输出为 2.30 s，XY RMSE 为 3.7 cm，最大 XY 误差为 5.5 cm，最大偏航误差为 0.33°，最大高度误差为 1.4 cm。该检查是同一东侧起点下的仿真验证。

**调试时保存完整图快照**。驾驶中在另一个终端执行以下命令，无需暂停或重启仿真。

```sh
bash tools/drive.sh --save-snapshot
```

命令在仿真所在的 ROS 域调用 `/lixvo/save`。默认域为 `117`，自定义域时两个终端需设置相同的 `LIXVO_SIM_DOMAIN`。服务在 10 秒内未响应时命令会超时退出。`queued` 表示请求已排队，看到仿真终端或 `session.log` 中的 `saved <路径>` 才表示写入完成。在线建图时，重复保存、重置和正常退出都会更新本轮的同一个 `run_XX_起点.map`。如需对比多个时刻，请在写入完成后将文件另存。

| 按键 | 控制 |
|---|---|
| `W` / `↑` | 前进，正常档 1.6 m/s |
| `S` / `↓` | 后退，正常档 1.6 m/s |
| `A` / `←` | 左转 |
| `D` / `→` | 右转 |
| 按住 `Shift` | 快速档，最高 3.0 m/s |
| 按住 `Ctrl` | 慢速档，最高 0.8 m/s，适合在平台微调 |
| `Space` | 刹车 |
| `P` | 暂停或继续 |
| `V` | RViz2 关闭后重新打开，保留当前轨迹 |
| `C` | 追踪镜头与俯视镜头切换 |
| `1` 至 `4` | 重置到东、北、西、南起点 |
| `5` / `6` | 重置到红侧 / 蓝侧坡底，车头朝上坡方向 |
| `R` | 从当前起点重置 |
| `Esc` | 退出 |

切到 RViz2 或其他窗口时，驾驶临时暂停，切回 MuJoCo 自动恢复。只有用 `P` 手动暂停时才需再按 `P`。关闭 RViz2 不会结束仿真。按 `Esc` 退出或按 `R` 开始新一轮时，程序会在 CSV 旁生成同名 `.svg` 图片，叠加真值、局部里程计、全局优化和可用的 `local_opt` 轨迹，并绘制平面、偏航和高度误差。估计轨迹与误差 CSV 也保存在 `build/drive/时间戳/` 目录。

RViz2 用 `/drive/reference` 显示已有地图，用 `/drive/hits` 显示每帧射线命中的点，通过 `/drive/traces` 分色显示雷达安装位置的真值、`/lixvo/odom` 与 `/lixvo/global`。根据底盘运动和安装外参计算的模拟 IMU 与带时间戳的 MID-360 `CustomMsg` 接到实际 FAST-LIO2 节点。用 `bash tools/drive.sh --check` 可自动短跑后退出。

驱动脚本使用带 MuJoCo、GLFW 和 NumPy 的 Python 打开窗口，再用系统 Python 3.12 连接 ROS 2。默认 MuJoCo Python 为当前 `python3`，找不到依赖时回退到 `~/miniconda3/envs/Tuna/bin/python3`。其他环境可先设置 `MUJOCO_PYTHON=/path/to/python3`。

完整键盘仿真使用方式见 [`tools/drive.sh`](tools/drive.sh)，支持范围和传感器假设见 [`tools/drive/robot.py`](tools/drive/robot.py)。

#### 上高台与对称定位测试

```sh
bash tools/drive.sh --start red
bash tools/drive.sh --start red --check
bash tools/drive.sh --start blue --check
```

键盘仿真默认使用原双向绕场图 `ring45_both/ros_reference.map`。按起点选取预设的粗略 `map_from_odom_xyyaw_deg`，例如红侧 `[-3.75, 9.10, -90.0]`、蓝侧 `[3.45, 9.10, -90.0]`。运动过程中估计器接收模拟点云、内置 IMU、模拟 G365 和由此前端计算的里程计。真值用于显示和评分。加 `--blind` 跳过冷启动初值，可观察对称歧义。

按住 `W` 到 `LANDING`，松开后红侧按 `A`、蓝侧按 `D` 转向场心约 90°，再按 `W` 进入一级平台。仿真采用沿地形运动的底盘模型，坡道高 0.60 m，水平长 3.50 m。能验证姿态、点云及定位，未模拟轮胎打滑与驱动力。

两次独立上坡仿真各运行 14.8 s，雷达上倾 45°，未接码盘。下表统计首次全局输出以后的误差，均使用原绕场图。改动前红侧最大平面误差 9.65 m，航向偏差接近 180°，蓝侧没有全局输出。

| 起点 | 首次全局定位 | 平面 RMSE | 最大平面误差 | 最大绝对航向误差 | 最大绝对高度误差 |
|---|---:|---:|---:|---:|---:|
| 红侧 | 4.50 s | 2.4 cm | 4.9 cm | 1.22° | 6.1 cm |
| 蓝侧 | 3.90 s | 3.3 cm | 5.8 cm | 1.19° | 3.0 cm |

辅助模式的 `--check` 会检查到达一级平台、首次定位时间、后续输出连续性和全程误差。`--blind` 只检查运动与局部里程计。若需另建覆盖坡道和台面的地图，可用下列命令生成并用 `--map ramps` 单独加载，原绕场图保留。

```sh
~/miniconda3/envs/Tuna/bin/python3 tools/drive/ramp_survey.py
source /opt/ros/jazzy/setup.zsh
source build/frontend/install/setup.zsh
/usr/bin/python3 tests/field_ros.py build/field/ramps45 --map-only --domain 116
bash tools/drive.sh --map ramps --start red
```
