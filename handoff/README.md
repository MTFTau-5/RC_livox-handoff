# RC_lixvo 工作交接

更新于 2026-12-22。本文档对应当前 `main` 工作区。项目的完整实现说明、数据接口、参数选择和上游来源见根目录 [README.md](../README.md)、[README (2).md](../README%20%282%29.md) 和 [THIRD_PARTY.md](../THIRD_PARTY.md)。

## 当前可运行架构

```text
MID-360 点云 + 雷达内置 IMU
             ↓
官方 FAST-LIO2 前端
             ↓
局部里程计和去畸变点云
             ↓
可选 15 状态 ESKF（M-G365 IMU + FAST-LIO2 位姿观测）
             ├── /lixvo/odom ──→ 重叠滑窗与局部 ICP
             │                         ↓
             │                BTC + SC++ 回环验证
             │                         ↓
             │                 GTSAM iSAM2 全局图
             │
             └── M-G365 原始 IMU + FAST-LIO2 位姿
                         ↓
                  固定时滞预积分与边缘化
                         ↓
                  /lixvo/local_opt（并行比较）
```

全局图优化使用 GTSAM iSAM2。图内是 Pose3 先验、相邻关键帧位姿约束和经过验证的回环约束，目前不含 IMU 预积分因子、速度变量或 IMU bias 变量。外层 ESKF 是可选的局部状态估计器，当前键盘测试使用模拟 M-G365 IMU、融合 FAST-LIO2 位姿，不使用码盘。FAST-LIO2 自己也使用 MID-360 内置 IMU。

外置 IMU 启用时，`/lixvo/local_opt` 并行输出约 2 秒窗口的位姿、速度和零偏联合估计。相邻 FAST-LIO 时刻之间直接预积分外置 IMU 原始样本，FAST-LIO 位姿使用 Huber 鲁棒因子。固定时滞到期后，通过线性化因子图的 Schur 补消元旧状态，把保留位姿、速度和零偏的联合信息作为边缘先验继续优化。原 ESKF 轨迹仍发布在 `/lixvo/odom`。参数 `global_odom_source` 默认为 `eskf`，设为 `local_opt` 后局部 ICP 和 GTSAM 全局图都会使用 Local Opt 位姿。驾驶仿真可通过 `--global-odom local_opt` 切换，并保留 CSV 中的 ESKF、Local Opt 和全局轨迹用于对比。IMU 噪声参数目前沿用初始估值，需依据 M-G365 实测数据校准。

回环配准会分别优化 BTC 对应和里程计初值，并双向配准。只有正反向结果在平移与旋转上闭合且候选解不冲突时才加入因子。

本仓库采用混合许可证。原创 RC_lixvo 文件使用根目录的 BSD-3-Clause。FAST-LIO2、Livox 接口、BTC、Scan Context++ 和仿真资源分别遵守 `THIRD_PARTY.md` 中的上游许可证。默认构建编译 BTC 和 Scan Context++，与当前导航测试流程一致。分发或商业使用前需要确认 BTC 授权并接受 SC++ 的 CC BY-NC-SA 4.0 条款。只需 legacy 特征时，可使用 `-DWITH_RESTRICTED_DESCRIPTORS=OFF`。

回环验证先用 BTC 三角对应；完整三角匹配失败时，也会用 ESKF/LIO 相对位姿先验筛选 BTC 角点对应，再由点云几何验证。纯 ICP 回环设有更高重叠率门限。跨高度回环使用较大的因子协方差。局部 ICP 以 ESKF 预测位姿作初值，并经过更紧的创新门限，图中保持低于连续 ESKF/LIO 约束的权重。

空图模式通过 `--map online` 启动。首张有效子图建立地图原点，前端里程计连接关键帧，局部配准和确认回环逐步约束地图。在线点云和全局轨迹随图更新。程序退出时保存本轮地图。自动稳定地图验收需要多次独立回访证据，单次驾驶的回环数量不能代替验收。

## 环境与首次构建

已验证环境为 Ubuntu 24.04、ROS 2 Jazzy、Python 3.12、GTSAM 4.2、PCL、Eigen3、TBB、Boost.Serialization、CMake、colcon。桌面键盘仿真另需 MuJoCo、GLFW 和 NumPy。仿真数据文件已包含在本目录的 `assets/` 中。

安装 ROS、C++ 构建依赖和图形驱动后，在项目根目录运行：

```sh
source /opt/ros/jazzy/setup.zsh
python3 -m pip install mujoco glfw numpy
bash tools/build_frontend.sh
cmake -S . -B build -DWITH_ROS2=ON -DWITH_RESTRICTED_DESCRIPTORS=ON \
  -DPython3_EXECUTABLE=/usr/bin/python3 \
  -DCMAKE_INSTALL_PREFIX="$PWD/build/install" -DCMAKE_BUILD_TYPE=Release
cmake --build build -j4
cmake --install build
source build/frontend/install/setup.zsh
source build/install/share/rc_lixvo/local_setup.zsh
ctest --test-dir build --output-on-failure
```

`pip` 应安装到用于打开 MuJoCo 窗口的 Python 环境。ROS 2 桥接程序由 `/usr/bin/python3` 运行。如需指定不同的 MuJoCo Python，启动前设置 `MUJOCO_PYTHON=/path/to/python3`。若系统安装的 Jazzy Python 包无法从该解释器导入，须将所用 ROS Python 环境与 MuJoCo Python 环境分开配置。FAST-LIO2 和 Livox 接口按固定上游版本收录，前端脚本在 `build/frontend` 下构建适配 ROS 2 Jazzy 的副本。

## 从空图启动键盘仿真

在仓库根目录运行：

```sh
source /opt/ros/jazzy/setup.zsh
source build/frontend/install/setup.zsh
source build/install/share/rc_lixvo/local_setup.zsh
bash tools/drive.sh --root "$PWD/handoff/assets" --map online --fusion eskf
```

用 Local Opt 作为局部 ICP 与全局图输入，并保留 ESKF 轨迹作为对照：

```sh
bash tools/drive.sh --root "$PWD/handoff/assets" --map online --fusion eskf --global-odom local_opt
```

这个命令从空图开始，启动 MuJoCo、FAST-LIO2、ESKF、在线 SLAM 和 RViz2。`--root` 指向本次交接包里的场地资源，不依赖原机器的 `~/lidar_and_robot`。如果另有自己的资源副本，可以省略 `--root`，程序默认读取 `~/lidar_and_robot`。

点击 MuJoCo 窗口。初始 IMU 状态准备完成并显示 `READY` 后可以驾驶。方向键或 `W`、`A`、`S`、`D` 控制运动。按住 `Shift` 使用快速档，按住 `Ctrl` 使用慢速档，`Space` 刹车，`P` 暂停或继续。`1` 至 `4` 更换平地起点，`5` 和 `6` 选择红侧与蓝侧坡底，`R` 重置当前起点，`Esc` 退出。完整按键说明见主 README 的键盘仿真章节。

`--fusion eskf` 使用仿真产生的独立 IMU 数据模拟 M-G365。`--fusion lio` 只用 FAST-LIO2 局部里程计。`--fusion wheels` 还会模拟三轮码盘，用于接口和算法测试。所有模式都不代表实机传感器标定结果。默认地图是既有双向绕场图，可用 `--map ring` 加载；`--map online` 才是无点云先验的在线建图测试。

## 记录、日志与快照

每次仿真输出写入新目录 `build/drive/<时间戳>/`。通常包括轨迹 CSV、节点日志、ROS 日志和退出时保存的地图。地图、CSV 和日志被 Git 忽略，不会混入源码提交或 ZIP。它们应从生成机器另行归档。

终端和 `session.log` 中每条 `LOOP_SUCCESS` 表示一个通过确认并加入图的回环。它计数的是本轮新增因子。因子数量本身不说明整幅地图已稳定。

驾驶过程中可在另一个终端请求完整图快照：

```sh
source /opt/ros/jazzy/setup.zsh
source build/frontend/install/setup.zsh
bash tools/drive.sh --save-snapshot
```

默认仿真 ROS 域为 `117`。快照终端会显示 `queued`，随后在仿真终端或日志中等待 `saved <路径>`，该消息出现后才表示写盘完成。使用自定义 `LIXVO_SIM_DOMAIN` 启动仿真时，快照命令也要使用相同的环境变量。

检查已有日志和 CSV 时，可先运行：

```sh
rg 'LOOP_SUCCESS|saved|Local odom' build/drive/<时间戳>/session.log
python3 -c "import csv, collections; p='build/drive/<时间戳>/run_01_east.csv'; c=collections.Counter(r['source'] for r in csv.DictReader(open(p))); print(c)"
```

## 最近一次空图 ESKF 驾驶

最近会话为 `build/drive/20261222_203924_477435/`，模式为 `map=online`、`fusion=eskf`、`global_odom=local_opt`，未使用码盘。驾驶时长 185.895 s，记录里程 182.74 m。完整快照含 374 个节点、642 个因子和 27 条成功回环记录，同时保存了稳定地图快照。

按 CSV 全部有效样本计算相对 MuJoCo 真值的误差，最小、最大、平均和中位数均使用绝对误差。

| 输出 | 平面最小 / 最大 | 平面平均 / 中位数 | 平面 RMSE | 高度平均 / 中位数 | 航向平均 / 中位数 |
| --- | ---: | ---: | ---: | ---: | ---: |
| Local ESKF | 0.23 / 11.63 cm | 5.38 / 5.13 cm | 5.87 cm | 1.84 / 1.32 cm | 0.136 / 0.126° |
| Local Opt | 0.26 / 11.63 cm | 5.38 / 5.13 cm | 5.87 cm | 1.84 / 1.32 cm | 0.135 / 0.125° |
| Global iSAM2 | 0.06 / 12.88 cm | 4.97 / 4.58 cm | 5.49 cm | 3.03 / 2.34 cm | 0.271 / 0.241° |

平面最大误差分别为 11.63 cm、11.63 cm 和 12.88 cm。高度最大误差分别为 6.12 cm、6.12 cm 和 10.46 cm。偏航最大误差分别为 0.450°、0.448° 和 0.868°。CSV 末尾输出间隔仍为 5 ms。

原始 `run_01_east.csv`、`run_01_east.svg`、两份地图快照和 `session.log` 位于该会话目录。它们是本机运行数据，由 Git 忽略。这里的指标来自仿真，不构成实机精度结论。

## 实机接口提示

实机默认输入为 FAST-LIO2 的 MID-360 点云和内置 IMU。驱动需发布官方 Livox `CustomMsg` 与 IMU，ROS 话题及坐标定义见主 README 的数据接口表。M-G365 可通过 `/mg365/imu` 接入可选 ESKF。三轮码盘通过 `/wheel_states` 接入，启用前必须提供实测半径、方向、安装位置、IMU 到参考点的杆臂和协方差。当前演示模型只用于验证软件路径。点云、雷达内置 IMU、外置 IMU 的时间戳和外参需在实机上单独标定。

## 版本、文件与分发说明

README 与交接文档随当前源代码提交。ZIP 使用 `git archive` 从提交生成，包含已跟踪的源码、文档、测试和本目录所需仿真资源。编译目录和运行数据不包含在 ZIP 中。收到交接 ZIP 后先解压，再按“环境与首次构建”操作。

仿真场地模型由 `assets/rc2027_field/` 提供，其随附 `LICENSE` 说明模型及网格许可和官方比赛设计的权利归属。MID-360 扫描表来自 Livox Laser Simulation，随附其上游 MIT `LICENSE`。第三方算法源码的许可及改动见根目录 `THIRD_PARTY.md`。Scan Context++ 上游许可限制非商业使用和相同方式共享，分发或用于商业项目时需按对应许可处理。
