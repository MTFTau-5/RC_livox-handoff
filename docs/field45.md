# MID-360 前上倾 45° 绕中央高台定位仿真

**2026-12-26 重新运行。** 本轮使用当前 FAST-LIO2、模拟 G365、ESKF、Local Opt、BTC + SC++ 和全局 GTSAM iSAM2，从空图重新建图。两个 0.9 s 双向图查询批次均完成四方向盲重定位，单向图只完成北、东两条路线。建议为本场地采集双向地图。两组查询使用相同路线，尚不能确定其他起点或实机的成功率。

![双向建图投影、起步朝向、平面误差和水平回波比例](field45.png)

左图灰色点云为本轮实际建图后导出的 PLY，彩色线为底盘中心真值轨迹。右上图为全局 XY 误差，从各路线首次全局输出开始统计。右下图为有效回波中命中近水平表面的比例，使用世界坐标下表面法向的 `|nz| > 0.995` 判据，包含地面、台面与方块顶部。

## 实验输入与算法

- 使用 `~/lidar_and_robot/rc2027_field/field_with_objects.xml`、场地网格和 MID-360 扫描模式。没有加载 PCD，没有额外添加墙体、路标或障碍物。物块保持初始位置，未模拟车辆遮挡、多径或振动。
- 雷达向车头前上方倾斜 45°，安装旋转为横滚 45°、俯仰 0°、偏航 90°。传感器位于底盘中心前方 0.15 m、离地 1.0 m，世界坐标高度为 1.025 m。内置 IMU、雷达和模拟 G365 共用参考点。内置 IMU 使用倾斜雷达坐标轴，外置 IMU 使用水平车体坐标轴，二者噪声独立。实际设备应使用实测外参与杆臂。
- 单向建图为 46 s、34.46 m。双向建图在停车后用 5 s 掉头，再向前沿反向路线行驶，总计 97 s、68.92 m。四条查询路线各 46 s、33.65–34.95 m，与建图路线的起点、偏移和转弯半径有差异。车头对准行进方向，起步静止 1 s，随后平滑加减速。路线覆盖中央高台四周，**本报告不包含上坡登台测试**。
- 雷达为 10 Hz，每帧发出 20,000 条射线，按 5 ms 分组生成运动畸变，保留逐点时间。过滤距离为 0.5–13 m，随机丢点 10%，距离噪声标准差 2 cm。两路 IMU 均为 200 Hz，陀螺和加速度白噪声标准差为 0.002 rad/s 和 0.02 m/s²，重力为 9.80665 m/s²。未模拟码盘及 IMU 零偏漂移。
- 当前默认使用 G365 与 FAST-LIO2 融合，ESKF 和 2 s 固定时滞 IMU 预积分 Local Opt 并行，全局图采用 Local Opt。局部 ICP 正则化、BTC 独立粗配准、自适应角点、ICP 后角点重算、前端诊断、回环自适应协方差和长基线保护全部开启。
- 0.9 s 为主测试窗口，步长 0.3 s、体素 7 cm、最大累计平移 3 m、转角 1.05 rad，关键帧平移门限为 0.30 m。SC++ 高度偏移为 1.9 m，与物理安装高度独立。FAST-LIO2 保持 `point_filter_num: 3`，体素 0.15 m，第五近邻距离上限 0.30 m，关闭在线外参估计。
- 单向与双向建图使用种子 2027，单向输入与双向输入首圈逐元素相同。首组查询种子为 2029，复测为 2039，各路线使用独立偏移，外置 IMU 的随机种子再加 1,000,003。单向图、双向图、600 ms 与 1200 ms 组复用完全相同的首组查询原始输入。

## 评分口径

每次查询独立重启 FAST-LIO2 和后端，地图只读加载，**不给起点、航向或 `map_from_odom` 先验**。建图起点真值只在节点退出后用于评分，将地图坐标一次性转到场地坐标。定位轨迹没有事后最佳拟合。局部输出相对各次启动坐标评分。

对每路所有实际发布样本统计 XY 欧氏距离、绝对高度误差和绝对航向误差。中位数包含整条已发布轨迹，不排除转弯、回环跳变或峰值。未定位阶段没有全局输出，单独报告首次定位时间与无输出路线。融合后输出约为 200 Hz，后端子图仍约为 3.33 Hz，样本数增加不代表独立激光约束数量增加。

旧报告使用未接外置 IMU 的流程，前端和后端配置也有变化。本轮整体重新运行，不能把新旧数值差异归因于某一个模块。

## 四方向盲重定位

下表全部使用 0.9 s 窗口。时间单位为秒，XY 误差单位为厘米。复测沿用首组的同一份双向地图，只更换查询扫描相位及测量噪声。

| 起点与方向 | 单向图首次定位 | 双向图首次定位 | 双向 XY 中位数 | 双向 XY RMSE | 双向 XY 最大 | 复测首次定位 | 复测 XY 中位数 | 复测 XY RMSE |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| 北，逆时针 | 2.70 | 2.70 | 4.05 | 4.56 | 9.44 | 3.00 | 4.93 | 6.23 |
| 南，顺时针 | 无输出 | 2.70 | 6.70 | 6.93 | 13.90 | 3.50 | 7.28 | 7.63 |
| 东，逆时针 | 5.38 | 5.38 | 4.97 | 5.92 | 12.31 | 4.20 | 5.17 | 6.70 |
| 西，顺时针 | 无输出 | 2.30 | 6.58 | 7.24 | 13.78 | 4.40 | 6.69 | 7.07 |

首组双向图的其余误差如下。高度单位为厘米，航向单位为度。

| 起点与方向 | 全局样本数 | XY 最小 | XY 平均 | XY P95 | 高度中位数 | 航向中位数 |
|---|---:|---:|---:|---:|---:|---:|
| 北，逆时针 | 8660 | 1.11 | 4.26 | 7.37 | 1.49 | 0.146 |
| 南，顺时针 | 8660 | 1.80 | 6.69 | 9.33 | 2.78 | 0.194 |
| 东，逆时针 | 8125 | 1.82 | 5.52 | 9.25 | 1.61 | 0.155 |
| 西，顺时针 | 8740 | 0.57 | 6.51 | 11.49 | 2.83 | 0.171 |

同一批首组查询的三路 XY 中位数如下，单位为厘米。各路使用自身全部有效输出，启动时间不同，逐路样本数量见详细 CSV。

| 起点与方向 | ESKF | Local Opt | Global |
|---|---:|---:|---:|
| 北，逆时针 | 9.41 | 9.42 | 4.05 |
| 南，顺时针 | 11.70 | 11.73 | 6.70 |
| 东，逆时针 | 4.64 | 4.69 | 4.97 |
| 西，顺时针 | 8.15 | 8.13 | 6.58 |

[逐次全局统计](field45.csv) 包含最小、平均、中位数、P95、RMSE、峰值及首次定位时间。[三路完整统计](field45_outputs.csv) 包含 ESKF、Local Opt、Global 的样本数、时段、最大输出间隔和位置、航向、高度误差。

本轮双向图有 151 个关键帧、251 个因子、606 条稳定三角形轨迹，导出 49,998 个点。建图时新加 4 条回环，其中 3 条触发长基线方向保护。首组四次查询新加 50 条回环，其中 8 条角点分布不足，触发自适应协方差。角点重算后的支持依赖 ICP 解，不能把这些回环都视作独立 BTC 定位。

首组查询平均每帧保留 3,461–3,691 个回波，近水平回波占比为 64.75%–67.00%，个别帧超过 91%。这是回波比例，不能直接换算为空地面积或单独解释定位误差。

## 积分窗口复测

每组分别重新运行 FAST-LIO2、双向建图与四条盲重定位路线，保持其他配置和原始输入相同。首次定位中位数对四条路线取值，平面 RMSE 均值给各路线相同权重，峰值取该组所有已发布全局样本。

| 窗口上限 | 完成定位 | 首次定位中位数 | 最慢首次定位 | 四圈 XY RMSE 均值 | XY 最大误差 | 航向最大误差 |
|---|---:|---:|---:|---:|---:|---:|
| 0.6 s | 4/4 | 2.30 s | 3.77 s | 5.49 cm | 13.53 cm | 1.31° |
| 0.9 s | 4/4 | 2.70 s | 5.38 s | 6.16 cm | 13.90 cm | 0.73° |
| 1.2 s | 4/4 | 3.49 s | 3.90 s | 5.29 cm | 12.47 cm | 0.91° |

本轮保留既有 0.9 s 默认配置。窗口组只使用首组查询噪声，需在第二组噪声和其他路线复测后再决定是否更换默认值。不同 ROS 回放的调度和前端数值状态仍可能有差异，这些结果不能单独确立窗口长度对误差的因果关系。

[离线窗口统计](field45_windows.csv) 也已重跑。该组直接输入理想去畸变点云与人为漂移里程计，开启当前回环权重开关和局部 ICP，独立构建 0.6、0.9、1.2 s 地图。它没有运行 FAST-LIO2 或外置 IMU 融合，不能与上述原始消息回放精度混合比较。

## 复现

本轮输出目录为 `build/field/refresh_20261226`，保留原始 NPZ、真值、三路 CSV、运行日志、配置副本、源码差异和输入配置清单。旧实验目录保持不变。先按[主 README](../README.md) 构建当前 Release 版本和官方 FAST-LIO2。仿真生成器使用 MuJoCo 3.17.0、NumPy 2.2.5，ROS 与绘图使用系统 Python、NumPy、Matplotlib 和 Noto CJK 字体。

以下命令在项目根目录的 bash 中执行，使用一个新输出目录。`sim` 指向已安装 MuJoCo 和 NumPy 的 Python；本机可使用 `~/miniconda3/envs/Tuna/bin/python3`。

```bash
source /opt/ros/jazzy/setup.bash
source build/frontend/install/setup.bash
ctest --test-dir build --output-on-failure
sim=python3
run=build/field/reproduce_field45
single="$run/single"
both="$run/both"
repeat="$run/repeat"
short="$run/short"
long="$run/long"

# 重新生成带独立 G365 噪声的两张地图与两组查询输入
"$sim" tests/field_scans.py --out "$single" --raw-map --seed 2027
"$sim" tests/field_scans.py --out "$both" --raw-map --bidirectional --seed 2027
"$sim" tests/field_scans.py --out "$both" --raw --seed 2029
"$sim" tests/field_scans.py --out "$repeat" --raw --seed 2039
cp "$both"/{north,south,east,west}_{raw.npz,truth.csv} "$single/"

# 每次查询都从零启动前端，不提供位置或航向先验
/usr/bin/python3 tests/field_ros.py "$single" --build-map --domain 150
/usr/bin/python3 tests/field_ros.py "$both" --build-map --domain 150
build/lixvo_map export "$both/ros_reference.map" "$both/ros_reference.ply"
cp "$both"/{ros_reference.map,mapping_truth.csv} "$repeat/"
/usr/bin/python3 tests/field_ros.py "$repeat" --ros-map --domain 150

# 两种窗口使用相同的原始数据，分别重建地图
mkdir -p "$short" "$long"
cp "$both"/*_{raw.npz,truth.csv} "$short/"
cp "$both"/*_{raw.npz,truth.csv} "$long/"
/usr/bin/python3 tests/field_ros.py "$short" --build-map --window-ms 600 --domain 150
/usr/bin/python3 tests/field_ros.py "$long" --build-map --window-ms 1200 --domain 150
MPLCONFIGDIR=/tmp/lixvo-field45-matplotlib /usr/bin/python3 tests/field_report.py "$both" \
  --single "$single" --repeat "$repeat" --short "$short" --long "$long" \
  --out "$run/report"

# 独立离线窗口实验，输入包含人为里程计漂移
"$sim" tests/field_scans.py --out "$run/offline" --bidirectional --seed 2027
/usr/bin/python3 tests/field_windows.py "$run/offline"
```

新回放脚本要求原始 NPZ 含 `external_imu` 与 `height`，旧 NPZ 需重新生成。运行时按消息时间至多实时发送数据，保留完整逐点时间，退出节点后才读取真值评分。若并行回放，使用互不重叠的 ROS 域段；本轮分别使用 150–154 和 160–164。

本轮双向地图位于 `build/field/refresh_20261226/both/ros_reference.map`。可再次盲回放四条路线，或在键盘仿真中加载并提供驾驶脚本的默认粗略起点先验。

```bash
/usr/bin/python3 tests/field_ros.py build/field/refresh_20261226/both --ros-map --domain 150
bash tools/drive.sh --map "$PWD/build/field/refresh_20261226/both/ros_reference.map" --start east
```

每条路线均保存 `*_raw.npz`、`*_truth.csv`、`*_local.csv`、`*_local_opt.csv`、`*_global.csv` 和 `*_ros.log`。再次运行会更新对应的位姿 CSV 与日志。真实机器人仍需核对外参、时间同步与 G365 噪声，并在包含动态目标和振动的环境中复测。
