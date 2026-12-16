# MID-360 前上倾 45° 绕中央高台定位仿真

**建议在这个场地先沿中央高台顺、逆时针各建一圈图。** 单向地图仅在与建图同向的两条路线完成定位。双向地图在两组扫描相位和噪声下都完成了四次重定位。每次都重新启动 FAST-LIO2 与后端，加载同一份只读先验图，未给定位节点提供起点或航向。两组使用相同的四条路线，不能据此推算其他场地、起点或实机的成功率。

![双向建图投影、起步朝向、平面误差和水平回波比例](field45.png)

左图灰色点云来自 FAST-LIO2 实际仿真建图后导出的 PLY。彩色线是底盘中心的真值轨迹。右上图比较雷达与 IMU 共同参考点的全局估计和同一参考点的真值，曲线从首次收到 `/lixvo/global` 开始。右下图统计有效回波中命中近水平表面的比例，判据为世界坐标下表面单位法向的 `|nz| > 0.995`，包含地面、台面和方块顶部。该比例不能直接换算为空地面积。

## 仿真设置

- 读取 `~/lidar_and_robot/rc2027_field/field_with_objects.xml`、场地网格和 `catkin_ws/src/livox_laser_simulation/scan_mode/mid360.csv`。没有用现有 PCD，没有额外添加墙体、路标或障碍物。物块保持初始位置，未模拟车体自遮挡、其他车辆及多径。
- 按 `rc_field_sim` 的 `set_tilt.sh` 和机器人模型中的偏航约定，采用横滚 45°、俯仰 0°、偏航 90°，雷达顶部轴朝车头前上方。激光与 IMU 同点，位于底盘中心前 0.15 m，离地 1.0 m，场地坐标 z 为 1.025 m。仿真中关闭在线外参估计并设雷达至内置 IMU 平移为零。实际设备的传感器间外参需要单独标定。
- 车头沿底盘速度方向。转角为五次贝塞尔曲线，与直线连接处曲率为零。传感器位置随前置杆臂转动，IMU 加速度由该点的运动计算。航向连续展开，避免跨越 ±180° 时产生角速度尖峰。轨迹测试每 5 ms 检查车头与行进方向、闭合、场地边界和 0.4 m 方形底盘与主要障碍物的平面包络。该测试不包含轮胎或底盘动力学。
- 单向建图从南侧向东出发，逆时针一圈 34.46 m，时长 46 s。双向建图在此基础上停车，用 5 s 原地掉头，再向前顺时针行驶一圈，合计 68.92 m、97 s。四条独立定位路线各 46 s、33.65 至 34.95 m，起点、四周偏移和转弯半径与建图路线有差异。每圈先静止 1 s，再平滑加速，末段减速停车。
- 10 Hz 雷达每帧发出 20000 条射线，按 5 ms 分组计算运动畸变，保留逐点时间，过滤至 0.5 至 13 m，随机丢弃 10%，距离噪声标准差 2 cm。IMU 为 200 Hz，陀螺与加速度白噪声标准差分别为 0.002 rad/s 与 0.02 m/s²。码盘与独立外置 IMU 均关闭。
- 以建图时首个传感器真值将地图坐标一次性变换到场地坐标，仅用于评分。没有对定位轨迹做事后最佳拟合。真值文件在每次回放节点退出后读取。局部误差相对该次启动坐标系计算。时间取仿真消息时间戳，包含初始化静止段。误差仅统计实际发布的样本，无输出单列。

## 定位结果

下表对应 0.9 s 窗口、0.3 s 步长，保持 `config/indoor.yaml` 配置。第一组原始扫描种子为 2029，复测为 2039。建图种子为 2027，每条路线使用独立偏移。SC++ 高度偏移沿用 1.9 m，仿真雷达物理离地高度为 1.0 m，两者是独立参数。前端保留 `point_filter_num: 3`。

| 起点与前进方向 | 单向图首次定位 | 双向图首次定位 | 双向图平面 RMSE | 最大平面误差 | 航向 RMSE | 复测首次定位 | 复测平面 RMSE |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 北，逆时针 | 3.50 s | 3.50 s | 15.36 cm | 30.60 cm | 1.93° | 3.20 s | 11.14 cm |
| 南，顺时针 | 无输出 | 3.60 s | 4.14 cm | 7.23 cm | 0.29° | 3.30 s | 4.16 cm |
| 东，逆时针 | 3.60 s | 3.60 s | 6.05 cm | 15.88 cm | 0.97° | 4.20 s | 7.34 cm |
| 西，顺时针 | 无输出 | 7.40 s | 5.29 cm | 10.93 cm | 0.50° | 3.00 s | 5.33 cm |

[逐次统计 CSV](field45.csv) 包含输出数量、局部误差、全局误差和航向峰值。单向图与双向图对比复用相同的查询点云和 IMU。双向地图有 150 个关键帧，导出 47767 个点。首组查询平均每帧保留 3461 至 3691 个点，近水平回波占 64.75% 至 67.00%，个别帧超过 91%。北侧起步的首组最大误差发生在约 28.1 s，位置接近东南角。仅凭这些数据不能把误差归因于空地。

## 积分窗口

固定步长 0.3 s、7 cm 体素和相同的首组原始数据，每种窗口都单独启动 FAST-LIO2，双向建图，再跑四条定位路线。表中的平均值给各圈相同权重，最后两列取所有有效全局输出中的峰值。

| 窗口上限 | 完成定位 | 首次定位中位数 | 最慢首次定位 | 各圈平面 RMSE 均值 | 最大平面误差 | 最大航向误差 |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| 0.6 s | 4/4 | 2.65 s | 8.59 s | 7.03 cm | 26.80 cm | 7.52° |
| 0.9 s | 4/4 | 3.60 s | 7.40 s | 7.71 cm | 30.60 cm | 3.57° |
| 1.2 s | 4/4 | 5.80 s | 10.10 s | 13.70 cm | 25.72 cm | 3.35° |

目前保留 0.9 s。它在这组测试中最慢的首次定位时间最短。0.6 s 的平均平面误差略低，南侧却出现较大的航向峰值。同一输入多次经过 ROS 前端时，部分局部里程计也有差异，特别是 0.6 s 组南侧的局部航向峰值达到 8.38°。这组试验无法单独确定窗口对误差的因果影响。1.2 s 在南、西起步时误差较高。没有因空地多而放宽几何验证。

[另一次离线窗口对比](field45_windows.csv) 固定去畸变点云和人为加入漂移的里程计，独立调用 C++ 后端。0.6、0.9、1.2 s 时每张子图平均约有 4627、5558、6338 个体素。离线样本以固定速度起步，评估用于比较进入后端的点数和匹配情况。上表全部采用原始消息回放。

## 复现

先按[主 README](../README.md) 完成 ROS 2、官方 FAST-LIO2、消息包及本项目 Release 构建。在项目根目录执行。生成器使用当前 Python 环境中的 MuJoCo 3.17.0 和 NumPy 2.2.5。ROS 脚本使用系统 Python、NumPy、Matplotlib 和 Noto CJK 字体。生成、回放默认只写入项目内的输出目录。

```sh
source /opt/ros/jazzy/setup.zsh
source build/frontend/install/setup.zsh
ctest --test-dir build --output-on-failure
python3 -m venv build/field-env
build/field-env/bin/python -m pip install mujoco==3.17.0 numpy==2.2.5
sim=build/field-env/bin/python
single=build/field/demo_single
both=build/field/demo_both
repeat=build/field/demo_repeat
short=build/field/demo_600
long=build/field/demo_1200

# 独立生成单向建图、双向建图和四条定位路线
$sim tests/field_scans.py --out "$single" --raw-map --seed 2027
$sim tests/field_scans.py --out "$both" --raw-map --bidirectional --seed 2027
$sim tests/field_scans.py --out "$both" --raw --seed 2029
cp "$both"/{north,south,east,west}_{raw.npz,truth.csv} "$single/"
/usr/bin/python3 tests/field_ros.py "$single" --build-map
/usr/bin/python3 tests/field_ros.py "$both" --build-map
build/lixvo_map export "$both/ros_reference.map" "$both/ros_reference.ply"

# 保持双向地图不变，换一组扫描相位和测量噪声
$sim tests/field_scans.py --out "$repeat" --raw --seed 2039
cp "$both"/{ros_reference.map,mapping_truth.csv} "$repeat/"
/usr/bin/python3 tests/field_ros.py "$repeat" --ros-map

# 改积分窗口需要重新建图。加载地图时使用其中保存的窗口配置
mkdir -p "$short" "$long"
cp "$both"/*_{raw.npz,truth.csv} "$short/"
cp "$both"/*_{raw.npz,truth.csv} "$long/"
/usr/bin/python3 tests/field_ros.py "$short" --build-map --window-ms 600
/usr/bin/python3 tests/field_ros.py "$long" --build-map --window-ms 1200
/usr/bin/python3 tests/field_report.py "$both" --single "$single" --repeat "$repeat" \
  --short "$short" --long "$long" --out build/field/demo_report

# 离线窗口对比使用独立的模拟里程计，生成不同的地图文件
$sim tests/field_scans.py --out build/field/demo_offline --bidirectional --seed 2027
/usr/bin/python3 tests/field_windows.py build/field/demo_offline
```

本次生成的双向图为 `build/field/ring45_both/ros_reference.map`，可视化为同目录 `ros_reference.ply`。地图坐标原点是建图初始传感器位置，对应场地 `(0.15, -5.10)` m，初始航向沿场地 +X。重新启动定位可运行下列命令，原始回放在本机 ROS 2 域 105 至 108 中依次进行，无需另开 launch。

```sh
/usr/bin/python3 tests/field_ros.py build/field/ring45_both --ros-map
```

同目录的每条路线都有 `*_raw.npz`、`*_truth.csv`、`*_local.csv`、`*_global.csv` 和 `*_ros.log`。再次运行会更新回放日志和位姿 CSV。原始数据使用仿真同点外参，实机运行前需按设备核对安装方位、雷达至 IMU 外参和时间同步。
