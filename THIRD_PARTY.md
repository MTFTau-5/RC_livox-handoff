# 特征模块的来源和改动

## BTC

Chongjian Yuan、Jiarong Lin 开发的 *BTC: A Binary and Triangle Combined Descriptor for 3D Place Recognition*。本项目收录 [hku-mars/btc_descriptor 固定提交](https://github.com/hku-mars/btc_descriptor/tree/742af157036144edad9a8350330c0158ea1a40d5) 的源码、示例、配置、构建文件及[上游说明](third_party/btc_descriptor/README.MD)，未收录展示媒体。

此提交的 [package.xml](third_party/btc_descriptor/package.xml) 将许可标记为 `TODO`，仓库根目录未见单独的许可文件。未确认对外分发或商业使用授权，需要向权利人核实。

`tools/btc_core.py` 校验 `include/btc.h` 和 `src/btc.cpp` 的 SHA-256 后，在构建目录的 `btc/` 下生成编译副本。保留 `GenerateBtcDescs`、体素及平面处理、二值投影、非极大值抑制、三角形生成和二值相似度。移除 ROS 1 发布、配置读取、`SearchLoop` 及 Ceres 配准依赖。副本增加空集合保护、邻居数限制、投影分箱数取整与边界保护，初始化未赋值的法向量，控制日志，允许在构造三角形前执行角点筛选。更新上游版本时应重新审查这些修改。

`src/btc_adapter.cpp` 提供室内参数、姿态补偿、可选的 ROI 筛选、50 位占据编码打包、三角形边序和单位转换及容量限制。候选排序、几何验证和 GTSAM iSAM2 更新由本项目实现。

## Scan Context++

Giseop Kim、Sunwook Choi、Ayoung Kim，*Scan Context++: Structural Place Recognition Robust to Rotation and Lateral Variations in Urban Environments*，IEEE Transactions on Robotics。参考 [gisbi-kim/scancontext_tro 的期刊版实现](https://github.com/gisbi-kim/scancontext_tro/tree/b463bb7159a883ae8c36b5825547299c5bbded26/tro2022)，保留 `tro2022/scancontext/`、部分批处理示例和[上游声明](third_party/scancontext_tro/README.md#license)。

Copyright KAIST and Naver Labs. 上游采用 [CC BY-NC-SA 4.0](https://creativecommons.org/licenses/by-nc-sa/4.0/)，要求署名、非商业性使用和相同方式共享。`include/lixvo/scan_context.hpp`、`src/scan_context.cpp` 及相应参考测试中对上游工作的改编沿用该许可。

| 上游 MATLAB 函数 | C++ 对应实现 |
| --- | --- |
| `ptcloud2polarcontext`、`ptcloud2polarcontextAug`、`xy2theta` | `sc::describe`、`sc::polarCell` 和极坐标高度网格 |
| `ptcloud2cartcontext` | `sc::cartesianView` 和笛卡尔高度网格 |
| `sc2invkey`、`sc2invkeyL0`、`sc2vkey` | `sc::Image::keys` |
| `alignUsingSectorKey`、`sc_dist_fast_with_argalign`、`sc_dist_with_argalign` | `sc::compare` |

移植版用 C++ 体素质心替代 MATLAB 点云工具箱，用单精度存网格、双精度累加相似度，无共同非空列时跳过匹配。默认体素从 0.5 m 调整为 0.15 m，增强平移从 2 m 调整为 1 m。反向 CC 由旋转 180° 后的点重新投影得到。项目在 `src/slam.cpp` 中分别检索 PC 与 CC，按节点合并增强视图，支持叠加 BoW 得分。室内参数、双路合并、ROI 及配准后的高度冲突检查为本项目选择。

`tests/reference/generate.m` 使用上游函数生成测试值。输入已按 0.5 m 体素隔开，替身函数只检查此条件并提供 `Location` 和 `Count`，不模拟 MATLAB 工具箱内的体素合并。运行常规 CTest 只需已有的 `sc_expected.txt`。

## 复现与其他依赖

`tools/fetch_descriptors.py` 按上述提交下载缺失的文件，并逐文件校验 Git blob 哈希。项目构建无需联网更新上游。FAST-LIO2、ikd-Tree 和 Livox 消息定义的版本见 [README.md](README.md#验证范围与上游来源)，其上游声明随源码保留。
