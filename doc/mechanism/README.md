# Lightning-LM 原理与实现文档

- **整理对象**：`lightning-lm` 仓库（`/home/xinxin/Code/lightning-lm`，`master` 分支，commit `46a7b88`）
- **整理日期**：2026-12-23
- **说明**：本套文档依据仓库当前源码、`config/*.yaml`、`design/*.md` 和 `README.md` 静态整理。数学推导与代码实现一一对应，并在各文末尾给出参考文献；未运行建图 / 定位 / 3DGS 训练实验，因此不声称任何精度或性能指标。按用户要求，飞书推送已取消。

## 文档目录

| 文档 | 内容 |
| --- | --- |
| [01_architecture_and_call_chains.md](01_architecture_and_call_chains.md) | 仓库功能总览、模块划分、运行入口、线程/消息模型、关键调用链路、坐标系与配置体系、输出产物 |
| [02_lio_eskf.md](02_lio_eskf.md) | 激光-惯性里程计：点云预处理、运动畸变补偿、迭代误差状态 Kalman 滤波（IESKF）完整推导、点到面/点到点残差与雅可比、退化处理、Anderson 加速、iVox 索引 |
| [03_maps_and_2p5d.md](03_maps_and_2p5d.md) | 分块点云地图（TiledMap）、动态图层与离线动态点滤除（DynamicPointFilter）、2.5D 栅格地图 G2P5（地面拟合、高度投射、射线占据更新） |
| [04_loop_closing_and_miao.md](04_loop_closing_and_miao.md) | 回环检测（多分辨率 NDT + 子地图）、miao 因子图优化库（LM / 鲁棒核 / 流形顶点边）及回环图优化 |
| [05_localization_pgo.md](05_localization_pgo.md) | 实时定位：NDT-OMP 位姿配准（体素分布、得分、梯度/海森推导）、PGO 位姿图融合（激光定位约束、里程计相对约束、先验约束、鲁棒核）、位姿外推与平滑输出 |
| [06_gs3d_reconstruction.md](06_gs3d_reconstruction.md) | 3DGS 紧耦合重建：0.5 m NDT 锚定初始化、3DGS 光栅化/EWA 投影/反向传播推导、光度与几何损失、自适应增密剪枝、NDT 硬遮挡地图深度、PromptDA 深度补全、PlanarAtlas 可微平面贴图与混合渲染 |
| [07_references.md](07_references.md) | 全部参考文献 |

## 模块总览

```
lightning-lm
├── src/core/lio            Faster-LIO 风格 LiDAR-Inertial 前端（ESKF + iVox 增量地图）
├── src/core/ivox3d         iVox 稀疏体素索引（哈希 + LRU）
├── src/core/maps           TiledMap 分块全局地图、动态图层、DynamicPointFilter
├── src/core/loop_closing   回环候选检索、子地图 NDT 对齐、位姿图回环优化
├── src/core/g2p5           2.5D 栅格地图（地面估计 + 360° 高度分布 + 射线占据）
├── src/core/localization   定位系统：LIO 前端 + NDT 定位（LidarLoc）+ PGO + 输出外推/平滑
├── src/core/gs3d           3DGS 建图与离线 NDT 锚定重建、深度补全、PlanarAtlas 混合渲染
├── src/core/miao           内置非线性最小二乘 / 因子图优化库（LM/GN/Dogleg）
├── src/core/system         SlamSystem / LocSystem 调度、ROS2 发布、地图存取
├── src/core/ui             Pangolin 可视化
├── src/wrapper, src/io     ROS bag / 传感器 IO 与时间对齐
└── src/app                 可执行入口（离线/在线建图、离线/在线定位、回环、前端测试）
```

## 核心数据流（一句话版）

- **建图（SlamSystem）**：IMU → `LaserMapping`（ESKF 预测 + 点云配准更新 + 关键帧）→ 关键帧进入 `LoopClosing` 回环检测与位姿优化 → 优化后位姿/点云进入 `TiledMap` 与 `G2P5`；有图像时同步进入 `GSMapping`（在线）或建图结束后 `BuildOfflineFromNDT`（离线 3DGS）。
- **定位（LocSystem/Localization）**：点云经去畸变后同时送入两路：一路 `LaserMapping` 输出高频激光里程计（LO/DR 状态），一路 `LidarLoc` 在全局 `TiledMap` 上做 NDT-OMP 重定位，`PGO` 以 LO 相对约束 + 定位绝对约束 + 先验约束融合，高频外推后发布 NavState/TF。
- **3DGS（GSMapping）**：沿用前端关键帧位姿与激光地图，离线阶段（`offline_ndt_mode`）用全局点云构建 0.5 m NDT 锚点，经硬遮挡深度投影、自适应采样、PromptDA 深度补全生成初始高斯，再经多阶段优化（光度 / 深度 / 畸变 / 自由空间 / 正则）与增密剪枝产出 `point_cloud.ply` 和可选 `planar_atlas/`。

## 符号与坐标系约定

- 位姿统一写作 $T_{ab}\in SE(3)$，表示把 $b$ 系坐标变换到 $a$ 系：$p_a=R_{ab}p_b+t_{ab}$。组合 $T_{ac}=T_{ab}T_{bc}$，逆 $T_{ba}=T_{ab}^{-1}$。
- 旋转矩阵、单位四元数（仓库中常见 Eigen 顺序 `w,x,y,z`）与李代数指数映射 $\mathrm{Exp}:\mathbb{R}^3\to SO(3)$ 在 `src/common/eigen_types.h` 与 `src/common/so3.hpp`（`SO3`、`SE3` 封装）中定义。
- 车辆/机器人本体坐标：IMU 与 LiDAR 间外参 $T_{il}$（`lidar_dir.rotate`/`lidar_dir.translate`），SLAM 状态维护 $T_{wl}$（激光雷达系）与 $T_{wb}$。
- 时间戳单位在内部统一为秒（`double`），点云按 IMU 时间展开去畸变。

## 与 `AGENTS.md` 的对应关系

本套文档仅新增 `docs/` 内容，未修改任何源码、配置或已有文档。代码路径均相对于仓库根目录 `lightning-lm/`。
