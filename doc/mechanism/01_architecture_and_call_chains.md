# 1. 仓库功能、实现框架与关键调用链路

## 1.1 功能范围

`lightning-lm` 是一个以 LiDAR-Inertial 前端为核心、可扩展视觉/3DGS 的多模式 SLAM 与定位系统，当前实现覆盖：

1. **激光-惯性里程计（LIO）**：Faster-LIO 风格迭代误差状态 Kalman 滤波（IESKF），配 iVox 稀疏增量点云地图，支持旋转式机械雷达（Velodyne/Ouster/Robosense）与固态 Livox 雷达（`src/core/lio/`）。
2. **回环检测与位姿图优化**：基于历史关键帧子地图的多分辨率 NDT 配准检测回环，使用内置 `miao` 因子图优化库修正关键帧位姿（`src/core/loop_closing/`、`src/core/miao/`）。
3. **地图构建与保存**：TiledMap 分块点云地图（体素+块加载）、动态图层、2.5D 栅格地图 G2P5、离线动态点滤除 `DynamicPointFilter`（`src/core/maps/`、`src/core/g2p5/`）。
4. **2D/3D 实时定位**：双路点云处理（LIO 高频里程计 DR + NDT 全局定位），PGO 融合输出 6DoF 位姿，支持外部位姿重定位、PoseSmoother 平滑与高频外推（`src/core/localization/`）。
5. **3DGS 稠密重建**：结合关键帧位姿、激光全局地图与相机图像，离线构建 0.5 m NDT 锚定高斯、硬遮挡地图深度、PromptDA 深度补全、动态/天空屏蔽、Mip-Splatting/RaDe-GS 深度、PlanarAtlas 可微平面纹理混合渲染（`src/core/gs3d/`）。
6. **系统集成与可视化**：ROS2 话题/服务接入、在线异步线程、Pangolin UI、TUM/PLY/栅格/PNG 等结果导出（`src/core/system/`、`src/app/`、`src/core/ui/`）。

## 1.2 分层实现框架

```
┌──────────────────────────────────────────────────────────────────────┐
│ App 入口  src/app/run_*.cc                                           │
│  run_slam_offline / run_slam_online / run_loc_offline / run_loc_online│
│  run_loop_offline / run_frontend_offline / test_ui                   │
└──────────────┬───────────────────────────────┬───────────────────────┘
               │ 离线：RosbagIO 逐条喂入        │ 在线：ROS2 订阅 + Spin
┌──────────────▼───────────────────────────────▼───────────────────────┐
│ 系统层  src/core/system/                                             │
│  SlamSystem：LIO + LoopClosing + TiledMap + G2P5 + GSMapping + 3DGS  │
│  LocSystem  ：Localization（LIO + LidarLoc + PGO）+ ROS2 发布         │
│  AsyncMessageProcess<T>：有界队列 + 消费线程 + 跳帧/丢弃策略           │
└──────┬─────────┬──────────┬──────────┬───────────┬───────────────────┘
       │         │          │          │           │
┌──────▼───┐ ┌───▼────┐ ┌───▼─────┐ ┌──▼───────┐ ┌─▼───────────────────┐
│ lio      │ │ loop_  │ │ maps    │ │ g2p5     │ │ gs3d                │
│ LaserMap │ │ closing│ │ TiledMap│ │ G2P5Map  │ │ GSMapping/Gaussian  │
│ ESKF/iVox│ │ + miao │ │ +动态滤除│ │ 2.5D栅格 │ │ NDTAnchor/PlanarAtlas│
└────┬─────┘ └───┬────┘ └────┬────┘ └────┬─────┘ └─┬───────────────────┘
     │           │           │           │          │
┌────▼───────────▼───────────▼───────────▼──────────▼───────────────────┐
│ 基础设施：common（SE3/SO3、NavState、Keyframe、Options/Params、S2）     │
│ wrapper（RosbagIO）、io（YAML_IO/FileIO）、utils、ui（Pangolin）        │
└───────────────────────────────────────────────────────────────────────┘
```

### 各子目录职责

| 路径 | 职责 | 关键入口 |
| --- | --- | --- |
| `src/core/lio/` | ESKF 状态估计、点云去畸变、配准、关键帧/地图发布 | `LaserMapping::Init/ProcessIMU/ProcessPointCloud2/Run` |
| `src/core/ivox3d/` | 稀疏体素哈希 + LRU 缓存点云索引，KNN/最近邻 | `IVox<3, ...>::AddPoints/GetClosestPoint/GetKNNPoints` |
| `src/core/maps/` | TiledMap 分块点云地图、NDT 体素、动态图层、动态点滤除 | `TiledMap::Init/LoadOnPose/AddCloud/Save`，`DynamicPointFilter::Filter` |
| `src/core/loop_closing/` | 回环候选筛选、子地图 NDT 对齐、图优化 | `LoopClosing::AddKF/HandleKF/PoseOptimization` |
| `src/core/g2p5/` | 3D 点云转 2.5D 占据栅格（地面+高度+射线） | `G2P5::PushKeyframe/AddKfToMap/Convert3DTo2DScan` |
| `src/core/localization/` | 定位管线：`LidarLoc`（NDT-OM）与 `PGO`、`PoseSmoother`、`PoseExtrapolator` | `Localization::Init/ProcessIMUMsg/ProcessLidarMsg` |
| `src/core/gs3d/` | 3DGS 数据准备、训练、渲染、深度补全、PlanarAtlas | `GSMapping::Init/OnLoopClosed/BuildOfflineFromNDT/SaveMap`，`GaussianModel::initializeFromNDT` / `optimizeOfflineNDT` |
| `src/core/miao/` | 通用非线性优化与因子图 | `miao::SetupOptimizer` / `Optimizer::Optimize` |
| `src/core/system/` | 模块编排、在线线程、ROS 通信、地图保存 | `SlamSystem::Init/SaveMap`，`LocSystem::Init/Spin` |
| `src/common/` | 位姿代数、消息定义、配置结构 | `SE3`、`SO3`、`NavState`、`Keyframe`、`Options`、`Params` |

## 1.3 构建与可执行入口

构建脚本见 `scripts/build_all_container.sh`（`R`/`D` 参数对应 Release/Debug），CMake 根文件为 `CMakeLists.txt`，应用目标定义在 `src/app/CMakeLists.txt`。

| 可执行文件 | 源文件 | 主要 flags | 作用 |
| --- | --- | --- | --- |
| `run_slam_offline` | `src/app/run_slam_offline.cc:18-25` | `--input_bag`、`--config`、`--map_path`、`--output_dir`、`--max_keyframes`、`--external_pose_file`、`--external_map_pcd`、`--external_max_pose_gap` | 离线跑完整 SLAM（LIO+回环+TiledMap/G2P5+可选 3DGS），结束时保存地图；指定外部轨迹/点云时跳过 LIO 直接驱动离线 3DGS |
| `run_slam_online` | `src/app/run_slam_online.cc` | `--config` | 在线 SLAM，ROS2 订阅话题，提供 `lightning/save_map` 服务 |
| `run_loc_offline` | `src/app/run_loc_offline.cc` | `--input_bag`、`--config`、`--map_path` | 离线读取 bag 做全局定位，内部两路异步处理 |
| `run_loc_online` | `src/app/run_loc_online.cc` | `--config` | 在线定位（初始位姿 `SE3()`，可外部设置） |
| `run_frontend_offline` | `src/app/run_frontend_offline.cc` | `--input_bag`、`--config`、`--show_grid_map` | 仅 LIO 前端 + G2P5，导出 `data/map.png` |
| `run_loop_offline` | `src/app/run_loop_offline.cc` | `--input_bag`、`--config` | LIO + LoopClosing 独立验证 |
| `test_ui` | `src/app/test_ui.cc` | — | 可视化测试 |

典型命令：

```bash
./build/run_slam_offline --input_bag data/xxx.bag --config config/default.yaml --output_dir ./data/new_map
./build/run_loc_offline  --input_bag data/xxx.bag --config config/loc.yaml --map_path ./data/new_map
```

## 1.4 关键调用链路

### 1.4.1 离线完整建图链路（`run_slam_offline.cc`）

```
main()
 ├─ RosbagIO rosbag(input_bag)                                   // src/wrapper/bag_io
 ├─ SlamSystem slam; slam.Init(config)                           // src/core/system/slam.cc:35
 │    ├─ lio_ = LaserMapping(); lio_->Init(config)
 │    ├─ 读取 system.* 开关（loop_closing / g2p5 / 3dgs / remove_dynamic_points / map_path）
 │    ├─ loop_closing_.Init(config)                              // 创建 miao 优化器
 │    ├─ g2p5_.Init(config)                                      // 可选，带更新回调
 │    ├─ gs3d_.Init(config)                                      // 可选，Torch/CUDA 引擎与 PromptDA
 │    └─ 注册部件间回调（回环更新→通知 LIO/TiledMap/GS）
 ├─ slam.StartSLAM("new_map")
 ├─ rosbag
 │    ├─ .AddImuHandle(imu_topic,      slam.ProcessIMU)          // slam.cc:461
 │    ├─ .AddPointCloud2Handle(lidar,  slam.ProcessLidar)        // slam.cc:468
 │    ├─ .AddLivoxCloudHandle(livox,   slam.ProcessLidar)        // slam.cc:521
 │    └─ .AddImageHandle(image_topic,  slam.ProcessImage)        // slam.cc:449（3DGS 开启时）
 ├─ rosbag.Go()                                                  // 按时间戳有序回放
 └─ slam.SaveMap(save_path)                                      // slam.cc:256
      ├─ lio_->GetGlobalMap()（按关键帧优化位姿拼接 / 体素降采样）
      ├─ 可选 DynamicPointFilter 离线动态点剔除
      ├─ 写出 global.pcd / 关键帧 / TiledMap 分块 / G2P5 地图
      ├─ 若 with_3dgs_：
      │    ├─ G2P5 / TiledMap 等地图文件
      │    └─ GSMapping::BuildOfflineFromNDT(global_map, all_kfs, save_path+"/gs3d")
      │         └─ optimizeOfflineNDT → saveMap(point_cloud.ply, planar_atlas/)
      └─ 其它结果（轨迹、pgos 等）
```

`ProcessLidar` 的核心同步链路（`src/core/system/slam.cc:468`）：

```
SlamSystem::ProcessLidar(msg)
 ├─ 点云转换 + 时间戳展开 → LaserMapping::ProcessPointCloud2(cloud)  // 预处理、IMU 去畸变、配准、ESKF 更新
 ├─ LaserMapping::Run() 返回 true 时：
 │    ├─ 更新关键帧（若产生新 KF）→ lio_->GetKeyframe()
 │    ├─ LoopClosing::AddKF(kf)        // 回环检测，可能触发 PoseOptimization
 │    ├─ TiledMap 增量更新             // 主图 + 动态图层
 │    ├─ G2P5::PushKeyframe(kf)        // 在线异步线程/离线同步渲染
 │    └─ GSMapping::PushFrame(GSFrame) // 在线异步线程/离线缓存（离线 NDT 模式下可能仅同步轨迹）
 └─ 外推/发布当前状态（在线模式 TF/Odometry）
```

### 1.4.2 在线建图链路（`run_slam_online.cc` + `SlamSystem::Spin`）

```
main()
 ├─ rclcpp::init
 ├─ SlamSystem{.online_mode_=true}.Init(config):
 │    ├─ 模块初始化（同上，G2P5/GSMapping/AsyncMessageProcess 启动消费线程）
 │    ├─ 订阅 IMU / 标准点云 / Livox 自定义点云 / 图像 / 压缩图像
 │    └─ 提供服务 lightning/save_map
 ├─ StartSLAM()
 └─ Spin() → rclcpp::spin(node_)
      ├─ IMU 回调：ProcessIMU → LaserMapping::ProcessIMU
      ├─ 点云回调：ProcessLidar（与离线相同，重量级模块走异步队列）
      ├─ 图像回调：ProcessImage → ImageFrame 入 3DGS 同步缓存
      └─ save_map 服务回调：SaveMap(request, response)
```

在线模式下 `AsyncMessageProcess<T>`（`src/core/system/async_message_process.h`）维护有界队列，`SetMaxSize`、`SetSkipParam(enable, skip_num)` 支持按比例跳帧；在线 LIO/G2P5/GS 在后端线程消费，避免回调阻塞。

### 1.4.3 回环触发的数据修正链路

```
LoopClosing::AddKF(kf)                          // src/core/loop_closing/loop_closing.cc:64
 ├─ all_keyframes_.append(kf)
 └─ 每隔 loop_kf_gap_ 个 KF 调用 HandleKF(kf)
      ├─ DetectLoopCandidates(): 按 ID 间隔/距离/位姿检索候选 LoopCandidate
      ├─ ComputeLoopCandidates() → ComputeForCandidate(c)
      │    ├─ 构建 idx1 周围 ±40 关键帧（步长4）子地图 submap_kf1
      │    ├─ 对分辨率 {10,5,2,1} m 依次 PCL NDT align(submap_kf2, submap_kf1, init=Tw2)
      │    └─ 记录 ndt_score (=getTransformationProbability) 与相对位姿 T_ij
      ├─ 过滤 ndt_score > ndt_score_th_
      ├─ PoseOptimization(): miao 图优化
      │    ├─ 新增 VertexSE3(cur_kf)
      │    ├─ 与最近 2 个 KF 加 EdgeSE3 相对约束（来自 LIO 位姿）
      │    ├─ 可选 EdgeHeightPrior (高度先验)
      │    ├─ 对每个候选加 EdgeSE3(T_ij) + RobustKernelCauchy(5.2/5)
      │    └─ Optimize(20)，Chi2 过大者 e->SetLevel(1) 剔除
      └─ 更新关键帧位姿后触发 loop_cb_
           ├─ LIO 滑窗/关键帧位姿更新与地图重建
           ├─ TiledMap / G2P5 重建
           └─ GSMapping::OnLoopClosed(all_keyframes)（锚定高斯与相机位姿随 KF 施加刚体修正）
```

### 1.4.4 离线/在线定位链路（`Localization`）

```
Localization::Init(yaml, global_map_path)           // src/core/localization/localization.cpp:19
 ├─ lio_ = LaserMapping{is_in_slam_mode_=false}.Init(yaml)   // 前端只输出里程计
 ├─ lidar_loc_ = LidarLoc(LidarLoc::Options).Init(yaml)      // 加载 TiledMap 全局地图 + NDT-OMP
 ├─ pgo_ = PGO(); pgo_->SetHighFrequencyGlobalOutputHandleFunction(TF 回调)
 ├─ 两个 AsyncMessageProcess<CloudPtr>:
 │    ├─ lidar_odom_proc_cloud_ → LidarOdomProcCloud
 │    └─ lidar_loc_proc_cloud_  → LidarLocProcCloud
 └─ 预处理器 PointCloudPreprocess（lidar_type、blind、ROI、time_scale）

ProcessIMUMsg(imu)                                   // localization.cpp:262
 ├─ lio_->ProcessIMU(imu)
 ├─ dr_state = lio_->GetIMUState()                   // ESKF 外推的 DR 状态（pose/vel/timestamp）
 ├─ lidar_loc_->ProcessDR(dr_state)                  // 提供预测位姿/同步时钟
 └─ pgo_->ProcessDR(dr_state)                        // 里程计高频约束/外推

ProcessLidarMsg(cloud)                               // localization.cpp:140
 ├─ preprocess_->Process(cloud, laser_cloud)
 └─ (online ? 入队 lidar_odom : 同步) LidarOdomProcCloud(cloud)
      ├─ lio_->ProcessPointCloud2(cloud); lio_->Run()  // LIO ESKF 位姿
      ├─ lo_state = lio_->GetState()
      ├─ lidar_loc_->ProcessLO(lo_state)
      ├─ pgo_->ProcessLidarOdom(lo_state)
      ├─ scan = lio_->GetProjCloud()
      └─ (loc_on_kf_ 为真时用新 KF 去畸变扫描) → LidarLocProcCloud(scan)
           ├─ lidar_loc_->ProcessCloud(scan)         // NDT-OMP 在 TiledMap 上配准 → LocalizationResult
           ├─ pgo_->ProcessLidarLoc(res)             // 加绝对位姿因子
           └─ ui/callback 更新
```

`LidarLoc::ProcessDR/ProcessLO/ProcessCloud` 以状态机形式管理预测、配准、有效性检查；`PGO` 输出高频结果（时间插值/外推 + `PoseExtrapolator`/`PoseSmoother`）后由 `LocSystem` 发布 TF、点云与定位状态（topic 名见 `src/core/system/loc_system.cc`）。

### 1.4.5 3DGS 离线重建链路（`GSMapping::BuildOfflineFromNDT`）

```
SlamSystem::SaveMap
 └─ GSMapping::BuildOfflineFromNDT(global_cloud, all_kfs, save_path)
      ├─ 收集/同步相机帧（examples/render 相机位姿来自 KF 插值或外部 TUM 轨迹）
      ├─ 关键帧点云 + 全局点云加载（可选 dynamic_pcd）
      ├─ NDTAnchorMap::BuildFromGlobalCloud(global_cloud, cam_positions)
      │    └─ 0.5m 体素 PCA/EVD：Planar / Linear / Volumetric 分类 + 轨迹走廊清理
      ├─ 视锥级投影：
      │    ├─ RenderViewsOcclusionAndDepth → 5cm 全局地图深度图 map_depth、
      │    │   Planar 硬遮挡深度 planar_depth、融合深度 fused_depth
      │    └─ (PromptDA / SPNet) 盲区深度补全 + 多视角校验
      ├─ SpawnInitialGaussians：
      │    ├─ Planar 体素：按最佳视角像素梯度自适应采样 + 切平面射线求交 → 扁平子高斯
      │    ├─ Linear/Volumetric：体素内点云子采样，遮挡校验，按点着色
      │    ├─ FreeCompletion：盲区补全点生成自由高斯（parent_ndt_idx=-1）
      │    └─ (可选) skybox 穹顶（Fibonacci 球冠采样）
      ├─ PlanarAtlas::BuildFromNDT（可选）：BFS 合并共面 Planar 体素 → 超级平面 +
      │    图集打包、多视角反投影初始化、自动玻璃打洞
      ├─ GaussianModel::initializeFromNDT(...)   // 局部坐标压缩 atanh 参数化
      └─ optimizeOfflineNDT(dataset, pc, ...)    // Stage-1 + Stage-2 多轮训练
           ├─ Stage-1：warmup + 自适应深度过滤 + PlanarAtlas WarmStart/打洞
           ├─ Stage-2：联合 RGB/SSIM/梯度 + LiDAR/PromptDA 深度 + 畸变 + 自由空间 +
           │           平面/法向/SH 正则 + 曝光/位姿外参联合优化
           ├─ 周期 ADC：densifyAndPruneNDT（AbsGS 梯度、分割/克隆、透明度、单视角过滤等）
           ├─ 周期 evaluator：训练/测试视角 SubPSNR → training_curve.csv
           └─ pc->saveMap(save_path) → point_cloud.ply + planar_atlas/ + tour.mp4(可选)
```

## 1.5 坐标系、外参与时间戳

- **LIO 状态**：`State`/`NavState` 维护位姿 $T_{wl}$（世界系到激光系）以 SE3 表达；车体信息通过 IMU-LiDAR 外参 `T_il`（`options_.extrinsic_*`/YAML `lidar_dir.rotate/translate`）转换。
- **点云时间**：`PointCloudPreprocess` 将每个点时间归一到相对扫描起始时间（`time_scale`），ESKF 据此在 IMU 时间轴上插值得到点去畸变位姿；点云帧头时间戳作为“扫描结束/当前 IMU 时间”。
- **定位输入输出**：雷达/IMU 消息时间用于 ESKF 预测；图像时间戳与激光关键帧位姿通过 `lidar_cam_sync`（`src/core/gs3d/lidar_cam_sync.cc`）线性插值对齐。
- **3DGS 相机**：`R_wc, t_wc` 为世界到相机变换，像素投影 $p_c=R_{cw}p_w+t_{cw}$，内参 `fx, fy, cx, cy`。

## 1.6 配置体系

配置读取采用 `YAML_IO`（`src/io/yaml_io.h`）与 `YAML::LoadFile`；主要配置分区：

| 配置段 | 消费者 | 主要内容 |
| --- | --- | --- |
| `common` | `SlamSystem`/入口 | 传感器 topic、`image_compressed`、`livox_lidar_topic` 等 |
| `system` | `SlamSystem`/`Localization` | `with_loop_closing`、`with_2dui`、`with_g2p5`、`with_3dgs`、`with_ui`、`map_path`、`lidar_loc_skip_num`、`lidar_odom_skip_num`、`remove_dynamic_points`、`step_on_kf` |
| `fasterlio` | `LaserMapping`/`PointCloudPreprocess` | 噪声/外参/滤波参数（`lidar_type`、`time_scale`、`blind`、`scan_line`、`point_filter_num`、`cov_gyr`、`cov_acc`、`cov_bias_gyr`、`cov_bias_acc`、`extrinsic_*`、`max_iterations`、`voxel_size`、`kf_dis_th`、`kf_ang_th` 等） |
| `roi` | 预处理器 | `height_max`/`height_min` 高度 ROI |
| `loop_closing` | `LoopClosing` | `loop_kf_gap`、`min_id_interval`、`closest_id_th`、`max_range`、`ndt_score_th`、噪声与 `with_height` |
| `g2p5` | `G2P5` | 栅格分辨率、扫描距离、地面阈值、`esti_floor`、线程开关 |
| `lidar_loc` | `Localization`/`LidarLoc` | `update_dynamic_cloud`、`force_2d`、`loc_on_kf`、定位状态机阈值、NDT 分辨率 |
| `dynamic_filter` | `DynamicPointFilter` | `enable`、体素尺寸、地面保护、投票阈值等 |
| `gs3d` | `GSMapping`/`GaussianModel`/`PlanarAtlas` | 相机内参、采样帧间隔、深度补全、优化学习率/损失权重、NDT 锚定、离线训练调度、PlanarAtlas 参数 |

配置文件示例：`config/default.yaml`（基础模块开关与参数骨架），`config/default_{vbr,s3e_campus,uosm_campus,fastlivo2,...}_gs.yaml`、`config/default_a_plus_gs*.yaml`、`config/default_oxford_spires*_gs.yaml`、`config/local_retail_street_gs.yaml`（数据集 + 3DGS 完整配置），以及 `config/default_livox.yaml`、`default_robosense.yaml`、`default_nclt.yaml`、`default_utbm.yaml` 等传感器/数据包预设。

## 1.7 输出产物

| 产物 | 产生位置 | 说明 |
| --- | --- | --- |
| `global.pcd`、`global_dynamic_removed.pcd`（可选） | `SlamSystem::SaveMap`（`slam.cc:333-338`） | 全局点云地图；离线 3DGS 模式先生成 5 cm 高分辨率 `global_map_gs`，动态滤除后同时供 global.pcd / TiledMap / 3DGS。`SaveMapExternal` 可跳过 LIO 直接用外部点云 |
| TiledMap 分块文件 | `TiledMap::ConvertFromFullPCD(global_map, start_pose, save_path)` | 100 m 分块 PCD、`index.txt`、可选动态图层（见第 3 章） |
| `traj_opt.txt`、`traj_lio.txt` | `SlamSystem::SaveMap` | 优化后轨迹（`T_wc`/位姿行）与 LIO 原始轨迹，TUM 风格文本 |
| `map.pgm`、`map.yaml` | `G2P5` / `G2P5Map::ToROS` + `SaveMap`（`slam.cc:362-405`） | ROS `OccupancyGrid`（256 视作未知，0 占用/254 自由等）另存为 pgm + yaml（image/resolution/origin） |
| 3DGS `gs3d/point_cloud.ply` | `GSMapping::BuildOfflineFromNDT` / `SaveMap` → `GaussianModel::saveMap` | 高斯位置、SH、缩放、旋转、不透明度（含 NDT 锚点关联信息）；在线模式无离线 NDT 时走 `SaveMap` 已有模型导出 |
| 3DGS 评测与可视化 | `evaluateVisualQuality`、`SaveStage1*Vis` | 渲染图、GT 对比拼图、`training_curve.csv`、可选 `tour.mp4` |
| `planar_atlas/` | `PlanarAtlas::Save` | 超级平面 `planes.yaml`、`atlas_albedo.png`、`atlas_occ.png`、`atlas_sh1.bin`、mesh obj/mtl |
| 定位输出 | `Localization` → `LocSystem` | `LocalizationResult`→TF/NavState/点云话题（见 `loc_system.cc`） |

## 1.8 在线与离线模式差异总结

| 维度 | 离线模式 (`online_mode_=false`) | 在线模式 (`online_mode_=true`) |
| --- | --- | --- |
| 输入 | `RosbagIO::Go()` 顺序回放 | ROS2 订阅回调 |
| 处理 | 同步调用（去掉 async 队列） | `AsyncMessageProcess` 线程 + 跳帧策略 |
| 地图保存 | 程序结束调用 `slam.SaveMap(path)` | `lightning/save_map` 服务触发 |
| 可视/调试 | 直接 UI 更新 | 可选 Pangolin/ROS 发布 |
| 定位重定位 | 默认 `SetInitialPose(SE3())`，可调 `SetExternalPose` | 同样接口，支持外部重定位 |

## 1.9 参考文献（本章）

- [1] Faster-LIO: Lightweight Tightly Coupled LiDAR-Inertial Odometry using Parallel Sparse Incremental Voxels. RA-L, 2022.
- [2] FAST-LIO2: Fast Direct LiDAR-Inertial Odometry. IEEE T-RO, 2022.
- [11] g2o: A General Framework for Graph Optimization. ICRA, 2011.
