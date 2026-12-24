# 5. 实时定位：NDT-OMP 全局配准、PGO 融合与高频外推

对应源码：`src/core/localization/`（`localization.cpp`、`lidar_loc/lidar_loc.cc`、`lidar_loc/pclomp/*`、`pose_graph/pgo.cc`、`pose_graph/pgo_impl.cc`、`pose_graph/smoother.h`、`pose_graph/pose_extrapolator.*`、`localization_result.h`）。

## 5.1 定位流水线

`Localization`（`localization.cpp`）的组成与数据流：

1. **LiDAR-Inertial 前端 `lio_`**：以 `is_in_slam_mode_=false` 运行 `LaserMapping`，只提供高频、连续的兄弟里程计状态 `NavState lo_state`（无全局修正）；
2. **激光全局定位 `lidar_loc_`**：加载 TiledMap，使用 NDT-OMP 将去畸变扫描对齐到已加载区块体素高斯地图，输出 `LocalizationResult`（全局位姿 + `confidence_`）；
3. **位姿图 `pgo_`**：将 `lidar_loc_` 的绝对位姿观测、`lio_` 的相对位姿观测、以及滑窗边缘化先验融合为全局最优轨迹，并在两帧之间按 DR/LO 高频外推；
4. **数学保护与输出**：`PoseSmoother` 对最终位姿做指数平滑，`PoseExtrapolator` 保守逼近；`LocSystem` 将结果转为 TF/点云/状态话题。

关键回调：

```
ProcessIMUMsg(imu)             // localization.cpp:262
  ├─ lio_->ProcessIMU(imu)
  ├─ lidar_loc_->ProcessDR(lio_->GetIMUState())
  └─ pgo_->ProcessDR(...)      // 更新 DR 队列、驱动高频 PubResult

ProcessLidarMsg(cloud)         // localization.cpp:140
  ├─ 预处理（盲区/ROI/抽稀/打包）→ laser_cloud
  ├─ LidarOdomProcCloud(cloud) // 前端 LIO 去畸变 + ESKF
  │    ├─ lio_->ProcessPointCloud2 + Run()
  │    └─ 得到当前帧 lo_state 与去畸变扫描
  ├─ lidar_loc_->ProcessLO(lo_state)
  ├─ pgo_->ProcessLidarOdom(lo_state)
  └─ LidarLocProcCloud(scan)   // 激光-地图配准
       ├─ lidar_loc_->ProcessCloud(scan) → 全局位姿/置信度
       ├─ pgo_->ProcessLidarLoc(result)
       └─ 更新 UI/回调
```

在线模式两个 `AsyncMessageProcess<CloudPtr>` 分离“高频 LIO”和“低频激光定位”，`SetMaxSize(1)` 且支持跳帧（`system.enable_lidar_odom_skip/lidar_loc_skip`）。

## 5.2 目标地图的体素高斯（NDT 参考模型）

### 5.2.1 地图来源

`LidarLoc::Init` 打开 `TiledMap`（`map_->LoadMapIndex()`），并在 `Align` 中按当前先验位姿 `map_->LoadOnPose(...)` 惰性加载区块。`TiledMap::SetNewTargetForNDT(ndt)`（`src/core/maps/tiled_map.h:211-239`）把已加载的**静态区块点云 + 动态区块点云**依次 `AddTarget` 到 NDT 目标，再 `ComputeTargetGrids()`。

`pclomp::NormalDistributionsTransform` 中目标体素由定制 `VoxelGridCovariance` 管理（`voxel_grid_covariance_omp_impl.hpp`）：

- 体素索引（`Pt2Key`）：$ k=\mathrm{round}(p/\ell_{voxel})$，$\ell_{voxel}=\text{resolution}$（精细 `1.0 m`，粗配准 `5.0 m`）；
- `AddTarget` 缓存点云原始点（可多次调用，`TiledMap` 对每个已加载静态区块、动态区块分别加入），`ComputeTargetGrids` 一次性统计；体素点数不足 `min_points_per_voxel`（构造函数默认 6，可用 `setMinPointPerVoxel` 修改；当前 `LidarLoc` 未调用 setter）则该体素模型无效；
- 目标查询支持 `DIRECT7` 邻域：当前体素 + 6 个面相邻体素（共 7 个），每个有效体素代表一个高斯。

### 5.2.2 均值与协方差

体素 $k$ 内点 $\{p_i\}_{i=1}^{n}$ 的统计使用单趟公式（`voxel_grid_covariance_omp_impl.hpp:133-199`）：

$$
\mu_k=\frac{1}{n}\sum_{i=1}^n p_i,\qquad
\Sigma_k=\frac{1}{n}\Big(\sum_{i=1}^n p_ip_i^\top-2\Big(\sum_i p_i\Big)\mu_k^\top\Big)+\mu_k\mu_k^\top,
$$
再乘 $\frac{n-1}{n}$ 得到以 $n-1$ 为分母的样本协方差（代码 `leaf.cov_ *= (nr_points-1)/nr_points`）。等价于中心化形式
$$
\Sigma_k=\frac{1}{n-1}\sum_{i=1}^n(p_i-\mu_k)(p_i-\mu_k)^\top.
$$

**数值保护**：特征分解 $\Sigma_k=U\mathrm{diag}(\lambda_0,\lambda_1,\lambda_2)U^\top$（$\lambda_0\le\lambda_1\le\lambda_2$），若 $\lambda_0<0$ 或 $\lambda_2\le0$ 则丢弃；取
$$
\lambda_{min}^{c}=\max\big(\lambda_0,\ \epsilon_{cov}\lambda_2\big),\quad \epsilon_{cov}=0.01,
$$
将 $\lambda_1,\lambda_2$ 同样抬升至不小于 $\epsilon_{cov}\lambda_2$，然后重建 $\Sigma_k\leftarrow U\mathrm{diag}(\tilde\lambda)U^\top$ 并求 $\Sigma_k^{-1}$（§6.11 Magnusson）。该处理保证平面/薄墙体素仍然可逆，且不放大过强方向。

此外 TiledMap 自身也会在体素上做增量均值/协方差统计（`TiledMap::UpdateVoxel`，见第 3 章），而 NDT-OMP 的 `VoxelGridCovariance` 是从区块点云独立统计目标体素，二者分辨率与用途不同（TiledMap 0.1 m / NDT 1.0 m 或 5.0 m）。

### 5.2.3 混合高斯分布与得分

单个目标体素分布采用带离群常量的混合模型（Magnusson 2009 Eq. 6.8；`ndt_omp_impl.hpp:92-97`）：
$$
p_k(x)=c_1\exp\!\Big(-\frac12(x-\mu_k)^\top\Sigma_k^{-1}(x-\mu_k)\Big)+c_2,
$$
$$
c_1=10(1-r_o),\qquad c_2=\frac{r_o}{\ell^3},
$$
其中 `outlier_ratio_` $r_o=0.45$（`LidarLoc` 配置），$\ell$ 为分辨率。定义
$$
d_3=-\ln c_2,\qquad
d_1=-\ln(c_1+c_2)-d_3,
$$
$$
d_2=-2\ln\!\left(\frac{-\ln(c_1 e^{-1/2}+c_2)-d_3}{d_1}\right).
$$
两次对数变换的作用：将 $(x-\mu)^\top\Sigma^{-1}(x-\mu)=1$（马氏距离 1）映射为 $-\ln p$ 的线性斜坡，使得分与马氏距离在常用区间内近似线性，从而对 `outlier_ratio` 鲁棒。最终单点单体的得分贡献为
$$
s_k(x)=-d_1\exp\!\Big(-\frac{d_2}{2}(x-\mu_k)^\top\Sigma_k^{-1}(x-\mu_k)\Big)
\ \ (\text{忽略常数 }-d_3),
$$
即代码 `score_inc = -gauss_d1_ * exp(...)`。

**总得分**：对源点云 $\{p_j\}$ 的变换 $\tilde p_j=T(p_j)$，枚举其 `DIRECT7` 邻域内所有有效体素 $\mathcal N(\tilde p_j)$：
$$
S(T)=\sum_{j}\sum_{k\in\mathcal N(\tilde p_j)} s_k(\tilde p_j).
$$
`getTransformationProbability()` 返回该 $S$ 的直接变换归一化（本仓库 `LidarLoc` 把该值作为 `confidence`，阈值 `min_init_confidence`，更新动态图层要求 `current_score_ > update_lidar_loc_score`）。

## 5.3 NDT-OMP 位姿估计：牛顿迭代与解析梯度/海森

### 5.3.1 位姿参数化

PCL NDT 使用 6 维参数
$$
\xi=(t_x,t_y,t_z,\phi_x,\phi_y,\phi_z)\in\mathbb R^6,
\qquad
T(\xi)=\begin{bmatrix}R(\phi)&t\\0&1\end{bmatrix},
\quad
R(\phi)=R_z(\phi_z)R_y(\phi_y)R_x(\phi_x)
$$
（代码更新 `transformation_ = Translation(δt) * AngleAxis(δφx, X) * AngleAxis(δφy, Y) * AngleAxis(δφz, Z)` 即增量左乘）。点变换 $x'=T(\xi)p-\mu_k\in\mathbb R^3$。

记 $J_p=\partial x'/\partial\xi\in\mathbb R^{3\times6}$ 为点雅可比。平移块为 $I_3$；旋转块由欧拉角链式法则给出：对欧拉角 $\phi$ 的微小变化，$\partial (R(\phi)p)/\partial \phi_i$。代码 `computeAngleDerivatives`（`ndt_omp_impl.hpp:390-463`）预计算 $R_x,R_y,R_z$ 与 `j_ang_a_...h_`，解析填入 $J_p$ 的 3 个旋转列（`computePointDerivatives`，467-540 行）。

### 5.3.2 得分梯度

对单个点-单个体素，令 $q=\|x'\|_{\Sigma_k^{-1}}^2=x'^\top\Sigma_k^{-1}x'$，$\gamma = d_1 d_2 \exp(-\frac{d_2}{2}q)$。对 $\xi$ 求导：
$$
\frac{\partial s_k}{\partial\xi_i}
=-d_1\exp\Big(-\frac{d_2}{2}q\Big)\Big(-\frac{d_2}{2}\Big)\frac{\partial q}{\partial\xi_i},
\qquad
\frac{\partial q}{\partial\xi_i}=2\,x'^\top\Sigma_k^{-1}\frac{\partial x'}{\partial\xi_i},
$$
故
$$
\boxed{\frac{\partial s_k}{\partial\xi_i}
= d_1 d_2 \exp\Big(-\frac{d_2}{2}q\Big)\,J_{p,:,i}^\top\Sigma_k^{-1}x'}.
$$
代码 `updateDerivatives`（`ndt_omp_impl.hpp:557-606`）：
`score_gradient += (gauss_d1_*gauss_d2_*exp(...)) * (x_trans * c_inv * point_gradient)`，与上式一致（其 `e_x_cov_x = gauss_d2 * exp` 后又乘 `gauss_d1_`）。

### 5.3.3 得分海森

记 $a_i=J_i^\top\Sigma^{-1}x'$，$H^{(p)}_{ij}=\partial^2 x'/\partial\xi_i\partial\xi_j$（3 维向量），则
$$
\frac{\partial^2 q}{\partial\xi_i\partial\xi_j}
=2\Big(J_i^\top\Sigma^{-1}J_j+x'^\top\Sigma^{-1}H^{(p)}_{ij}\Big).
$$
对得分再次求导：
$$
\frac{\partial^2 s_k}{\partial\xi_i\partial\xi_j}
= d_1d_2 e^{-\frac{d_2}{2}q}\Big[-d_2 a_i a_j
+J_i^\top\Sigma^{-1}J_j+x'^\top\Sigma^{-1}H^{(p)}_{ij}\Big].
$$
代码 `updateDerivatives:583-601`：
```
e = gauss_d1_ * gauss_d2 * exp(...);
H(i,j) += e * ( -gauss_d2 * a_i * a_j
              + x_trans^T c_inv H_p(i,j)
              + J_i^T c_inv J_j );
```
完全对应。代码用 4 维齐次点与 24 维一阶/二阶预计算块（`point_gradient4`, `point_hessian_`）降低模板开销。$H^{(p)}_{ij}$ 只有旋转三列非零，来自 $R(\phi)p$ 对 $\phi_i,\phi_j$ 的二阶导数。

### 5.3.4 修正方程与步长线搜索

每轮迭代：

1. 变换点云，为每点收集 `DIRECT7` 有效邻域体素；
2. 并行（OpenMP）累加 $g=\sum s_k$ 的梯度与海森；
3. 求解下降方向（`ndt_omp_impl.hpp:191-227`）：
   $$
   H\Delta\xi=-g,\qquad \Delta\xi\leftarrow \text{归一化方向},
   $$
   用 `Eigen::JacobiSVD` 求解（比直接 Cholesky 对近奇异 $H$ 更稳，奇异值小则截断）；支持 `mask_xyz/mask_xy/mask_z/mask_rp/mask_rpy/mask_yaw` 屏蔽特定自由度（本仓库当前未启用）。
4. 方向归一化后沿 $\alpha\Delta\xi$ 做 **More–Thuente 线搜索**（`computeStepLengthMT`，`ndt_omp_impl.hpp:813+`）：在初始步长 `step_size_=0.1` 与 `transformation_epsilon_/2` 之间用三次 Hermite 插值更新区间 $[a_l,a_u]$，寻找满足 Wolfe/强 Wolfe 条件且沿方向得分上升最大的步长，保证牛顿方向全局化；
5. 更新 $T\leftarrow \exp(\delta\xi^\wedge)\,T$（左乘），迭代至 $|\Delta\xi|< \text{transformation\_epsilon\_}$ 或 `max_iterations_`。

实际参数（`lidar_loc.cc:26-44` 与 `Localize:822-887`）：精细 NDT 分辨率 1 m、步长 0.1、变换收敛阈值 0.01、最多 20 次迭代、4 线程；粗略 NDT 分辨率 5 m、最多 4 次迭代。`Localize` 主路径：`Swap` 设置源点云 → `align(guess_pose)` → 取 `final_transformation` 与 `getTransformationProbability`；`loc_success = loc_inited_ || confidence > min_init_confidence_`。若 `enable_icp_adjust_ && loc_inited_`，再用 0.2 m 体素降采样的 PCL ICP（最多 4 次、eps 0.01）微调；仅当 ICP 收敛且与 NDT 差异 $\le0.05\text{ m}$ 与 $\le0.05\text{ rad}$ 时采纳 ICP 结果。

> 与标准 NDT 的差别：PCL 实现采用 `DIRECT7` 多体素邻域累加（同一源点可被 7 个相邻体素共同赋分），而经典 Magnusson 使用点落入的单个体素或 26 邻域；PCLomp 并行化对点云外层循环做 OpenMP，线程各自累加后归约。

## 5.4 LidarLoc 状态机与工程逻辑（`lidar_loc.cc`）

### 5.4.1 输入时间与相对位姿队列

- `Align(input)` 计算帧时刻：
  $$
  t_{cur}=t_{header}+ \Delta t_{lidar\_scan},\qquad \Delta t_{lidar\_scan}=\text{lo::lidar\_time\_interval}
  $$
  即去畸变后点云代表**扫描结束时刻**位姿（`lidar_loc.cc:447`）；
- `ProcessLO(state)`、`ProcessDR(state)` 把 `NavState` 压入有界双端队列（LO 保留 ≤50 帧、DR ≤1000 帧），时间戳回退的帧拒绝；
- `AssignLOPose/AssignDRPose(t)` 通过 `math::PoseInterp` 在队列中线性插值，寻找最接近 $t$ 的相对位姿作为配准初值；
- 初值选择（`Align:543-577`）：
  $$
  T_{guess}^{LO}=T_{abs,last}\,\big(T_{LO,last}^{-1}T_{LO,cur}\big),
  $$
  $T_{guess}^{self}$ 由近期绝对定位位姿队列插值得到；优先 LO 外推。

### 5.4.2 初始化与状态迁移

- 未初始化 `loc_inited_==false` 时：
  - 若外部设置过初始位姿 `initial_pose_set_`：`InitWithFP(input, initial_pose_)`（直接 Localize，置信度 > `min_init_confidence_` 即成功）；
  - 否则若 `init_with_fp_`：遍历地图功能点 `GetAllFP()`，对每个功能点位姿 `LoadOnPose(fp.pose)` 后 `InitWithFP` 尝试，全部失败则记住失败位姿并触发 2 s / 0.3 m / 10° 的退避重试；
- 成功后进入正常循环：`guess` → `map_->LoadOnPose(guess)` → `Localize`；误差/平滑检查；`force_2d_` 时将 roll/pitch/z 置零（`SE3ToRollPitchYaw`→`XYZRPYToSE3`）；
- **成功状态**：`match_fail_count_ < 100`：`lidar_loc_valid_=true, status=GOOD`；`100≤fail<300`：`FOLLOWING_DR`；`≥300`：`FAIL`（`lidar_loc.cc:716-735`）；
- **平滑性检查**：当前绝对位姿与自身外推之差满足 $|dx|<0.5, |dy|<0.5$ 且旋转 $<2^\circ$ → `lidar_loc_smooth_flag_=true`；
- **LO 有效性检查** `CheckLidarOdomValid(current_pose, delta)`：比较激光里程计与绝对定位的相对位移差 `delta_rel_abs_pose` 与 `lidar_loc_odom_th_=0.3 m`，超阈标记 `lidar_loc_odom_error_normal_=false` 并触发 PGO 对 LO 的 10 帧信任冷却；
- **静态/停车**：`parking_&&loc_inited_` 时不匹配，保持上次绝对位姿；
- **YawSearch（重定位初始化）**：在 `grid_search_angle_range`（±角度）与 `grid_search_angle_step` 步长上遍历偏航角网格做 NDT，取最高分（`lidar_loc.cc:226-288`）；另有 `TryOtherSolution` / `ResetLastPose` 等恢复接口；
- **动态图层在线更新**：`update_dynamic_cloud_ && loc_success` 且（距上次更新 $>update\_kf\_dis$ 或 $>update\_kf\_time=10\text{ s}$）且 `current_score_ > update_lidar_loc_score_=2.2` 时，将当前帧点云 z∈[0.5,filter_z_max] 变换到世界系后 `map_->UpdateDynamicCloud(cloud, true)`（替换式更新）。独立线程 `UpdateMapThread` 周期性处理 `UpdateGlobalMap()` 重载地图（当索引更新）。

### 5.4.3 定位输出

`LocalizationResult`（`localization_result.h`）同时作为 LidarLoc/PGO 的内部与对外结构：位姿、时间戳、`confidence_`、`status_`、`valid_`、LO 与绝对定位误差/时延/平滑标志等。`GetState()` 返回 `NavState`（位姿取自 `current_abs_pose_`，速度取 LO 队列尾速度）。

## 5.5 PGO 位姿图融合

### 5.5.1 窗口与待估变量

`PGOImpl`（`pgo_impl.h/*.cc`）维护滑动窗口 `frames_`（最近 `PGO_MAX_FRAMES = 5` 帧 PGOFrame），每帧变量是 SE(3) 位姿 $T_k$。优化器为 `miao` LM 增量模式（`SetupOptimizer`，vertex dim 6），`max_vertex_size_=5`；增量模式下，当顶点超过容量时新加入的帧替换旧顶点并复用顶点 ID，因此代码用 `current_frame_->frame_id_ = v->GetId()` 保持 ID 一致（`pgo_impl.cc:305-319`）。

`PGO::ProcessLidarLoc(loc_result)` 收到一次激光全局定位结果时构造 PGOFrame：
- 缓存 `lidar_loc_pose_=loc_result.pose_`，`confidence_` 归一化权重：
  $$
  w_{loc}=\begin{cases}1,& c>0.6\\ \max(c,0.5),& c\le0.6\end{cases}
  $$
  （`lidar_loc_normalized_weight_`）；
- 传送给 `impl_->AddPGOFrame(frame)`：时间单调检查 → `AssignLidarOdomPoseIfNeeded`/`AssignDRPoseIfNeeded` 在队列中插值相对位姿 → **仅当 `lidar_loc_set_ && lidar_loc_valid_` 才接受本帧**（否则打印错误并返回）→ `frame_id=accumulated_frame_id_++` → 加入窗口 → `RunOptimization()` → 统计/发布 → 滑窗。

### 5.5.2 因子与残差

图优化目标：
$$
\min_{\{T_k\}}\ \sum_{k\in\text{window}}\Big[
\rho_{loc}\big(\|e_k^{loc}\|_{\Omega_k^{loc}}^2\big)
+\sum_{m\in\mathcal N(k)}\rho_{lo}\big(\|e_{km}^{lo}\|_{\Omega_k^{lo}}^2\big)
+\rho_{prior}\big(\|e_k^{prior}\|_{\Omega^{prior}}^2\big)
\Big].
$$

**(a) 激光全局定位一元因子**（`AddLidarLocFactors`）：
$$
e_k^{loc}=\begin{bmatrix}t_k-t_k^{loc}\\ \log(R_k^\top R_k^{loc})\end{bmatrix}\in\mathbb R^6,
\qquad
\Omega^{loc}=W_k\,\mathrm{diag}\Big(\frac1{\sigma_t^2}I_3,\frac1{\sigma_r^2}I_3\Big),
$$
默认 $\sigma_t=0.3\text{ m}$、$\sigma_r=1^\circ$（`pgo_impl.h:180-200` 的 Options），$W_k$ 为上面由 `confidence` 截断的逐维权重。鲁棒核 `RobustKernelHuber`，$\Delta=\text{lidar\_loc\_outlier\_th}=30$。仅当 `is_in_map_==true` 时在 `BuildProblem` 中调用（`pgo_impl.cc:283-294`）。

**(b) 激光里程计相对因子**（`AddLidarOdomFactors`）：
对窗口中最近 `lo_relative_constraints_num_=5` 个历史帧（按 `frames_` 逆序，跳过当前帧；`++distance >= lo_relative_constraints_num_` 时 break，因此默认最多加入 4 个历史帧相对约束），若两帧 LO 有效：
$$
e_{km}^{lo}=\mathrm{err}\Big(\big(T_{k,lo}^{-1}T_{m,lo}\big)_{meas}
,\ T_k^{-1}T_m\Big),
\quad
T_{k,lo}^{-1}T_{m,lo}\ \text{为两帧 LO 位姿差（世界系相对位姿）},
$$
$$
\Omega^{lo}=\mathrm{diag}\Big(\frac1{\sigma_{t,lo}^2}I_3,\ \frac1{\sigma_{r,lo}^2}I_3\Big),
\qquad \sigma_{t,lo}=0.3\text{ m},\ \sigma_{r,lo}=1^\circ,
$$
`RobustKernelCauchy`，$\Delta=\text{lidar\_odom\_ang\_noise}=1^\circ$。该“历史多帧相对约束”使图连接稠密，降低单帧外点对滑窗的冲击。

**(c) DR 因子**（`AddDRFactors`，`pgo_impl.cc:418-467`）：实现方式与 LO 因子相同但使用 `dr_rel_noise_` 且无鲁棒核；**当前 `BuildProblem()` 只调用 (a)(b)(d)，未调用 DR 因子**（是否未接完为代码现状，不推断其设计意图）。DR 主要在无 LO 时用于插值/外推与高频输出触发。

**(d) 滑窗先验因子**（`AddPriorFactors`，`pgo_impl.cc:468-511`）：当帧上有 `prior_set_ && prior_valid_` 时添加 `EdgeSE3Prior`（同 (a) 的残差形式，信息矩阵为 `lidar_loc_noise` 的协方差逆乘 `prior_normalized_weight_`，无鲁棒核）。

**滑窗外推（简化边缘化）**：`SlideWindowAdaptively` 当 `frames_.size() >= PGO_MAX_FRAMES=5` 时，取最老帧 `frame_to_remove` 与次老帧 `frame_to_keep`，`Marginalize`：
$$
T_{keep}^{prior}\leftarrow T_{keep}^{opti},\qquad
w^{prior}\leftarrow \mathbf 1,\qquad
\text{prior covariance}\leftarrow\mathrm{diag}(\sigma_{loc,t}^2,\sigma_{loc,r}^2),
$$
即用次老帧当前最优位姿作为一元先验、丢弃其余跨窗信息。源码注释明确这是“极简处理，严格按边缘化理论实现见 TODO”。它保留了被丢帧对后续帧的锚定作用，但不是精确 Schur 补边缘化；在窗口仅 5 帧且 LO 观测较密时，作为正则项可防止解飘移。删除最老帧后对应顶点的边保留在增量优化器中（miao 增量模式下通过 `max_vertex_size_` 复用顶点 ID）。

### 5.5.3 求解与结果更新

`RunOptimization`（`pgo_impl.cc:245-281`）：
1. `BuildProblem()`：`AddVertex()` + 上述因子；
2. `optimizer_->InitializeOptimization()`、`Optimize(5)`（LM 最多 5 次迭代）；
3. 遍历 `frames_`，以顶点 ID 读取优化后的 SE3 写回 `frame->opti_pose_`（并保留 `last_opti_pose_` 与 `opti_times_`）。
   （`RemoveOutliers` 代码有定义但在当前流程注释掉，未执行二次求解。）

结果选取：
- 窗口帧数 < `kMinNumRequiredForOptimization=2`：`UpdateFinalResultByLastFrame`；
- 否则 `UpdateFinalResultByWindow`：用最新帧 `frames_.back()` 优化位姿填充 `result_`，并与窗口首帧比较 LO 相对位移与优化位姿误差，写入 `lidar_odom_error_vert_/hori_`；`SetPgoGraphVertexes` 留空（调试用钩子）；
- `PGO::PubResult`：当 `processDR`/`ProcessPGOFrame` 时检测到最新 DR 或 LO 时间超过当前起点，调用 `ExtrapolateLocResult` 生成高频结果并回调 `high_freq_output_func_`；期间根据 `confidence_ < lidar_loc_score_thd_` 连续计数 `localization_unusual_count_`，超过 `localization_unusual_thd_` 时打标 `localization_unusual_tag_` 并记录告警。

## 5.6 位姿外推与平滑

### 5.6.1 PoseExtrapolator（`pose_extrapolator.h/cc`）

设计目标（源码注释）：高频但保守，避免快速补偿造成定位回退或跳变。实际实现（`pose_extrapolator.cc:11-134`）：

- **初始化**只能由 PGO 结果触发，`AddPGOLoc(pgo_loc)` 首次调用设置 `current_time_`、`current_pose_`，并把初始状态压入 `output_pose_queue_`；
- `AddPGOLoc` 常规路径：时间戳必须不回退；若 PGO 时间晚于当前预测时间（`pgo_loc.timestamp_ > current_time_`，说明预测源中断），直接把当前位姿跳到 PGO 位姿并清队列；否则用 `math::PoseInterp` 在 `output_pose_queue_` 上按时间插值得到 `interp_pose`，计算
  $$
  \Delta t_{gap}=t_{PGO}-\hat t_{interp},\qquad
  \Delta R_{gap}=\mathrm{Log}\big(\hat R_{interp}^{-1}R_{PGO}\big),
  $$
  存入 `pgo_curr_trans_gap_` / `pgo_curr_rot_gap_` 并置 `pgo_compensate_trans_needed_` / `pgo_compensate_rot_needed_`。
- `AddDRLocAndExtrapolate(dr_loc, output_pose)`（每来一帧 DR 调用）：时间回退则拒绝；正常情况下用相邻 DR 位姿的增量更新预测位姿：
  $$
  \hat T_k=\hat T_{k-1}\big(T_{DR,k-1}^{-1}T_{DR,k}\big),\qquad \hat t_k\mathrel{=}t_{current}=dr\_loc.timestamp .
  $$
  若存在平移补偿缺口，则每个 DR 周期按限速推进剩余缺口 $g_t$：
  $$
  v_{curr}=\frac{\|t_{DR,k}-t_{DR,k-1}\|}{\Delta t},\qquad
  v_{comp}=\max\big(0.5\text{ m/s},\ 0.5\,v_{curr}\big),\qquad
  \delta=v_{comp}\Delta t,
  $$
  若 $\delta\ge\|g_t\|$ 则一步补完 $g_t$ 并清除标志；否则 $\hat t_k\mathrel{+}=\frac{g_t}{\|g_t\|}\delta,\ g_t\mathrel{-}=\delta$；若某分量抵消过量则把残差整体加回并清零（防止超调）。
  **旋转补偿分支目前为空实现**（`if (pgo_compensate_rot_needed_) { // }`，`pose_extrapolator.cc:53-55`），`pgo_curr_rot_gap_` 只记录不补偿；`AddLidarOdomLoc` 亦为空壳预留（63-75 行）。
- 输出 `output_pose = current_pose_`，并更新内部 `last_dr_loc_`。
- 作用：把较慢的 PGO 修正分摊到高频 DR 输出上，限制每次修正速度（最低 0.5 m/s 或 DR 当前速度的一半），避免定位结果瞬时跳变；旋转暂只透传 DR 增量。

### 5.6.2 PoseSmoother（`smoother.h`）

用于最终输出前的指数平滑（`PGO` 构造传入 `pgo::pgo_smooth_factor`）：

设输入位姿序列 `pose_queue_`、`dr_queue_` 与已输出位姿 $\hat T$，取最近 DR 增量
$$
\Delta T_{dr}=T_{dr,n-2}^{-1}T_{dr,n-1},
\qquad
\tilde T = \hat T\,\Delta T_{dr}\quad\text{（运动预测）},
$$
然后按系数 $\alpha$ 在流形上插值：
$$
\hat R\leftarrow \tilde R\mathrm{Exp}\big(\alpha\log(\tilde R^\top R_{in})\big),\qquad
\hat t\leftarrow(1-\alpha)\tilde t+\alpha t_{in}.
$$
平滑系数自适应：
- 默认 $\alpha=0.01$；
- 若输出-输入 XY 偏差 $d_n>2\text{ m}$（`smoother_trans_limit2_`）则 $\alpha\leftarrow0.2$（快速跟随）；
- 若 $d_n>5\text{ m}$（`smoother_trans_limit_`）则直接跳到输入并清空队列（该分支体现滤波器发散保护）。

## 5.7 参数与配置（`lidar_loc`、`pgo`、`maps` 段）

| 参数（YAML 位置） | 说明 |
| --- | --- |
| `lidar_loc.min_init_confidence` | 初始化/每帧成功门限（`Localize` 的 confidence 阈值） |
| `lidar_loc.loc_on_kf` | 是否只在关键帧时刻做激光定位（默认 true，可提升效率） |
| `lidar_loc.lidar_loc_odom_th` | 激光定位与 LO 相对位移差阈值（0.3 m） |
| `lidar_loc.enable_icp_adjust`, `enable_parking_static`, `init_with_fp`, `try_self_extrap` | ICP 精调、静态保持、功能点初始化、自外推开 |
| `lidar_loc.grid_search_angle_step/range` | YawSearch 网格搜索参数 |
| `lidar_loc.force_2d`, `with_height` | 输出约束与高度处理 |
| `maps.*` | TiledMap 区块与动态图层加载/保存策略（`dyn_cloud_policy`、`with_dyn_area`、`max_pts_dyn_chunk`、`load_map_size`/`unload_map`） |
| `system.enable_lidar_odom_skip/lidar_loc_skip`、`lidar_*_skip_num` | 异步队列跳帧策略 |
| PGO 噪声（`PGOImpl::Options`/`pgo` 常量） | `lidar_loc_pos_noise=0.3`, `lidar_loc_ang_noise=1°`, `lidar_loc_outlier_th=30`；`lidar_odom_pos_noise=0.3`, `ang=1°`, `lo_relative_constraints_num=5`；窗长 `PGO_MAX_FRAMES=5`；`pgo_smooth_factor` |

## 5.8 参考文献（本章）

- [9] Biber P, Straßer W. *The Normal Distributions Transform: A New Approach to Laser Scan Matching*. IROS, 2003.
- [10] Magnusson M. *The Three-Dimensional Normal-Distributions Transform*. PhD thesis, Örebro University, 2009（Eq. 6.8, 6.9, 6.11, 6.12, 6.13）。
- [28] Magnusson M, Lilienthal A, Duckett T. *Scan Registration for Autonomous Mining Vehicles Using 3D-NDT*. J. Field Robotics, 24(10), 2007.
- [29] Takeuchi E, Tsubouchi T. *A 3-D Scan Matching using Improved 3-D Normal Distributions Transform for Mobile Robotic Mapping*. IROS, 2006.
- [30] PCL NDT 实现与 PCLomp 并行扩展；仓库内 `pclomp/ndt_omp*`、`pclomp/voxel_grid_covariance_omp*`。
- [31] Moré J J, Thuente D J. *Line Search Algorithms with Guaranteed Sufficient Decrease*. ACM TOMS, 20(3), 1994（`computeStepLengthMT`）。
- [32] Kümmerle R, et al. *g2o: A General Framework for Graph Optimization*. ICRA, 2011.
- [33] Dellaert F, Kaess M. *Factor Graphs for Robot Perception*. Foundations and Trends in Robotics, 2017（因子图/滑动窗口 MAP）。
- [34] Barfoot T D. *State Estimation for Robotics*. Cambridge, 2017（SE3 插值、外推、滤波平滑）。
