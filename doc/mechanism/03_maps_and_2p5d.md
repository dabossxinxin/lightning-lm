# 3. 地图模块：TiledMap、动态滤除与 2.5D 栅格地图 G2P5

对应源码：`src/core/maps/`（`tiled_map.*`、`tiled_map_chunk.*`、`dynamic_point_filter.*`）、`src/core/g2p5/`（`g2p5.*`、`g2p5_map.*`、`g2p5_subgrid.h`、`g2p5_grid_data.h`）。

## 3.1 TiledMap 分块地图

### 3.1.1 数据结构

`TiledMap::Options`（`src/core/maps/tiled_map.h:48-68`）：

| 参数 | 默认 | 含义 |
| --- | --- | --- |
| `chunk_size_` | 100 m | 单个静态区块 XY 边长（世界系） |
| `voxel_size_in_chunk_` | 0.1 m | 区块内点云体素化分辨率（存盘与加载） |
| `load_map_size_` | 2 | 以当前位姿所在区块为中心、曼哈顿距离 ≤ 2 的区块载入内存 |
| `unload_map_size_` | 3 | 曼哈顿距离 > 3 的区块从内存卸载 |
| `load_nearby_chunks_` | 8 | 邻近高精度匹配/检索时附加载入范围 |
| `policy_` | `PERSISTENT` | 动态图层策略：`SHORT / LONG / PERSISTENT` |
| `save_dynamic_layer_`, `save_dyn_when_quit_/unload_`, `delete_when_unload_` | — | 动态图层落盘/清理开关 |
| `max_pts_in_dyn_chunk_` | 50000 | 单动态区块最大缓存点数，超限时随机丢弃旧点或体素化 |

内部同时维护三份数据：

- `static_chunks_`：`unordered_map<Vec2i, shared_ptr<MapChunk>>`，按 `grid=floor(xy/chunk_size)` 索引静态区块；`MapChunk::cloud_` 惰性加载/卸载（`tiled_map_chunk.h`）。
- `loaded_chunks_`：当前加载的区块集合。
- `dynamic_chunks_` / `dynamic_grids_`：动态图层按区块与体素索引，受 `DynamicCloudPolicy` 控制生命周期：
  - `SHORT`：车辆离开该区块（距离超过 unload 范围）即清空内存中的动态点云；
  - `LONG`：移出后仍保留在内存但不落盘；
  - `PERSISTENT`：移出时落盘、下次启动可再次加载，超时/超量后才清理。

### 3.1.2 存储格式与加载

`TiledMap::SaveToBin`（`tiled_map.cc:41-95`）输出：

1. `index.txt`：首行为 `origin[0..2]`；随后每行为 `chunk_id grid_x grid_y file_path`；末尾 `# functional points` 段保存功能点 `name x y z qx qy qz qw`。
2. 每块静态点云 `<chunk_id>.pcd`：区块内先做 `voxel_size_in_chunk_=0.1` 的 `VoxelGrid`，再保存压缩二进制 PCD。
3. 动态图层单独保存为 `<chunk_id>_dyn.pcd`（`SaveToBin(true)` 或卸载/退出时的开关控制）。

`TiledMap::LoadMapIndex` / `LoadOnPose`（`tiled_map.cc:99-226, 277-330`）：

- 初始化只读取索引和创建 `MapChunk` 描述符，延迟到 `LoadOnPose(pose)` 时根据当前 XY 网格加载邻近区块；
- 曼哈顿距离计算公式：
  $$
  g=\left(\left\lfloor \frac{p_x}{s_{chunk}}+0.5\right\rfloor,\left\lfloor \frac{p_y}{s_{chunk}}+0.5\right\rfloor\right),\qquad
  d(g,g_0)=|g_x-g_{0,x}|+|g_y-g_{0,y}|.
  $$
  当 $d\le \text{load\_map\_size}$ 载入（`LoadCloud()`），$d>\text{unload\_map\_size}$ 卸载，并同步管理动态区块；
- 位姿所在网格未变化时直接返回，避免重复加载。

点的组织：区块内以 $0.1\text{ m}$ 体素存储/显示；动态图层按体素累加（`UpdateVoxel` 维护 `VoxelData` 的均值/协方差与 NDT 信息矩阵）。

### 3.1.3 体素统计与 NDT 协方差更新

`TiledMap::UpdateVoxel`（`tiled_map.cc:544-604`）把体素内点归纳为高斯分布：

首次估计（`pts_.size()>1`）或达到最小点数（`min_pts_in_voxel_=3`）时（由 `ComputeMeanAndCov` 近似实现）：
$$
\mu=\frac1n\sum_{i=1}^n p_i,\qquad
\Sigma=\frac{1}{n-1}\sum_{i=1}^n(p_i-\mu)(p_i-\mu)^\top \quad(\text{近似}),
$$
$$
\Lambda \triangleq \text{cov}^{-1}=\big(\Sigma+\epsilon I_3\big)^{-1},\qquad \epsilon=10^{-3}.
$$
后续新点与已有统计量**增量合并**时，设旧统计 $(n_1,\mu_1,\Sigma_1)$、新批 $(n_2,\mu_2,\Sigma_2)$，$n=n_1+n_2$，则合并均值与合并平方和满足（Chan 并行方差公式）：
$$
\delta=\mu_2-\mu_1,
$$
$$
\mu=\mu_1+\frac{n_2}{n}\,\delta
\qquad
S=\sum_{i=1}^{n}(p_i-\mu)(p_i-\mu)^\top
=S_1+S_2+\frac{n_1n_2}{n}\,\delta\delta^\top,
\qquad \Sigma=\frac{S}{n-1}.
$$
代码调用 `math::UpdateMeanAndCov(n1,n2,mu1,sigma1,mu2,sigma2,...)` 实现该合并（`tiled_map.cc:577-579`）。

随后对 $\Sigma$ 做 SVD $\Sigma=U\mathrm{diag}(\lambda)V^\top$（对称阵 $U=V$），对次/最小奇异值施加下限：
$$
\lambda_i\leftarrow\max(\lambda_i,\ 10^{-3}\lambda_{max}),\quad i=1,2,
\qquad
\Lambda=U\,\mathrm{diag}(\lambda_1^{-1},\lambda_2^{-1},\lambda_3^{-1})\,V^\top,
$$
防止退化体素（平面/直线）求逆爆炸，同时保留极强方向性信息，供 `LidarLoc` 的 NDT-OMP 使用（见第 5 章）。代码还保存 `flag_first_scan` 分支：首帧直接估计后清空原始点；后续若已有 NDT 且体素点数超过 `max_pts_in_voxel_` 则停止合并。

### 3.1.4 动态图层机制

`AddDynamicCloud` / `UpdateDynamicCloud`（`tiled_map.cc:253-330, 405-540`）按当前位姿世界坐标把点写入对应 `MapChunk`：

- 若配置了动态区域多边形 `enable_dynamic_polygon_`，先用 `cv::pointPolygonTest` 判定点是否落入动态区（`FallsInDynamicArea`，`tiled_map.cc:606-622`）；不在动态区则丢弃；
- 当动态区块点云超过 $1.5\times$ 上限时做 `0.5 m` 体素压缩；
- `remove_old=true`（由 `loc` 配置 `update_dynamic_cloud` 控制）时超出上限后丢掉最旧 70% 点，以维持移动窗口式的动态点记忆；`remove_old=false` 时满了不再添加；
- 动态区块只有在同网格存在静态区块时才创建（`static_chunks_` 已存在）。

动态图层的设计动机：定位时既保留静态地图先验，又能把场景中的临时障碍（车辆、行人）放入独立图层参与配准。`NdtMapOptions` 中保留 `static_cloud_weight_=1.0`、`dynamic_cloud_weight_=0.1` 两个字段（以及 `max_iteration_=5`、`eps_=1e-2`、`voxel_size_=1.0` 等早期 NdtMap 参数），但当前 `TiledMap::SetNewTargetForNDT` 通过定制 NDT 的 `AddTarget(cloud)` 只传点云、不读取这两个权重（`tiled_map.h:211-241`），动态图层目前作为普通目标点云一起参与 NDT 评分。

## 3.2 离线动态点滤除 DynamicPointFilter

实现文件：`src/core/maps/dynamic_point_filter.{h,cc}`，在 `SlamSystem::SaveMap` 中于导出 `global.pcd` 和送入 NDT/3DGS 之前调用一次；头文件注释说明其为“DUFOMap-inspired 3D DDA visibility filter”，纯 C++17 + OpenMP，不依赖 Torch/CUDA，兼容旋转式与固态雷达。

### 3.2.1 原理：多关键帧自由空间可见性投票

静态地图中的真实表面应当被多个关键帧的激光点“命中（occupied）”；而行人在移动过程中只在少数帧被命中，但在其他关键帧里，本应被激光穿过其占据体素的射线会将该体素视为**自由空间（free）**。设体素 $v$ 被不同关键帧命中的计数为 $O_v$、被不同关键帧射线干净穿过的计数为 $F_v$，当 $F_v$ 足够大且相对 $O_v$ 明显占优时，判为动态并删除其中点。

### 3.2.2 具体算法（与代码对应）

**(1) 细体素索引与局部结构统计**（`dynamic_point_filter.cc` Step 1）

- 用 `voxel_size=0.15 m` 的哈希体素合并全局点，得到体素质心 $\bar p_v$、点数与哈希索引；每个点记录所属体素；
- 用 `planar_voxel_size=1.0 m` 的父体素对点做累计一、二阶矩，得到局部均值 $\mu_p$ 与协方差 $C_p$ 的特征值 $\nu_1\ge\nu_2\ge\nu_3$、特征向量作为法向 $\mathbf n_p$ 与平面性判据（用于地面/墙面/车顶保护）；
- 2D 网格（`ground_grid_size=1.0 m`）统计局部最低高度作为地面参考 $z_g(x,y)$，用于保护距地面 `ground_protect_height=0.30 m` 以内的路面/路缘点。

**(2) 多关键帧射线投票**（Step 2，OpenMP 并行）

对关键帧 $k$，点云位于 IMU 系，位姿 $T_{w,imu}^{(k)}$（`use_lio_pose` 决定用 LIO 原始位姿还是回环优化后的 `GetOptPose()`），雷达光心位于
$$
\mathbf o_k = \left(T_{w,imu}^{(k)} T_{imu,lidar}\right)\mathbf t,\qquad T_{w,lidar}^{(k)}=T_{w,imu}^{(k)}T_{imu,lidar}.
$$
对每个点 $p_i^{lidar}$ 变换至世界系 $\mathbf q_i=T_{w,lidar}^{(k)}p_i^{lidar}$，射线方向 $\mathbf d_i=\frac{\mathbf q_i-\mathbf o_k}{\|\mathbf q_i-\mathbf o_k\|}$，距离 $r_i=\|\mathbf q_i-\mathbf o_k\|$，仅在 $[r_{min},r_{max}]=[0.6,40]$ m 内投票：

- **Pass A（包括命中与自保护）**：`occ_votes` 对命中体素（按不同关键帧去重）加 1；同时把命中体素及其 26 邻域标记为本帧的自保护区，避免同帧邻近射线误把自己的表面雕掉；
- **Pass B（3D DDA 穿透）**：只对终点体素去重后的射线，从起点 $r_{start}$ 到回缩终点
  $$
  r_{end}=r_i-\max\big(h_{margin\_base},\ \alpha_r r_i\big),\quad h_{margin\_base}=0.30\text{ m},\ \alpha_r=0.03
  $$
  按 Amanatides–Woo 三维 DDA 逐体素遍历。对每个穿越的体素 $v$：
  1. 若 $v$ 是本帧保护/命中体素，跳过（自保护）；
  2. 体素内点累计值需位于射线投影区段，且射线到体素质心的垂直距离满足
     $$
     \|\mathbf q_\perp - (\mathbf q_\perp\cdot \mathbf d)\mathbf d\|\ \text{（相对质心）}\le d_\perp^{max}=0.075\text{ m},
     $$
     保证射线真正穿过点云核心，而非擦角；
  3. 若 $v$ 是平面体素，要求非掠射条件
     $$
     |\mathbf d\cdot\mathbf n_v|\ \ge \sin\theta_{min},\quad \theta_{min}=15^\circ,\ \sin\approx0.26,
     $$
     否则不投穿透票（保护路面、墙面、水平车顶）；
  4. 通过后 `free_votes[v]++`（按关键帧计数，不重复累计同一帧）。

三维 DDA 的单步公式（射线 $\mathbf o+t\mathbf d$ 在体素网格中的参数区间）：设当前体素索引 $\mathbf c$，对三轴分别维护下一次穿面参数 $t_{max,i}$、步进方向 $s_i=\mathrm{sign}(d_i)$ 与步长 $\Delta t_i=|\Delta/d_i|$（$\Delta$ 为体素边长 $0.15$ m），每次取 $\arg\min_i t_{max,i}$ 前进并在该轴加 $s_i$，同时 $t_{max,i}\mathrel{+}=\Delta t_i$；这正是 `dynamic_point_filter.cc` 的 DDA 部分。

**(3) 动态判定与簇扩展**（Step 3，`dynamic_point_filter.cc:465-497`）

核心动态体素条件：
$$
F_v \ge F_{min}=3,\qquad
\begin{cases}
F_v \ge \rho_1 O_v, & \rho_1=2.0,\ O_v\le O_{static}=4,\\
F_v \ge \rho_2 O_v, & \rho_2=4.0,\ O_v>O_{static},
\end{cases}
$$
并施加保护门槛：
- 点距局部地面高度 $\le h_{ground}=0.30\text{ m}$ 的体素禁止判动态；
- 点距地面高度 $> h_{dyn}^{max}=2.8\text{ m}$ 的高空结构（树冠、架空线）不参与剔除；
- 平面体素在掠射保护下不易得到票，若非平面且弱支撑（$O_v\le2,F_v\ge1$）进行 26 邻域 1 步扩张，清除行人脚边/车辆尾迹残渣（`enable_cluster_grow`）。

**(4) 剔除**（Step 4）：对全局点云中落在动态簇体素内的点全部剔除，输出 `removed_cloud_out`（可选保存）及统计：输入/输出/剔除点数、体素类型计数、耗时。

> 注：代码中投票是“按不同关键帧去重”而非按总射线数，因此 $F_v, O_v$ 是帧级计数，比例判据尺度与视点数量无关，适合长轨迹多视角场景。理论与 DUFOMap（自由空间可见性）以及 Removert（多分辨率可见性）同源；与 OctoMap 的概率对数几率不同，本实现直接采用可解释的阈值计数。

## 3.3 2.5D 占据栅格地图 G2P5

实现：`src/core/g2p5/g2p5.*`、`g2p5_map.*`、`g2p5_subgrid.h`。`G2P5` 消费关键帧（点云在 LiDAR/体坐标系，位姿 $T_{wb}$），生成二维平面栅格：每个 cell 包含最低命中高度、命中次数与访问次数，用于地面/障碍判定、俯视投影与 3DGS 规划。

### 3.3.1 存储结构

- **栅格精度**：`G2P5Map::Options::resolution_`（配置项，如 0.2 m），外层数组按 `grids_[xi][yi]` 分块，每个 `SubGrid` 固定 $16\times16$（`SUB_GRID_SIZE=4`，`width_=1<<4`）；
- **每个单元格 `GridData`**：`float height_`（记录的最低表面高度）、`uint32 hit_cnt_`、`uint32 visit_cnt_`；
- **动态尺寸扩展**：`G2P5::ResizeMap` 计算当前帧点云/位姿的包围盒，超出当前范围时把旧栅格复制到以新原点 `min_x_,min_y_` 对齐的新数组（`g2p5_map.cc:60-108`）；
- **图像/ROS 输出**：`G2P5Map::ToCV()` 按占据率渲染图像，`ToROS()` 转 `OccupancyGrid`（离线 `SaveMap` 将其导出为 `map.pgm` + `map.yaml`）；观测少于 3 次（`visit_cnt<=3`）视为未知。

### 3.3.2 3D 点云到 2D 射线剖面

`Convert3DTo2DScan`（`g2p5.cc:300-401`）按关键帧处理：

**(1) 地面平面估计**（`DetectPlaneCoeffs`, `g2p5.cc:432+`）

取 $z < h_{lidar}+h_{default\_floor}$ 的候选点（点数不足 200 或法向 $n_z<0.99$ 时退回默认参数），用 PCL RANSAC 拟合平面
$$
n_x x+n_y y+n_z z+d=0,\quad \|n\|=1,\quad n_z>0.99,\qquad
\text{dist}_{floor}(p)=n^\top p+d .
$$
失败时使用 `floor_coeffs_=(0,0,1,-default_floor_height_)`。

**(2) 每个方向的高度剖面**

将平面内点云按水平方位角 $\theta=\mathrm{atan2}(y,x)$ 四舍五入到 360 个 1° 扇区：
$$
\theta_i=\text{round}\left(\frac{180^\circ}{\pi}\mathrm{atan2}(y_i,x_i)\right)\bmod360,
$$
在每个扇区内建立从距离 $r$ 到相对地面高度 $h_{floor}=n^\top p+d$ 的有序映射 `rays[θ]: map<r, h_floor>`，仅保留在 $(min\_th\_floor, max\_th\_floor)$ 高度带内的点（典型低矮障碍/地面以上结构）。对每个点同时写入栅格命中：
```
if h_floor ∈ (min_th_floor, max_th_floor):
    map->SetHitPoint(p_w.x, p_w.y, true, h_floor)
```
即“低障碍”被视为占据（hit）。

**(3) 选取每方向最近障碍**

对每个方位角，从近到远扫描有序高度序列，找到第一个“从高于阈值 `min_th_floor_` 落到低于阈值”的转折点作为障碍距离与高度；若整条射线都高于阈值，则取最后一个点。无有效点时置 $r=0$（表示空方向）。

**(4) 射线走白与高度插值**

`SetMissPoint`（`g2p5_map.cc:151-240`）从传感器光心 2D 位置 $(x_o,y_o)$ 到目标点 $(x,y)$ 沿整数网格 Bresenham 式步进：比较 $|Δx|$ 与 $|Δy|$，以较长轴为主轴，逐格计算
$$
k=\frac{Δ_{minor}}{Δ_{major}},\qquad
h_j = h_{origin} - (j)\frac{h_{origin}-h_{target}}{Δ_{major}},
$$
对经过的 cell 调用 `UpdateCell(cell, false, h_j)` 投白；接近传感器（$r<0.1$）也被特殊处理为空白射线（`g2p5.cc:404-430`）。

### 3.3.3 子栅格更新规则与占据率

`SubGrid::SetGridHitPoint`（`g2p5_subgrid.h:40-67`）按高度优先更新：

- **命中**（`hit=true`）：
  - 若 $h <$ `height_`：更新 `height_=h`，`hit_cnt_++`，`visit_cnt_++`；
  - 否则忽略（更高表面不会覆盖已记录的最低障碍，避免树冠/上层回波覆盖下层地面）。
- **空观测**（`hit=false`）：
  - 若 `hit_cnt_ > 3`（已确认为障碍）：仅当 $h<$ `height_` 时 `visit_cnt_++`（低掠射视线才能削减该障碍）；否则不改变；
  - 否则：`visit_cnt_++` 且 `height_=h`（空白区更新高度为射线通过的高度）。

可视化/栅格化占据率：
$$
\text{occ}(x,y)=
\begin{cases}
\dfrac{\text{hit\_cnt}}{\text{visit\_cnt}}, & \text{visit\_cnt}>3,\\[4pt]
\text{unknown} & \text{其它}.
\end{cases}
$$
它是对“射线是否在低高度处被阻挡”的经验频率估计，等价于二元观测 $z_j\in\{0,1\}$ 的极大似然估计：
$$
\hat p_{occ}=\arg\max_{p}\sum_j \log\big(p^{z_j}(1-p)^{1-z_j}\big)
=\frac{\sum_j z_j}{\sum_j 1}=\frac{\text{hit\_cnt}}{\text{visit\_cnt}},
$$
相比固定对数几率累加（OctoMap），本实现更靠近“低高度障碍的最小面 + 经验频率”，对多层点云与雷达外参噪声更鲁棒，但缺少显式概率饱和保护。

此外 `RemoveCarNoise`（`g2p5_subgrid.h:71-78`）提供手动清除区域点的接口：`hit_cnt_=0, visit_cnt_+=4`，可将车辆/动态区域刷白。

### 3.3.4 关键参数

| 参数（`g2p5` 段 / `G2P5::Options`） | 含义 |
| --- | --- |
| `resolution_` / `grid_map_resolution_` | 栅格分辨率（米/格） |
| `min_th_floor_` / `max_th_floor_` | 障碍相对地面高度带（米） |
| `esti_floor_`、`default_floor_height_` | 是否 RANSAC 拟合地面及默认地面高度 |
| `usable_scan_range_` | 有效测距范围 |
| `lidar_height_` | 传感器安装高度（用于地面候选/射线插值） |
| `usable_scan_range_`, `verbose_` | 调试输出 |
| `online_mode_`, 线程配置 | 在线异步渲染 `RenderFront` vs 后端 `RenderBack` |

### 3.3.5 渲染与线程模型

- `PushKeyframe(kf)`（`g2p5.cc:32-46`）：离线模式立即 `RenderFront(kf)`；在线模式把 KF 投入 `AsyncMessageProcess`；
- `RenderFront` 把 KF 叠加到前端地图并回调 `map_update_cb_` 发布最新栅格（`newest_map_`）；
- `RenderBack`（`g2p5.cc:78-150`）：`RedrawGlobalMap()` 设置标志后，由后台线程按全部历史 KF 重建 `backend_map_`，期间若再次触发则中止重来，保证前后端一致。

## 3.4 参考文献（本章）

- [9] Biber P, Straßer W. *The Normal Distributions Transform: A New Approach to Laser Scan Matching*. IROS, 2003.
- [10] Magnusson M. *The Three-Dimensional Normal-Distributions Transform — an Efficient Representation for Registration, Surface Analysis, and Loop Detection*. PhD thesis, Örebro University, 2009.
- [11] Horn B K P. *Closed-form solution of absolute orientation using unit quaternions*. JOSA A, 1987（PCA/SVD 位姿与扫平面基础）。
- [12] Rusu R B, Cousins S. *3D is here: Point Cloud Library (PCL)*. ICRA, 2011.
- [13] Welford B P. *Note on a Method for Calculating Corrected Sums of Squares and Products*. Technometrics, 1962; Chan T F, Golub G H, LeVeque R J. *Updating Formulae and a Pairwise Algorithm for Computing Sample Variances*. 1979（增量均值/方差合并）。
- [14] Kim G, Kim A. *Remove, then Revert: Static Point Cloud Map Construction using Multiresolution Range Images*. IROS, 2020.
- [15] Lim H, Hwang S, Myung H. *ERASOR: Egocentric Ratio of Pseudo Occupancy-Based Dynamic Object Removal for Static 3D Point Cloud Map Building*. IEEE RA-L, 2021.
- [16] Jeong M, et al. *DUFOMap: Efficient Dynamic Object Filtering for 3D Occupancy Mapping*（自由空间射线投票思想；仓库头文件注释引用）。
- [17] Amanatides J, Woo A. *A Fast Voxel Traversal Algorithm for Ray Tracing*. Eurographics, 1987（3D DDA）。
- [18] Hornung A, Wurm K M, Bennewitz M, Stachniss C, Burgard W. *OctoMap: An Efficient Probabilistic 3D Mapping Framework Based on Octrees*. Autonomous Robots, 2013（占据概率对数几率对照）。
