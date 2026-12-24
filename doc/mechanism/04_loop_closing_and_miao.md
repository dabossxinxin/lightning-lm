# 4. 回环检测与 miao 因子图优化库

对应源码：`src/core/loop_closing/`、`src/core/miao/core/`（通过 CMake include path 以 `core/graph/optimizer.h` 等路径被业务代码包含）。仓库内置的 `miao` 相当于裁剪版 g2o：SE(3) 顶点/边、鲁棒核、LM/GN/Dogleg、稀疏块求解器与增量模式。

## 4.1 LoopClosing 流程

`LoopClosing::HandleKF`（`src/core/loop_closing/loop_closing.cc:72-94`）：

```
HandleKF(kf)
 ├─ cur_kf_ = kf; all_keyframes_.push_back(kf)
 ├─ DetectLoopCandidates()      // 候选回环帧对 (idx1=历史, idx2=当前 id)
 ├─ ComputeLoopCandidates()     // 子地图多分辨率 NDT，得到 T_ij 与 ndt_score
 └─ PoseOptimization()          // miao 因子图优化并回写 OptPose，触发 loop_cb_
```

在线模式下 `AddKF` 经 `AsyncMessageProcess<Keyframe::Ptr>` 线程异步处理（`loop_closing.cc:64-70`）。

### 4.1.1 候选筛选（`DetectLoopCandidates`, `loop_closing.cc:96-143`）

- 门限：距上次回环关键帧 ID 间隔须 $>\text{loop\_kf\_gap}=20$（否则直接跳过）；
- 遍历历史关键帧 `kfs_mapping`：
  - 相邻候选间 ID 间隔需 $>\text{min\_id\_interval}=20$（同轨迹局部相邻帧去重）；
  - 与当前帧 ID 差 $<\text{closest\_id\_th}=50$ 时终止遍历（避免时间上太近的“退化回环”）；
  - 水平距离（XY 平面，`dt.head<2>().norm()`）$< \text{max\_range}=30\text{ m}$ 时建立候选：
    $$
    \text{LoopCandidate}(idx_1=\text{kf.id},\ idx_2=\text{cur.id}),\qquad
    T_{ij}^{(0)} = T_{w,kf}^{LIO\,-1} T_{w,cur}^{LIO}.
    $$
  注：`Tij_` 初值为 LIO 相对位姿，后续由 NDT 覆盖。

### 4.1.2 子地图构建与多分辨率 NDT 对齐

`ComputeForCandidate`（`loop_closing.cc:168-251`）：

1. **历史帧子地图**：以 $idx_1$ 为中心，步长 4 取 $[-40,40]$ 范围内关键帧（约 ±20 m 轨迹段），各帧点云按 $T_{w,kf}$ 变换到世界系拼接；当前帧使用单关键帧点云 `kf2->GetCloud()`（位于其 LiDAR/体坐标系）。
2. **多分辨率 NDT**（PCL `pcl::NormalDistributionsTransform<PointType, PointType>`）：
   $$
   r\in\{10.0,\ 5.0,\ 2.0,\ 1.0\}\text{ m},
   $$
   每级先用 $0.1r$ 体素下采样子地图与当前帧，设 `step_size=0.7`、`transformation_epsilon=0.05`、`max_iterations=40`，初值为上一级对齐结果（初值 $T_{w2}$ 取当前帧原 LIO 位姿 `GetOptPose()`）。注意输入 `setInputTarget(rough_map1=历史子地图世界系)`、`setInputSource(rough_map2=当前帧)`，故对齐求解的是当前帧到世界系的位姿 $T_{w2}$。
3. **回环得分**：每级取 `ndt.getTransformationProbability()`（PCL NDT 的概率得分 $\sum_i \exp(-\frac12(p_i-\mu_i)^\top \Sigma_i^{-1}(p_i-\mu_i))$ 归一化形式，见第 5 章）。最后一级 `ndt_score_` 保留，阈值 `ndt_score_th_=1.0`。
4. **相对位姿**：
   $$
   T_{ij}=T_{w,kf_1}^{-1}\,T_{w2},\qquad
   q \leftarrow \mathrm{normalize}(q(R_{w2})),\quad t=t_{w2}.
   $$

### 4.1.3 回环图优化（`PoseOptimization`, `loop_closing.cc:253-346`）

构造因子图（miao，LM + 稀疏 Eigen 求解器 + `incremental_mode_=true`，`SetupOptimizer<6,3>`）：

1. **顶点**：新增当前 KF 的 `VertexSE3`，初值 `cur_kf_->GetOptPose()`，缓存到 `kf_vert_`；
2. **运动约束**：对 $i=1,2$ 取前 $i$ 个历史 KF，建立 `EdgeSE3`：
   $$
   T_{rel}=T_{w,last}^{LIO\,-1} T_{w,cur}^{LIO},
   $$
   信息矩阵
   $$
   \Omega_{motion}=
   \begin{bmatrix}
   \sigma_{t,m}^{-2}I_3&0\\
   0&\sigma_{r,m}^{-2}I_3
   \end{bmatrix},\quad
   \sigma_{t,m}=0.1\text{ m},\quad \sigma_{r,m}=3^\circ\times\frac{\pi}{180}.
   $$
3. **高度先验**（`with_height_=true` 默认）：`EdgeHeightPrior`，误差 $e=z-\bar z$，$\bar z=0$（`SetMeasurement(0)`），信息 $1/\sigma_h^2=1/0.1^2=100$，抑制图优化后高度漂移；
4. **回环约束**：对通过 NDT 的候选 $c$ 加 `EdgeSE3`：
   $$
   \tilde T_{ij}=c.T_{ij},\qquad
   \Omega_{loop}=\mathrm{diag}(\sigma_{t,l}^{-2}I_3,\ \sigma_{r,l}^{-2}I_3),\quad
   \sigma_{t,l}=0.2\text{ m},\ \sigma_{r,l}=3^\circ,
   $$
   并设 `RobustKernelCauchy`，$\delta_{\text{rk}}=$ `rk_loop_th_` $=5.2/5\approx1.04$；
5. `InitializeOptimization()` 后 `Optimize(20)`，并对每条回环边做卡方检查：
   $$
   \mathrm{Chi2}(e)=\|e\|_{\Omega}^2 > \text{Delta} \;\Rightarrow\; \text{SetLevel(1)}（踢出优化）,
   $$
   （对应代码 `if (e->Chi2() > e->GetRobustKernel()->Delta()) e->SetLevel(1); else e->SetRobustKernel(nullptr);`，注意比较对象是 `Delta()` 而非 `Delta()^2`，属当前实现细节）；
6. **结果回写**：遍历 `kf_vert_`，把优化后位姿写回 `all_keyframes_[id]->SetOptPose(pose)`，随后调用 `loop_cb_()` 触发 LIO 滑窗/地图/3DGS 等下游模块同步修正。

> 说明：回环优化以 **LIO 相对运动先验 + 回环相对 NDT 约束 + 高度先验** 联合优化；回环误差在 kf 之间通过图优化传播，不直接重新配准所有帧。`miao` 的增量模式使历史顶点已存储 Hessian 索引，新增 KF 只需新增顶点与边。

## 4.2 miao 优化库架构

```
miao/core
├─ common/{config.h, math.h, macros.h}              配置与数值小工具
├─ graph/{base_vertex, base_edge, base_fixed_sized_edge,
│         base_binary_edge, base_unary_edge,
│         vertex, edge, graph, optimizer}           图与因子抽象
├─ types/{vertex_se3, edge_se3, edge_se3_prior,
│         edge_se3_height_prior, vertex_se2, ...}   常用流形因子
├─ robust_kernel/{cauchy, huber, tukey, ...}        鲁棒核
├─ solver/{solver, block_solver, linear_solver_*}   正规方程构造与线性求解
├─ sparse/*                                         块稀疏矩阵（CCS/HashMap）
├─ opti_algo/{opti_algo_lm, opti_algo_gauss_newton,
│             opti_algo_dogleg}                     迭代算法
└─ math/marginal_covariance_cholesky.*              边缘协方差（如使用）
```

### 4.2.1 变量与流形

- 顶点（`base_vertex.h`）持有估计值 `estimate_`；优化时维护推送栈（`Push/Pop/DiscardTop`），`Oplus(update)` 定义流形更新；
- `VertexSE3 : BaseVertex<6, SE3>`（`vertex_se3.h`）：局部 6 维增量 $\xi=(\delta t,\delta\theta)$，
  $$
  T\leftarrow T\boxplus \xi \triangleq \big(R\mathrm{Exp}(\delta\theta),\ t+\delta t\big).
  $$
  即对平移做欧氏加法、对旋转做右乘指数（与第 2 章误差定义一致）。

### 4.2.2 边误差与因子图目标

一般因子图优化目标：
$$
x^\star=\arg\min_{x}\sum_{e=1}^{E}\ \rho_e\big(e_e(x)^\top\Omega_e e_e(x)\big),
$$
其中 $\Omega_e$ 为信息矩阵（协方差逆），$\rho_e(\cdot)$ 为鲁棒核函数（可空），$e_e(x)$ 为误差向量。

代码中的具体边：

**EdgeSE3**（`types/edge_se3.h`）——两个 SE(3) 顶点间的相对位姿约束：
$$
T_{12}=T_1^{-1}T_2,\qquad \Delta=T_{obs}^{-1}T_{12}
=\begin{bmatrix}R_\Delta&t_\Delta\\0&1\end{bmatrix},
$$
$$
e=\begin{bmatrix}t_\Delta\\ q_\Delta^{vec}\end{bmatrix}\in\mathbb R^6,
$$
其中 $q_\Delta^{vec}=\mathrm{Im}(q_\Delta)$（四元数虚部，前 3 分量）。注释明确指出平移在前、旋转在后以与 g2o 一致。

**EdgeSE3Prior**（`types/edge_se3_prior.h`）——绝对位姿先验（一元边）：
$$
e=\begin{bmatrix}t-T_{meas}.t\\ \log(R^{-1}R_{meas})\end{bmatrix}.
$$

**EdgeHeightPrior**（`types/edge_se3_height_prior.h`）：
$$
e=z-\bar z,\qquad J=\begin{bmatrix}0&0&1&0&0&0\end{bmatrix}\ (\text{解析雅可比}).
$$

**雅可比实现**：绝大多数边（如 `EdgeSE3`、`EdgeSE3Prior`）没有覆盖解析 `LinearizeOplus`，而是 `BaseFixedSizedEdge::LinearizeOplusN`（`base_fixed_sized_edge.hpp:20-66`）对每维以步长 $\delta=10^{-9}$ 在流形上做中心差分：
$$
J_{:,d}\approx\frac{e\big(x\boxplus(\delta\mathbf e_d)\big)-e\big(x\boxplus(-\delta\mathbf e_d)\big)}{2\delta},
$$
因此雅可比精度依赖 $\delta$ 且计算量随顶点 DOF 增加（每边 $2\times$ 各顶点 DOF 次误差求值）；`EdgeHeightPrior` 等给出解析式以提高速度。

### 4.2.3 鲁棒核

`RobustKernel` 接口 `Robustify(double squaredError, Vec3& rho)` 返回：
$$
\rho_0=\tilde\rho(\|e\|_\Omega^2)=\text{鲁棒化后的代价},\quad
\rho_1=\frac{d\tilde\rho(e^2)}{d(e^2)},\quad
\rho_2=\frac{d^2\tilde\rho(e^2)}{d(e^2)^2}.
$$
类 `BaseEdge::RobustInformation(rho)` 返回 $\rho_1\,\Omega$，即在正规方程中等价于用权重 $\rho_1$ 对信息矩阵重加权（IRLS）。两个常用核：

- **Cauchy**（`robust_kernel/cauchy.h`）：
  $$
  \tilde\rho(s)=\delta^2\log\left(1+\frac{s}{\delta^2}\right),\qquad
  \rho_1=\frac{1}{1+s/\delta^2},\qquad
  \rho_2=-\frac{1}{\delta^2}\rho_1^2 .
  $$
  权重随残差平方增大而平滑衰减，$\rho_1\to0$（$s\to\infty$），无需显式门限。
- **Huber**（`robust_kernel/huber.h`）：
  $$
  \tilde\rho(s)=
  \begin{cases}
  s,& s\le\delta^2,\\
  2\delta\sqrt{s}-\delta^2,& s>\delta^2,
  \end{cases}
  \qquad
  \rho_1=\begin{cases}1,&s\le\delta^2\\ \delta/\sqrt{s},&s>\delta^2.\end{cases}
  $$
  即误差 $\|e\|_\Omega\le\delta$ 时为平方损失，超出后退化为线性损失（对应 L1，抗大外点）。
- `ActiveRobustChi2`（`optimizer.cc`）：累计 $\sum_e\tilde\rho(e^\top\Omega e)$，若边无核则直接取 $e^\top\Omega e$。

### 4.2.4 正规方程组装与线性求解

优化器在每次线性化时为每条活动边构造：
- 顶点局部 Hessian 块 $H_{ii}\mathrel{+}=J_i^\top \Omega'_e J_i,\ H_{ij}\mathrel{+}=J_i^\top\Omega'_e J_j$（$i,j$ 为该边关联的顶点序号），
- 梯度 $b_i\mathrel{+}=J_i^\top\Omega'_e e$，
其中 $\Omega'_e=\rho_1\Omega_e$。全局形成稀疏块系统 $H\delta=-b$。`miao` 内部 `BlockSolver` 以固定顶点维度（默认 6）的块稀疏矩阵存储，可选用：
- `LINEAR_SOLVER_SPARSE_EIGEN`：Eigen `SparseLU`/稀疏 Cholesky 风格分解（回环与定位使用）；
- `LINEAR_SOLVER_DENSE`：稠密 LLT/LU；
- `LINEAR_SOLVER_PCG`：预条件共轭梯度（迭代近似解）。

`Optimizer::InitializeOptimization(level)`（`optimizer.cc:21-53`）筛选 level 级别、未被 fixed、非全固定顶点的边组成 `active_edges_`，建立 `iv_map_`（顶点 → Hessian 索引）以映射到线性系统；增量模式下只把新加入的顶点/边追加到活动集（`InitFromLast`, 107-135 行）。

## 4.3 Levenberg–Marquardt 算法推导与 miao 实现

### 4.3.1 阻尼 Gauss–Newton 的推导

记当前迭代点为 $x_k$，局部误差向量 $e(x)\in\mathbb R^m$，鲁棒化目标（忽略核时）$F(x)=\frac12\sum_e\|e_e(x)\|_{\Omega_e}^2$（注意代码 `ActiveRobustChi2` 定义未乘 $1/2$，但步长推导不受整体因子影响）。以流形右扰动 $x_k\boxplus\delta$ 展开：
$$
e(x_k\boxplus\delta)\approx e+J\delta,\qquad J=\frac{\partial e}{\partial \delta}\Big|_0,
$$
$$
F(x_k\boxplus\delta)\approx F_k+g^\top\delta+\frac12\delta^\top H\delta,
\qquad g=J^\top\Omega e,\quad H=J^\top\Omega J.
$$
无约束极小值满足 $H\delta=-g$（Gauss–Newton）。直接求解在 $H$ 病态（观测不足/退化）时发散，Levenberg–Marquardt 用信赖域模型：
$$
\min_\delta\ F_k+g^\top\delta+\frac12\delta^\top H\delta
\quad\text{s.t.}\quad \|\delta\|_D^2\le\Delta^2
$$
拉格朗日乘子给出带阻尼正规方程
$$
(H+\lambda D)\delta=-g,
$$
其中 $D$ 可取 $I$（Levenberg 原始形式）或 $\mathrm{diag}(H)$（Marquardt 尺度形式；miao 的 `solver_->SetLambda(lambda, true)` 即对对角加 $\lambda$ 阻尼）。

**增益比（gain ratio）**：
$$
\rho=\frac{F(x_k)-F(x_k\boxplus\delta)}{F(x_k)-L_k(\delta)},\qquad
L_k(\delta)=F_k+g^\top\delta+\frac12\delta^\top H\delta .
$$
若 $\rho>0$：模型预测下降且实际误差下降，接受步并减小 $\lambda$（更接近 GN）；否则拒绝步、增大 $\lambda$（更接近梯度下降），直到成功或达到重试上限。

miao 实现（`opti_algo/opti_algo_lm.cc:24-112`）：

| 步骤 | 代码与公式 |
| --- | --- |
| 初始阻尼 | $\lambda_0=\tau\max_j H_{jj},\ \tau=10^{-5}$（或用户给定）`ComputeLambdaInit` |
| 尝试步 | `solver_->Solve()` 解 $(H+\lambda I)\delta=-g$，`optimizer_->Update(x)` 后计算新 $\chi^2_{new}$ |
| 增益比 | $\rho=(\chi^2_{cur}-\chi^2_{new})/scale$，`scale = ComputeScale() + 1e-3`，其中代码 `ComputeScale`$=\sum_j\delta_j(\lambda\delta_j+b_j)$ 近似模型下降量 |
| 接受 | $\rho>0$ 且 $\chi^2_{new}$ 有限：$\alpha\leftarrow\min\big(\frac23,\max(\frac13,1-(2\rho-1)^3)\big)$（Nielsen 规则），$\lambda\leftarrow\alpha\lambda$，`DiscardTop()` 丢弃备份、保留新状态；$\nu\leftarrow2$ |
| 拒绝 | $\lambda\leftarrow\nu\lambda,\ \nu\leftarrow2\nu$，`Pop()` 恢复上一状态，重试；最多 `max_trails_after_failure_=10` 次 |
| 终止 | 重试次数超限、$\rho=0$ 或非有限值返回 `Terminate`；外层 `Optimizer::Optimize` 迭代次数上限或 $\Delta\chi^2<\epsilon_{\chi^2}=10^{-4}$ 提前结束（`optimizer.cc:155-199`） |

**Nielsen 更新规则的直觉**：当 $\rho\approx1$（模型精确），$1-(2\rho-1)^3\to1$，步长被放大；当 $\rho$ 很小（模型差）时因子变小，阻尼迅速增加。系数 1/3 与 2/3 防止 λ 振荡。

### 4.3.2 高斯-牛顿与 Dogleg

`miao` 同时提供 `opti_algo_gauss_newton.cc`（$\lambda=0$ 直接解）与 `opti_algo_dogleg.cc`（信赖域狗腿插值 GN 步与梯度下降步），通过 `OptimizerConfig::algo_type_` 选择；本仓库业务代码（回环、PGO）统一使用 `LEVENBERG_MARQUARDT + LINEAR_SOLVER_SPARSE_EIGEN`（`loop_closing.cc:30-33`、`pgo_impl.cc:64-69`）。

### 4.3.3 增量模式

`OptimizerConfig::incremental_mode_`（`common/config.h:45-56`）为定位/回环设计：

- `AddVertex` 时若达到 `max_vertex_size_>0`，用新顶点替换最旧顶点（复用其 Hessian 索引与内存映射，剔除旧边），否则放入 `new_vertices_` 队列；
- `AddEdge` 放入 `new_edges_`；
- `Optimize()->InitializeOptimization()->InitFromLast()` 只把新增顶点/边加入 `active_vertices_/active_edges_`，避免每次全量重建图结构与块稀疏模式；
- 限制：增量模式不支持被边缘化（marginalized）顶点，也不建议对固定顶点自动重排索引（源码注释明确）。

## 4.4 参考文献（本章）

- [11] Kümmerle R, Grisetti G, Strasdat H, Konolige K, Burgard W. *g2o: A General Framework for Graph Optimization*. ICRA, 2011.
- [19] Grisetti G, Kümmerle R, Strasdat H, Konolige K, Burgard W. *g2o: A General Framework for (Hyper) Graph Optimization*. Tech. report, 2011.
- [20] Levenberg K. *A Method for the Solution of Certain Non-Linear Problems in Least Squares*. Quarterly of Applied Mathematics, 2(2), 1944.
- [21] Marquardt D W. *An Algorithm for Least-Squares Estimation of Nonlinear Parameters*. J. SIAM, 11(2), 1963.
- [22] Moré J J. *The Levenberg–Marquardt Algorithm: Implementation and Theory*. Numerical Analysis, Lecture Notes in Mathematics 630, 1978.
- [23] Nielsen H B. *Damping Parameter in Marquardt's Method*. IMM-REP-1999-05, 1999.
- [24] Nocedal J, Wright S J. *Numerical Optimization* (2nd ed.). Springer, 2006（信赖域与 LM 推导）。
- [25] Huber P J. *Robust Estimation of a Location Parameter*. Annals of Mathematical Statistics, 35(1), 1964.
- [26] Black M J, Rangarajan A. *On the Unification of Line Processes, Outlier Rejection, and Robust Statistics with Applications in Early Vision*. IJCV, 19(1), 1996（Cauchy 核与 IRLS）。
- [27] Kümmerle R 等 g2o 中 Cauchy/Kernel 公式；miao 的 Cauchy/Huber 公式与之一致（见源码注释）。
