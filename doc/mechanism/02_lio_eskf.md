# 2. LiDAR-Inertial 前端：预处理、去畸变与迭代误差状态 Kalman 滤波（IESKF）

本章对应 `src/core/lio/`、`src/core/ivox3d/` 与 `src/common/nav_state.*`。该前端沿用 Faster-LIO / FAST-LIO2 的紧耦合结构：IMU 驱动的误差状态 Kalman 预测 + 以当前扫描在增量体素地图中匹配点面/点到的观测更新，迭代直至收敛。

## 2.1 李群与李代数约定

设 $R\in SO(3)$，其切空间向量 $\phi\in\mathbb{R}^3$，反对称矩阵
$$
[\phi]_\times = \begin{bmatrix}0&-\phi_3&\phi_2\\\phi_3&0&-\phi_1\\-\phi_2&\phi_1&0\end{bmatrix},\qquad [\phi]_\times v = \phi\times v.
$$

**指数/对数映射**（Rodrigues 公式，`math::Exp/Log`，`src/core/lightning_math.hpp`）：
$$
\mathrm{Exp}(\phi)=\exp([\phi]_\times)=I+\frac{\sin\theta}{\theta}[\phi]_\times+\frac{1-\cos\theta}{\theta^2}[\phi]_\times^2,\quad \theta=\|\phi\|,
$$
$$
\mathrm{Log}(R)=\frac{\theta}{2\sin\theta}\begin{bmatrix}R_{32}-R_{23}\\R_{13}-R_{31}\\R_{21}-R_{12}\end{bmatrix},\quad \theta=\arccos\frac{\mathrm{tr}(R)-1}{2}.
$$

**右雅可比与逆**：对扰动有恒等式（Baker–Campbell–Hausdorff 一阶近似）
$$
\exp([\phi+\delta]_\times)\approx \exp([\phi]_\times)\exp([J_r(\phi)\delta]_\times),
$$
其中
$$
J_r(\phi)=I+\frac{1-\cos\theta}{\theta^2}[\phi]_\times+\frac{\theta-\sin\theta}{\theta^3}[\phi]_\times^2,
\qquad J_r^{-1}(\phi)=I-\frac{1}{2}[\phi]_\times+\Big(\frac{1}{\theta^2}-\frac{1+\cos\theta}{2\theta\sin\theta}\Big)[\phi]_\times^2.
$$
仓库中 `math::A_matrix(v)` 实现 $J_r(v)$，`math::A_inv(v)` 实现 $J_r^{-1}(v)$（小角度时退化为 $I$ 与 $I-\frac12[\phi]_\times+\frac1{12}[\phi]_\times^2$）。

> 约定：全文对姿态误差采用**右扰动**定义，与代码 `NavState::boxminus/boxplus` 一致：
> $$
> \delta x = x\boxminus \hat x \triangleq \begin{bmatrix}p-\hat p\\ \log(\hat R^\top R)\\ v-\hat v\\ b_g-\hat b_g\end{bmatrix}\in\mathbb{R}^{12},
> \quad
> x = \hat x\boxplus \delta x \triangleq (\hat p+\delta p,\ \hat R\mathrm{Exp}(\delta\theta),\ \hat v+\delta v,\ \hat b_g+\delta b_g).
> $$
> 代码位于 `src/common/nav_state.h:102-126`。

## 2.2 状态定义与名义运动方程

误差状态向量（`src/common/nav_state.h:21-31`）：
$$
\delta x=(\delta p,\ \delta\theta,\ \delta v,\ \delta b_g)^\top\in\mathbb R^{12},
\qquad
\text{索引：}p:0\!:\!3,\ \theta:3\!:\!6,\ v:6\!:\!9,\ b_g:9\!:\!12 .
$$
名义状态 $\hat x=(\hat p,\hat R,\hat v,\hat b_g)$，固定世界系重力 $g=(0,0,-9.81)^\top$（`grav_`，不作为状态估计），加速度计零偏不参与在线估计（`get_f` 注释“加计零偏不再参与在线估计”，视为已外参/预标定，见 `src/core/lio/laser_mapping.cc` 中 `b_acc` 相关配置）。

**连续时间动力学**（真值）：
$$
\dot p=v,\qquad
\dot R=R[\omega]_\times,\quad \omega=\omega_m-b_g-n_g,
$$
$$
\dot v=R(a_m-n_a)+g,\qquad
\dot b_g=n_{bg},
$$
其中 $n_g,n_a,n_{bg}$ 为零均值高斯白噪声。`NavState::get_f`（`nav_state.h:54-66`）对应：
$$
f(x)=\begin{bmatrix}v\\ \omega_m-b_g\\ R a_m+g\\ 0\end{bmatrix}.
$$

**名义预测**（对 IMU 相邻采样在 $dt$ 上积分）：
$$
\hat p_{k+1}=\hat p_k+\hat v_k dt,\qquad
\hat R_{k+1}=\hat R_k\mathrm{Exp}((\omega_m-\hat b_{g,k})dt),
$$
$$
\hat v_{k+1}=\hat v_k,\qquad \hat b_{g,k+1}=\hat b_{g,k}.
$$
> 实现注意：`NavState::oplus`（`nav_state.h:89-95`）中速度积分语句 `vel_ += vec.row(kVelIdx)*dt;` 被注释，名义速度在预测阶段保持不变（分段常速度模型），加速度仅通过 $F$ 矩阵影响协方差的交叉项；速度在 LiDAR 观测更新时才被修正。文档后续推导同时给出标准形式与该实现差异。

## 2.3 误差状态线性化与协方差传播

### 2.3.1 连续误差动力学

由右扰动 $R=\hat R\mathrm{Exp}(\delta\theta)$，旋转运动学线性化（利用 $\mathrm{Exp}(\delta\theta)\approx I+[\delta\theta]_\times$ 与 $R[\delta\theta]_\times R^\top=[R\delta\theta]_\times$）：
$$
\dot{\hat R}\mathrm{Exp}(\delta\theta)+\hat R\mathrm{Exp}(\delta\theta)[\delta\dot\theta]_\times
=\hat R\mathrm{Exp}(\delta\theta)[\omega_m-\hat b_g-\delta b_g]_\times .
$$
左乘 $\hat R^\top$ 并保留一阶项：
$$
[\delta\dot\theta]_\times
\approx -[\omega_m-\hat b_g]_\times[\delta\theta]_\times+[\delta\theta]_\times[\omega_m-\hat b_g]_\times-[\delta b_g]_\times
\;\Longrightarrow\;
\delta\dot\theta=-[\hat\omega]_\times\delta\theta-\delta b_g-n_g,
$$
其中 $\hat\omega=\omega_m-\hat b_g$。位置、速度误差：
$$
\delta\dot p=\delta v,
$$
$$
\dot{\hat v}+\delta\dot v=(\hat R\mathrm{Exp}(\delta\theta))(a_m-n_a)+g
\approx \hat R a_m+\hat R[\delta\theta]_\times a_m-\hat R n_a+g
\implies
\delta\dot v=-\hat R[a_m]_\times\delta\theta-\hat R n_a .
$$
零偏：$\delta\dot b_g=n_{bg}$（随机游走）。因此连续线性化系统：
$$
\delta\dot x=F_c(x)\delta x+G_c n,\qquad
F_c=\begin{bmatrix}
0&0&I&0\\
0&-[\hat\omega]_\times&0&-I\\
0&-\hat R[a_m]_\times&0&0\\
0&0&0&0
\end{bmatrix},\quad
G_c=\begin{bmatrix}
0&0&0\\
-I&0&0\\
0&-\hat R&0\\
0&0&I
\end{bmatrix},
\quad n=\begin{bmatrix}n_g\\n_a\\n_{bg}\end{bmatrix}.
$$
`NavState::df_dx(acce)`（`nav_state.h:69-77`）冻结了 $\delta p$ 行与 $\theta\leftarrow bg$，实现了上式中除零元素外的全部项：
$F_{p,v}=I,\ F_{v,\theta}=-\hat R[a_m]_\times,\ F_{\theta,bg}=-I$；`df_dw`（`nav_state.h:80-86`）实现 $G_c$（列块 0:3 陀螺、3:6 加计、6:9 陀螺零偏）。

### 2.3.2 离散协方差预测（`src/core/lio/eskf.cc:45-102`）

一阶零阶保持离散化：
$$
F_{x1}=\exp(F_c\,dt)\approx I+F_c dt,
\qquad F_w=dt\,G_c,
\qquad
P^+_{x1}=F_{x1}P F_{x1}^\top+F_w Q F_w^\top,
$$
代码实现（`eskf.cc:50-99`）：

1. 先以 $x\leftarrow x\boxplus f dt$ 完成均值更新；
2. 对向量子块直接填入 $f_x$；对 $SO(3)$ 旋转块使用群上的精确映射修正（消除一阶离散误差，代码 `math::exp(seg_SO3, 0.5)`，其中 $seg\_SO3=-f_\theta dt$）：
   $$
   F_{\theta\theta}=\mathrm{Exp}(-f_\theta\,dt/2),
   $$
   $$
   f_x[\theta,\cdot]\leftarrow J_r(-f_\theta dt)\, f_x[\theta,\cdot],\qquad
   f_w[\theta,\cdot]\leftarrow J_r(-f_\theta dt)\, f_w[\theta,\cdot].
   $$
   这一步来自 $R_{k+1}=\hat R_k\mathrm{Exp}(f_\theta dt)$ 下右误差传递
   $\hat R_{k+1}^\top R_{k+1}=\mathrm{Exp}(-f_\theta dt)\mathrm{Exp}(\delta\theta)\mathrm{Exp}(f_\theta dt+\delta f_\theta dt)$，其线性化系数为 $\mathrm{Exp}(-f_\theta dt)$ 与 $J_r(-f_\theta dt)$；代码取半时间步 `0.5` 近似（`eskf.cc:78-96`）。
3. 协方差更新后做对称化、对角线下限/上限保护（`SymmetrizeAndFloorCovariance`, `eskf.cc:13-41`）：对称化 $P\leftarrow\frac12(P+P^\top)$；每维 $P_{ii}$ 限制在 $[10^{-9},100]$，超过上限时按 $\sqrt{100/P_{ii}}$ 同时对行列缩放以保持半正定；再乘以膨胀因子 `predict_cov_inflation_=1.01`，防止协方差塌缩。

过程噪声 $Q$ 为 12 维对角阵，由 IMU 初始化阶段估计的噪声方差构成（`src/core/lio/imu_processing.hpp:243-245`）：
$$
Q=\mathrm{diag}(\mathrm{cov}_{gyr},\ \mathrm{cov}_{acc},\ \mathrm{cov}_{bias\_gyr},\ \mathbf{0}_{3}). 
$$
初始化时由静止段采样统计均值与协方差；若加速度均值模长落在 $(0.5,1.5)$ 则按 $g$ 单位换算（单位 `g`，乘 9.81），若落在 $(7,12)$ 则按 $\mathrm{m/s^2}$ 直接使用；重力估计 $\hat g=-\mathrm{mean}(a)$ 或取 $-\mathrm{mean}(\|a\|)\cdot \hat z$（见 `imu_processing.hpp` 初始化分支）。初始协方差：旋转/位置/速度/陀螺零偏取较大值，零偏初值由静止均值估计。

## 2.4 迭代观测更新（IESKF）推导

### 2.4.1 贝叶斯/MAP 与信息形式

设传播后的先验为 $\delta x\sim\mathcal N(0,P)$，非线性观测模型 $z=h(x)+v$，$v\sim\mathcal N(0,R)$。在当前迭代点 $x_i$ 处线性化：对任意真值误差 $\delta=x_{true}\boxminus\hat x$，有
$$
z-h(x_i)\approx H_i\,(x_{true}\boxminus x_i)\triangleq H_i(\delta-\delta_i)+v,\qquad \delta_i=x_i\boxminus \hat x,
$$
即等价于对 $\delta$ 的线性观测：$\tilde r_i+H_i\delta_i = H_i\delta+v$，其中 $\tilde r_i=z-h(x_i)$。MAP/MLE 的正规方程（信息形式）：
$$
\Lambda\,\delta^\star=H_i^\top R^{-1}(\tilde r_i+H_i\delta_i),\qquad
\Lambda=P^{-1}+H_i^\top R^{-1}H_i,
$$
解出的绝对误差 $\delta^\star$ 在迭代点处的增量修正为：
$$
\Delta x_i = \delta^\star-\delta_i
= \underbrace{\Lambda^{-1}H_i^\top R^{-1}}_{K}\tilde r_i
\quad +(KH_i-I)\delta_i .
$$
这正是 FAST-LIO 的迭代更新公式。当前代码假设所有观测残差共用标量方差 $R$（`Update(ObsType::LIDAR, 1.0)`，权重已乘入 $H^\top H$ / $H^\top r$），因此写作
$$
H^\top R^{-1}H \rightarrow HTH \in\mathbb R^{6\times6},\qquad
H^\top R^{-1}r \rightarrow HTr\in\mathbb R^{6}.
$$
而且当前 $h(x)$ 只依赖位姿块 $x[0:6]$，故：
$$
H_{\text{full}} = \begin{bmatrix}H_{\text{pose}}&0_{N\times6}\end{bmatrix},\quad
H_{\text{full}}^\top R^{-1}H_{\text{full}}=
\begin{bmatrix}HTH&0\\0&0\end{bmatrix}.
$$

### 2.4.2 代码实现的信息形式与 Woodbury 恒等式

`ESKF::Update`（`eskf.cc:109-371`）不使用显式增益 $K$，而是：

1. **旋转误差重参数化**：把当前迭代点的 $\delta_i$ 与协方差映射到先验起点切空间（`eskf.cc:177-205`）：
   $$
   \delta_i \leftarrow J_r(\delta_{i,\theta})^\top \delta_i,\qquad
   P \leftarrow J_r(\delta_{i,\theta})^\top P J_r(\delta_{i,\theta})
   $$
   （代码对旋转块行列分别左乘/右乘 `A_matrix(dx_rot).transpose()`）。
2. **构造增广信息阵并消元**（`eskf.cc:242-258`）：
   $$
   P_{\text{temp}}=R\,P^{-1}+\begin{bmatrix}HTH&0\\0&0\end{bmatrix},\qquad
   Q_{\text{inv}}=P_{\text{temp}}^{-1}.
   $$
   令 $E=\begin{bmatrix}I_6\\0\end{bmatrix}$，$C=HTH$。由 Woodbury 恒等式（$R=1$ 时 $A=P^{-1}$）：
   $$
   Q_{\text{inv}}=(A+ECE^\top)^{-1}=P-PE(C^{-1}+E^\top P E)^{-1}E^\top P,
   $$
   因此 $(I-KH)P=Q_{\text{inv}}$（采用信息形式增益 $K=Q_{\text{inv}}EH^\top R^{-1}$ 的等价写法），于是：
   $$
   K_r=Q_{\text{inv}}[:,0:6]\,HTr,\qquad
   K_H^{(6)}=Q_{\text{inv}}[:,0:6]\,HTH,
   $$
   将其补零为 $12\times12$ 矩阵 $K_H$，得到增量：
   $$
   \boxed{\Delta x = K_r + (K_H - I)\delta_i}
   $$
   与上节推导一致（`eskf.cc:264`）。
3. **状态与协方差更新**（`eskf.cc:296-302`, `330-364`）：
   $$
   x_{i+1}=x_i\boxplus\Delta x,
   \qquad
   P^\star=(I-K_H)P,
   $$
   随后代码恢复 $P\leftarrow P^\star$（`eskf.cc:359`）；若检测到退化（见 2.6），位姿协方差块再乘 `degeneracy_cov_inflation_=1.02`。
4. **收敛判断**：每步残差与状态增量满足 `limit_`（配置中的收敛阈值）时标记 `converge_`；迭代次数上限 `max_iteration`（默认 `options_.max_iterations_`，见 `laser_mapping.cc:29,46`）而提前退出；每次迭代会重新关联点面（“若未收敛不重算最近邻”的旧逻辑已由 `iterations_`/`lidar_residual_mean_` 控制）。
5. **步长门限保护**：若单次迭代增量平移 $>0.5\text{ m}$ 或旋转 $>5^\circ$（`max_update_translation_step_`/`max_update_rotation_step_deg_`），则回滚到先验 $x=\text{start\_x},\,P=P_{\text{propagated}}$，拒绝本次更新（`eskf.cc:284-293`）。

### 2.4.3 点面残差、平面拟合与雅可比

**最近邻与平面拟合**（`LaserMapping::ObsModel`, `src/core/lio/laser_mapping.cc:703-840`）：

- 对每个降采样后的当前帧点 $p_b$（LiDAR 系），变换到世界系：
  $$
  p_w=R_{wl}p_b+t_{wl},\qquad
  R_{wl}=R_{wb}R_{bl},\quad t_{wl}=R_{wb}t_{bl}+t_{wb},
  $$
  其中 $R_{bl},t_{bl}$ 为外参 `offset_R_lidar_fixed_`/`offset_t_lidar_fixed_`（$T_{body,lidar}$）。
- 在 iVox 中取最近 5 个点（`NUM_MATCH_POINTS=5`），至少 3 点（`MIN_NUM_MATCH_POINTS=3`）才拟合平面。`math::esti_plane` 用特征值法求法向：对邻域中心化后 $A=\sum_i (q_i-\bar q)(q_i-\bar q)^\top$，取最小特征值对应特征向量为法向 $n$，并令 $d=-n\cdot\bar q$，平面为 $n\cdot p+d=0$（通过 `ESTI_PLANE_THRESHOLD` 检查点面距离一致性）。
- 设当前点面残差 $r_p=n^\top p_w+d$（代码 `residuals_[i]=pd2`，更新时取 `res = -pd2`；符号约定与 $r = z-h$ 一致）。点到面距离为 0 的线性化：

令 $q=R_{bl}p_b+t_{bl}$（点在 body 系），则 $p_w=R_{wb}q+t_{wb}$。对右扰动 $\delta p,\delta\theta$（$R=R\mathrm{Exp}(\delta\theta)$）：
$$
\delta p_w = \delta t + R\mathrm{Exp}(\delta\theta)q-Rq
\approx \delta t+R[\delta\theta]_\times q
=\delta t-R[q]_\times\delta\theta.
$$
于是
$$
\delta r_p=n^\top\delta p_w
=\underbrace{n^\top}_{J_p}\delta t
+\underbrace{\big([q]_\times(R^\top n)\big)^\top}_{J_\theta}\delta\theta .
$$
最后一步用了 $n^\top R[\delta\theta]_\times q=-(R^\top n)^\top [q]_\times \delta\theta = ([q]_\times R^\top n)^\top\delta\theta$。对照代码 `laser_mapping.cc:801-812`：
$$
C=R^\top n,\quad A=[q]_\times C,\quad
J=\begin{bmatrix}n^\top & A^\top\end{bmatrix}_{1\times6}.
$$
每点贡献（未加鲁棒核，`w=1`，`laser_mapping.cc:817-819`）：
$$
HTH \mathrel{+}= w\,J^\top J,\qquad HTr \mathrel{+}= w\,J^\top r_p.
$$
累加后乘 `plane_icp_weight_`（配置 `fasterlio.plane_icp_weight`）。代码中有额外筛选 `||p_b|| > 81 * pd2^2`（即剔除距离估计平面超过约 $p/9$ 的极端残差）。

### 2.4.4 点到点 ICP 残差与雅可比

可选开关 `enable_icp_part_`（`laser_mapping.cc:843-902`）。对同一最近邻点 $q_{near}$（世界系，取 KNN 第 1 个）定义残差：
$$
e=p_w-q_{near}.
$$
对状态右扰动线性化：
$$
\delta p_w=\delta t - R_{wb}R_{bl}[p_b]_\times\delta\theta
=\delta t - R_{wl}[p_b]_\times\delta\theta,
$$
因此
$$
\frac{\partial e}{\partial\delta t}=I_3,\qquad
\frac{\partial e}{\partial\delta\theta}=-R_{wl}[p_b]_\times,
$$
即代码 `J.block<3,3>(0,3) = -(s.rot_*offset_R)*SKEW(q)`。残差超过 0.5 m 的点直接丢弃（外点抑制），累积 $HTH\mathrel{+}=w\,J^\top J,\ HTr\mathrel{+}=-w\,J^\top e$（注意对 $HTr$ 的符号，等价于 $J^\top(z-h)$），并乘 `icp_weight_`。点面+点到点共同构成 6×6 观测信息。

### 2.4.5 退化检测与可观测性投影

`eskf.cc:214-270` 对 $HTH$ 做尺度归一与特征分解，以剔除不可观测/弱可观方向：

1. **量纲归一**：平移块与旋转块量级差异大（$n$ 无量纲，$[q]_\times C$ 为长度量纲，$HTH$ 旋转块量纲为 $\mathrm m^2$）。分别取对角迹 $\tau_t=\mathrm{tr}(HTH_{pp})$、$\tau_r=\mathrm{tr}(HTH_{\theta\theta})$，令
   $$
   \rho=\sqrt{\tau_t/\tau_r},\qquad D=\mathrm{diag}(1,1,1,\rho,\rho,\rho),
   $$
   归一化信息阵 $HTH_{norm}=D\,HTH\,D$。
2. **特征阈值**：对 $HTH_{norm}$ 对称特征分解 $\sum_k\lambda_k u_k u_k^\top$，$\lambda_{max}=\max_k\lambda_k$，阈值 $\lambda_{th}=\lambda_{max}\cdot10^{-3}$（`degeneracy_threshold_ratio_`）。定义可观测投影算子：
   $$
   \mathcal O=\sum_{\lambda_k>\lambda_{th}} u_k u_k^\top.
   $$
   零空间方向（$\lambda_k\le\lambda_{th}$）对应长廊/平面场景下的滑移、高度、偏航退化。
3. **投影重建**：用 $\mathcal O$ 对 $HTH_{norm}$、$HTr$ 做正交投影并还原尺度：
   $$
   HTH_{\text{eff}}=D^{-1}\,\mathcal O\,HTH_{norm}\,\mathcal O\,D^{-1},\qquad
   HTr_{\text{eff}}=D^{-1}\,\mathcal O\,(D\,HTr).
   $$
   在 MAP 求解中相当于只沿可观测子空间更新，弱可观方向由先验协方差约束。
4. **协方差膨胀**：若存在 $\lambda_k\le\lambda_{th}$（`nullity>0`），在更新后对位姿 6×6 协方差块乘 $1.02$，避免过度自信。

### 2.4.6 Anderson 加速（可选）

`src/core/lio/anderson_acceleration.h` 对不动点迭代 $x_{k+1}=G(x_k)$（这里 $G(x)=x\boxplus$ 本次增量）做 Anderson 加速，维度 $D=12$，历史窗口 $m$（模板参数）。维护最近 $m$ 组差分（代码对应 `current_F_=G-current_u_`）：
$$
\Delta F_k=G_k-G_{k-1},\qquad
\Delta G_k=\Delta F_k + \text{前一 }\Delta F\ \text{（等价于 }G_k-G_{k-1}\text{）}.
$$
每步构造最小二乘问题
$$
\min_{\sum_i\alpha_i=1}\Big\|\sum_i\alpha_i F_i\Big\|_2^2,
$$
代码将其化为对列缩放后的正规方程 $M\theta=d$：
$$
M_{ij}=\tilde F_i^\top\tilde F_j,\quad
\tilde F_i=F_i/\|\tilde F_i\|_{2},\quad
\theta=M^{-1}\tilde F^\top F_k
\ (\text{CompleteOrthogonalDecomposition 求解}),
$$
然后
$$
u_{k+1}=G_k-\Delta G\,(\theta_i/\text{scale}_i),\qquad \text{scale}_i=\|\Delta F_i\|_2\ \text{（下限 }10^{-14}\text{）}.
$$
代码在更新循环中当 `use_aa` 开启时把迭代值转回起点切空间（`x=start.boxplus(aa.compute(x.boxminus(start)))`），并在 `iter==-1` 初始化。$\theta$ 求解使用列缩放与 COV，避免病态。原理与文献 [7] 一致。

## 2.5 点云预处理、IMU 初始与运动畸变补偿

实现位于 `src/core/lio/pointcloud_preprocess.*`、`imu_processing.hpp`。

### 2.5.1 预处理

- 支持传感器：`LidarType::{AVIA, VELO32, OUST64, ROBOSENSE}`（`laser_mapping.cc:100-136`）。机械雷达按线束/环号与水平角展平，Livox 按 `offset_time`/`line` 解析；
- 滤除 `blind` 盲区、高度 ROI（`roi.height_max/min`），按 `point_filter_num` 等间隔抽稀；
- 点时间按 `time_scale` 归一化为相对扫描起始时间差（`PointType::curvature`/`timestamp`），供去畸变与后续建图使用。

### 2.5.2 IMU 初始化

```cpp
// imu_processing.hpp:130-180（流程概述）
读取前 N 帧 IMU：累积 sum_acc/sum_gyr -> mean
if (mean_acc.norm() in (0.5, 1.5)) mean_acc *= 9.81;   // 单位 g
else if (mean_acc.norm() in (7, 12)) 直接使用;          // m/s^2
grav = -mean_acc; 或根据配置投影到 z 轴
离轴 bg 初始化 = mean_gyr
初始化 P：对角 1（位置/速度/旋转），bg 方差 1e-4；协方差以初始重力方向旋转
```

### 2.5.3 运动畸变补偿（FAST-LIO 风格，`imu_processing.hpp`）

对当前扫描覆盖的 IMU 段做**前向积分**：在 IMU 采样间以中点角速度/加速度调用 `kf_state_.Predict(dt, Q, omega_mid, acc_mid)` 得到扫描开始相对各 IMU 时刻的位姿 `Pose6D`（`imu_poses`）；随后对每个点按其相对扫描起点的时刻 $t_i$（offset）做**反向补偿**，将点移到扫描结束（或起点）位姿：

记扫描结束位姿为 $\hat T_{e}$，点时刻位姿 $\hat T_i$，扫描起点的世界系 $world$（或 body 系）。先由前向 ESKF 状态给出 $p_i,v_i,a_i$ 与 $\hat T_i$ 并预测结束位置：
$$
T_{ei}=p_i+v_i\Delta t+\tfrac12 a_i\Delta t^{2}-p_e,\qquad \Delta t=t_{end}-t_i,
$$
则把点 $p$（在 LiDAR 系）先转到 IMU 系 $p_{b}=R_{bl}p+t_{bl}$，再补偿到结束时刻：
$$
p_{comp}=R_{e}^\top\Big(R_i\,p_b+t_i+T_{ei}-t_e\Big)\ \ (\text{代码等价实现}).
$$
> 代码注释明确这是近似补偿（忽略旋转高阶项与加速度零偏，用前向积分终点构造修正量）；实际使用的逐点 Pose6D 插值见 `imu_processing.hpp` 中 `UndistortPcl`，并在 `laser_mapping.cc` 中保存 200 Hz 校正轨迹 `scan_imu_poses_`（`laser_mapping.cc:288-307`）。

## 2.6 iVox 增量地图

实现：`src/core/ivox3d/ivox3d.h`（三维，模板 `dim=3`，支持 `PointType` PHC 等）。

- **哈希键**：`floor(p/size)` 得整数体素坐标 `KeyType=Eigen::Vector3i`，用 `math::hash_vec<dim>` 组合哈希到 `unordered_map<key, list::iterator>`。
- **缓存结构**：`grids_cache_` 是 `std::list<std::pair<KeyType,NodeType>>`，按最近访问排序（LRU）；`capacity_`（默认 $10^6$）限制缓存体素个数，超出后淘汰队尾节点并删除对应哈希项（增量建图中用于限制内存）。
- **插入**：`AddPoints` 将点写入所属体素（可选 PHC 表示），对未命中体素新建节点 push_front；同样点/点云更新用并行遍历。
- **近邻查询**：`GetClosestPoint(pt, near_pts, max_num)` 先枚举 `NearbyType` 给出的邻域体素（`CENTER`/`NEARBY6`/`NEARBY18`/`NEARBY26`，对应中心 + 6/18/26 邻域，代码选项对应 `ivox_nearby_type` 0/6/18/26），把候选展平，按 `nth_element` 取最大 $k$ 个近邻；`GetKNNPoints` 类似。`GetClosestPoint` 的候选在体素点数不足时继续扩大网格。
- 地图外（远距离）的点不会建立体素；降采样后的地图点随 `scan_down_body_` 加入 iVox，供下一帧观测匹配；关键帧落盘保存 `Keyframe::GetCloud()`。

复杂度：$O(N_{pts})$ 插入期望，KNN 只搜索邻域体素，避免全图重建 kd-tree；对 Faster-LIO 的并行增量特性（`std::for_each(par_unseq)`）在点云配准里保留（`laser_mapping.cc:723`）。

## 2.7 关键参数（`fasterlio` 段，节选）

| 参数 | 作用 |
| --- | --- |
| `lidar_type` | 1 AVIA / 2 VELO32 / 3 OUST64 / 4 ROBOSENSE |
| `scan_line`, `point_filter_num`, `blind`, `time_scale` | 预处理线数/抽稀/盲区/时间缩放 |
| `gyr_cov`, `acc_cov`, `b_gyr_cov`, `b_acc_cov` | 过程噪声对角（对应 `SetGyrCov/SetAccCov/SetGyrBiasCov/SetAccBiasCov`，构成初始化 Q） |
| `extrinsic_T`, `extrinsic_R` | IMU-LiDAR 外参（`extrinsic_est_en` 预留在线估计开关；代码中构成 `offset_R_lidar_fixed_`/`offset_t_lidar_fixed_`） |
| `max_iteration`（默认 4） | ESKF 迭代最大次数 |
| `esti_plane_threshold` | 平面拟合内点阈值 |
| `plane_icp_weight`（默认 300）、`enable_icp_part`、`icp_weight`（代码内 `icp_weight_`） | 点面/点 ICP 观测信息权重与开关 |
| `use_aa` | 是否启用 Anderson 加速 |
| `filter_size_scan`、`filter_size_map`、`point_filter_num`、`skip_lidar_num` | 扫描/地图降采样、抽稀、跳帧 |
| `ivox_grid_resolution`、`ivox_nearby_type` | iVox 体素分辨率与近邻搜索邻域（0/6/18/26，代码中 `NearbyType::{CENTER,NEARBY6,NEARBY18,NEARBY26}`；未知值回退 `NEARBY18`） |
| `kf_dis_th`, `kf_angle_th` | 关键帧创建的距离/角度阈值（`laser_mapping.cc` 中关键帧判断） |
| `min_pts` | 有效点云最小点数过滤 |

## 2.8 参考文献（本章）

- [1] Bai C, Guo T, Chen Y, Wang Z, Zhang F. *Faster-LIO: Lightweight Tightly Coupled LiDAR-Inertial Odometry using Parallel Sparse Incremental Voxels*. IEEE RA-L, 7(2), 2022.
- [2] Xu W, Cai Y, He D, Lin J, Zhang F. *FAST-LIO2: Fast Direct LiDAR-Inertial Odometry*. IEEE T-RO, 38(4), 2022.
- [3] Solà J. *Quaternion kinematics for the error-state Kalman filter*. arXiv:1711.02508, 2017.
- [4] Barfoot T D. *State Estimation for Robotics*. Cambridge University Press, 2017.
- [5] Kalman R E. *A New Approach to Linear Filtering and Prediction Problems*. J. Basic Eng., 1960.
- [6] Grisetti G, Stachniss C, Burgard W. *Nonlinear Constraint Network Optimization for Efficient Map Learning*. IEEE T-ITS, 2009（IEKF/迭代更新背景）。
- [7] Walker H F, Ni P. *Anderson Acceleration for Fixed-Point Iterations*. SIAM J. Numer. Anal., 49(4), 2011.
- [8] Ye H, Chen Y, Liu M. *Tightly Coupled 3D Lidar Inertial Odometry and Mapping*（LO/IOS 预处理与运动补偿参考）, ICRA 2019.
