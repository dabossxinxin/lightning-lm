# 6. 3DGS 稠密重建：NDT 锚定、光栅化、损失与 PlanarAtlas 混合表示

对应源码：`src/core/gs3d/`（`gs_mapping.*`、`gaussian.*`、`ndt_anchor.*`、`ndt_transform.cu`、`planar_atlas.*`、`planar_atlas_kernel.cu`、`lidar_cam_sync.*`、`depth_completer.*`、`loss_utils.h`、`rasterizer/`）以及 `design/*.md`。该模块在标准 3D Gaussian Splatting（Kerbl et al., 2023）之上引入：激光地图 NDT 锚定初始化、5 cm 全局地图硬遮挡深度、PromptDA 深度补全、动态/天空屏蔽、RaDe-GS 深度与 2DGS 型畸变正则、Mip-Splatting 抗走样、可选 PlanarAtlas 可微平面贴图混合渲染。

## 6.1 模块职责与离线重建调用链

`GSMapping`（`gs_mapping.h/cc`）负责：

1. `Init(yaml)`：读取 `gs3d` 配置与相机模型（`camera.h`：Pinhole/RadTan、KB4 鱼眼（Kannala–Brandt））、初始化 `Torch` 推理线程/设备、`LidarCamSync`、可选 `PlanarAtlas` 引擎；
2. 离线建图（本仓库当前主要流程，`offline_ndt_mode=true`）：`BuildOfflineFromNDT(global_cloud, all_kfs, save_dir)`；
3. 在线建图模式：图像、LIO 位姿、去畸变扫描经 `LidarCamSync` 同步成 `GSFrame`（`src/common/image_frame.h`），异步队列缓存，离线优化/建图后 `saveMap` 导出。

`GSMapping::BuildOfflineFromNDT`（`gs_mapping.cc:640-1410`）流程：

```
BuildOfflineFromNDT(global_cloud, all_kfs, save_dir)
 ① 外部位姿/关键帧 + 图像帧（LidarCamSync::MakeExternalFrame）构造 views（相机内外参、图像、sky/dyn mask）
 ② NDTAnchorMap::BuildFromGlobalCloud(global_cloud, cam_positions)
      0.5m 体素 EVD → Planar/Linear/Volumetric 分类 + 轨迹走廊清理
 ③ 视锥裁剪 + RenderViewsOcclusionAndDepth(views)
      5cm global_map_depth、Planar 硬遮挡 planar_depth、融合 fused_depth
 ④ PromptDA-Large / SPNet 深度补全（DepthCompleter）
      输入 5cm map_depth → promptda_map；鲁棒米制对齐 → dense 监督深度
 ⑤ SpawnInitialGaussians(ndt_map, views, ...)
      Planar 体素：按视角图像梯度自适应采样 + 射线-平面求交生成扁平子高斯
      Linear/Volumetric：体素内点云降采样/遮挡可见性检查 → 各向同性小高斯
      FreeCompletion：PromptDA 盲区补全点 → parent_ndt_idx=-1 的自由高斯
      可选 skybox dome（parent_ndt_idx=-2）
 ⑥ 构建 GaussianModel（sh_degree=3）与 PlanarAtlas（可选 use_planar_atlas）
      initializeFromNDT：写入 xyz/features/scaling/rotation/opacity/parent_ndt_idx
      PlanarAtlas::BuildFromNDT：BFS 合并共面 Planar 体素 → 超级平面 + 图集打包 + 初始化
 ⑦ optimizeOfflineNDT(dataset, pc, ...)
      多视图随机梯度训练 + 自适应视点重要性采样
      + 相机外参/时间偏移/逐帧位姿/曝光/双边网格联合优化
      + 周期 ADC（densifyAndPruneNDT）与 compute3DFilter
      + 周期 SubPSNR 评估 → training_curve.csv
 ⑧ pc->saveMap(save_dir) → point_cloud.ply (+ planar_atlas/)
    evaluate / 可视拼图 / tour.mp4（可选）
```

## 6.2 高斯基元参数化与球谐颜色

标准 3DGS 基元集合 $\{\mathcal G_i\}_{i=1}^N$，每个高斯由参数
$$
\mathcal G_i=(\mu_i\in\mathbb R^3,\; s_i\in\mathbb R^3,\; q_i\in\mathbb R^4,\; o_i\in\mathbb R,\; \{c_{i,lm}\})
$$
定义：

- 位置 $\mu_i$（世界系）；尺度采用对数参数 $\tilde s_i$，实际 $s_i=\exp(\tilde s_i)$；
- 旋转四元数 $q_i$（$w,x,y,z$ 单位化），旋转矩阵 $R(q)$；
- 不透明度 logit $\tilde o_i$，实际 $o_i=\sigma(\tilde o_i)=1/(1+e^{-\tilde o_i})$；
- 颜色的 SH 系数 `features_dc`（1×3）与 `features_rest`（15×3），$L=3$ 共 16 阶基函数。

三维协方差（`computeCov3D`，`forward.cu`）：
$$
\Sigma_i=R(q_i)\,\mathrm{diag}(s_i^2)\,R(q_i)^\top\in\mathbb R^{3\times3}.
$$

**球谐颜色**（`computeColorFromSH`，`gaussian.cpp`）：对世界系视线方向单位向量 $\mathbf d=\widehat{(\mu_i-p_{cam})}$（注：标准 3DGS 用从相机指向高斯的单位方向），颜色为
$$
\mathbf c_i(\mathbf d)=\sum_{l=0}^{L}\sum_{m=-l}^{l} c_{i,lm}Y_{lm}(\mathbf d),
$$
其中 $c_{i,0m}$ 存于 `features_dc`，其余存于 `features_rest`；实球谐基 $Y_{lm}$ 在 `gaussian.cpp` 中按标准常数表展开到 3 阶（与 3DGS 官方实现一致）：
$$
Y_0^0=\sqrt{\tfrac1{4\pi}},\quad
Y_{1}^{-1}=\sqrt{\tfrac3{4\pi}}y,\ Y_{1}^{0}=\sqrt{\tfrac3{4\pi}}z,\ Y_{1}^{1}=\sqrt{\tfrac3{4\pi}}x,
$$
$$
Y_{2}^{-2}=\sqrt{\tfrac{15}{4\pi}}xy,\quad
Y_{2}^{-1}=\sqrt{\tfrac{15}{4\pi}}yz,\quad
Y_{2}^{0}=\sqrt{\tfrac5{16\pi}}(2z^2-x^2-y^2),\quad
Y_{2}^{1}=\sqrt{\tfrac{15}{4\pi}}xz,\quad
Y_{2}^{2}=\frac12\sqrt{\tfrac{15}{4\pi}}(x^2-y^2),
$$
及 $l=3$ 对应的 7 项多项式。其余参数梯度由自动微分/自写 CUDA 反向核传播（§6.4）。

## 6.3 EWA 投影、2D 协方差与 alpha 合成

### 6.3.1 线性化投影（EWA，Zwicker 2002；3DGS Eq. 29）

世界点经相机世界到相机变换（$R_{wc},t_{wc}$）：
$$
\mu_c=R_{wc}\mu_i+t_{wc}=(X,Y,Z)^\top,\qquad
\Sigma_c=R_{wc}\Sigma_iR_{wc}^\top .
$$
透视投影 $\pi(\mu_c)=\big(f_x X/Z+c_x,\ f_y Y/Z+c_y\big)$ 在均值处的 Jacobian（2×3）：
$$
J_\pi=\frac{\partial \pi}{\partial \mu_c}=
\begin{bmatrix}
f_x/Z & 0 & -f_x X/Z^2\\
0 & f_y/Z & -f_y Y/Z^2
\end{bmatrix}.
$$
三维高斯投影到图像近似为
$$
\Sigma_{2d}=J_\pi\,\Sigma_c\,J_\pi^\top\in\mathbb R^{2\times2}.
$$
实现细节（`computeCov2D`，`forward.cu`）为数值稳定对近远裁剪：
- 先把 $X$ 夹到 $[-\lim_x t,\lim_x t]$、$\lim_x=1.3\tan(fov_x/2)\,t$（$t=Z$），相机变换 $W$ 视具体 NDC 约定在 `W` 中修正符号，然后 $T=W J_\pi$、$\Sigma_{2d}=T\Sigma_{3d}T^\top$；
- 对屏幕协方差加低通项 $\Sigma_{2d}\leftarrow\Sigma_{2d}+\varepsilon I_2,\ \varepsilon=0.3$ px²，再求逆为二次曲线参数：
  $$
  \Sigma_{2d}^{-1}=\frac{1}{ac-b^2}\begin{bmatrix}c&-b\\-b&a\end{bmatrix},
  \qquad
  \text{conic}=(a',b',c')
  $$
  像素距离 $d=(x-x_i,y-y_i)$ 上的权重 $\rho(d)=\exp\big(-\tfrac12(c'_x d_x^2+2 b'_x d_y+c'_z d_y^2)\big)$。

**Mip-Splatting 滤波**（`use_mip_filter`，默认开，`forward.cu:88-125`）：为避免远距离点变成小于 1 像素的混叠，代码用 $\Sigma_{\text{blur}}=\Sigma_{2d}+0.3I$ 定义 `det_orig/det_blur`，并把 2D opacity 补偿为
$$
o'_i = o_i\cdot\sqrt{\frac{\det\Sigma_{2d}}{\det\Sigma_{\text{blur}}}},
$$
即 `mip_comp` 乘到不透明度（`gaussian.cpp` 预处理阶段）。面积被滤波放大 $r=\det\Sigma_{\text{blur}}/\det\Sigma_{2d}$ 倍，按 2D 投影面积归一化保持覆盖能量（$\sqrt{\cdot}$ 为高斯积分缩放近似，与 Mip-Splatting 源码一致）。

**3D 平滑滤波**（`compute3DFilter` / `getScalingAndOpacityWith3DFilter`，`gaussian.cpp:298-370`）：对每个高斯 $\mu_i$，遍历所有相机计算其在像平面的最大采样率
$$
\mathrm{rate}_i=\max_{c,\ z_i^c>0.2}\frac{\tfrac12(f_{x,c}+f_{y,c})}{z_i^c},
\qquad
f_i=\mathrm{clamp}\Big(\frac{\texttt{mip\_3d\_filter\_scale}}{\mathrm{rate}_i},\ 0,\ 0.04\text{ m}\Big)
$$
（`mip_3d_filter_scale=0.15`，天空穹顶 `parent=-2` 设 $f_i=0$）。预渲染时
$$
s'_{i,k}=\sqrt{s_{i,k}^2+f_{i,\text{axis}}^2},\qquad
o'_i=o_i\prod_{k=1}^{3}\frac{s_{i,k}}{s'_{i,k}},
$$
且**锚定 Planar 高斯的法向（第三轴）不加 $f_i$**（保持面片厚度），其余各轴加同样的 3D 低通滤波器，从而兼顾抗走样与薄平面几何。filter 在每次 ADC/相机位姿更新后重算。

### 6.3.2 前向光栅化与 alpha 混合

渲染采用 tile-based（16×16）深度排序 + 径向采样（`forward.cu::renderCUDA`；`gaussian.cpp` 预排序与 bin）。对像素 $x$，按深度从前到后遍历高斯：
$$
\alpha_i(x)=\min\!\big(0.99,\ o'_i\,\exp(-\tfrac12 d_i^\top\Sigma_{2d,i}^{-1}d_i)\big),\qquad
\alpha_i<\frac1{255}\text{ 跳过},
$$
$$
T_0=1,\qquad T_i=\prod_{j<i}(1-\alpha_j(x)),\qquad
\mathbf C(x)=\sum_{i=1}^{N}\alpha_i(x)T_i(x)\,\mathbf c_i + T_N \mathbf C_{bg}.
$$
若 $T_i(1-\alpha_i)<10^{-4}$ 则终止（天空/不透明表面）。后向排序使 $T$ 的截断误差有界，且 $\partial T_i/\partial\alpha_j=-T_{i-1}$（$j<i$）。

**深度**（RaDe-GS）：每个参与混合的高斯还贡献该像素射线与该高斯的近似深度：
- `backward.cu` 由局部二次曲线梯度反算射线-椭球修正量，渲染时
  $$
  z_g=\max\Big(0.05,\ \text{collected\_depth}[i]+\mathrm{clamp}(-(\partial d_x\,d_x+\partial d_y\,d_y),-g_z,g_z)\Big)
  $$
  （代码 `dg = collected_depth_grad`，`dz = fmin(fmax(-(dg.x*d.x+dg.y*d.y), -dg.z), dg.z)`）。
- 训练时输出期望深度：
  $$
  \hat D_{exp}(x)=\frac{\sum_i w_i z_{g,i}}{\sum_i w_i}=\frac{\sum_i w_i z_{g,i}}{1-T_N},\qquad w_i=\alpha_i T_i;
  $$
- 推理/评测时输出 RaDe-GS **中值深度**：累乘到第一个满足 $T_i<0.5$ 的高斯时取 $z_{g,i}$（代码 `if (!has_median && test_T < 0.5f) depth_median = z_g`），以贴合表面、避免半透明雾化。

## 6.4 反向传播推导（关键梯度）

设单像素或 tile 像素颜色 $\mathbf C$、不透明度（累计 $T_N$），损失 $L$。记 $w_i=\alpha_i T_i$、$T_i=\prod_{j<i}(1-\alpha_j)$。对参数 $\theta$（位置/协方差/颜色/不透明度）的梯度由链式法则：

1. 颜色：$\dfrac{\partial L}{\partial \mathbf c_i}=T_i\alpha_i\dfrac{\partial L}{\partial \mathbf C}$（在非背景处）。
2. 不透明度：混合递推 $\partial C/\partial\alpha_i=T_i\big(\mathbf c_i-\sum_{j>i}\frac{w_j}{1-\alpha_i}\mathbf c_j\big)$，即
   $$
   \frac{\partial L}{\partial\alpha_i}=T_i\Big(\mathbf g_i^\top\mathbf c_i-\sum_{j>i}\frac{T_j}{T_i(1-\alpha_i)}\alpha_j\,\mathbf g_j^\top\mathbf c_j\Big)
   $$
   （标准 3DGS 反向式，代码 `backward.cu` 用累积 `accum_rec` 实现线性复杂度）。
3. 2D 均值/协方差：$\alpha_i$ 对 $d=(x-\mu_{2d,i})$ 与 $\Sigma_{2d,i}^{-1}$ 可微，
   $$
   \frac{\partial \alpha_i}{\partial \mu_{2d,i}}=\alpha_i\,\Sigma_{2d,i}^{-1}d,\qquad
   \frac{\partial \alpha_i}{\partial \Sigma_{2d,i}^{-1}}=-\frac12\alpha_i\,d d^\top ,
   $$
   再由 $\Sigma_{2d}=T\Sigma_{3d}T^\top$ 的矩阵求导传播到 $\Sigma_{3d}$（`computeCov3D` 反向解析实现）；由 $\Sigma_{3d}=R S S^\top R^\top$ 得
   $$
   \frac{\partial L}{\partial S_k}=2\,\mathrm{diag}\big(\frac{\partial L}{\partial\Sigma_{3d}}S_k\big)_k,\quad
   \frac{\partial L}{\partial R}=\frac{\partial L}{\partial\Sigma_{3d}}\cdot 2 R S S^\top,
   $$
   $R$ 再映射到四元数 $q$（`backward.cu` 中显式实现 3D covariance backward）。
4. EWA 雅可比：$J_\pi$ 与 $\Sigma_{2d}$ 的反向传播到 $\mu_c$、$\Sigma_c$；位置 $\mu$ 还收到投影项 $\partial \mu_{2d}/\partial \mu_c$。
5. 深度/畸变/自由空间反向核：对 $z_g$ 的梯度再经上述投影与 2D 高斯梯度链传播。

## 6.5 深度、畸变与自由空间损失（完整推导）

### 6.5.1 深度监督（双层级 Tier-1/Tier-2，`gaussian.cpp:2325-2375`）

- **Tier-1（LiDAR / Planar 硬遮挡精确深度，Log-Depth + Huber）**：
  $$
  L_{lidar}=\frac{1}{|\mathcal M_L|}\sum_{u\in\mathcal M_L}\Big[0.65\,|\ln \hat D_u-\ln d^{L}_u|+0.35\,\mathrm{Huber}\big(\hat D_u-d^{L}_u;\delta=0.25\big)\Big],
  $$
  注意代码中 log 项无额外系数，Huber 项按 $|diff|<0.25$ 为 $0.5\,diff^2$、否则 $0.25(|diff|-0.125)$ 的标准形式，`tier1_elem = 0.65*log_diff + 0.35*huber_elem`，二者加权平均而非各自乘 0.5。有效掩码：$\hat D\in(0.1,120)$、$d^L\in(0.3,55)$，且排除天空/动态像素。权重随时间衰减
  $$
  \lambda_{lidar}(t)=\lambda_{lidar}^{init}(1-0.4\,t),\quad \lambda_{lidar}^{init}=0.08,
  $$
  其中 $t\in[0,1]$ 为训练进度。
- **Tier-2（PromptDA 稠密先验，仅在无 LiDAR 的像素）**：
  $$
  L_{pda}=\frac{1}{|\mathcal M_P|}\sum_{u\in\mathcal M_P}\big|\ln \hat D_u-\ln d^{PDA}_u\big|,
  $$
  ```
  pda_mask = lidar_depth <= 0.05 & gt_depth in (0.3,45) & rendered_depth in (0.1,120) & ~sky & ~dynamic
  lambda_pda = lambda_depth_init (t<0.6) or 0.35*lambda_depth_init (t>=0.6)
  ```
- 当无 Tier-1 时走单层 Huber：$\lambda_{depth}(t)=\lambda_{depth}^{init}$（$t<0.6$）或 $0.25\lambda_{depth}^{init}$，$0=\lambda_{depth}^{init}=0.015$。

### 6.5.2 深度畸变损失（2DGS/Mip-NeRF 360 思想的 3DGS 版本）

对同一像素沿射线有 $N$ 个按深度升序的样本 $z_i$，权重 $w_i=\alpha_i T_i$（$\sum_i w_i=1-T_N$）。定义归一化深度
$$
m_i=\frac{z_i}{1+z_i}\in[0,1),
$$
代码在线累积：
$$
\text{dist\_acc}\mathrel{+}=2w_i\,(m_i A_{i-1}-B_{i-1}),\qquad
A_{i}\mathrel{+}=w_i,\quad B_i\mathrel{+}=w_i m_i .
$$
其中 $A_{i-1}=\sum_{j<i}w_j=1-T_i$、$B_{i-1}=\sum_{j<i}w_jm_j$。求和得
$$
\text{dist}=\sum_i 2w_i\Big(m_i\sum_{j<i}w_j-\sum_{j<i}w_jm_j\Big)
=\sum_{i}\sum_{j<i}2w_iw_j(m_i-m_j)
=\sum_{i,j}w_iw_j|m_i-m_j|,
$$
最后一步利用 $i>j$ 时 $m_i\ge m_j$（深度排序单调）且有序对 $(i,j)$ 与 $(j,i)$ 两两成对合并。此即
$$
\boxed{L_{dist}=\sum_{i,j}w_iw_j\big|m_i-m_j\big|}
$$
的精确在线 O($N$) 计算；代码再取有效前景像素平均乘 $\lambda_{distortion}\cdot\mathrm{clamp}(t/0.15,0.25,1)$，$\lambda_{distortion}^{init}=0.005$。作用是压缩多层浮动雾状高斯、使权重集中到单个表面。标准 2DGS/Mip-NeRF 360 畸变用 ray distance $z_i$，此处用有界单调映射 $z/(1+z)$ 将远处深度差异压缩到 $[0,1)$，防止远端主导。

### 6.5.3 激光自由空间约束（Free-space carving）

LiDAR 深度 $d^{lid}_u$ 经光栅化/地图得到 5 cm 表面深度；定义截断深度
$$
d^{cut}_u=d^{lid}_u-\text{margin},\qquad \text{margin}=\text{freespace\_margin}=0.25\text{ m}.
$$
在光栅化中对每个贡献像素累加位于表面之前的权重：
$$
F_u=\sum_{i:\,z_{g,i}<d^{cut}_u} w_i,
$$
（代码 `fs_occ += weight`，当 `z_g < d_cut`）。然后
$$
L_{fs}=\frac{1}{|\mathcal V|}\sum_{u\in\mathcal V}F_u\ ,
$$
仅在 `views >= warmup_views` 后启用，$\lambda_{freespace}=0.05$ 且仅在有效截断掩码 $\mathcal V$ 上平均。其导数推动表面之前所有高斯的 $\alpha_i\to0$（通过 $w_i$），是“LiDAR 光线穿过的空间不应有漂浮物”的直接可微表达；与 NDT 锚定/增密配合消除 floaters。

## 6.6 综合损失函数与训练调度

单批（batch_size=2）多视图损失（`gaussian.cpp:2290-2555`）：

$$
L= L_{rgb}+L_{sky}+L_{depth}+L_{dist}+L_{fs}+L_{reg},
$$

其中（记 $\lambda_{ssim}=\text{lambda\_dssim}=0.2$）：

1. **前景 RGB（边缘加权 L1 + Fused-SSIM + 梯度一致）**：
   $$
   L_{grad}=\frac12\Big(\mathbb E|\Delta_x\hat I-\Delta_x I^{gt}|+\mathbb E|\Delta_y\hat I-\Delta_y I^{gt}|\Big),
   $$
   $$
   W=\frac{1+\beta_E\min(\frac{\|\nabla I^{gt}\|}{0.16},1)}{\mathbb E\big[1+\beta_E\min(\frac{\|\nabla I^{gt}\|}{0.16},1)\big]},\quad \beta_E=0.8,
   $$
   $$
   L_{rgb}=(1-\lambda_{ssim})\,\mathbb E\big[W\,|\hat I-I^{gt}|\big]
   +\lambda_{ssim}\big(1-\mathrm{SSIM}_{fused}(\hat I,I^{gt})\big)
   +k_{\Lambda grad}\cdot L_{grad},\quad k_{\Lambda grad}=0.05.
   $$
   `fused_ssim` 为 CUDA 融合 11×11 高斯窗 SSIM（`fused-ssim/ssim.cu`），$C_1=0.01^2,C_2=0.03^2$。天空/动态像素在计算 SSIM 前用 GT 替换预测值（`rgb_pred = where(valid, rendered, gt)`），防止掩码边界形成人工暗边。
2. **天空约束**（`mask_sky` 时）：在腐蚀后的纯天空区域 $\mathcal S$（天空且非动态，并 eroded 2 px）
   $$
   L_{sky}=(1-\lambda_{ssim})\frac{\sum_{u\in\mathcal S}|\mathbf C(u)|}{3N_{pix}}
   +\lambda_{sky}^{empty}\frac{\sum_{u\in\mathcal S}(1-T_N(u))}{N_{pix}},
   $$
   $||$ 逐通道求和、$\lambda_{sky}^{empty}=0.05$，第一项拉黑天空漂浮颜色、第二项直接压缩天空射线透射前的高斯 opacity。
3. **深度**：§6.5.1。
4. **畸变**：§6.5.2。
5. **自由空间**：§6.5.3。
6. **正则**：
   - **锚定平面薄度/法向对齐**（对 `is_planar` 高斯、每 epoch 第一 batch 计）：
     $$
     L_{flat}=\frac{\lambda_{flat}^{raw}}{|\mathcal P|}\sum_{i\in\mathcal P}\Big[\mathrm{ReLU}(s_{i,z}-0.008)+0.5\big(q_{i,y}^2+q_{i,z}^2\big)\Big],
     $$
     $\lambda_{flat}^{raw}=0.012$，$q_{i}$ 为该高斯局部旋转四元数（z 轴为平面法向，故 $q_x$ 允许绕法向旋转，$q_{y,z}\approx0$ 表示法向对齐到锚定平面法向）。代码乘 `batch_size` 使 batch 大小无关。
   - **SH 高阶 L2**：$L_{SH}=\lambda_{sh}\frac{1}{|\text{rest}|}\sum c_{rest}^2$，$\lambda_{sh}=0.002$（仅 DC 以外的 15 阶，约束视角相关颜色不过拟合）。
   - **自由高斯不透明度稀疏**：$L_{free}=\lambda_{free,o}\overline{o_{i:\text{parent}=-1}}$，$\lambda_{free,o}=0.0005$，让盲区补全高斯在证据不足时自动透明。
   - **PlanarAtlas** 正则：`planar_atlas_floater_reg`（纹理图集上的“无锚点不透明度/颜色能量”代理）、`planar_atlas_alpha_bin_weight`（alpha 二值化）、TV（沿图集空间梯度，`planar_atlas_tv_weight=0.008`），由 `PlanarAtlas` 内部损失与显式 proximal Laplacian 施加。
   - 可选 `lambda_erank`、尺度/法向正则细节见 `gaussian.cpp`。

### 6.6.1 训练调度

- `offline_total_iters=5000` 与总渲染视角预算 `offline_max_total_iters=150000`；`offline_min_passes_per_view=55` 保证每个相机至少被访问 55 次（自动计算所需总 view passes，与帧数解耦）。
- 多视图随机采样：每步批量 `offline_batch_size=2` 视角；按 XY 空间块（`offline_spatial_block_size=35 m`）组织视角以共享梯度一致性；`offline_hard_view_ratio=0.25` 以离群/高损失/训练梯度在线重要性抽样困难视角；每 epoch 统计每相机 EMA loss 计算采样权重。自动曝光/双边网格只在 `apply_exposure`/`use_bilateral_grid` 时启用。
- **学习率**：`position_lr=1.6e-4`，`feature_lr=5e-3`，`opacity_lr=0.05`，`scaling_lr=5e-3`，`rotation_lr=1e-3`，ADC 后 opacity 重置为接近 0 的值（0.01）；SH DC 单独 0.0025 lr，位置随训练指数衰减至 1e-6；`lr_scale` 按目标 view passes 调整。
- **联合相机标定**（`refine_extrinsic`/`refine_cam_poses`）：固定 NDT 地图坐标，在训练中联合优化全局 6DoF 相机-IMU 外参微扰 $\delta\xi_{ic}\in\mathbb R^6$、图像时间偏移 $\Delta t\in\mathbb R$、每帧相机位姿微扰 $\delta\xi_k\in\mathbb R^6$（Adam 学习率 `extrinsic_lr=5e-4`、`cam_pose_lr=2.5e-4`），把 3DGS 光度/深度损失梯度反传到位姿/外参。这利用了 LiDAR 地图的锁定几何，使视觉光度一致性反过来精化外参与位姿（Gaussian-LIC 系列思想）。
- **每帧曝光**：`apply_exposure=true` 学习每帧 4×3 仿射曝光矩阵；`use_bilateral_grid=true` 用 3D 双边网格（$12\times$ 空间×强度维，`bilagrid_*`）做局部色调映射，TV/时域/identity 正则。

### 6.6.2 评估

`evaluateVisualQuality` 每隔若干迭代/保存前，对测试视角渲染并与 GT 计算 **SubPSNR**（`loss_utils.h:79`）：
$$
\mathrm{PSNR}=20\log_{10}\frac{1}{\sqrt{\mathrm{MSE}}},\qquad \mathrm{MSE}=\frac1{3HW}\sum_{c,u}(\hat I-I^{gt})^2,
$$
写入 `training_curve.csv`；`save_render_images` 输出渲染与 GT 拼图。

## 6.7 NDT 锚定：0.5 m 体素 EVD 与视锥硬遮挡

`NDTAnchorMap`（`ndt_anchor.h`、`ndt_anchor.cc`、`ndt_transform.cu`）是离线 3DGS 的结构骨架，几何来自全局 LiDAR 点云而非 SfM。

### 6.7.1 体素化与 PCA/EVD 分类（`BuildFromGlobalCloud`, `ndt_anchor.cc:124-339`）

体素大小 `ndt_voxel_size=0.5 m`；把 `global_cloud` 按键 $k=\lfloor p/0.5\rfloor$ 分配，累积体素统计均值和协方差（单趟/后续合并公式同第 3 章）：
$$
\mu_v=\frac1{n_v}\sum_{p_i\in v}p_i,\qquad
C_v=\frac1{n_v-1}\sum_{p_i\in v}(p_i-\mu_v)(p_i-\mu_v)^\top .
$$
对 $C_v$ 对称特征分解 $\lambda_1\ge\lambda_2\ge\lambda_3$（对应标准差 $s_i=\sqrt{\lambda_i}$，单位特征向量 $e_1,e_2,e_3$，$e_3$ 为最小方差方向）。`NDTAnchorOptions` 默认阈值（`ndt_anchor.h:98-107`）与 `ndt_anchor.cc:237-258` 的分类公式：

- **Planar（面片）**：点数 $n_v\ge \text{min\_pts\_planar}=6$，且
  $$
  P=\frac{s_2-s_3}{s_1}\ge 0.35,\qquad
  \frac{s_3}{s_2}<0.35,\qquad
  s_3<0.06\text{ m},
  $$
  则 $n=e_3$ 为平面法向，法向允许厚度界
  $$
  \text{normal\_bound}_v=\mathrm{clamp}\big(2s_3,\ 0.015,\ 0.04\big)\ \text{m}.
  $$
- **Linear（线/杆）**：不满足 Planar，且 $n_v\ge\text{min\_pts\_linear}$，
  $$
  L=\frac{s_1-s_2}{s_1}\ge 0.55,\qquad s_2<0.08\text{ m},
  $$
  主轴为 $e_1$，`normal_bound=clamp(2*s2, 0.015, 0.12)`（如树干、电线杆、路灯）；
- **Volumetric（体/杂波）**：其余体素，`normal_bound=0.55*voxel_size=0.275 m`，保留点云分布（树冠、灌木等）；
- 点数不足的体素回退 Volumetric，协方差直接置 $0.0025 I_3$（`ndt_anchor.cc:256-262`）；
- Planar 锚点还保存平面切平面内点 2D 凸包 `planar_hull`（带 `planar_patch_margin` 外扩），消除 0.5 m 矩形边界锯齿；
- **轨迹走廊清理**（`ndt_ego_clear_radius=0.45 m` 水平，`ego_clear_z_min=-0.25 m`、`ego_clear_z_max=0.70 m` 相对相机高度）：对靠近相机轨迹（2D 空间哈希加速，cell 1 m）的体素，删除/标记自车与动态残影的锚点/点，避免把车体自身表面当作静态结构锚定；这是与第 3 章离线自由空间滤除互补的第二道保护。

代码还保存每个锚点的 `anchor_type`（0=Planar、1=Linear、2=Volumetric）、质心 $\mu_v$、法向 $n_v$、平面基 $t_1,t_2$、体素包围盒、法向界、可观测视点数等（`anchor_type_` 张量同步到高斯用于 ADC 保护与损失掩码）。

### 6.7.2 5 cm 全局地图深度与 Planar 硬遮挡（`RenderViewsOcclusionAndDepth`, `ndt_anchor.cc:340-640`）

对每个训练视角（相机 $T_{wc}$、内参 $f_x,f_y,c_x,c_y$）：

1. **5 cm 全局地图深度图**：把全局点云投影到相机像平面，按像素 $2.5$ 像素窗口/体素 0.05 m 栅格化，取最近深度 $\min$，得 `map_depth`（5cm 分辨率），用于给 PromptDA 提供低噪声提示深度；
2. **Planar 硬遮挡解析深度**：对每个高置信 Planar 锚点 $(\mu,n)$，记相机系平面点 $m_c=R_{wc}^\top(\mu-t_{wc})$、法向 $n_c=R_{wc}^\top n$，平面方程 $n_c^\top(x-m_c)=0$。对像素方向归一化射线 $x=t r$（相机原点出发），求交参数
   $$
   t_{hit}=\frac{n_c^\top m_c}{n_c^\top r}\quad(n_c^\top r<0),
   $$
   与体素在图像中的投影范围比较，逐像素取最近有效平面深度 `planar_depth`（含法向尺度置信与边界收缩）；
3. **遮挡校验与融合**：
   - 对 `map_depth` 与 `planar_depth`，若 $|d_{map}-d_{plane}|>\text{ndt\_occ\_depth\_tol}=0.20\text{ m}$ 则平面/地图冲突，优先用 Planar 解析面（因为平面是鲁棒拟合, 不易被悬空点污染）；
   - 得到 `fused_depth`：近景/高置信 Planar 取平面解析深度，其余取 5cm map 点云深度；
   - 对每个视角的 LiDAR 深度做严格遮挡可见性过滤（后面 spawn 阶段），并可选 `ndt_completion_mv_check` 多视角一致性检查：同一点投影到多个训练视角深度图应一致，否则丢弃。
4. 这些深度图用于 ① PromptDA 提示、② 训练时 Tier-1 深度监督、③ 自由空间截断切面 `freespace_cut_depth`。

### 6.7.3 自适应锚定子高斯初始化（`SpawnInitialGaussians`, `ndt_anchor.cc`）

对每个 Planar 锚点，从可见该体素的训练视角中给出初始面片子高斯：

- **图像梯度自适应采样**（`ndt_anchor.cc:1100-1166`）：体素投影到各视角的像素集合 `anchor_pixels[aid]`（由 Planar 硬遮挡光栅化得到），按图像梯度幅值 $g=\|\nabla I\|$ 分档：
  - 粗档步长 `ndt_planar_coarse_stride=8` px，细档 `ndt_planar_fine_stride=3` px，判据 $g\ge \text{ndt\_grad\_threshold}=22$ 用细档，否则粗档，仅当像素坐标是相应步长的整数倍时保留；
  - 每体素最多 `ndt_max_gs_per_planar=64` 个，超出时均匀下采样；若一个都没命中（体素太远），取质心像素兜底；
  - 对每个选中像素，取 Planar 解析深度 $d$ 得相机点 $p_c=((x-c_x)d/f_x,(y-c_y)d/f_y,d)$，反投影到世界系并**投影回父平面**：
    $$
    p_w\leftarrow \mu_v+R_v\,\big(t_1,t_2,0\big)R_v^\top(p_w-\mu_v),
    $$
    即严格置于平面切平面内（局部法向坐标 $w=0$）；颜色由该视角图像双线性采样；
  - 切向尺度按像素足迹和入射角补偿（避免近景低视角地面透视压缩黑缝）：
    $$
    \cos_{inc}=\mathrm{clamp}\big(|n^\top \hat d_{cam}|,\ 0.25,\ 1\big),\quad
    \mathrm{boost}=\min\big(\cos_{inc}^{-1/2},2\big),
    $$
    $$
    s_{tan}=\mathrm{clamp}\Big(\frac{1.05\cdot \text{stride}\cdot d}{f}\cdot \mathrm{boost},\ 0.010,\ 0.22\Big),\qquad
    s_{nor}=\mathrm{clamp}\big(0.08\,s_{tan},\ 0.001,\ 0.004\big),
    $$
    $f=(f_x+f_y)/2$；最终尺度 $(s_{tan},s_{tan},s_{nor})$（切向各向同性圆盘、法向极薄），初始 opacity 0.70。法向最薄 4 mm，后续正则 `ReLU(s_z−0.008)` 进一步约束厚度；ADC 中 Planar 只在切向分裂、不做法向抖动与法向缩小外的操作。
- **Linear / Volumetric 锚点**（`ndt_anchor.cc:1190-1285`）：从体素内所有原始点（或截断至 `max_pts_per_volumetric=24` 的均匀抽样子集）选代表性点，并在训练视角中选最佳可见视图 `best_vi`：投影有效、未被更近的 LiDAR/Planar 深度遮挡（遮挡容差 `occ_depth_tol`）、尽量不被 sky/dynamic 掩码遮挡，再用该视图回投颜色。尺度
  $$
  s=\mathrm{clamp}\Big(\frac{2.2\,d}{f},\ 0.015,\ 0.09\Big)\ \text{m};
  $$
  Linear 生成各向异性长条高斯 $(1.4s,0.7s,0.7s)$（长轴沿体素主轴方向）；Volumetric 生成各向同性 $(s,s,s)$；初始 opacity 0.45；局部偏移 `local_offset` 相对父锚点记录。
- **FreeCompletion**（`ndt_add_completion_free_gs=true`，`ndt_anchor.cc:1300-1455`）：对 PromptDA 数据中 LiDAR 盲区，把图像分成 `completion_patch_size=10` px 的图像块，在梯度/深度可信像素处反投影到 `completion_max_depth=35 m` 内生成 `parent_ndt_idx=-1` 的自由高斯：位置为反投影点，尺度
  $$
  s=\mathrm{clamp}\Big(\frac{0.85\,p_s\,d}{f},\ 0.025,\ 0.30\Big)\ \text{m},
  $$
  $p_s$ 为 patch 像素步长、$f=(f_x+f_y)/2$、$d$ 为最佳视角深度；初始 opacity 0.40，颜色双线性采样图像。多视角一致性校验（`completion_mv_check`）：若候选在其他训练视图投影落入天空/动态掩码则拒绝；若某视角 LiDAR 融合深度 $d_{nb}$ 存在且 $z_{nb}<d_{nb}-\max(0.35,0.08d_{nb})$ 则判为空中漂浮硬拒绝；若邻域参考深度与 $z_{nb}$ 相差在 $\max(0.35,0.12\max(z,d_{ref}))$ 内则记为一致；无任何一致视图则拒绝。最后用 5 cm 空间网格去重后加入初始化（不绑定 NDT 锚点），由 $L_{free}$ 与自由空间约束其 opacity。
- **Skybox dome**（`skybox_points_num>0`）：在半径 1000 m 的半球 Fibonacci 采样放置 `parent_ndt_idx=-2` 天空高斯（不参与 ADC 分裂），"空"天由 $L_{sky}$/掩码约束。

### 6.7.4 初始化写入（`GaussianModel::initializeFromNDT`, `gaussian.cpp:533-705`）

对 `InitialSubGaussian` 列表：
- `xyz_ = position`；
- `scaling_ = log(scale)`；`rotation_ = normalized quaternion`；
- `opacity_ = logit(clamp(opacity, 1e-4, 1-1e-4))`；
- `features_dc_ = RGB2SH(color)`（把线性 RGB 转为 DC 系数乘以 $\sqrt{4\pi}$），`features_rest_ = 0`；
- `parent_ndt_idx_ = anchor_id`（-1 自由补全、-2 天空）；
同步 `anchor_type_`（每个高斯的父锚点类型）供法向/尺度正则使用。

### 6.7.5 深度补全（`depth_completer.cpp`）

- 支持 PromptDA（`promptda_engine_path`）与 SPNet（`engine_path`）两种 TensorRT 引擎；输入 RGB $[0,1]$ + 稀疏/地图深度，输出稠密米制深度。
- **Prompt 深度构造**（`buildDensePromptDepth`）：把稀疏深度下采样到 `promptH×promptW`（如 256×192 等，代码由引擎形状确定），采用 **最小池化**（避免将前景/背景混合）→ 对无效格做有界 Voronoi/最近有效种子填充（`seed_depths`），天空区域填远景 `d_far`；边界半径检查防天空渗漏；最后 3×3 中值滤波、天空强制 `d_far`、裁剪到 $[d_{lo}, d_{hi}]$。
- **鲁棒米制对齐**（`alignMetricDepthRobust`，`depth_completer.cpp:230-348`）：PromptDA 输出整体尺度/偏移可能与 LiDAR 有偏。先剔除预测深度梯度 $|\nabla \hat d|>0.45$ 的深度边缘像素（防 LiDAR-相机视差边缘污染），在有效稀疏点对 $\{(\hat d_i, d_i^{sparse})\}$ 上做 **IRLS Huber 仿射拟合**：
  $$
  \min_{a,b}\sum_i w_i\,(a\hat d_i+b-d^{sparse}_i)^2,\qquad
  w_i=\begin{cases}1,&|r_i|\le 0.15\\0.15/|r_i|,&|r_i|>0.15\end{cases}
  $$
  5 次迭代，约束 $a\in[0.70,1.40],\ b\in[-3,3]$。线性项解析（加权最小二乘正则方程）：
  $$
  \begin{bmatrix}\sum w_i&\sum w_i\hat d_i\\ \sum w_i\hat d_i&\sum w_i\hat d_i^2\end{bmatrix}
  \begin{bmatrix}b\\a\end{bmatrix}
  = \begin{bmatrix}\sum w_i d_i\\ \sum w_i\hat d_i d_i\end{bmatrix}.
  $$
  然后对残差 $r_i=d_i-(a\hat d_i+b)$ 在 $8\times10$ 粗网格上取每格中值（|r|≤1.5 m，格内≥8 点）、四邻域扩散 4 次、3×3 高斯平滑并双三次上采样，得到低频残差场 $R(u,v)$，最终输出
  $$
  \hat d_{aligned}(u,v)=\max\big(a\hat d(u,v)+b+R(u,v),\ 0.1\big).
  $$
  这把全局尺度偏移与缓变非线性都校正掉，同时保持深度边缘。

## 6.8 自适应增密剪枝（ADC，`densifyAndPruneNDT`，`gaussian.cpp:864-1110`）

### 6.8.1 触发与梯度统计

- 每隔 `kDensifyIntervalViews = clamp(2*n_cams, 500, max(1000, target_views/10))` 个已见视角触发一次，从 `kDensifyStartViews=max(500, interval)` 开始，直到 `kDensifyUntilViews=0.65*target_views` 停止；
- 累计每个高斯在有效渲染中被覆盖时的 **平均 2D 梯度幅值** `avg_grad`（AbsGS：累积 $|∂L/∂\mu_{2d}|$ 而非最大梯度，解决大高斯梯度稀释问题）；仅统计出现过的视角 `obs_view_count`；
- 候选条件：
  $$
  \text{avg\_grad}_i\ge \tau_g,\qquad
  \max(s_{i,x},s_{i,y})>2\text{ mm},\qquad \text{parent\_ndt\_idx}_i\ne-2,
  $$
  `use_abs_grad` 时 $\tau_g=\text{abs\_grad\_thresh}=0.00048$，否则 $0.00017$；若 PlanarAtlas 有效，跳过位于 atlas 已覆盖平面附近（`IsPointOnAtlas` 且 alpha 不透明）的高斯，避免重复增密已由贴图表达的墙面。

### 6.8.2 Split / Clone

对每个候选高斯：
- 切向最大尺度 $s_{max}=\max(s_x,s_y)$，阈值 1.8 cm：
  $$
  \begin{cases}
  s_{max}>0.018\text{ m} & \text{Split（复制 1 份并两侧都缩小）},\\
  s_{max}\le0.018\text{ m} & \text{Clone（复制 1 份并沿位置抖动）}.
  \end{cases}
  $$
- **Split**：沿尺度较大轴（对 Planar，仅切向）缩小 $\gamma=1/1.5$（代码 `log(1.5)` 从对数尺度减）：
  $$
  s'_k = s_k/\gamma\quad(\text{被选中的切向轴}),\qquad s'_z=s_z\quad(\text{Planar 不缩法向}).
  $$
  位置子代在切平面内高斯抖动 `jitter ~ N(0,0.025m)`，**Planar 子代法向抖动为 0**（严格在平面内）；自由高斯（parent=-1）抖动与尺度成比例：$\delta p\sim\mathcal N(0,(0.35 s)^2)$，物理上分开粗大盲区块。
- **Clone**：复制位置在相同点周围小抖动（自由高斯同理），尺度不缩；
- 子高斯继承父的 `features_dc/rest/opacity/rotation` 与 `parent_ndt_idx`；若 `parent=-1` 则新位置按自由空间世界坐标抖动；若 total cap `offline_max_gaussians<=0` 表示无硬上限，只受梯度阈值与最小尺度门限约束；
- 单轮新增数可由 `max_add_per_round`（≤0 不限）限制。

### 6.8.3 剪枝

1. **透明度剪枝**：$\sigma(\tilde o_i)<\text{min\_opacity}$（0.01）删除；
2. **尺度上限剪枝**（`max_gaussian_scale=0.8`，`max_gaussian_aspect=45`）：自由高斯 $s_{max}\le0.8\text{ m}$，锚定高斯 $s_{max}\le0.65\times0.8=0.52\text{ m}$；非 Planar 高斯 $s_{max}/s_{min}>45$ 的“针状”高斯删除；Planar 薄片有意允许大纵横比，只按厚度/尺度上限约束；
3. **单视角自由高斯剪枝**（`prune_single_view_free`）：统计 `obs_view_count`，对 `parent=-1` 且仅被 ≤1 个视角观测到的自由高斯删除（不可靠盲区补全漂浮物）；
4. 若保留数 ≤1000 不执行实际删除以防塌缩；更新后丢弃旧 `filter_3d_` 下轮重算；
5. 输出统计：`+split, -pruned (scale/needle, single-view free)`。

## 6.9 PlanarAtlas：可微平面纹理图集与 3DGS 混合渲染

`PlanarAtlas`（`planar_atlas.h/cc`、`planar_atlas_kernel.cu`）把高置信平面锚点合并为连续大面片，用显式纹理参数化替代大量平面高斯，适合大面积地面/墙面/文字立面。设计文档见 `design/planar_ndt_textured_splatting.md`。

### 6.9.1 超级平面合并（`BuildFromNDT`，`planar_atlas.cc:60-300`）

1. 以 `ndt_voxel_size=0.5 m` 的 Planar 锚点为节点，按法向相似性与共面距离建立邻接（`PlanarAtlasOptions`）：
   $$
   |n_i^\top n_j|\ge\cos(6^\circ),\qquad
   |n_{seed}^\top n_j|\ge\cos(9^\circ),\qquad
   \text{点到面距离}<\text{merge\_dist}=0.05\text{ m},
   $$
   BFS 同时限制从种子出发的径向跨度 $< \text{max\_plane\_span}=28\text{ m}$（避免把缓坡长道路合并为超大倾斜面）；
2. 合并后超级平面体素数须 $\ge\text{min\_voxels}=12$（约 3 m²）；若 `include_walls=false` 则只保留地面类；
3. 对超级平面内全部点做 PCA/最小二乘拟合：
   $$
   \min_{n,\|n\|=1,d}\sum_{i}(n^\top p_i+d)^2,\qquad \mu=\bar p,
   $$
   法向取协方差最小特征向量 $n$（向上定向 $n_z$ 符号统一），切向基 $(t_1,t_2,n)$ 构成右手系；RMS 厚度
   $$
   s_{rms}=\sqrt{\frac{1}{N}\sum_{i}(n^\top(p_i-\mu))^2}\le\text{max\_rms}=0.045\text{ m},
   $$
   超限则丢弃该面；
4. **地面/墙分类**：$|n_z|>0.85$ 且 $\mu_z$ 位于最近相机轨迹高度邻域 $z_{cam}\in[-5.0,\,z_{cam}+0.30]$ 内判为 `ground`；$|n_z|<0.35$ 判为 `wall`；其余 `other`（`include_walls` 仅控制 `ground` vs 非 `ground`）；
5. 投影到 $(u,v)=(t_1^\top(p-\mu),t_2^\top(p-\mu))$，加 0.15 m padding，按 `texel_size=0.012 m` 生成 $W_{tex}\times H_{tex}$（16 对齐，单平面最大 `max_tex_dim=2048 px`，超限时增大有效 texel），占据掩码 `occ_mask` 标记有点 texel；
6. 把各超级平面的小矩形 2D bin-pack 进全局图集 `(atlas_x0,atlas_y0)`，总图集尺寸受 `max_atlas_dim=5120` 限制；`cull_thick=0.06 m` 为后续 3DGS 高斯在平面法向带内被图集替代的剔除/抑制厚度。

### 6.9.2 纹理参数化与渲染公式

每个超级平面保留解析平面几何 $(n,\mu,t_1,t_2)$ 与 UV 仿射映射。图集存储（`planar_atlas.cc:411-436`）：
- 粗层反照率 `tex_coarse` $[1,3,H_a/4,W_a/4]$（初值 0.45） + 细层残差 `tex_fine` $[1,3,H_a,W_a]$（初值 0）；
- 视角相关一阶球谐 `sh1_atlas` $[1,9,H_a/16,W_a/16]$：按 `[3_rgb, 3_dir]` 展开，与局部视线方向基 `dirs_u` $[1,3,H,W]$ 点积（仅 $l=1$ 视角项）；
- 软 alpha logits `alpha_logit` $[1,1,H_a/4,W_a/4]$（初值 4.5，即 $\sigma\approx0.989$；主要给墙面（walls）可微通透度，地面默认不透明）；
- 占据掩码 `occ_mask`（CPU 同步 alpha 缓存也由 `sigmoid(alpha_logit)` 量化到 0..255）。

**逐像素解析求交**（`IntersectRays`，`planar_atlas.cc:482-532` + `planar_atlas_kernel.cu`）：对像素射线 $(\mathbf o,\mathbf r)$（相机系方向 $r\propto K^{-1}[u,v,1]^\top$），与每个平面在相机系 $m_c=R_{wc}^\top(\mu-t_{wc}),\ n_c=R_{wc}^\top n$：
$$
t=\frac{n_c^\top m_c}{n_c^\top r},\qquad t\in[d_{min},d_{max}],
$$
交点 $p_w=t\,R_{wc}r+t_{wc}$，UV 由仿射映射得 $(u,v)$ 并检查 `occ_mask`；多平面重叠取最近 $t$。同时用射线方向对屏幕的解析导数得到纹理足迹的椭圆长短轴 $\sigma_{max},\sigma_{min}$，在 kernel 中计算：
$$
\text{aniso}=\min\!\Big(\frac{\sigma_{max}}{\sigma_{min}},4\Big),\quad
\text{LOD}=\mathrm{clamp}\!\left(\log_2\max\!\Big(\frac{\hat\sigma}{1.4},1\Big),0,3\right),\quad
w_{fine}=\mathrm{clamp}\!\Big(1-\frac{\text{LOD}}{1.8},0,1\Big),
$$
以及 3-tap 各向异性偏移向量 `aniso_duv`（沿短轴主轴 ± 方向偏移 `du_norm,dv_norm`，步长 $\le0.26\sigma_{max}$ 纹理单位，上限 6 texel）。

**纹理采样**（`SampleRGB/SampleAlpha`，`planar_atlas.cc:534-700`）：采用 4 级 Mip + 3-tap 各向异性：
1. `tex_coarse_`（1/4×）做 3-tap 采样（`uv-aniso`, `uv`, `uv+aniso` 均值）；
2. 对 `avg_pool2d(tex_coarse_)`（1/8×，Mip 3 级）做 3-tap 采样，按 LOD 权重与 level 混合；
3. 全分辨率 `tex_fine_` 单次双线性采样，权重 $w_{fine}$ 保证近距离锐利（无额外 blur/avg_pool 开销）；
$$
\mathbf c_{base}(u,v)=\mathrm{blend}_{LOD}\big(T_{coarse},T_{coarse/2},T_{fine};u,v\big),
$$
4. 一阶 SH 调制（`SampleRGB` 内）：
$$
\mathbf c_{planar}(u,v)=\mathbf c_{base}(u,v)+\sum_{d=1}^{3}\sum_{k=1}^{3}T^{sh1}_{k,d}(u,v)\,\mathbf d_{local,d},
$$
其中 $\mathbf d_{local}$ 为相机视线在平面局部切空间中的方向基（`dirs_u`），最终 clamp 到 $[0,1]$。
软 alpha：
$$
\alpha_p(u,v)=\sigma\!\Big(\mathrm{bilinear}(\text{alpha\_logit})(u,v)\Big)\cdot\mathbf 1_{hit},
$$
无软 alpha 时按占据掩码/命中取硬二值。纹理优化使用 `StepMaskedAdam`（`planar_atlas_lr=0.015`、`alpha_lr=0.03`、`warmstart` 6 epochs），并显式加 TV/Laplacian、floater 与 alpha 二值化正则后写回梯度（`planar_atlas.cc:793+`）。

**自动玻璃打洞**（`WarmStartAndAutoPunch`，`planar_atlas.cc:838-1180`）：在 warm-start（可流式）后，对墙面图集单元格统计多视角残差——将超级平面图集颜色按各视图投影/重采样，与真实图像做（平滑/腐蚀后的）L1 残差并跨视角平均：
$$
\bar r(u,v)=\frac{1}{|\mathcal V(u,v)|}\sum_{v\in\mathcal V(u,v)}\big\|\hat I_v(u,v)-I_v^{gt}(u,v)\big\|_1 .
$$
- 残差处于过渡区（$\bar r$ 接近 `glass_l1_thresh=0.068`）的墙面 texel 初始化为低 alpha_logit（软透明，交给 3DGS 补几何）；
- 极端玻璃/视差区（如 $\bar r\ge1.25\times$ 阈值）设 `alpha_logit=-3.5`（$\alpha\approx0.029$），并在开启 `auto_glass_punch` 时对 $\bar r>\text{hard\_punch\_th}$（软 alpha 模式为 $1.30\times$ 阈值，否则 $1.0\times$）的 texel 做硬打洞（alpha 清零），避免平面“贴死”玻璃/凹陷。`planar_atlas_auto_glass_punch` 与 `use_soft_alpha` 共同控制该流程，`planar_atlas_glass_l1_thresh` 为全局残差门限；地面不参与软 alpha 打洞。

### 6.9.3 混合合成（3DGS + PlanarAtlas）

渲染时先计算 3DGS 颜色/深度/透射 $(\mathbf c_{fg}, d_{fg}, T_{fg})$，同时 `PlanarAtlas::IntersectRays` + `SampleRGB/SampleAlpha` 得平面命中 $(hit, d_p, \mathbf c_p, \alpha_p)$。代码 `CompositeHybrid`（`planar_atlas.cc:580-700`）：

- **不透明平面区域**（$\alpha_p\ge\text{alpha\_early\_z\_thresh}=0.92$）：CUDA Early-Z 在光栅化阶段把 $d_p$ 之后的 3DGS 截断（`d_plane_cut`，`forward.cu:...`），仅保留平面前景 3DGS；合成
  $$
  \mathbf c = \mathbf c_{fg} + T_{fg}\,\mathbf c_p,\qquad
  d=\begin{cases}d_{fg},& \text{前景}\ T_{fg}<0.5\ (\text{median深度})\\ d_p,&\text{否则}\end{cases},\quad T_{hyb}=0.
  $$
  训练（可微）时用期望深度混合 $(1-T_{fg})d_{fg}+T_{fg}d_p$；推理时上述 median 切换。
- **半透明平面区域**（$\alpha_p<0.92$，软墙/玻璃/边缘）：Early-Z 不裁剪，前景 3DGS 可能包含平面之后高斯。先按 3DGS 深度估计前景遮挡权重：
  $$
  w_{fg}=\mathbf 1_{d_{fg}>0.05}\,\sigma\!\Big(\frac{d_p+0.05-d_{fg}}{0.025}\Big),
  $$
  表示 $d_{fg}<d_p$ 时 $w_{fg}\to1$（前景遮挡平面），否则 $0$。平面在 3DGS 之后，其可用透射：
  $$
  T_{to\_plane}=1-w_{fg}(1-T_{fg}),\qquad
  w_{plane}=\mathrm{clamp}(T_{to\_plane}\alpha_p,0,1),
  $$
  最终
  $$
  \mathbf c=(1-w_{plane})\mathbf c_{fg}+w_{plane}\mathbf c_p,\qquad
  T_{hyb}=T_{fg}(1-\alpha_p),
  $$
  $$
  d=\begin{cases}
  (1-w_{plane})d_{fg}+w_{plane}d_p & \text{训练（可微）}\\
  d_p\ \text{若}\ T_{to\_plane}\ge0.5>T_{to\_plane}(1-\alpha_p),\ \text{否则}\ d_{fg} & \text{推理（中值）}.
  \end{cases}
  $$
  这是对两条独立渲染分支（体积 alpha 混合与显式平面贴图）的深度有序分段合成：前景不透明物体正确遮挡平面；平面半透明部分按 $\alpha_p$ 与 3DGS 剩余透射叠加。
- 无平面命中时直接返回 3DGS 结果；平面命中区域 clamp 到 $[0,1]$。

与纯 3DGS 相比，该混合表示使大平面区域的几何精度由解析平面与图集纹理提供（可细到 1.2 cm texel），显著降低平面所需高斯数量并保持文字/标线锐度；3DGS 只需处理非平面、体积与前景物体。

## 6.10 相关参数总表（`gs3d` 段默认值）

| 分组 | 参数 | 默认/含义 |
| --- | --- | --- |
| 相机/采样 | `camera.{width,height,fx,fy,cx,cy}`、`camera_model`、`cam_to_imu_R/t`、`img_time_offset` | 内参、Pinhole/RadTan/KB4、IMU-相机外参、图像时间偏移 |
| 采样 | `select_every_k_frame`、`image_skip`、`depth_window_scans`、`patch_size` | 选帧/图像抽帧/窗口点云数/块大小 |
| 模型 | `sh_degree=3`、`white_background`、`random_background`、`max_depth=20` | 球谐阶数、背景、最大深度 |
| 训练 | `max_iters=100`、`position_lr=1.6e-4`、`feature_lr=5e-3`、`opacity_lr=0.05`、`scaling_lr=5e-3`、`rotation_lr=1e-3`、`lambda_dssim=0.2` | 通用 3DGS 优化参数（离线进一步由 view-pass schedule 控制） |
| 深度/正则 | `lambda_depth=0.015`、`lambda_lidar_depth=0.08`、`lambda_distortion=0.005`、`lambda_freespace=0.05`、`freespace_margin=0.25`、`lambda_sh_reg=0.002`、`lambda_free_opacity=0.0005`、`lambda_sky_empty=0.05` | 各损失权重 |
| 抗走样 | `use_mip_filter=true`、`mip_3d_filter_scale=0.15`、`use_abs_grad=true`、`abs_grad_thresh=0.00048`、`prune_single_view_free=true` | 2D/3D Mip 滤波、AbsGS 增密 |
| ADC/尺度 | `max_gaussian_scale=0.8`、`max_gaussian_aspect=45`、`offline_max_gaussians=0`（不限） | 剪枝门限与容量 |
| 离线 NDT | `offline_ndt_mode=true`、`ndt_voxel_size=0.5`、`ndt_max_normal_bound=0.04`、`ndt_occ_depth_tol=0.20`、`ndt_planar_coarse_stride=8`、`ndt_planar_fine_stride=3`、`ndt_grad_threshold=22`、`ndt_max_gs_per_planar=64`、`ndt_max_pts_per_volumetric=24`、`ndt_ego_clear_radius=0.45`、`offline_total_iters=5000`、`offline_max_total_iters=150000`、`offline_min_passes_per_view=55`、`offline_batch_size=2`、`offline_spatial_block_size=35`、`offline_hard_view_ratio=0.25` | NDT 锚定/视锥/优化预算 |
| 相机标定 | `refine_extrinsic=true`、`refine_cam_poses=true`、`extrinsic_lr=5e-4`、`cam_pose_lr=2.5e-4` | 外参/位姿联合优化 |
| 深度补全 | `depth_completion=true`、`engine_path`(SPNet)、`promptda_engine_path`、`ndt_use_map_depth=true`、`ndt_completion_mv_check=true` | PromptDA/SPNet 推理与对齐 |
| 掩码 | `mask_sky=false`、`mask_dynamic=true`、`use_sam3_masks=false`、`sky_empty_erode_px=2` | 天空/动态屏蔽（`dynamic_filter` 预处理 + 可选 SAM3） |
| 曝光/双边网格 | `apply_exposure=false`、`exposure_lr=0.001`、`use_bilateral_grid=false`、`bilagrid_x/y/w=12/8/8`、`bilagrid_lr=0.005` | 曝光与局部色调映射 |
| PlanarAtlas | `use_planar_atlas=false`、`planar_atlas_include_walls=true`、`planar_atlas_texel_size=0.012`、`planar_atlas_max_dim=5120`、`planar_atlas_max_rms=0.045`、`planar_atlas_cull_thick=0.06`、`planar_atlas_min_voxels=12`、`planar_atlas_warm_epochs=6`、`planar_atlas_auto_glass_punch=true`、`planar_atlas_glass_l1_thresh=0.068`、`planar_atlas_lr=0.015`、`planar_atlas_tv_weight=0.008`、`planar_atlas_floater_reg=0.006`、`planar_atlas_use_soft_alpha=true`、`planar_atlas_alpha_lr=0.03`、`planar_atlas_alpha_bin_weight=0.002` | 平面图集参数 |
| 输出 | `evaluate_on_save=true`、`save_render_images=true`、`save_tour_video=true`、`tour_video_*` | 训练曲线/渲染图/漫游视频 |

## 6.11 参考文献（本章）

- [36] Kerbl B, Kopanas G, Leimkühler T, Drettakis G. *3D Gaussian Splatting for Real-Time Radiance Field Rendering*. ACM TOG (SIGGRAPH), 42(4), 2023.
- [37] Zwicker M, Pfister H, van Baar J, Gross M. *EWA Splatting*. IEEE TVCG, 8(3):223–238, 2002.
- [38] Zwicker M, Pfister H, van Baar J, Gross M. *Surface Splatting*. SIGGRAPH, 2001.
- [39] Yu Z, Chen A, Huang B, Sattler T, Geiger A. *Mip-Splatting: Alias-free 3D Gaussian Splatting*. CVPR, 2024.
- [40] Ye Z, et al. *AbsGS: Recovering Fine Details for 3D Gaussian Splatting*. arXiv:2404.10484, 2024.
- [41] Zhang B, et al. *RaDe-GS: Rasterizing Depth in Gaussian Splatting*. arXiv:2406.01467, 2024.
- [42] Huang B, Yu Z, Chen A, Geiger A, Gao S. *2D Gaussian Splatting for Geometrically Accurate Radiance Fields*. SIGGRAPH, 2024.
- [43] Barron J T, Mildenhall B, Verbin D, Srinivasan P P, Hedman P. *Mip-NeRF 360: Unbounded Anti-Aliased Neural Radiance Fields*. CVPR, 2022（distortion loss）。
- [44] Xiong et al. *Gaussian-LIC: Photo-realistic LiDAR-Inertial-Camera SLAM with 3D Gaussian Splatting*. IROS, 2024；Gaussian-LIC2, arXiv:2507.04004, 2025（仓库 README 引用）。
- [45] Yang L, Kang B, Huang Z, Zhao Z, Xu X, Feng J, Zhao H. *Depth Anything V2*. NeurIPS, 2024；PromptDA: *Prompt Depth Anything: Prompting Depth Anything for 4K Resolution Accurate Metric Depth Estimation*, CVPR 2025（仓库使用其 TensorRT 导出引擎）。
- [46] Wang Z, Bovik A C, Sheikh H R, Simoncelli E P. *Image Quality Assessment: From Error Visibility to Structural Similarity*. IEEE TIP, 13(4):600–612, 2004.
- [47] Zhang R, Isola P, Efros A A, Shechtman E, Wang O. *The Unreasonable Effectiveness of Deep Features as a Perceptual Metric*. CVPR, 2018（LPIPS，可选）。
- [48] Mildenhall B, Srinivasan P P, Tancik M, Barron J T, Ramamoorthi R, Ng R. *NeRF: Representing Scenes as Neural Radiance Fields for View Synthesis*. ECCV, 2020（体渲染 alpha 合成公式）。
- [49] Chen J, Paris S, Durand F. *Real-time Edge-Aware Image Processing with the Bilateral Grid*. ACM TOG (SIGGRAPH), 2007.
- [50] Kannala J, Brandt S S. *A Generic Camera Model and Calibration Method for Conventional, Wide-Angle, and Fish-Eye Lenses*. IEEE TPAMI, 28(8):1335–1340, 2006（KB4 相机模型）。
- [51] Kirillov A, et al. *Segment Anything*. ICCV, 2023；Ravi N, et al. *SAM 2: Segment Anything in Images and Videos*. 2024；Meta SAM 3, 2025（`use_sam3_masks` 与 `scripts/sam3_mask_worker.py`）。
- [52] Kingma D P, Ba J. *Adam: A Method for Stochastic Optimization*. ICLR, 2015.
- [53] Sabour S, et al. *Robust Gaussian Splatting / SpotLessSplats*. CVPR, 2024（动态/瞬态鲁棒对照）。
- [54] 仓库设计文档：`design/planar_ndt_textured_splatting.md`、`design/large_scale_3dgs_optimization.md`、`design/ndt_planar_3dgs_v2_roadmap.md`、`design/outdoor_campus_3dgs_psnr_depth_research.md`。
