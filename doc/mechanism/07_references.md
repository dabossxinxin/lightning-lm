# 参考文献与资料来源

以下编号与各章内联引用一致。文献按在文档中的用途归类；开源实现链接最后访问日期为 2026-12-23。

## A. LiDAR-Inertial 前端与误差状态滤波（第 2 章）

1. Bai C, Guo T, Chen Y, Wang Z, Zhang F. *Faster-LIO: Lightweight Tightly Coupled LiDAR-Inertial Odometry using Parallel Sparse Incremental Voxels*. IEEE Robotics and Automation Letters, 7(2):4861–4868, 2022. arXiv:2202.01967.
2. Xu W, Cai Y, He D, Lin J, Zhang F. *FAST-LIO2: Fast Direct LiDAR-Inertial Odometry*. IEEE Transactions on Robotics, 38(4):2053–2073, 2022. arXiv:2107.06829.
3. Solà J. *Quaternion Kinematics for the Error-State Kalman Filter*. arXiv:1711.02508, 2017.
4. Barfoot T D. *State Estimation for Robotics*. Cambridge University Press, 2017.
5. Kalman R E. *A New Approach to Linear Filtering and Prediction Problems*. Journal of Basic Engineering, 82(1):35–45, 1960.
6. Grisetti G, Stachniss C, Burgard W. *Nonlinear Constraint Network Optimization for Efficient Map Learning*. IEEE Transactions on Intelligent Transportation Systems, 10(3):428–439, 2009（IEKF / 迭代线性化思想）。
7. Walker H F, Ni P. *Anderson Acceleration for Fixed-Point Iterations*. SIAM Journal on Numerical Analysis, 49(4):1715–1735, 2011.
8. Ye H, Chen Y, Liu M. *Tightly Coupled 3D Lidar Inertial Odometry and Mapping*. IEEE ICRA, 2019（运动畸变补偿与紧耦合观测参考）。

## B. NDT、地图与 2.5D 栅格（第 3、5 章）

9. Biber P, Straßer W. *The Normal Distributions Transform: A New Approach to Laser Scan Matching*. IEEE/RSJ IROS, 2003.
10. Magnusson M. *The Three-Dimensional Normal-Distributions Transform — an Efficient Representation for Registration, Surface Analysis, and Loop Detection*. PhD thesis, Örebro University, 2009.
11. Horn B K P. *Closed-form Solution of Absolute Orientation Using Unit Quaternions*. Journal of the Optical Society of America A, 4(4):629–642, 1987（SVD/PCA 姿态与几何拟合基础）。
12. Rusu R B, Cousins S. *3D Is Here: Point Cloud Library (PCL)*. IEEE ICRA, 2011.
13. Welford B P. *Note on a Method for Calculating Corrected Sums of Squares and Products*. Technometrics, 4(3):419–420, 1962；Chan T F, Golub G H, LeVeque R J. *Updating Formulae and a Pairwise Algorithm for Computing Sample Variances*. Computing Techniques for Fast Algorithms, 1979.
14. Kim G, Kim A. *Remove, then Revert: Static Point Cloud Map Construction Using Multiresolution Range Images*. IEEE/RSJ IROS, 2020.
15. Lim H, Hwang S, Myung H. *ERASOR: Egocentric Ratio of Pseudo Occupancy-Based Dynamic Object Removal for Static 3D Point Cloud Map Building*. IEEE Robotics and Automation Letters, 6(2):2272–2279, 2021.
16. *DUFOMap: Efficient Dynamic Object Filtering for 3D Occupancy Mapping*（开源实现，KAIST URL Lab: https://github.com/kaist-urlab/DUFOMap；本仓库 `src/core/maps/dynamic_point_filter.h` 头注释注明 DUFOMap-inspired）。
17. Amanatides J, Woo A. *A Fast Voxel Traversal Algorithm for Ray Tracing*. Eurographics, 1987（3D DDA）。
18. Hornung A, Wurm K M, Bennewitz M, Stachniss C, Burgard W. *OctoMap: An Efficient Probabilistic 3D Mapping Framework Based on Octrees*. Autonomous Robots, 34(3):189–206, 2013.

## C. 因子图优化、miao 与 LM（第 4 章）

19. Kümmerle R, Grisetti G, Strasdat H, Konolige K, Burgard W. *g2o: A General Framework for Graph Optimization*. IEEE ICRA, 2011.
20. Grisetti G, Kümmerle R, Strasdat H, Konolige K, Burgard W. *g2o: A General Framework for (Hyper) Graph Optimization*. Technical Report, University of Freiburg, 2011.
21. Levenberg K. *A Method for the Solution of Certain Non-Linear Problems in Least Squares*. Quarterly of Applied Mathematics, 2(2):164–168, 1944.
22. Marquardt D W. *An Algorithm for Least-Squares Estimation of Nonlinear Parameters*. Journal of the Society for Industrial and Applied Mathematics, 11(2):431–441, 1963.
23. Moré J J. *The Levenberg–Marquardt Algorithm: Implementation and Theory*. In Numerical Analysis, Lecture Notes in Mathematics 630, Springer, 1978.
24. Nielsen H B. *Damping Parameter in Marquardt's Method*. Technical Report IMM-REP-1999-05, Technical University of Denmark, 1999.
25. Nocedal J, Wright S J. *Numerical Optimization* (2nd ed.). Springer, 2006.
26. Huber P J. *Robust Estimation of a Location Parameter*. Annals of Mathematical Statistics, 35(1):73–101, 1964.
27. Black M J, Rangarajan A. *On the Unification of Line Processes, Outlier Rejection, and Robust Statistics with Applications in Early Vision*. International Journal of Computer Vision, 19(1):57–91, 1996.

## D. 定位、NDT-OMP、外推与平滑（第 5 章）

28. Magnusson M, Lilienthal A, Duckett T. *Scan Registration for Autonomous Mining Vehicles Using 3D-NDT*. Journal of Field Robotics, 24(10):803–827, 2007.
29. Takeuchi E, Tsubouchi T. *A 3-D Scan Matching Using Improved 3-D Normal Distributions Transform for Mobile Robotic Mapping*. IEEE/RSJ IROS, 2006.
30. Point Cloud Library（PCL）`pcl::NormalDistributionsTransform` 与 PCLomp 并行扩展（https://github.com/koide3/ndt_omp；本仓库 `src/core/localization/lidar_loc/pclomp/` 为定制版，新增 `AddTarget/ComputeTargetGrids` 多目标与动态图层支持）。
31. Moré J J, Thuente D J. *Line Search Algorithms with Guaranteed Sufficient Decrease*. ACM Transactions on Mathematical Software, 20(3):286–307, 1994（`computeStepLengthMT`）。
32. 同 [19]（g2o / 因子图工程实现对照）。
33. Dellaert F, Kaess M. *Factor Graphs for Robot Perception*. Foundations and Trends in Robotics, 6(1–2):1–139, 2017.
34. Barfoot T D. *State Estimation for Robotics*. Cambridge University Press, 2017（第 7、8 章 SE(3) 插值、Kalman 平滑）。

## E. 3DGS 与混合重建（第 6 章）

36. Kerbl B, Kopanas G, Leimkühler T, Drettakis G. *3D Gaussian Splatting for Real-Time Radiance Field Rendering*. ACM Transactions on Graphics (SIGGRAPH), 42(4), 2023. arXiv:2308.04079.
37. Zwicker M, Pfister H, van Baar J, Gross M. *EWA Splatting*. IEEE Transactions on Visualization and Computer Graphics, 8(3):223–238, 2002.
38. Zwicker M, Pfister H, van Baar J, Gross M. *Surface Splatting*. ACM SIGGRAPH, 2001.
39. Yu Z, Chen A, Huang B, Sattler T, Geiger A. *Mip-Splatting: Alias-free 3D Gaussian Splatting*. IEEE/CVF CVPR, 2024.
40. Ye Z, et al. *AbsGS: Recovering Fine Details for 3D Gaussian Splatting*. arXiv:2404.10484, 2024.
41. Zhang B, et al. *RaDe-GS: Rasterizing Depth in Gaussian Splatting*. arXiv:2406.01467, 2024.
42. Huang B, Yu Z, Chen A, Geiger A, Gao S. *2D Gaussian Splatting for Geometrically Accurate Radiance Fields*. ACM SIGGRAPH, 2024.
43. Barron J T, Mildenhall B, Verbin D, Srinivasan P P, Hedman P. *Mip-NeRF 360: Unbounded Anti-Aliased Neural Radiance Fields*. IEEE/CVF CVPR, 2022（distortion loss）。
44. Xiong et al. *Gaussian-LIC: Photo-realistic LiDAR-Inertial-Camera SLAM with 3D Gaussian Splatting*. IEEE/RSJ IROS, 2024（https://github.com/APRIL-ZJU/Gaussian-LIC）；Gaussian-LIC2. arXiv:2507.04004, 2025（本仓库 README 特别致谢的紧耦合 3DGS 架构与基准来源）。
45. Yang L, Kang B, Huang Z, Zhao Z, Xu X, Feng J, Zhao H. *Depth Anything V2*. NeurIPS, 2024；PromptDA: *Prompt Depth Anything: Prompting Depth Anything for 4K Resolution Accurate Metric Depth Estimation*. CVPR, 2025（仓库使用其 TensorRT 导出的 PromptDA 引擎，参见 https://github.com/DepthAnything/PromptDA）。
46. Wang Z, Bovik A C, Sheikh H R, Simoncelli E P. *Image Quality Assessment: From Error Visibility to Structural Similarity*. IEEE Transactions on Image Processing, 13(4):600–612, 2004.
47. Zhang R, Isola P, Efros A A, Shechtman E, Wang O. *The Unreasonable Effectiveness of Deep Features as a Perceptual Metric*. IEEE/CVF CVPR, 2018（LPIPS）。
48. Mildenhall B, Srinivasan P P, Tancik M, Barron J T, Ramamoorthi R, Ng R. *NeRF: Representing Scenes as Neural Radiance Fields for View Synthesis*. ECCV, 2020（体渲染公式）。
49. Chen J, Paris S, Durand F. *Real-time Edge-Aware Image Processing with the Bilateral Grid*. ACM Transactions on Graphics (SIGGRAPH), 2007.
50. Kannala J, Brandt S S. *A Generic Camera Model and Calibration Method for Conventional, Wide-Angle, and Fish-Eye Lenses*. IEEE TPAMI, 28(8):1335–1340, 2006（KB4 鱼眼模型）。
51. Kirillov A, et al. *Segment Anything*. IEEE/CVF ICCV, 2023；Ravi N, et al. *SAM 2: Segment Anything in Images and Videos*. arXiv:2408.00714, 2024；Meta SAM 3, 2025（`use_sam3_masks` 与 `scripts/sam3_mask_worker.py` 调用）。
52. Kingma D P, Ba J. *Adam: A Method for Stochastic Optimization*. ICLR, 2015.
53. Sabour S, et al. *SpotLessSplats: Ignoring Distractors in 3D Gaussian Splatting*. arXiv:2406.10373, 2024（动态/瞬态鲁棒对照）。
54. 本仓库设计文档与脚本：`design/planar_ndt_textured_splatting.md`、`design/large_scale_3dgs_optimization.md`、`design/ndt_planar_3dgs_v2_roadmap.md`、`design/outdoor_campus_3dgs_psnr_depth_research.md`、`scripts/planar_ndt_hybrid_train.py`、`scripts/eval_gs_refiner.py`、`scripts/fuse_l2_imu_poses.py`。

## 说明

- 编号 35 在正文中未引用，保留空号不影响阅读。
- 文档中的公式均对照仓库当前实现写出；当实现与原始论文存在差异（如预测阶段速度未积分、NDT 使用 `DIRECT7` 邻域累加、miao 数值雅可比、PGO 简化滑窗先验、旋转补偿分支为空）时，已在相应章节明确标注，不将其表述为已修正或已验证。
