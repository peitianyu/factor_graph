# factor_graph

一个从零实现的 C++ 因子图优化库，参考 mini_sam 的思路：core 分层解耦，
雅可比计算、优化算法、线性求解器都是可替换策略，新增一种变量或因子只需要写残差。

参考实现：[peitianyu/factor_graph](https://github.com/peitianyu/factor_graph)

![preview](visual/preview.png)

> 左：2D 位姿图（killian.g2o）优化前后轨迹；右：3D 位姿图（torus3d_guess.g2o），
> 灰色为初值，红色为优化结果。

## 效果

| 数据集 | 规模 | 初始误差 | 收敛误差 | 迭代 | 耗时 |
| :--- | :--- | ---: | ---: | ---: | ---: |
| killian.g2o (2D) | 1941 位姿 / 3995 边 | 1.54e8 | 5.17e3 | 4 | 0.05 s |
| torus3d_guess.g2o (3D) | 5000 位姿 / 9048 边 | 9.78e5 | 1.21e4 | 5 | 0.8 s |

2D 残差均值：位置 8.48 m → 0.016 m，角度 0.098 rad → 0.0025 rad。

### 2D 位姿图：killian.g2o

<img src="visual/trajectory_2d.png" width="900">

灰色虚线是优化前，红色实线是优化后（重合处红线覆盖灰线）；
右图是每个位姿被挪动的距离，平均 42.2 m、最大 119.7 m，说明误差沿里程计链累积、由回环边吸收。

### 3D 位姿图：torus3d_guess.g2o

<img src="visual/trajectory_3d.png" width="900">

初值是一团散布的噪声（灰色），优化后收敛成干净的环面（红色）。

### 收敛曲线

<img src="visual/error_curves.png" width="620">

对数坐标下的加权残差 `0.5 * ||e||^2`，前几轮陡降，之后是高斯-牛顿典型的线性收敛尾巴。

## 快速开始

依赖：C++14、Eigen3、CMake ≥ 3.10。

```bash
mkdir -p build && cd build
cmake .. && make -j
./g2o_slam2d            # 跑全部用例
./g2o_slam2d slam3d     # 只跑 3D 位姿图
```

## 测试

| 命令 | 检查什么 | 结果 |
| :--- | :--- | :--- |
| `./g2o_slam2d jacobian` | 解析 / 自动微分 vs 数值微分（各因子每个变量），2d 与 3d 自动微分端到端优化 | 最大偏差 ≤ 3.4e-11，两端误差一致 |
| `./g2o_slam2d algorithm` | GaussNewton 与 LevenbergMarquardt 收敛到同一目标值 | 1.01128e-7 / 1.01317e-7 |
| `./g2o_slam2d imu` | IMU 预积分：真值处残差、扰动后优化回真值 | 残差 8.9e-16，回真值误差 ≤ 6.6e-8 |
| `./g2o_slam2d incremental` | 结构复用 + 只重装配受影响因子后与全量装配对比 | max\|dH\| = max\|db\| = 0 |
| `./g2o_slam2d robust` | 位姿图里塞一条离群边，对比 Huber 核与普通二次代价 | 最大位姿误差 0.426 m → 0.082 m |
| `./g2o_slam2d marginalization` | Schur 补边缘化后重新优化，保留位姿的解不变 | 最大位移 1.25e-9 m |
| `./g2o_slam2d window` | 滑动窗口（窗口 30）+ 逐帧边缘化，与全量优化对比 | 前 100 帧差 2e-10 m，全量漂移 21.5 m，图内变量数 ≤ 31 |
| `./g2o_slam2d bench` | 单轮各阶段耗时剖析 | 见「性能」 |
| `./g2o_slam2d block` | 块稀疏 Cholesky vs Eigen SimplicialLDLT（解与耗时） | 差 ≤ 1.9e-11，factorize 快 3 倍 |
| `./g2o_slam2d p2p` | 纯 2D 点优化 | 收敛 |
| `./g2o_slam2d p2pose` | 2D 点 + 位姿联合优化 | 收敛 |
| `./g2o_slam2d slam2d` | 2D 位姿图（读 g2o） | 收敛，见上表 |
| `./g2o_slam2d slam3d` | 3D 位姿图（读 g2o） | 收敛，见上表 |

## 性能

单轮各阶段耗时（`./g2o_slam2d bench`，Release `-O3`，20 轮平均，不同机器会有浮动）：

| 数据集 | assemble | solve | update | error | 合计 | nnz(H) | nnz(L) |
| :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| killian (2D) | 2.39 ms | 0.84 ms | 0.11 ms | 0.18 ms | **3.52 ms** | 47 559 | 71 610 |
| torus3d (3D) | 16.54 ms | 101.14 ms | 0.80 ms | 2.23 ms | **120.72 ms** | 430 599 | 3 054 570 |

- `solve` 占 85%：默认求解器 `BlockSparseCholeskySolver` 的数值分解；符号分析只在第一轮做一次。
- `assemble` 主要是雅可比计算，解析雅可比策略把 3D 的线性化从 93 ms 降到 15 ms。
- 装配只写 H 的下三角（对角块也只写下三角）。

`./g2o_slam2d bench` 还会在同一张 H 上比较几种分解（纯 Eigen，不依赖 SuiteSparse）：

| 分解 | analyze | factorize | nnz(L) |
| :--- | ---: | ---: | ---: |
| AMD + LDLT（Eigen） | 28.4 ms | 484.7 ms | 3 129 591 |
| AMD + LLT | 26.4 ms | 494.9 ms | 3 159 585 |
| natural order + LDLT | 75.0 ms | 12240.2 ms | 26 766 939 |
| **block Cholesky（默认）** | 249.0 ms | **147.7 ms** | 3 054 570 |

`BlockSparseCholeskySolver` 是按变量块（3/6/9 维）消元的 left-looking 块 Cholesky，
factorize 比标量 LDLT 快 3 倍多，解完全一致（`./g2o_slam2d block` 校验 |dx - dx_ref| ≤ 1.9e-11）。
它是 `Optimizer` 的默认求解器，块大小不统一时自动回退到 `SparseCholeskySolver`。

另外试过但更差的：`COLAMD` 排序（factorize 56 s）、
`ConjugateGradient` + 不完全 Cholesky（200 次迭代仍未收敛，残差 8e-5）。

踩过的坑：Eigen 的 `AMDOrdering` 内部会算 `A + A^T`，
把**对称**的块邻接矩阵传进去会让它退化成恒等置换（填充从 3M 涨到 26M）；
必须只给下三角，而且对角块要显式放进去，否则度算不对。

## 可视化

```bash
cd build
./g2o_slam2d slam2d > ../log/optimize_2d.log
./g2o_slam2d slam3d > ../log/optimize_3d.log
cd ../visual && python3 trajectory_plot.py
```

产出 `preview.png`（顶部预览）、`trajectory_2d.png`、`trajectory_3d.png`、`error_curves.png`。

## 架构

`src/core` 分为五层 + 一个扩展模块，依赖方向严格单向：

```
base    -> types -> variable / factor -> graph -> linear -> solver -> optimizer
                                    \-> marginalization (依赖 graph 与 linear, 由 optimizer 可选调用)
```

| 模块 | 职责 |
| :--- | :--- |
| `core/base` | 横切基础设施：日志（`LogLevel` + 可替换 sink）与断言，不依赖任何模块 |
| `core/types` | 公共类型、维度与索引、配置项 |
| `core/variable` | 变量抽象与更新语义（`Plus` / `Minus` / `Clone` / Jet 状态） |
| `core/factor` | 残差模型、变量依赖、信息矩阵 / 鲁棒核 |
| `core/factor/jacobian` | 雅可比计算策略：数值微分 / 解析微分 / 自动微分（对偶数，支持 3d 流形） |
| `core/graph` | 因子图领域模型（增删变量与因子、结构指纹） |
| `core/linear` | `VariableIndex` + `HessianStructure` + `LinearSystemAssembler` |
| `core/solver` | 线性求解器抽象（块稀疏 / 稀疏 / 稠密 Cholesky，符号分析缓存） |
| `core/optimizer` | `Optimizer` 编排 + 算法策略（GN / LM）+ 收敛判断 + 状态更新 |
| `core/marginalization` | Schur 补边缘化 + 线性先验因子 |

一次优化的数据流：

```
因子图 -> 建立变量索引 -> 因子线性化与雅可比计算 -> 装配稀疏 H、b
       -> 线性求解器求 dx -> 状态更新器更新变量 -> 收敛判断 -> 算法策略决定下一轮
```

分层带来的几条硬约束：

- `factor` 不知道优化算法，也不知道求解器
- `linear` 不知道具体求解器，`solver` 不知道因子图
- `optimizer` 只做编排，算法细节在 `OptimizationAlgorithm` 里
- `graph` 只是领域模型，不承担线性化与求解

## 修复记录

| # | 问题 | 现象 / 根因 |
| :--- | :--- | :--- |
| 1 | 装配 `b` 时用了未加权的 `Error()`，而 `J` 已乘 `sqrt_info` | H 与 b 来自不同目标函数，迭代方向错 |
| 2 | 收敛判据把“误差上升”当成 `Converged` | 3D 第 4 轮误差 70368 → 74660 就被判收敛，就是“加 sqrt_info 后变慢/不对”的根因 |
| 3 | 3D 旋转残差误用绝对位姿 `v_a` | `v_b` 的旋转完全不受约束 |
| 4 | `Pose3D::TransformFrom` 算成了 `pose⁻¹∘self` | 相对位姿方向反了 |
| 5 | g2o `VERTEX_SE3:QUAT` 少读四元数 `w` 分量 | 3D 初值旋转错误 |
| 6 | 因子 `Dim()==2` 却返回 3x2 雅可比 | 断言开启时直接 abort |
| 7 | `killian.g2o` 信息矩阵分量顺序非标准 | 按 g2o 标准顺序读出来特征值 −61.8，`llt()` 静默给出垃圾 `sqrt_info` |
| 8 | 2D 用例优化前后都写进 `optimized.txt` | `original.txt` 从未更新 |
| 9 | 装配时块被写到 H 的上三角，而 `SimplicialLDLT<Lower>` 只读下三角 | killian 的 3995 条边全是 `a > b`，35919 个非对角元素全被丢弃，H 退化成对角矩阵（1492 轮迭代、误差 24263）；修复后 4 轮、误差 5172。torus3d 也有 72 条边受影响 |
| 10 | `H_prior` 半正定时 `LLT` 失败被当成边缘化失败 | 局部子图没有绝对锚定时 Schur 补是秩亏的（保留链整体还缺一个刚体自由度，2D 是 3 个零特征值），`./g2o_slam2d marginalization` 报 `H_prior is not positive definite`；改成 `LLT` 失败后回退特征分解，零特征方向留全零行，等价的“该方向不加约束” |

性能上：解析雅可比策略把单轮线性化从 93 ms 降到 15 ms，
求解器缓存符号分析后每轮只做数值分解，整体单轮 300 ms → 200 ms。

## TODO

- 块 Cholesky 的符号分析还可以更快（现在是 O(Σ|col|²) 的简单消元，可以换成 elimination tree）
- 块大小只支持 3/6/9 且要求统一，混合维度的图会回退到标量求解器

## 最后

1. 有问题可以在 issues 上提
2. 如果有自己的修改，也建议放到 issues 上开放出来
