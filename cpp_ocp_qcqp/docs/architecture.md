# RSS 单精度 OCP-QCQP 的计算流程

[单步示例](../example/paper_demo.cpp) 选择一个规划器。P6 和 V3 分别在各自的后端中构造模型、设置车轮约束并调用 HPIPM 单精度接口。

| 任务 | 入口 | 模型构造 | 每步状态 |
| --- | --- | --- | --- |
| P6 位置跟踪 | [`PositionPlanner<K, N>`](../include/rss/position_planner.hpp) | [`PositionBackend<K, N>`](../include/rss/detail/position_backend.hpp) | 世界系位姿误差及体速度，共 6 项 |
| V3 速度跟踪 | [`VelocityPlanner<K, N>`](../include/rss/velocity_planner.hpp) | [`VelocityBackend<K, N>`](../include/rss/detail/velocity_backend.hpp) | 体速度，共 3 项 |

`K` 表示预测步数，`N` 表示车轮数。两个规划器头文件各自包含对应的后端，后端通过前向声明引用 `RobotConfig<N>`。每个头文件用自己的 `#ifndef` 保护整份文件，另用共同的 `RSS_ROBOT_CONFIG_DEFINED` 保证同时包含两个头文件时只定义一次配置类型。规划器借用配置，配置对象在规划器使用期间应保持有效且内容固定。

## 一次控制周期

`calculate()` 从同一组实测值和参考序列出发，默认进行两轮 RSS 迭代。每轮优化同一个预测窗口，每次调用 HPIPM 都可能执行多次内点迭代。

1. `prepareMpcStep()` 准备参考数据，P6 还会更新本周期的航向旋转矩阵和位姿误差方程。
2. 将整个速度增量数组 `u_` 置零，初始锚点对应保持当前体速度。
3. `solveConvexSubproblem()` 先读取 `u_`，更新转向约束和正则项，再把新解写回 `u_`。下一轮直接读取这份序列。
4. 完成指定轮数后，`velocity()` 给出实测体速度加上末轮第一组增量。

规划器执行指定轮数，前一轮的 NaN 或 Inf 也可能传入下一轮。C 桥接在返回末轮结果时检查数值是否有限。下一控制周期从新的实测值和全零增量重新开始。

## 参考时刻与预测状态

令 $p_k$ 为世界系位姿，$\nu_k$ 为体速度。第 $k$ 行参考对应 $t_0+k\Delta t$。决策量 $u_k=\nu_{k+1}-\nu_k$ 对应从第 $k$ 步到第 $k+1$ 步的转移。窗口内有 $K$ 组增量和 $K+1$ 个状态。

**P6** 令 $e_0=p_0-p^{ref}_0$。预测时固定本周期实测航向 $\psi_0$，用当前阶段的速度 $\nu_k$ 推进误差。$C(\psi_0)$ 旋转平移分量，保持角速度分量不变。

$$
e_{k+1}=e_k+\Delta t\,C(\psi_0)\nu_k+p_k^{ref}-p_{k+1}^{ref}
$$

任务项为 $e_{k+1}^{\mathsf T}Qe_{k+1}$。预测状态前三项是误差，恢复预测位姿时要加回同一时刻的参考。

**V3** 只递推 $\nu_{k+1}=\nu_k+u_k$。任务项使用 $\nu_{k+1}-\nu^{ref}_{k+1}$ 和权重 $Q_v$。第 1 到 K 行体速度参考依次对应第 1 到 K 个预测速度。

## 目标与车轮约束

单精度求解时，以本轮锚点为原点。令 $\hat\nu_0=\nu_0$，$\hat\nu_{k+1}=\hat\nu_k+\hat u_k$，HPIPM 求解 $\delta u_k=u_k-\hat u_k$ 和 $\delta\nu_k=\nu_k-\hat\nu_k$。位姿误差保持原坐标。已知初值直接代入首步方程，HPIPM 的第 0 阶段只含控制量。仿真导出的第 0 行记录初值。第 1 到 K 阶段的状态维度分别为 P6 的 6 和 V3 的 3。

HPIPM 使用带 $1/2$ 系数的二次型。P6 的位姿误差块写入 $2Q$，动力学常数项包含 $\Delta t C(\psi_0)\hat\nu_k$。V3 写入 $2Q_v$ 和线性项 $2Q_v(\hat\nu_{k+1}-\nu^{ref}_{k+1})$。控制代价 $u_k^{\mathsf T}Ru_k$ 和正则项 $\rho\lVert u_k-\hat u_k\rVert^2$ 展开得到矩阵 $2(R+\rho I)$、线性项 $2R\hat u_k$。省略与决策变量无关的常数。每轮从 HPIPM 读取控制偏差，加回锚点增量后写入 `u_`。

两个后端使用相同的车轮运动学，将体速度映射为各轮速度。P6 将车轮约束的速度系数写入状态的第 3–5 列，V3 写入第 0–2 列，列下标从 0 开始。

| 构造阶段 | 工作 |
| --- | --- |
| 创建对象 | `setWheelHessians()` 根据轮位写入固定二次项 |
| 每轮 RSS | `updateWheelConstraints()` 设置首步线性转向限制、第 1 到 K 步的轮速上限和 K 次转移的凸转向约束 |

对单轮映射 $H$，令 $a=H\hat\nu_k$，$b=H\hat\nu_{k+1}$。轮速不等式 $\lVert a+H\delta\nu_k\rVert^2\leq v_{max}^2$ 的缩放因子取 $v_{max}^2$，当其为零时取 1。将不等式两边同时除以这个因子。

对任一侧转向矩阵 $T$，凸代理的状态线性项为 $-H^{\mathsf T}(Tb+T^{\mathsf T}a)$，控制线性项为 $-H^{\mathsf T}T^{\mathsf T}a$，上界为 $a^{\mathsf T}Tb$。首步 $\delta\nu_0=0$，当该车轮初始速度的模大于 $10^{-12}$ m/s 时，后端还会写入首步转向锥的线性约束。测试用物理坐标下独立构造的稠密表达式核对实际传给 HPIPM 的约束值。

## 数值计算与存储

每个后端在构造时分配问题、解、参数和工作区的存储。每轮调用后端的 `solve()`，重用这些缓冲区，重新初始化解和工作区，再调用 `s_ocp_qcqp_ipm_solve()`。计算采用 32 位 `float` 和 `SPEED_ABS` 原生参数。

仿真时，[桥接层](../src/pipeline_bridge.cpp) 在控制计算结束后读取 HPIPM 工作区的末轮状态码，复制控制增量，并将预测速度偏差加回锚点速度。第一步预测速度来自 HPIPM 的状态变量，`velocity()` 由实测值和控制增量相加得到。有限精度及求解残差可能使两者略有不同。调用端仍须独立验证实际运动与执行器指令。接口和生命周期见[用户手册](user-guide.md)。
