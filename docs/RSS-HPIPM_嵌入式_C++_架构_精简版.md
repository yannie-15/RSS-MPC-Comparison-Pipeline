# RSS 单精度规划器的嵌入式接入

[配置与调用示例](../cpp_ocp_qcqp/docs/user-guide.md#配置与单步调用) · [模型与约束](../cpp_ocp_qcqp/docs/architecture.md) · [Cortex-M4F 构建命令](../cpp_ocp_qcqp/docs/user-guide.md#cortex-m4f-编译与链接检查)

## 选择规划器

| 任务 | 应用包含的头文件 | 模型与求解 | 参考窗口每行的含义 |
| --- | --- | --- | --- |
| P6 位置跟踪 | [`rss/position_planner.hpp`](../cpp_ocp_qcqp/include/rss/position_planner.hpp) | [`PositionBackend<K, N>`](../cpp_ocp_qcqp/include/rss/detail/position_backend.hpp) | 世界系位姿 `[x, y, yaw]`，单位 m、m、rad |
| V3 速度跟踪 | [`rss/velocity_planner.hpp`](../cpp_ocp_qcqp/include/rss/velocity_planner.hpp) | [`VelocityBackend<K, N>`](../cpp_ocp_qcqp/include/rss/detail/velocity_backend.hpp) | 车体系速度 `[vx, vy, ω]`，单位 m/s、m/s、rad/s |

应用通过对应的规划器头文件获得 `rss::RobotConfig<N>`。两个头文件可以同时包含。P6 预测六维的位姿误差和体速度，V3 预测三维体速度。两者都以三维体速度增量为控制量，使用单精度 HPIPM 和 BLASFEO。

## 启动时确定尺寸和配置

1. 用正整数模板参数 `<K, N>` 指定预测步数和车轮数。例如 `rss::PositionPlanner<20, 4>` 为四轮底盘预测 20 步，有 21 个状态和 20 组增量。HPIPM 自身的 `dim_.N` 表示预测步数，对应这里的 `K`。
2. 在 `rss::RobotConfig<N>` 中填写采样周期、N 行轮心坐标、轮速上限、转向角速率上限和任务权重。P6 使用 `Q`，V3 使用 `Q_v`，两者都使用增量权重 `R` 和正则化权重 `proximal_weight`。
3. 用配置对象构造规划器，在多个控制周期中复用。后端持有配置的引用，并在构造时写入固定矩阵。配置对象应比规划器存活更久，并在使用期间保持内容固定。

## 每个采样周期调用一次

下面两个函数分别接收已经构造好的规划器。输入的 `pose` 是当前世界系位姿，`measured` 是实测体速度。参考窗口的第 0 行对应测量时刻，第 20 行对应 20 个采样周期后。输出复制到调用方的 `next` 数组，供系统独立校验。

```cpp
#include "rss/position_planner.hpp"
#include "rss/velocity_planner.hpp"
#include <algorithm>

void positionStep(rss::PositionPlanner<20, 4>& planner,
                  const float (&pose)[3], const float (&pose_ref)[21][3],
                  const float (&measured)[3], float (&next)[3])
{
    planner.calculate(pose, pose_ref, measured);
    std::copy_n(planner.velocity(), 3, next);
}

void velocityStep(rss::VelocityPlanner<20, 4>& planner,
                  const float (&pose)[3], const float (&velocity_ref)[21][3],
                  const float (&measured)[3], float (&next)[3])
{
    planner.calculate(pose, velocity_ref, measured);
    std::copy_n(planner.velocity(), 3, next);
}
```

`calculate()` 的第四个参数指定 RSS 外层轮数，默认为 2。每轮都优化同一个预测窗口。

1. `prepareMpcStep()` 处理本周期输入。P6 根据实测航向构造旋转矩阵和位姿误差方程，V3 取参考窗口中第 1 到 K 行体速度。
2. 规划器将 `u_[K][3]` 置零。首轮锚点对应全窗口保持当前体速度。
3. 每轮 `solveConvexSubproblem()` 从当前增量序列递推锚点速度，更新目标和车轮约束，调用 `SPEED_ABS` 求解，并将本轮增量写回 `u_`。
4. `velocity()` 返回指向规划器内部 `next_velocity_[3]` 的指针。三个分量等于实测体速度加末轮的 `u_[0]`，下一次调用会更新这块存储。

## 估算目标板内存

| 存储位置 | 内容 | 如何估算 |
| --- | --- | --- |
| 规划器对象 | `u_[K][3]`、`next_velocity_[3]`、后端和 HPIPM 结构体 | 用目标编译器的 `sizeof` 计算对象大小 |
| 后端成员 | 锚点速度 `anchor_[K+1][3]`、约束线性项 `qq_`，以及 P6 的 `rotation_dt_`、`bias_` 或 V3 的 `reference_` | 已包含在规划器对象大小中 |
| 常驻堆内存 | HPIPM 维度、问题、参数、解和工作区的 5 个缓冲区 | 构造时按对应的 `*_memsize()` 分配，跨周期复用 |
| 初始化临时内存 | `setWheelHessians()` 组装固定二次项时分配的浮点数组 | 计入构造期间的堆峰值 |
| 运行栈和调用方存储 | 求解函数的局部数组、参考窗口、测量值、输出与任务栈 | 结合对象的实际放置位置测量栈峰值 |

每轮求解都在已分配的缓冲区中重新初始化解和工作区。确定 K 和 N 后，应分别测量启动阶段与连续运行时的峰值，包含分配器开销，并为系统任务和中断留出余量。

## Cortex-M4F 验证范围

[交叉编译配置](../cpp_ocp_qcqp/cmake/cortex-m4f.cmake) 使用 Cortex-M4、FPv4-SP-D16、hard-float ABI 和 newlib-nano。[链接检查程序](../cpp_ocp_qcqp/tests/embedded_link.cpp) 分别实例化 P6 与 V3。两个目标使用通用系统调用桩，`arm-none-eabi-size` 报告静态段大小。

板级工程需提供启动代码、链接脚本、堆栈和运行库支持。实机接入前，在目标板上测量最坏计算时间，独立核验输入、控制与预测状态的数值有效性、原始物理约束、初值和动力学一致性，以及下一步实际轮速与转向速率。
