# RSS 规划器用户手册

[构建与运行](../README.md) · [配置与单步调用](#配置与单步调用) · [参考窗口](#参考窗口) · [嵌入式检查](#cortex-m4f-编译与链接检查)

## 配置与单步调用

选择规划器时，先确定上层提供的参考量。P6 跟踪机器人应到达的位置和航向，V3 跟踪机器人应具有的纵向、横向和转动速度。初始航向相同时，机器人从两个位置执行相同的体速度序列，会保留原有的位置偏差。需要纠正位置偏差时，使用 P6。

### 一个完整的 C++17 示例

下面的程序给两个规划器相同的初始位姿和速度。P6 的参考沿世界系 x 轴前进，V3 的参考在前进中逐渐增加角速度。各自打印一次计算得到的下一步体速度。只使用一个任务时，包含对应的头文件并创建该规划器即可。

```cpp
#include "rss/position_planner.hpp"
#include "rss/velocity_planner.hpp"
#include <iostream>

int main()
{
    constexpr int K = 20, N = 4;
    rss::RobotConfig<N> cfg{
        0.01F,
        {{ 0.3275F,  0.1675F}, {-0.3275F,  0.1675F},
         {-0.3275F, -0.1675F}, { 0.3275F, -0.1675F}}
    };
    cfg.max_wheel_speed_mps = 5.0F;
    cfg.max_wheel_steering_rate_rad_per_s = 15.707963F;
    for (int j = 0; j < 3; ++j) {
        cfg.Q[j][j] = j < 2 ? 30.F : 1.F;
        cfg.R[j][j] = 0.3F;
    }

    rss::PositionPlanner<K, N> p6(cfg);
    rss::VelocityPlanner<K, N> v3(cfg);
    const float pose[3]{0.F, 0.F, 0.F};
    const float body_velocity[3]{0.6F, 0.F, 0.F};
    float pose_ref[K + 1][3]{};
    float velocity_ref[K + 1][3]{};
    for (int k = 0; k <= K; ++k) {
        const float t = k * cfg.control_period_s;
        pose_ref[k][0] = 0.6F * t;
        velocity_ref[k][0] = 0.6F;
        velocity_ref[k][2] = 1.5F * t;
    }

    p6.calculate(pose, pose_ref, body_velocity);
    v3.calculate(pose, velocity_ref, body_velocity);
    const float* p = p6.velocity();
    const float* v = v3.velocity();
    std::cout << "P6 " << p[0] << ' ' << p[1] << ' ' << p[2] << '\n';
    std::cout << "V3 " << v[0] << ' ' << v[1] << ' ' << v[2] << '\n';
}
```

在仓库的 [CMake 项目](../CMakeLists.txt) 中，应用目标链接 `rss_ocp_qcqp` 即可获得头文件路径和求解库。参考 [paper_demo.cpp](../example/paper_demo.cpp) 及其构建目标 `rss_ocp_qcqp_demo`。

### 预测步数与迭代轮数

用模板参数 `<K, N>` 指定预测步数和车轮数。例如，`rss::PositionPlanner<20, 4>` 为四轮底盘预测 20 步。每次调用 `calculate()` 时可以用第四个参数指定 RSS 迭代轮数，默认 2 轮。每一轮都优化同一个预测窗口。

仓库的四轮示例使用 CMake 配置项 `RSS_CPP_PREDICTION_HORIZON` 指定 K，默认值为 20。同一个应用可以实例化多种尺寸的规划器。

### RobotConfig 参数

[位置头文件](../include/rss/position_planner.hpp) 和 [速度头文件](../include/rss/velocity_planner.hpp) 各自提供 `rss::RobotConfig<N>`。可单独包含任一头文件，也可像上面的示例一样同时包含，用同一份四轮配置构造两个规划器。

| 字段 | 含义 | 示例值 |
| --- | --- | --- |
| `control_period_s` | 相邻采样时刻的间隔，单位 s | 0.01 |
| `wheel_positions_m[i]` | 车体坐标系下第 i 个轮心相对旋转中心的 `[x, y]`，单位 m | 第一轮为 `[0.3275, 0.1675]` |
| `max_wheel_speed_mps` | 单轮线速度上限，单位 m/s | 5 |
| `max_wheel_steering_rate_rad_per_s` | 单轮转向角速率上限，单位 rad/s | 约 5π |
| `Q` | P6 位姿误差权重，顺序为 x、y、航向 | diag(30, 30, 1) |
| `Q_v` | V3 速度误差权重，顺序为 vx、vy、ω | 默认单位矩阵 |
| `R` | 每步体速度增量的权重 | diag(0.3, 0.3, 0.3) |
| `proximal_weight` | 每轮 RSS 控制序列相对锚点的正则化权重 | 默认 0.01 |

`Q`、`Q_v`、`R` 均为 3×3 对称半正定矩阵。直接创建 `rss::RobotConfig<N> cfg{};` 时，`Q` 和 `R` 初值为零，按任务填写所需权重及机器人参数。V3 的单位权重可作为调试起点。

**配置的生命周期要覆盖规划器。** C++ 规划器持有配置引用，在构造时分配 HPIPM 工作区并写入固定矩阵。让配置在使用期间保持原值，跨控制周期复用同一规划器。每套参数对应一个独立的规划器实例。

## 参考窗口

以本次测量时间为 `t0`，采样周期为 `dt`，预测步数为 `K`。每次调用 `calculate()` 都传入三个数组。

| 参数 | C++ 形状 | 含义 |
| --- | --- | --- |
| `pose` | `float[3]` | 当前世界系 `[x, y, yaw]`，单位 m、m、rad。V3 的预测使用体速度 |
| `reference` | `float[K+1][3]` | 第 k 行对应 `t0 + k × dt`。P6 填世界系位姿，V3 填车体系速度 |
| `body_velocity` | `float[3]` | 当前实测 `[vx, vy, ω]`，单位 m/s、m/s、rad/s |

当 K 为 20、dt 为 10 ms 时，窗口有 21 行。第 0 行对应当前时刻，第 1 行对应 10 ms 后，第 20 行对应 200 ms 后。第一个控制增量连接当前速度和第 1 步速度。

- **P6** 用当前位姿减去第 0 行参考得到初始误差。航向参考使用连续的弧度值。跨越 ±π 时先展开角度，保持相邻采样点连续。
- **V3** 将第 1 至 K 步预测体速度逐行对齐第 1 至 K 行速度参考。若原始数据是世界系速度，先选定参考航向 ψ，并在每个采样时刻计算 `vx = cos(ψ)·vx_world + sin(ψ)·vy_world`、`vy = −sin(ψ)·vx_world + cos(ψ)·vy_world`，角速度沿用原值。

`calculate()` 返回 `void`。每个新周期从全零速度增量开始，每轮把本轮控制序列用作下一轮锚点。计算过程见[模型与约束](architecture.md)。

`velocity()` 指向规划器内部的三个 `float`，其值为当前体速度加末轮第一组速度增量。每个控制周期读入新的测量值和参考窗口，再调用一次 `calculate()`。需要保存本步结果时，在下一次调用或对象销毁前复制这三个值。

## Cortex-M4F 编译与链接检查

将 Arm GNU Toolchain、CMake 和 Ninja 加入 `PATH`，使用带 newlib-nano 的工具链。在仓库根目录执行以下命令。

```powershell
cmake -S cpp_ocp_qcqp -B cpp_ocp_qcqp/build/m4f-check -G Ninja "-DCMAKE_TOOLCHAIN_FILE=cmake/cortex-m4f.cmake" -DCMAKE_BUILD_TYPE=Release
cmake --build cpp_ocp_qcqp/build/m4f-check --parallel 4
arm-none-eabi-size cpp_ocp_qcqp/build/m4f-check/rss_position_link_check cpp_ocp_qcqp/build/m4f-check/rss_velocity_link_check
```

[工具链配置](../cmake/cortex-m4f.cmake) 使用 Cortex-M4、FPv4-SP-D16 和 hard-float ABI。[两个链接目标](../tests/embedded_link.cpp) 分别实例化 P6 和 V3，采用通用运行库桩。`arm-none-eabi-size` 给出静态段大小。评估 RAM 时还需计入 HPIPM 动态缓冲区、构造时的临时数组和调用栈。

**实机接入前**，在目标板上验证启动代码、驱动、内存峰值和最坏计算时间。控制系统还须独立核验输出数值、原始物理约束、预测动力学及下一步执行器指令。
