# RSS 规划器用户手册

每个采样周期调用一次 `calculate()`，再用 `velocity()` 读取下一步的车体速度 `[vx, vy, ω]`。先根据上层提供的参考量选择规划器。

| 你希望底盘怎样运动 | 使用的规划器 | 每行参考数据 |
| --- | --- | --- |
| 沿指定轨迹行驶，并纠正位置和航向偏差 | [`rss::PositionPlanner<K, N>`](../include/rss/position_planner.hpp)（P6） | 世界系 `[x, y, yaw]`，单位 m、m、rad |
| 跟随给定的前进、侧移和转动速度 | [`rss::VelocityPlanner<K, N>`](../include/rss/velocity_planner.hpp)（V3） | 车体系 `[vx, vy, ω]`，单位 m/s、m/s、rad/s |

例如，底盘起点偏离路径 10 cm，后续体速度和航向都与参考完全一致，这 10 cm 的偏移仍会保留。要主动回到路径上，选 P6。

[运行仓库示例](../README.md#在-windows-上运行单步示例) · [接入自己的项目](#配置与单步调用) · [参考窗口](#参考窗口) · [读取结果](#读取结果) · [参数表](#机器人参数)

## 配置与单步调用

`K` 是预测步数，`N` 是车轮数。四轮示例的采样周期为 10 ms，预测 20 步。把 `cpp_ocp_qcqp/` 放在应用的 `CMakeLists.txt` 和 `main.cpp` 旁边。

**CMakeLists.txt**

```cmake
cmake_minimum_required(VERSION 3.20)
project(rss_app LANGUAGES C CXX)

add_subdirectory(cpp_ocp_qcqp)
add_executable(rss_app main.cpp)
target_link_libraries(rss_app PRIVATE rss_ocp_qcqp)
```

**main.cpp**

两种任务从相同的测量值出发。P6 的目标是沿世界系 x 轴直行，V3 的目标是保持前进速度并逐渐增大角速度。实际应用只需包含所选规划器的头文件并创建对应实例。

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
    cfg.max_wheel_speed_mps = 5.F;
    cfg.max_wheel_steering_rate_rad_per_s = 15.707963F;
    for (int j = 0; j < 3; ++j) {
        cfg.Q[j][j] = j < 2 ? 30.F : 1.F;
        cfg.R[j][j] = 0.3F;
    }

    rss::PositionPlanner<K, N> p6(cfg);
    rss::VelocityPlanner<K, N> v3(cfg);

    const float pose[3]{0.F, 0.F, 0.F};
    const float measured[3]{0.6F, 0.F, 0.F};
    float pose_ref[K + 1][3]{};
    float velocity_ref[K + 1][3]{};
    for (int k = 0; k <= K; ++k) {
        const float t = k * cfg.control_period_s;
        pose_ref[k][0] = 0.6F * t;
        velocity_ref[k][0] = 0.6F;
        velocity_ref[k][2] = 1.5F * t;
    }

    p6.calculate(pose, pose_ref, measured);
    v3.calculate(pose, velocity_ref, measured);
    const float* p = p6.velocity();
    const float* v = v3.velocity();
    std::cout << "P6 " << p[0] << ' ' << p[1] << ' ' << p[2] << '\n';
    std::cout << "V3 " << v[0] << ' ' << v[1] << ' ' << v[2] << '\n';
}
```

在 Windows 上，将 MinGW-w64 UCRT64、CMake 和 Ninja 加入 `PATH`，从应用目录运行以下命令。

```powershell
cmake -S . -B build -G Ninja -DCMAKE_C_COMPILER=gcc -DCMAKE_CXX_COMPILER=g++ -DCMAKE_BUILD_TYPE=Release
cmake --build build --target rss_app
./build/rss_app.exe
```

运行后会打印两行。P6 的下一步体速度约为 `[0.6, 0, 0]`，V3 约为 `[0.6, 0, 0.015]`。V3 的第三个数是 10 ms 后的角速度，单位为 rad/s。

## 参考窗口

每个周期更新三个输入数组。接口按固定尺寸的数组引用接收参数。若数据来自动态容器，先复制到下表对应的数组中。

| 参数 | 类型 | 填入的数据 |
| --- | --- | --- |
| `pose` | `float[3]` | 当前世界系位姿。V3 保留这个参数，传入全零数组即可 |
| `reference` | `float[K+1][3]` | 从当前时刻开始，按采样时间排列的 K+1 行参考 |
| `measured` | `float[3]` | 当前实测体速度 `[vx, vy, ω]`，两种任务都需要 |

**第 0 行是现在，第 1 行是下一步。** 本例中每组参考都有 21 行。

| 行号 | 相对当前时间 | P6 的 `pose_ref` | V3 的 `velocity_ref` |
| --- | --- | --- | --- |
| 0 | 0 ms | `[0, 0, 0]` | `[0.6, 0, 0]` |
| 1 | 10 ms | `[0.006, 0, 0]` | `[0.6, 0, 0.015]` |
| 20 | 200 ms | `[0.12, 0, 0]` | `[0.6, 0, 0.3]` |

P6 用实测位姿减去第 0 行参考得到初始误差。航向使用连续的弧度值，跨越 ±π 时先展开角度。V3 用 `measured` 作为初始速度，依次跟踪第 1 至 K 行参考。

若上层提供世界系平移速度，按每行的参考航向 ψ 转到车体系。纵向速度为 `cos(ψ)·vx_world + sin(ψ)·vy_world`，横向速度为 `−sin(ψ)·vx_world + cos(ψ)·vy_world`，角速度沿用原值。

## 读取结果

`calculate()` 返回 `void`。可用第四个参数指定 RSS 迭代轮数，例如 `p6.calculate(pose, pose_ref, measured, 3)`。默认 2 轮，每轮优化同一段参考。请传正整数，传入 0 或负数会跳过求解，输出保持当前体速度。

`velocity()` 给出**下一步体速度**，等于实测体速度加上末轮求得的第一组增量。输出指针指向规划器内部的三个 `float`。需要保留本步结果时，在下次调用或对象销毁前复制这三个值。

进入下一个采样周期时，复用已有的规划器，读取新的测量值，将参考窗口向前移动一行并补上新的末行。模型和迭代过程见[计算流程与公式](architecture.md)。

## 机器人参数

在构造规划器前填好 `rss::RobotConfig<N>`。规划器持有该对象的引用，使用期间应保持配置有效、内容固定。参数变化时，用新配置重新构造规划器。

| 字段 | 含义 | 上例取值 |
| --- | --- | --- |
| `control_period_s` | 采样周期，单位 s | 0.01 |
| `wheel_positions_m[i]` | 第 i 个轮心相对旋转中心的车体系坐标，单位 m | 第一个轮心为 `[0.3275, 0.1675]` |
| `max_wheel_speed_mps` | 单轮线速度上限，单位 m/s | 5 |
| `max_wheel_steering_rate_rad_per_s` | 单轮转向角速率上限，单位 rad/s | 约 5π |
| `Q` | P6 的 x、y、航向误差权重 | diag(30, 30, 1) |
| `Q_v` | V3 的 vx、vy、ω 误差权重 | 默认单位矩阵 |
| `R` | 三个体速度增量的权重 | diag(0.3, 0.3, 0.3) |
| `proximal_weight` | 每轮相对锚点的正则项权重 | 默认 0.01 |

`Q`、`Q_v`、`R` 应为 3×3 对称半正定矩阵。`RobotConfig` 中的 `Q` 和 `R` 默认都是零矩阵。上表中的轮位、限值与权重为示例配置，请按实际底盘和任务填写。
