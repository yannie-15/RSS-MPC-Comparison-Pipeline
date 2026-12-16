# RSS 转向轮底盘运动规划器

每个采样周期输入当前测量值和一段参考序列，规划器计算下一步车体速度 `[vx, vy, ω]`。根据上层提供的参考量选择一个规划器。

| 任务 | C++ 类型 | 每行参考数据 |
| --- | --- | --- |
| P6 沿指定轨迹行驶，纠正位置和航向偏差 | [`rss::PositionPlanner<K, N>`](cpp_ocp_qcqp/include/rss/position_planner.hpp) | 世界系位姿 `[x, y, yaw]`，单位 m、m、rad |
| V3 跟随纵向、横向和转动速度指令 | [`rss::VelocityPlanner<K, N>`](cpp_ocp_qcqp/include/rss/velocity_planner.hpp) | 车体系速度 `[vx, vy, ω]`，单位 m/s、m/s、rad/s |

## 接入 CMake

将 `cpp_ocp_qcqp/` 放在应用的 `CMakeLists.txt` 和 `main.cpp` 旁。链接 `rss_ocp_qcqp` 即可使用 C++17 头文件和单精度 HPIPM 求解库。

```cmake
cmake_minimum_required(VERSION 3.20)
project(rss_app LANGUAGES C CXX)
add_subdirectory(cpp_ocp_qcqp)
add_executable(rss_app main.cpp)
target_link_libraries(rss_app PRIVATE rss_ocp_qcqp)
```

## 配置与调用

`K` 是预测步数，`N` 是车轮数。下面的 `main.cpp` 用同一份四轮配置分别演示 P6 直行和 V3 转弯。实际接入时只需创建所选的规划器。

```cpp
#include "rss/position_planner.hpp"
#include "rss/velocity_planner.hpp"
#include <iostream>

int main()
{
    constexpr int K = 20, N = 4;
    rss::RobotConfig<N> cfg{
        0.01F,  // control_period_s
        {{ 0.3275F,  0.1675F}, {-0.3275F,  0.1675F},  // wheel_positions_m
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

**启动时配置一次。** `control_period_s` 是采样周期，`wheel_positions_m` 的每行是一个轮心相对车体旋转中心的坐标 `[x, y]`（m）。按底盘参数填写轮速上限（m/s）和转向角速率上限（rad/s）。规划器持有 `cfg` 的引用，使用期间请保持配置对象有效且内容固定。

| 权重 | 作用 | 默认值 |
| --- | --- | --- |
| `Q` | P6 的 x、y、航向误差 | 零矩阵 |
| `Q_v` | V3 的 vx、vy、ω 误差 | 单位矩阵 |
| `R` | 两种任务的体速度增量 | 零矩阵 |
| `proximal_weight` | RSS 每轮相对锚点的正则项 | 0.01 |

前三项均为 3×3 对称半正定矩阵。示例给 `Q` 和 `R` 设置了对角权重，`Q_v` 使用默认值。

**每个周期调用一次。** 复用规划器，更新实测值和参考窗口。

1. `pose` 是当前世界系位姿，V3 可传全零数组。`measured` 是当前实测体速度。两者均为 `float[3]`。
2. `pose_ref` 和 `velocity_ref` 的形状均为 `float[K+1][3]`。本例的 21 行中，第 0 行对应当前时刻，第 1 行对应 10 ms 后，第 20 行对应 200 ms 后。P6 用第 0 行计算初始误差，航向以弧度表示，跨越 ±π 时先展开角度。V3 从实测速度出发，跟踪第 1 至 K 行。
3. `calculate()` 默认执行两轮 RSS，每轮采用 HPIPM 的 `SPEED_ABS` 原生参数。第四个参数可指定正整数轮数，例如 `p6.calculate(pose, pose_ref, measured, 3)`。
4. `velocity()` 给出下一步体速度，等于实测体速度加上末轮的首步增量。指针指向规划器内部的三个 `float`，下次计算会更新它们。需要留存时先复制。

## 编译运行

在 Windows 上将 MinGW-w64 UCRT64、CMake 和 Ninja 加入 `PATH`。从应用目录运行以下命令。

```powershell
cmake -S . -B build -G Ninja -DCMAKE_C_COMPILER=gcc -DCMAKE_CXX_COMPILER=g++ -DCMAKE_BUILD_TYPE=Release
cmake --build build --target rss_app
./build/rss_app.exe
```

本例中，P6 的下一步体速度约为 `[0.6, 0, 0]`，V3 约为 `[0.6, 0, 0.015]`。最后一个分量是角速度，单位 rad/s。

<details>
<summary>直接运行仓库自带的单步示例</summary>

在仓库根目录打开 PowerShell，编译并运行 [paper_demo.cpp](cpp_ocp_qcqp/example/paper_demo.cpp)。

```powershell
cmake -S cpp_ocp_qcqp -B build -G Ninja -DCMAKE_C_COMPILER=gcc -DCMAKE_CXX_COMPILER=g++ -DCMAKE_BUILD_TYPE=Release
cmake --build build --parallel 4
ctest --test-dir build --output-on-failure
./build/rss_ocp_qcqp_demo.exe --tracking-mode position
./build/rss_ocp_qcqp_demo.exe --tracking-mode velocity
```

</details>

[计算流程与公式](cpp_ocp_qcqp/docs/architecture.md) · [嵌入式接入与内存估算](docs/RSS-HPIPM_嵌入式_C++_架构_精简版.md)
