# RSS 转向轮底盘运动规划器

给定底盘当前的运动状态和接下来一段时间的目标，规划器会计算**下一个采样时刻的车体速度** `[vx, vy, ω]`。其中 `vx` 是前进速度，`vy` 是横向速度，单位均为 m/s，`ω` 是角速度，单位为 rad/s。

## 1. 选择规划器

假设底盘应该沿一条直线前进，当前速度已经达标，但车身位于目标线左侧 2 cm。你希望它接下来怎么走？

| 你的目标 | 选择 | 每个采样时刻需要提供的参考 |
| --- | --- | --- |
| 一边前进，一边回到目标线上 | [`PositionPlanner<K, N>`](cpp_ocp_qcqp/include/rss/position_planner.hpp)（P6） | 世界系位姿 `[x, y, yaw]`，单位 m、m、rad |
| 保持给定的前进、侧移和转动速度 | [`VelocityPlanner<K, N>`](cpp_ocp_qcqp/include/rss/velocity_planner.hpp)（V3） | 车体系速度 `[vx, vy, ω]`，单位 m/s、m/s、rad/s |

P6 预测 **3 个位姿误差和 3 个速度分量**。V3 只预测 **3 个速度分量**。当速度已经符合指令时，V3 会继续沿当前方向行驶。

## 2. 配置底盘

两个规划器的模板参数依次是预测步数 `K` 和车轮数 `N`。底盘参数填在 `rss::RobotConfig<N>` 中。

下图是四轮底盘的俯视图。以旋转中心 O 为原点，车头方向为 +x，左侧为 +y，逆时针转动为正。

```text
                     +x
                      ↑
       0  ●───────────┼───────────●  3
          │           │           │
  +y  ←───┼───────────O           │
          │                       │
       1  ●───────────────────────●  2
```

`wheel_positions_m[i]` 填第 i 个轮心相对 O 的 `[x, y]`，单位为米。例如，左前轮在 O 前方 327.5 mm、左侧 167.5 mm，填 `{0.3275F, 0.1675F}`。图中 0、1、2、3 依次对应左前、左后、右后、右前。

| 配置字段 | 如何填写 | 示例值 |
| --- | --- | --- |
| `control_period_s` | 两次控制更新之间的时间，单位 s | `0.01F` |
| `max_wheel_speed_mps` | 单轮线速度上限，单位 m/s | `5.F` |
| `max_wheel_steering_rate_rad_per_s` | 单轮转向角速率上限，单位 rad/s | `15.707963F` |
| `Q` | P6 的 x、y、航向误差权重 | diag(30, 30, 1) |
| `Q_v` | V3 的 vx、vy、ω 误差权重 | diag(1, 1, 1) |
| `R` | 每一步的速度增量权重 | diag(0.3, 0.3, 0.3) |
| `proximal_weight` | 每轮控制序列偏离当前锚点时的惩罚权重 | `0.01F` |

`Q`、`Q_v` 和 `R` 都是 3×3 对称半正定矩阵。初次使用可以从对角矩阵开始。提高 `Q[1][1]` 会让 P6 更重视世界系 y 方向的位置误差，提高 `Q_v[1][1]` 会让 V3 更重视车体系横向速度误差。提高 `R` 的对应权重通常会让该分量的速度变化更平缓。

默认构造时，`Q` 和 `R` 是零矩阵，`Q_v` 是单位矩阵。示例权重用于演示，请按底盘和任务选择实际参数。

<a id="配置与调用"></a>

## 3. 每个周期调用一次

启动时创建配置和规划器，之后重复使用。规划器持有配置的引用，使用期间请保持配置有效且内容固定。

```cpp
// P6 位置跟踪
p6.calculate(pose, pose_ref, measured);
const float* p6_next = p6.velocity();

// V3 速度跟踪
v3.calculate(velocity_ref, measured);
const float* v3_next = v3.velocity();
```

| 输入 | C++ 数组 | 数据来源 |
| --- | --- | --- |
| `pose` | `float[3]` | 仅 P6 需要定位系统给出的世界系位姿 |
| `pose_ref` 或 `velocity_ref` | `float[K+1][3]` | 上层规划给出的位姿或速度序列，按时间先后排列 |
| `measured` | `float[3]` | 里程计或状态估计器给出的当前实测体速度 |

V3 也可以在构造时绑定测速函数 `readVelocity`。函数签名为 `void readVelocity(float (&v)[3])`，按 `[vx, vy, ω]` 写入实测值。每次调用 `calculate(velocity_ref)` 时读取一次，两轮 RSS 共用这次测量。

```cpp
rss::VelocityPlanner<20, 4> v3(cfg, readVelocity);  // 初始化时绑定
v3.calculate(velocity_ref);                         // 每个周期传入速度序列
```

**预测步数 K 决定向前看多久。** 例如 `PositionPlanner<20, 4>` 为四轮底盘预测 20 步。采样周期为 10 ms 时，窗口覆盖 200 ms。加上当前时刻，一共要准备 21 行参考。

| 调用时刻 | `reference[0]` | `reference[1]` | … | `reference[20]` |
| --- | --- | --- | --- | --- |
| 0 ms | 0 ms | 10 ms | … | 200 ms |
| 10 ms | 10 ms | 20 ms | … | 210 ms |

第 0 行预留给当前时刻，两个规划器都从第 1 行开始读取未来目标。P6 的航向参考应保持连续，跨越 ±π 时先展开角度。

**每次调用 `calculate()` 时，后端固定执行 2 轮 RSS。** 两轮优化同一个预测窗口，均使用单精度 HPIPM 的 `SPEED_ABS` 原生参数。

**`p6_next` 和 `v3_next` 分别给出下一步体速度。** `calculate()` 返回 `void`，调用后用 `velocity()` 读取结果。规划器已将首步速度增量加到实测速度上。下一次调用会更新这三个值，需要保留时先复制。下个周期重新读取测量值，并将参考窗口向前移动一行。

## 4. 运行四轮示例

下面的程序用两帧测量数据演示开头的场景。两帧相隔 10 ms，车身始终在直线左侧 2 cm，车头朝世界系 +x 方向，实测前进速度为 0.6 m/s。P6 的目标是沿 `y = 0` 直行，V3 的目标是保持 `[0.6, 0, 0]`。

<details>
<summary>展开完整的 C++17 示例和编译命令</summary>

把 `cpp_ocp_qcqp/`、`CMakeLists.txt` 和 `main.cpp` 放在同一目录下。示例同时创建两种规划器，实际接入时只需选择其中一种。

**CMakeLists.txt**

```cmake
cmake_minimum_required(VERSION 3.20)
project(rss_app LANGUAGES C CXX)
add_subdirectory(cpp_ocp_qcqp)
add_executable(rss_app main.cpp)
target_link_libraries(rss_app PRIVATE rss_ocp_qcqp)
```

**main.cpp**

```cpp
#include "rss/position_planner.hpp"
#include "rss/velocity_planner.hpp"
#include <iostream>

int main()
{
    // Set up once.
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

    // Replay two measurements, 10 ms apart.
    const float pose[2][3] = {{0.F, 0.02F, 0.F}, {0.006F, 0.02F, 0.F}};
    const float measured[2][3] = {{0.6F, 0.F, 0.F}, {0.6F, 0.F, 0.F}};
    for (int step = 0; step < 2; ++step) {
        float pose_ref[K + 1][3]{};
        float velocity_ref[K + 1][3]{};
        for (int k = 0; k <= K; ++k) {
            const float t = (step + k) * cfg.control_period_s;
            pose_ref[k][0] = 0.6F * t;
            velocity_ref[k][0] = 0.6F;
        }

        p6.calculate(pose[step], pose_ref, measured[step]);
        v3.calculate(velocity_ref, measured[step]);
        const float* p = p6.velocity();
        const float* v = v3.velocity();
        std::cout << "P6 " << p[0] << ' ' << p[1] << ' ' << p[2] << '\n';
        std::cout << "V3 " << v[0] << ' ' << v[1] << ' ' << v[2] << '\n';
    }
}
```

在 Windows 上将 MinGW-w64 UCRT64、CMake 和 Ninja 加入 `PATH`，从应用目录运行以下命令。

```powershell
cmake -S . -B build -G Ninja -DCMAKE_C_COMPILER=gcc -DCMAKE_CXX_COMPILER=g++ -DCMAKE_BUILD_TYPE=Release
cmake --build build --target rss_app --parallel 4
./build/rss_app.exe
```

</details>

**看输出的第二个速度分量 `vy`。** 下表是第一帧的示例运行结果，数值保留四位小数。

| 规划器 | vx (m/s) | vy (m/s) | ω (rad/s) | 如何理解 |
| --- | ---: | ---: | ---: | --- |
| P6 | 0.6120 | −0.0969 | 0.0000 | 负的横向速度表示向右修正，朝目标线移动 |
| V3 | 0.6000 | 0.0000 | 0.0000 | 速度已符合指令，保持直行 |

程序为两个规划器回放相同的输入。第二帧仍取自预设测量值。接入实际控制循环时，每帧使用新的传感器数据。规划输出用于后续控制决策，实际执行前需独立核验约束。

[仓库单步示例](cpp_ocp_qcqp/example/paper_demo.cpp) · [Planner 和 Backend 怎么配合](cpp_ocp_qcqp/docs/planner-backend.md) · [计算流程与公式](cpp_ocp_qcqp/docs/architecture.md) · [内存估算](docs/RSS-HPIPM_嵌入式_C++_架构_精简版.md#估算目标板内存)
