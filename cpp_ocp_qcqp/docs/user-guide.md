# RSS 规划器用户手册

[构建与运行](../README.md) · [配置与单步调用](#配置与单步调用) · [参考窗口](#参考窗口) · [变速转弯示例](#变速转弯示例) · [结果解读](#结果解读) · [C 接口](#c-接口) · [嵌入式检查](#cortex-m4f-编译与链接检查)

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

**预测长度和轮数在哪里设置**

| 使用场景 | 预测步数 K 和车轮数 N | 每步 RSS 迭代轮数 |
| --- | --- | --- |
| C++ 应用 | 实例化时写入模板参数，例如 `rss::PositionPlanner<20, 4>`。同一程序可创建多种尺寸的实例 | 调用 `calculate()` 时传入第 4 个参数，默认 2 |
| 仓库示例与 C 桥接 | CMake 配置项 `-DRSS_CPP_PREDICTION_HORIZON=20` 指定 K，示例和桥接使用四轮模型 | 单步示例使用 2 轮，C 接口创建句柄时指定轮数 |
| Python 闭环 | `--K` 与加载的 DLL 保持一致。修改桥接的 K 后重新编译，并将 `RSS_CPP_BRIDGE_DLL` 指向对应文件 | `--iters` 指定轮数，省略时按算法名取值 |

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

`calculate()` 返回 `void`。可用第四个参数指定正整数 RSS 轮数，默认 2 轮。每个新周期从全零速度增量开始，每轮把本轮控制序列用作下一轮锚点。计算过程见[模型与约束](architecture.md)。

`velocity()` 指向规划器内部的三个 `float`，其值为当前体速度加末轮第一组速度增量。每个控制周期读入新的测量值和参考窗口，再调用一次 `calculate()`。需要保存本步结果时，在下一次调用或对象销毁前复制这三个值。

## 变速转弯示例

按 [README](../README.md) 完成主机构建，在仓库根目录的 PowerShell 中运行。以下命令将车体速度参考和仿真结果保存到一个带时间戳的目录。前 0.4 s 逐步提速并开始转弯，中间 0.4 s 保持速度，随后逐步减小前进速度和角速度。

```powershell
$env:RSS_CPP_BRIDGE_DLL = (Resolve-Path ./cpp_ocp_qcqp/build/single/rss_cpp_bridge.dll).Path
$out = Join-Path ./test/velocity_tracking/runs (Get-Date -Format 'yyyyMMdd-HHmmss-fff')
New-Item -ItemType Directory -Path $out | Out-Null
$csv = Join-Path $out 'body_velocity.csv'
@'
time_s,vx_body_mps,vy_body_mps,omega_radps
0.00,0.60,0.00,0.00
0.40,0.90,0.00,0.30
0.80,0.90,0.00,0.30
1.20,0.60,0.00,0.00
'@ | Set-Content -LiteralPath $csv -Encoding ascii

python -m pipeline.main --seed 0 --K 20 --tracking-mode velocity --velocity-reference $csv --out $out
```

打开运行目录中的 `figures/body_velocity_tracking.png`。左列显示各分量的参考值和实际值，右列显示实际值减参考值。前两行单位为 m/s，第三行为 rad/s。

### 时间戳和输入格式

CSV 表头和列顺序按示例填写，时间单位为秒。至少提供两行有限数值，时间戳严格递增。[参考生成器](../../pipeline/velocity_tracking.py) 在给定区间内逐分量做线性插值。

**CSV 需要覆盖最后一个预测窗口。** 设任务执行 M 步，参考应覆盖从 0 到 `(M + K − 1) × dt`。本例的 100 次计算从 0.00 s 持续到 0.99 s，最后一次计算需要 1.19 s 的参考。参与跟踪误差统计的 100 个时刻是 0.01 s 至 1.00 s。

Python 按 `(3, T)` 存放整段参考。[适配器](../../pipeline/cpp_algorithm.py) 取出窗口后转为 C++ 使用的 `(K+1, 3)` 连续单精度数组。P6 的窗口越过轨迹终点时重复末端位姿，V3 使用 CSV 或恒定指令提供的完整窗口。

| 命令行参数 | 用法 |
| --- | --- |
| `--tracking-mode` | `position` 对应 P6，`velocity` 对应 V3 |
| `--K` | 预测长度，与所加载 DLL 的编译值一致 |
| `--iters` | 每个控制周期的 RSS 轮数，默认入口 `proposed-2iter-cpp` 取 2 |
| `--velocity-constant` | 车体系恒定指令，格式为 `"vx,vy,omega"`，与 `--velocity-reference` 二选一 |
| `--q-velocity`、`--r-control` | V3 的两组对角权重，例如 `--q-velocity "1,1,1" --r-control "0.3,0.3,0.3"` |
| `--out` | 指定结果根目录，程序在其下按算法和场景创建运行目录 |

## 结果解读

一个控制周期内，RSS 可能多次调用 HPIPM。仿真使用指定末轮的数值结果。读日志时先确认仿真完成了多少步，再看求解状态和跟踪误差。

| 位置 | 关注的内容 |
| --- | --- |
| `run_config.json` | 场景、机器人参数、权重、预测长度和求解设置 |
| `metrics.json` | 任务代价、跟踪误差和计时汇总 |
| `simulation_data.npz` | `states` 世界系位姿、`bodyVelocities` 体速度、`executedU` 实际采用的增量、`hpipm_status` 末轮状态 |
| `step_diagnostics.jsonl` | 每步的 `solver_call_count`、`hpipm_status`、`algorithm_step_time_s` 和可用的末轮预测数据 |

逐步日志每行的 `diagnostics` 对象中，`returned_u` 按 `(3, K)` 存放速度增量。P6 的 `returned_x` 按 `(K+1, 6)` 存放位姿误差和体速度，V3 的 `solver_raw_nu` 按 `(K+1, 3)` 存放体速度。读取第一个控制增量时，Python 取 `returned_u` 的第 0 列，C 接口取 `result.u` 的前三个元素。

### 跟踪精度与代价

- **P6**　`rmse` 为平面位置误差的均方根，单位 m。`rmseOrientation` 为航向误差的均方根，单位 rad。第 k 步以控制前位姿对齐同一时刻的参考。任务代价 `J` 累加位置、航向和到达该状态的控制增量代价，首步的到达增量取零。
- **V3**　`translationalVelocityRMSE_m_per_s` 统计平移速度向量误差，`angularVelocityRMSE_rad_per_s` 统计角速度误差。`J_v` 逐步累加执行后速度相对同一时刻参考的加权误差和当步增量代价。`velocity_errors` 保存三个分量的逐步误差。

两种任务的代价各自按实际仿真阶段累计。RSS 锚点正则项用于预测子问题。比较多次运行时，选取相同任务、参考、权重和时长下的同一指标。

### 求解状态与耗时

终端的 `validSteps` 显示已完成步数和计划步数。`metrics.json` 中的 `numSteps` 是已完成步数，`successRate` 是完成比例。若仿真提前结束，可在 `run_config.json` 的 `run_info` 中查看 `first_fail_step` 和 `failure_reason`，再定位 `step_diagnostics.jsonl` 中的对应记录。

`hpipmStatusCounts` 按各步末轮的原生状态码计数。例如，同一步可以有有限速度输出，且状态为 `1`（达到迭代上限）。末轮求解成功率为状态码 `0` 的次数除以全部已记录的末轮状态数。

`algorithmStepTimes` 以秒为单位记录各步 C++ `calculate()` 的耗时，覆盖参考处理、各轮建模和求解、下一步速度计算。桥接数据导出、Python 仿真、写文件和绘图在计时区间之外。完整任务可对全部正式步的原生时间求和。

## C 接口

[桥接头文件](../include/rss/pipeline_bridge.h) 使用四轮模型和 ABI 4。调用 `rss_cpp_abi_info_json()` 可核对单精度数据类型、预测长度、车轮数量和结构体大小。矩阵按行连续存放。

1. 填写 `RssCppConfig`。用 `rss_cpp_create_f32(&cfg, 2, "position", NULL)` 创建 P6 句柄，或用 `rss_cpp_create_f32(&cfg, 2, "velocity", velocity_q)` 创建 V3 句柄。最后一个参数指向 9 个连续的 `float`，传 `NULL` 时速度权重取单位矩阵。句柄持有配置副本。
2. P6 调用 `rss_cpp_solve()`，V3 调用 `rss_cpp_solve_velocity()`。两者都按顺序接收句柄、当前位姿、参考窗口、当前体速度和 `RssCppResult` 指针。
3. 每个周期复用句柄，在任务结束后调用 `rss_cpp_destroy(handle)`。若创建返回空指针或求解接口返回负值，调用 `rss_cpp_last_error()` 读取原因。

| 求解接口返回值 | 含义 | 可读取的信息 |
| --- | --- | --- |
| `0` | 输出数值有限 | 控制增量、预测状态、求解状态、轮数和计时 |
| `-1` | 指针、输入数据或任务类型有误 | 接口错误信息 |
| `-2` | 本步输出含 NaN 或 Inf | 末轮求解状态、轮数、计时和接口错误信息 |

`result.status` 记录 [HPIPM 原生状态码](../HPIPM-patched/include/hpipm_common.h)。常见值为 `0 SUCCESS`、`1 MAX_ITER`、`2 MIN_STEP`、`3 NAN_SOL`。`result.rounds_completed` 是本步调用 HPIPM 的次数，`result.total_calculate_time_seconds` 是原生计算总秒数。

| 结果数组 | 读取形状 | 每行含义 |
| --- | --- | --- |
| `result.u` | `K × 3` | 体速度增量 `[Δvx, Δvy, Δω]` |
| P6 的 `result.x` | `(K+1) × 6` | `[ex, ey, e_yaw, vx, vy, ω]`，前三项加同一时刻参考位姿可恢复预测位姿 |
| V3 的 `result.x` | `(K+1) × 3` | `[vx, vy, ω]`，连续读取数组前 `3 × (K+1)` 项 |

`result.x` 的第 0 行对应当前状态，第 1 行来自 HPIPM 的首个预测状态。复现 `velocity()` 时，使用当前体速度加 `result.u` 的第 0 行。有限精度和求解残差可能使这个值与首个预测速度略有差异。

## Cortex-M4F 编译与链接检查

将 Arm GNU Toolchain、CMake 和 Ninja 加入 `PATH`，使用带 newlib-nano 的工具链。在仓库根目录执行以下命令。

```powershell
cmake -S cpp_ocp_qcqp -B cpp_ocp_qcqp/build/m4f-check -G Ninja "-DCMAKE_TOOLCHAIN_FILE=cmake/cortex-m4f.cmake" -DCMAKE_BUILD_TYPE=Release
cmake --build cpp_ocp_qcqp/build/m4f-check --parallel 4
arm-none-eabi-size cpp_ocp_qcqp/build/m4f-check/rss_position_link_check cpp_ocp_qcqp/build/m4f-check/rss_velocity_link_check
```

[工具链配置](../cmake/cortex-m4f.cmake) 使用 Cortex-M4、FPv4-SP-D16 和 hard-float ABI。[两个链接目标](../tests/embedded_link.cpp) 分别实例化 P6 和 V3，采用通用运行库桩。`arm-none-eabi-size` 给出静态段大小。评估 RAM 时还需计入 HPIPM 动态缓冲区、构造时的临时数组和调用栈。

**实机接入前**，在目标板上验证启动代码、驱动、内存峰值和最坏计算时间。控制系统还须独立核验输出数值、原始物理约束、预测动力学及下一步执行器指令。仿真中的轮速和转向超限统计用于离线分析。
