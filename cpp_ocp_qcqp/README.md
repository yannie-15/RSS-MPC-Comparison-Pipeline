# RSS 转向轮底盘运动规划器

[用户手册](docs/user-guide.md) · [计算流程与公式](docs/architecture.md) · [C++ 示例](example/paper_demo.cpp)

规划器根据当前位姿、车体速度和一段参考序列，计算下一个采样时刻的车体速度 `[vx, vy, ω]`。每个控制周期调用一次 `calculate()`，用 `velocity()` 读取结果。

| 规划器 | 适用任务 | 每个采样时刻的参考 | C++ 入口 |
| --- | --- | --- | --- |
| **P6** 位置跟踪 | 沿指定轨迹运动，同时跟踪航向 | 世界系位姿 `[x, y, yaw]`，单位为 m、m、rad | [`rss::PositionPlanner<K, N>`](include/rss/position_planner.hpp) |
| **V3** 速度跟踪 | 跟随给定的平移和转动指令 | 车体系速度 `[vx, vy, ω]`，单位为 m/s、m/s、rad/s | [`rss::VelocityPlanner<K, N>`](include/rss/velocity_planner.hpp) |

P6 的六维状态包含位姿误差和车体速度。V3 的三维状态只包含车体速度。若任务要求机器人从偏离的位置回到指定路径，选 P6。

两个规划器均以速度增量为控制量，模型包含轮速和转向速率约束。用模板参数 `<K, N>` 指定预测步数和车轮数。示例和 Python 桥接默认使用 `<20, 4>`，采样周期为 10 ms 时预测窗口覆盖 200 ms。每个周期默认做 2 轮 RSS 迭代，每轮由 HPIPM 使用 `SPEED_ABS` 原生参数求解一个单精度 OCP-QCQP。

## 在 Windows 上运行单步示例

准备 MinGW-w64 的 GCC 和 G++，并将 CMake（≥ 3.20）和 Ninja 加入 `PATH`。在**仓库根目录**打开 PowerShell。示例使用 MSYS2 的 UCRT64 工具链，请按本机安装位置填写工具链路径。CMake 从 [HPIPM-patched/source](HPIPM-patched/source) 读取 HPIPM 和 BLASFEO 源码包。

```powershell
$savedPath = $env:Path
$env:Path = "C:\msys64\ucrt64\bin;$env:Path"
cmake -S cpp_ocp_qcqp -B cpp_ocp_qcqp/build/single -G Ninja -DCMAKE_C_COMPILER=gcc -DCMAKE_CXX_COMPILER=g++ -DCMAKE_BUILD_TYPE=Release
cmake --build cpp_ocp_qcqp/build/single --parallel 4
ctest --test-dir cpp_ocp_qcqp/build/single --output-on-failure
$env:Path = $savedPath
```

分别运行两个规划器。省略 `--tracking-mode` 时使用 `position`。

```powershell
./cpp_ocp_qcqp/build/single/rss_ocp_qcqp_demo.exe --tracking-mode position
./cpp_ocp_qcqp/build/single/rss_ocp_qcqp_demo.exe --tracking-mode velocity
```

程序输出一行 JSON。`body_velocity` 依次给出下一步的纵向速度、横向速度和角速度。位置示例让静止底盘保持当前位姿，输出如下。

```json
{"tracking_mode":"position","body_velocity":[0,0,0]}
```

## 在 Python 中运行闭环

使用 Python 3.12 和安装了 NumPy、h5py、Matplotlib 的环境。在同一个 PowerShell 会话中执行以下命令。种子 0 提供 100 个控制周期，采样周期为 10 ms。

```powershell
$env:RSS_CPP_BRIDGE_DLL = (Resolve-Path ./cpp_ocp_qcqp/build/single/rss_cpp_bridge.dll).Path
python -m pipeline.main --seed 0 --K 20 --tracking-mode position
python -m pipeline.main --seed 0 --K 20 --tracking-mode velocity
```

P6 使用带航向参考的平面贝塞尔曲线。V3 使用车体系速度指令，支持恒定指令和随时间变化的 CSV 序列。用户手册提供[变速转弯示例](docs/user-guide.md#变速转弯示例)。

| 任务 | 默认结果根目录 | 建议先看 |
| --- | --- | --- |
| P6 | `results/pipeline/` | `figures/trajectory_*.png` 中的实际轨迹与参考轨迹 |
| V3 | `test/velocity_tracking/runs/` | `figures/body_velocity_tracking.png` 中的三分量速度与误差 |

终端会打印本次运行目录。`metrics.json` 汇总跟踪误差和代价，`simulation_data.npz` 保存逐步数据，`step_diagnostics.jsonl` 记录各步末轮的 HPIPM 状态。

## 接入项目

- **C++**　按任务包含 `rss/position_planner.hpp` 或 `rss/velocity_planner.hpp`。`K` 为预测步数，`N` 为车轮数。两个头文件都提供 `rss::RobotConfig<N>`，可单独使用或同时包含。参见[配置与单步调用](docs/user-guide.md#配置与单步调用)。
- **求解实现**　[P6 后端](include/rss/detail/position_backend.hpp) 和 [V3 后端](include/rss/detail/velocity_backend.hpp) 分别负责建模、车轮约束、HPIPM 工作区和求解。
- **仿真与分析**　通过 [C 接口](include/rss/pipeline_bridge.h) 读取完整预测序列、末轮状态和原生耗时。参见[结果解读](docs/user-guide.md#结果解读)。
- **嵌入式**　可分别为两个规划器执行 [Cortex-M4F 编译与链接检查](docs/user-guide.md#cortex-m4f-编译与链接检查)。

规划器输出指定末轮的计算结果。实机接入前，控制系统须独立验证数值有效性、机器人约束、执行器指令和实时性。
