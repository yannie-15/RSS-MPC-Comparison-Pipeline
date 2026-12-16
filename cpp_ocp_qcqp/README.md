# RSS 转向轮底盘运动规划器

[用户手册](docs/user-guide.md) · [计算流程与公式](docs/architecture.md) · [C++ 示例](example/paper_demo.cpp)

规划器根据当前位姿、车体速度和一段参考序列，计算下一个采样时刻的车体速度 `[vx, vy, ω]`。每个控制周期调用一次 `calculate()`，用 `velocity()` 读取结果。

| 规划器 | 适用任务 | 每个采样时刻的参考 | C++ 入口 |
| --- | --- | --- | --- |
| **P6** 位置跟踪 | 沿指定轨迹运动，同时跟踪航向 | 世界系位姿 `[x, y, yaw]`，单位为 m、m、rad | [`rss::PositionPlanner<K, N>`](include/rss/position_planner.hpp) |
| **V3** 速度跟踪 | 跟随给定的平移和转动指令 | 车体系速度 `[vx, vy, ω]`，单位为 m/s、m/s、rad/s | [`rss::VelocityPlanner<K, N>`](include/rss/velocity_planner.hpp) |

P6 的六维状态包含位姿误差和车体速度。V3 的三维状态只包含车体速度。若任务要求机器人从偏离的位置回到指定路径，选 P6。

两个规划器均以速度增量为控制量，模型包含轮速和转向速率约束。用模板参数 `<K, N>` 指定预测步数和车轮数。四轮示例默认使用 `<20, 4>`，采样周期为 10 ms 时预测窗口覆盖 200 ms。每个周期默认做 2 轮 RSS 迭代，每轮由 HPIPM 使用 `SPEED_ABS` 原生参数求解一个单精度 OCP-QCQP。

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

程序输出一行 JSON。`body_velocity` 依次给出下一步的纵向速度、横向速度和角速度。位置示例让静止底盘保持当前位姿，对应的输出为

```json
{"tracking_mode":"position","body_velocity":[0,0,0]}
```

## 接入 C++ 应用

按任务包含 `rss/position_planner.hpp` 或 `rss/velocity_planner.hpp`。两个头文件可以共同使用。使用 CMake 时，在应用目标中链接 `rss_ocp_qcqp`。配置和实例化示例见[用户手册](docs/user-guide.md#配置与单步调用)。

[位置后端](include/rss/detail/position_backend.hpp) 和 [速度后端](include/rss/detail/velocity_backend.hpp) 分别准备预测模型、车轮约束和 HPIPM 工作区。配置对象应在规划器使用期间保持有效且内容固定。

[单步示例](example/paper_demo.cpp) 对末轮输出的三个速度分量进行有限性检查。出现 NaN 或 Inf 时，程序将 `body_velocity` 写为 `null` 并返回 1。实机接入前须独立验证执行器指令、物理约束和实时性。
