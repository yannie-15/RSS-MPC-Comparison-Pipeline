# RSS-MPC-Comparison-Pipeline

本项目实现论文 *Exploit Agile Mobility of Steerable-Wheeled Mobile Robots: A Fast Motion Planning Approach* 中的 RSS 运动规划方法。C++ 规划器根据当前测量值和未来参考序列计算下一步车体速度。Python 负责准备场景、推进闭环仿真和统计结果。

[C++ 构建与示例](cpp_ocp_qcqp/README.md) · [用户手册](cpp_ocp_qcqp/docs/user-guide.md) · [计算流程与公式](cpp_ocp_qcqp/docs/architecture.md) · [嵌入式接入](docs/RSS-HPIPM_嵌入式_C++_架构_精简版.md)

## 选择跟踪任务

| 任务 | C++ 规划器 | 参考序列每一行 | 末轮预测状态 |
| --- | --- | --- | --- |
| P6 位置跟踪 | [`PositionPlanner<K, N>`](cpp_ocp_qcqp/include/rss/position_planner.hpp) | 世界系位姿 `[x, y, yaw]` | 世界系位姿误差和车体速度 `[ex, ey, e_yaw, vx, vy, ω]` |
| V3 速度跟踪 | [`VelocityPlanner<K, N>`](cpp_ocp_qcqp/include/rss/velocity_planner.hpp) | 车体速度 `[vx, vy, ω]` | 车体速度 `[vx, vy, ω]` |

需要跟随指定路径并纠正位置偏差时选 P6。上层直接给出纵向、横向和角速度指令时选 V3。位置和航向的单位为 m 和 rad，平移与角速度的单位为 m/s 和 rad/s。

`K` 是预测步数，`N` 是车轮数，均为 C++ 模板参数。规划器使用 `rss::RobotConfig<N>` 中的轮位、采样周期、约束和权重。示例及 C 桥接默认使用 `<20, 4>`，闭环仿真每 10 ms 更新一次参考窗口，预测未来 200 ms。C++ 模型、C 接口、HPIPM 和 BLASFEO 均使用 32 位单精度。每轮 RSS 调用 HPIPM 的 **SPEED_ABS** 原生默认配置。

## 快速运行

在仓库根目录打开 PowerShell。准备 MinGW-w64 UCRT64 工具链、CMake 3.20 或以上版本、Ninja，以及装有 NumPy、h5py 和 Matplotlib 的 Python 3.12 环境。Python 依赖见 [requirements.txt](requirements.txt)。以下命令使用内置的 100 步场景。请按本机安装位置填写工具链路径。

```powershell
$savedPath = $env:Path
$env:Path = "C:\msys64\ucrt64\bin;$env:Path"
cmake -S cpp_ocp_qcqp -B cpp_ocp_qcqp/build/single -G Ninja -DCMAKE_C_COMPILER=gcc -DCMAKE_CXX_COMPILER=g++ -DCMAKE_BUILD_TYPE=Release
cmake --build cpp_ocp_qcqp/build/single --parallel 4
ctest --test-dir cpp_ocp_qcqp/build/single --output-on-failure
$env:Path = $savedPath

$env:RSS_CPP_BRIDGE_DLL = (Resolve-Path ./cpp_ocp_qcqp/build/single/rss_cpp_bridge.dll).Path
python -m pipeline.main --seed 0 --K 20 --tracking-mode position
python -m pipeline.main --seed 0 --K 20 --tracking-mode velocity
```

P6 使用带航向参考的贝塞尔曲线。V3 支持车体系恒定指令和带时间戳的 CSV 参考，见[变速转弯示例](cpp_ocp_qcqp/docs/user-guide.md#变速转弯示例)。程序结束时打印本次结果目录。

直接使用 C++ 时，每个控制周期调用一次 `planner.calculate(pose, reference, body_velocity)`。通过 `planner.velocity()` 读取实测体速度与末轮第一组增量之和。完整调用见[单步示例](cpp_ocp_qcqp/example/paper_demo.cpp)。

## 目录结构

```
RSS-MPC-Comparison-Pipeline/
├── cpp_ocp_qcqp/                         # 单精度 RSS 规划器
│   ├── include/rss/
│   │   ├── position_planner.hpp          # P6 入口和 RobotConfig<N>
│   │   ├── velocity_planner.hpp          # V3 入口和 RobotConfig<N>
│   │   ├── detail/position_backend.hpp   # P6 OCP-QCQP 构造与求解
│   │   ├── detail/velocity_backend.hpp   # V3 OCP-QCQP 构造与求解
│   │   └── pipeline_bridge.h             # C 接口与数据布局
│   ├── src/pipeline_bridge.cpp           # 桥接句柄、计算与末轮结果导出
│   ├── HPIPM-patched/                    # 求解库与构建源码
│   ├── example/paper_demo.cpp            # C++ 单步示例
│   └── docs/                             # 用户手册与模型说明
│
├── pipeline/                             # 单场景仿真
│   ├── main.py                          # 命令行、运行配置、结果保存
│   ├── params.py                        # 机器人、权重与求解设置
│   ├── trajectory_generator.py          # 初始条件与世界系位姿参考
│   ├── velocity_tracking.py             # 车体系速度参考、误差统计和速度图
│   ├── dynamics.py                      # 状态传播与车轮运动学
│   ├── simulator.py                     # 仿真循环与逐步记录
│   ├── metrics.py                       # 跟踪误差、代价、用时和约束统计
│   ├── plotting.py                      # 位置任务图表
│   └── cpp_algorithm.py                 # 单精度 C 接口适配
├── docs/                                # 嵌入式接入与内存说明
└── requirements.txt                      # Python 依赖
```

## 算法说明

| 算法 | 实现 | 任务与默认设置 |
| --- | --- | --- |
| `proposed-2iter-cpp` | C++ HPIPM OCP-QCQP，SPEED_ABS | P6 或 V3，默认 2 轮 RSS |
| `proposed-3iter-cpp` | C++ HPIPM OCP-QCQP，SPEED_ABS | P6 或 V3，默认 3 轮 RSS |

## 命令行参数

从仓库根目录运行 `python -m pipeline.main --help` 查看完整参数。默认算法是 `proposed-2iter-cpp`，默认任务是 `position`。

| 参数 | 用法 |
| --- | --- |
| `--seed` | `0` 使用内置场景。正整数种子从 `scenario_bank/scenario_seed{编号}.mat` 读取场景，运行前确认对应文件存在 |
| `--algorithm` | 选择上表中的算法入口 |
| `--tracking-mode` | 两个 C++ 入口均支持 `position` 和 `velocity` |
| `--K` | 预测步数。C++ 默认 20，与所加载 DLL 的编译值一致。 |
| `--iters` | 每个控制周期的 RSS 外层轮数，取正整数。默认值见算法表 |
| `--steps` | 闭环运行步数。位置任务可截取场景的前若干步 |
| `--velocity-constant`、`--velocity-reference` | V3 选择恒定指令 `"vx,vy,omega"` 或带时间戳的 CSV 文件 |
| `--q-velocity`、`--r-control` | V3 速度误差与增量的对角权重，每组填三个以逗号分隔的非负数，默认分别为 `1,1,1` 和 `0.3,0.3,0.3` |
| `--vimax`、`--phidotmax` | 轮速上限（m/s）和转向角速率上限（rad/s），默认取场景值 |
| `--rho` | RSS 锚点正则化权重，C++ 使用单个固定值 |
| `--integrator` | 仿真状态积分方式。默认 `euler`，`ode45` 使用 SciPy RK45 |
| `--algorithm-warmup-calls` | 正式计时前用第一步输入预热的次数，默认 0 |
| `--out` | 结果根目录，程序在其下按算法和场景创建子目录 |
| `--quiet` | 关闭逐次打印 |

例如，加载快速运行中构建的 DLL 后，可指定位置任务执行三轮 RSS，并将仿真长度设为 30 步。

```powershell
python -m pipeline.main --seed 0 --algorithm proposed-3iter-cpp --K 20 --steps 30
```

## 一个控制周期如何运行

1. [入口](pipeline/main.py) 读取参数。[场景生成器](pipeline/trajectory_generator.py) 提供初始条件和位姿参考，V3 由[速度参考模块](pipeline/velocity_tracking.py) 准备车体系速度序列。
2. [仿真器](pipeline/simulator.py) 读取当前位姿、体速度及从当前时刻开始的 `K+1` 行参考。每次仿真复用同一规划器实例。
3. [C++ 适配器](pipeline/cpp_algorithm.py) 将窗口转换为连续的单精度数组，通过 [C 接口](cpp_ocp_qcqp/include/rss/pipeline_bridge.h) 调用对应规划器。每个周期从全零速度增量开始，后续各轮用上一轮序列更新转向约束和锚点正则项。末轮给出 `K` 组增量、`K+1` 个预测状态和 HPIPM 状态码。
4. 仿真取第一组增量更新车体速度。[动力学模块](pipeline/dynamics.py) 将世界系位姿向前推进一个采样周期。下一次规划从新状态开始。
5. [指标模块](pipeline/metrics.py) 汇总实际仿真轨迹、计算时间和约束超限量。[位置绘图模块](pipeline/plotting.py) 或[速度模块](pipeline/velocity_tracking.py) 生成对应图表。

## 读取闭环结果

快速运行的两条命令分别使用以下目录。指定 `--out` 可替换根目录。同名 C++ 运行依次追加 `_run002`、`_run003` 等后缀。

| 任务 | 默认运行目录 | 建议先打开 |
| --- | --- | --- |
| P6 | `results/pipeline/proposed-2iter-cpp/seed0_K20_hpipm_speed_abs_f32/` | `figures/trajectory_*.png`、`figures/tracking_errors_*.png` |
| V3 | `test/velocity_tracking/runs/proposed-2iter-cpp/seed0_K20_velocity3_hpipm_speed_abs_f32/` | `figures/body_velocity_tracking.png`、`figures/checks_and_timing.png` |

**先确认完成情况。** `run_config.json` 保存场景、权重及求解设置。查看 `run_info.success` 和 `run_info.solved_count`，中断时查看 `first_fail_step` 和 `failure_reason`。`metrics.json` 中 `successRate` 表示已完成步数占计划步数的比例，`hpipmStatusCounts` 统计 C++ 每步末轮的 HPIPM 状态码。`0` 表示求解成功，`1` 表示达到迭代上限。非零状态也可能有有限数值输出。

**再看任务指标。** 以下代价均按实际仿真阶段逐步累计，锚点正则项用于 RSS 预测子问题。

- **P6** 的 `rmse` 为平面位置误差均方根（m），`rmseOrientation` 为航向误差均方根（rad）。`J` 将本步控制前的位姿误差与到达该位姿的上一步增量配对，首步到达增量为零。
- **V3** 的 `translationalVelocityRMSE_m_per_s` 和 `angularVelocityRMSE_rad_per_s` 分别衡量平移与角速度误差。`J = J_v = J_velocity + J_control`，每步用更新后的车体速度对齐同一时刻的参考，并计入当步增量代价。
- **耗时**以秒记录。`algorithmStepTimes` 存放 C++ 每次 `calculate()` 的用时，包含本步的全部 RSS 轮次。预热、跨语言调用、仿真积分和文件写入在正式原生计时范围之外。

**按步核对数据。** 设完成步数为 M。`simulation_data.npz` 中的 `states` 保存含初始值的世界系位姿，形状为 `(3, M+1)`。`bodyVelocities` 和 `executedU` 分别保存每步更新后的体速度和采用的增量，形状均为 `(3, M)`。`step_diagnostics.jsonl` 每行的 `diagnostics` 对象保存本步求解记录，预测数组布局见[结果解读](cpp_ocp_qcqp/docs/user-guide.md#结果解读)。

轮速和转向约束的超限统计来自仿真轨迹的离线计算。实机接入前须独立验证数值有效性、原始物理约束、初始条件和预测动力学、下一步实际执行器指令及实时性。
