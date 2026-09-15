# RSS26 OCP-QCQP C++ 实现

本目录是一个独立工程，不会修改仓库中已有的 MATLAB 或 Python 实现。
程序使用 C++17 复现 RSS26 论文中的轨迹优化算法，并直接调用 HPIPM 的
双精度 OCP-QCQP 原生接口求解凸子问题。

## 核心流程与项目结构

主干流程：**输入当前位姿、车体速度及参考位姿 → 构造论文 OCP-QCQP 模型 →
HPIPM 求解并执行三次外层逐次凸化 → 检查原始硬约束 → 输出完整控制序列**。

整理后的源码目录如下；只列出本项目的主干文件，不展开第三方依赖的上游源码：

```text
cpp_ocp_qcqp/
├── README.md                     中文说明、数学接口和编译方法
├── CMakeLists.txt                C++ 工程、示例和测试的构建配置
├── .gitignore                    忽略可重新生成的编译产物
├── include/
│   └── rss_mpc/
│       └── planner.hpp           对外接口：配置、三项输入和完整 u 序列输出
├── src/
│   ├── planner.cpp               三次外层迭代、可行解保留和结果组装
│   ├── ocp_builder.hpp           OCP 问题及阶段约束的数据结构
│   ├── ocp_builder.cpp           论文动力学、代价和二次约束构造
│   ├── hpipm_solver.hpp          求解器封装接口
│   ├── hpipm_solver.cpp          HPIPM 原生 OCP-QCQP 调用
│   └── matrix.hpp                列主序矩阵与基础运算
├── examples/
│   └── paper_demo.cpp            论文固定场景的 100 步闭环调用示例
├── tests/
│   └── planner_tests.cpp         自动化测试与 Python golden 数值对照
├── scripts/
│   └── build_msvc.ps1            从依赖源码开始的一键 MSVC 构建与测试
└── vendor/
    ├── blasfeo/                  固定版本的 BLASFEO 源码
    └── hpipm/                    固定版本的 HPIPM 源码
```

`build/`、`build-deps/` 和 `vendor/install/` 是编译时自动生成的目录，已从
整理后的源码目录中清除，并由 `.gitignore` 忽略。运行构建脚本会重新生成它们。
依赖源码保留，但已移除克隆时附带的嵌套 `.git` 元数据；具体版本见下文。

## 数学接口

每次求解需要以下三个输入：

- 当前世界坐标系位姿 ξ₀ = [x, y, ψ]ᵀ；
- 当前车体坐标系速度 ν₀ = [vₓ, vᵧ, ω]ᵀ；
- 从第 0 个到第 K 个时刻的 K+1 个世界坐标系参考位姿。

OCP 状态定义为

> **xₖ = [eₖᵀ, νₖᵀ]ᵀ ∈ ℝ⁶**

阶段控制量定义为

> **uₖ = νₖ₊₁ − νₖ ∈ ℝ³**

返回值中的 `u_sequence` 包含全部 K 个优化后的
速度增量。程序还会返回第一步的各轮速度，因为论文 Algorithm 1 最终将其
作为面向执行器的输出。

最小调用示例：

```cpp
#include "rss_mpc/planner.hpp"

rss_mpc::RssOcpQcqpPlanner planner;
rss_mpc::PlannerInput input;
input.current_pose_world = {x, y, psi};
input.current_velocity_body = {vx, vy, omega};
input.reference_pose_world = reference_poses; // 必须恰好包含 K+1 个位姿

const rss_mpc::PlannerOutput output = planner.solve(input);
if (output.diagnostics.success) {
    // output.u_sequence 中依次存放 u^1, ..., u^K。
}
```

默认配置复现论文实验参数：

- 预测时域 K = 6；
- 采样周期 Δt = 0.01 s；
- 四个轮子位于 0.655 m × 0.335 m 矩形的四角；
- 位姿误差权重 Q = diag(30, 30, 1)；
- 控制权重 R = diag(0.3, 0.3, 0.3)；
- 最大轮速 vₘₐₓ = 5 m/s；
- 最大转向角速度 φ̇ₘₐₓ = 5π rad/s；
- 三次外层逐次凸化迭代。

ρ = 0.01 沿用本仓库已有 golden 实现，因为论文没有给出该参数的具体数值。

## Windows/MSVC 编译

需要安装：

- Visual Studio，并勾选“使用 C++ 的桌面开发”工作负载；
- CMake；
- Ninja；
- 本目录 `vendor/hpipm` 和 `vendor/blasfeo` 下固定版本的依赖源码。

在 PowerShell 中进入本目录，然后执行：

```powershell
Set-ExecutionPolicy -Scope Process Bypass
.\scripts\build_msvc.ps1
```

脚本会依次完成以下操作：

1. 使用 MSVC 编译并安装静态 BLASFEO；
2. 使用同一套 MSVC 编译并安装静态 HPIPM；
3. 配置并编译本 C++ 工程；
4. 运行 CTest 测试。

如果 `vendor/install` 中的依赖已经编译完成，也可以手动执行：

```powershell
cmd /c '"C:\Program Files\Microsoft Visual Studio\18\Community\VC\Auxiliary\Build\vcvars64.bat" >nul && cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=RelWithDebInfo'
cmd /c '"C:\Program Files\Microsoft Visual Studio\18\Community\VC\Auxiliary\Build\vcvars64.bat" >nul && cmake --build build'
ctest --test-dir build --output-on-failure
```

运行论文固定场景的 100 步闭环 MPC 示例：

```powershell
.\build\rss_ocp_qcqp_demo.exe
```

若要查看每一次闭环求解的全部预测控制量（100 步 × 6 个控制量），可运行：

```powershell
.\build\rss_ocp_qcqp_demo.exe --dump-predictions
```

此模式额外打印 `predicted_u[闭环步号][预测序号]`；两个序号都从 0 开始。
不加参数时仍保持简洁的默认输出。

示例先打印第 1 次求解的完整 6 个预测控制量，以便与原来的单步结果对照；
随后每次只执行本次序列的 `u[0]`，按默认 Euler 方法更新世界位姿与车体系速度，
将参考窗口向前移动一格，再求解下一步。接近轨迹末尾时，窗口中超出范围的
参考位姿会重复最后一个轨迹点，与 Python 的索引截断方式一致。每步新建
求解器，避免把上一 MPC 步的 HPIPM 热启动变量带入新的问题。

示例程序会打印：

- 第 1 次求解是否成功及完整的 `first_prediction_u[0]` 至
  `first_prediction_u[K-1]`；
- 100 次实际执行的 `executed_u[0]` 至 `executed_u[99]`，以及每步
  被接受的外层迭代次数 `accepted_outer`；
- 实际完成步数和最终世界系位姿；若某步没有被接受的新解则提前停止并
  返回非零退出码，不把零锚点回退误报为本步求解成功。

`first_prediction_u` 是第 1 步求解器预测的完整序列；`executed_u` 是各次
闭环求解真正执行的首个控制量。两者都不是一次性求出的“100 步开环控制”。

## 依赖版本

- HPIPM：`87ef7a6ab773427a8c416030a2b9d075a744c223`
- BLASFEO：`60493284741b3e4e5b0bf25155221d4b5f0b2232`

两个依赖均使用 MSVC、`TARGET=GENERIC` 和静态库模式编译。传递给 HPIPM 的
C++ 矩阵显式采用列主序存储。

## 验证情况

`rss_ocp_qcqp_tests` 覆盖以下内容：

- 输入长度校验；
- 静止参考轨迹；
- HPIPM 求解状态；
- 凸子问题约束、原始轮速约束和原始转向锥约束；
- 论文固定场景与仓库现有 Python/HPIPM golden 结果的数值对照。

CTest 还会执行 `rss_ocp_qcqp_100_step_demo`，检查固定场景的 100 步闭环
示例能走满全程，且每步至少有一轮外层求解产生被接受的新解。

论文固定场景的 C++ 全部控制量与 Python golden 结果采用 2×10⁻⁸ 的绝对误差
容限进行比较。本机 MSVC 构建测试已全部通过。另用当前 Python 实现对同一
固定场景运行 100 步闭环：根据 demo 打印的 10 位小数控制量，100 个实际
执行控制的最大绝对差约为 1.49×10⁻⁸，最终位姿最大绝对差约为
2.42×10⁻¹⁰；这些是数值容差内的对齐，不代表浮点逐位相同。

使用 `--dump-predictions` 对当前 Python 实现的 100 次完整预测序列逐项
核对，共比较 600 个控制向量、1800 个标量。最大绝对差为 9.22×10⁻⁷，
均方根误差为 3.94×10⁻⁸；全部标量差异小于 1×10⁻⁶，但有 32 个标量
超过 2×10⁻⁸。最大差异出现在第 70 次求解的最后一个预测控制量，
该项的两端结果都接近零。因此完整预测序列属于 1×10⁻⁶ 绝对容差内的
数值对齐，不能声称逐位相同，也不能套用实际执行 `u[0]` 的较严容差。

## 后续移植到单片机

当前版本首先建立 Windows/MSVC 下可编译、可运行且与 golden 数值一致的基线。
移植到单片机时，还需要根据目标 MCU、RAM/Flash 容量以及是否具备浮点运算单元，
进一步处理交叉编译、静态内存分配、浮点精度和运行时间预算。
