# C++ 主线接口与构建说明

## 构造和位置任务

`rss::RobotConfig<N> config{}` 后填写 `control_period_s`、`wheel_positions_m`、`Q`、`R`、`max_wheel_speed_mps`、`max_wheel_steering_rate_rad_per_s`，再构造 `rss::Planner<K,N> planner(config)`。`config` 在 Planner 整个生命周期内必须保持有效且不变。K、N 是正的编译期整数；默认 `proximal_weight=0.01`。

```cpp
// config 已完整填写；位置模式默认，无须额外选择。
constexpr int K = 20;
rss::Planner<K,4> planner(config);
double pose_world[3]{};
double reference_pose_world[K+1][3]{};
double current_body_velocity[3]{};
planner.calculate(pose_world, reference_pose_world, current_body_velocity);
if (planner.executionDiagnostics().usable) {
    const double* next_body_velocity = planner.velocity();
    // 将通过硬检查的下一体速度交给系统执行层。
}
```

位姿输入和位置参考为世界系 `[x m,y m,yaw rad]`，yaw 需连续展开。参考第0行对应当前时刻，随后为未来1..K个控制周期。当前体速度为 `[vx m/s,vy m/s,omega rad/s]`。

位置原生状态为 `[世界系位姿误差; 车体系速度]`，每阶段六维。预测使用当前 yaw 的固定旋转矩阵；这与仿真 plant 每步更新实际姿态后再推进的完整闭环时序应区分。位置任务及其目标构造保留原实现。

## 三维速度任务与预测索引

在构造前设置 `config.tracking_mode=rss::TrackingMode::Velocity`，然后调用独立参考接口：

```cpp
config.tracking_mode = rss::TrackingMode::Velocity;
config.Q_v[0][0] = config.Q_v[1][1] = config.Q_v[2][2] = 1.;
rss::Planner<20,4> planner(config);
double pose_world[3]{};
double nu0[3]{0.5,0.,0.};
double reference_body_velocity[21][3]{};
for (auto& row : reference_body_velocity) row[0] = 0.75;
planner.calculateVelocity(pose_world, reference_body_velocity, nu0);
```

HPIPM 的真实原生状态只有 `nu=[vx,vy,omega]`，满足 `nu[k+1]=nu[k]+u[k]`。参考 `[K+1][3]` 的第j行是 `t0+j*dt` 的已知体速度；任务将预测 `nu[1..K]` 分别与 `ref[1..K]` 比较，第0行不产生跟踪代价。

\[
J_v=\sum_{k=0}^{K-1}\left[(\nu_{k+1}-\nu^{ref}_{k+1})^TQ_v(\nu_{k+1}-\nu^{ref}_{k+1})+u_k^TRu_k\right].
\]

`Q_v`、`R` 是可配置的有限对称半正定3×3矩阵。`Q_v=I` 是功能默认值；demo/pipeline 的 `R=0.3 I` 沿用原设置，未宣称为最佳权重。RSS 子问题另外保留 `rho*sum(||u[k]-anchor[k]||²)`，与 `J_v` 分开记录。

HPIPM 使用 `1/2*z^T H z+g^T z`。速度状态阶段1..K对应 `Q=2Q_v`、`q=-2Q_v*ref`；控制阶段0..K-1对应 `R_H=2(R+rho I)`、`r=-2rho*anchor`。完整目标还包含参考常数及锚点常数；等价坐标平移另产生目标偏移。各项在诊断中单独保留，不能用省略常数的 HPIPM 数值冒充完整任务代价。单元测试独立核对系数、1/2系数、常数、凸性和阶段索引。

不构造速度任务的位置/朝向代价，不接受六维速度求解请求。位置任务只能调用 `calculate`，速度任务只能调用 `calculateVelocity`，接口不匹配会报错。参考必须已经是与测量相同的体坐标系；世界速度可由调用者用已知参考朝向 `psi_ref` 先按 `R(psi_ref)^T` 转换，角速度保持 rad/s，转换结果在子问题求解前固定。

## 状态、原始候选和生命周期

`controlSequence()` 为 `K×3` 的速度增量 `[delta vx m/s,delta vy m/s,delta omega rad/s]`，不是加速度。`velocity()` 指向首个预测速度 `nu[1]`，下一次计算会更新。一个 Planner 实例不可并发调用。

`stateSequence()` 的兼容形状为 `(K+1)×6`：位置模式包含位姿误差和体速度；速度模式包含按原预测动力学重建的世界位姿和体速度。速度模式前三列是派生输出，不能声称为 HPIPM 优化或返回的位姿。

使用 `nativeStateDimension()`、`nativeDimensions()` 读取实际维数；`executionRawVelocity()` 配合 `executionRawVelocityAvailable()` 读取真正返回的三维速度。可用性为false时不得把缓存或备用序列标记成求解器原始输出。`executionPoseReconstructed()` 标识派生位姿；`nativeProblemMemoryBytes()`、`nativeSolutionMemoryBytes()`、`nativeArgumentMemoryBytes()`、`nativeWorkspaceMemoryBytes()` 来自实际原生对象分配。Facade 的 variant 存储仍按最大后端尺寸保留。

## Pipeline 入口与参考格式

所有命令从仓库根运行，详见 [C++ README](../README.md)。任务、算法和 HPIPM 模式分别选择：

```powershell
python -m pipeline.main --seed 0 --algorithm proposed-2iter-cpp --K 20 --tracking-mode position --hpipm-mode speed_abs --steps 30 --quiet --out results/pipeline/position
python -m pipeline.main --seed 0 --algorithm proposed-2iter-cpp --K 20 --tracking-mode velocity --velocity-constant 0.5,0,0 --hpipm-mode robust --steps 30 --quiet --out results/pipeline/velocity
```

默认位置任务、C++两轮、K20、SPEED_ABS。速度任务使用 `--velocity-constant vx,vy,omega`，或者 `--velocity-reference path/to/reference.csv`；两者不能同时传入。速度默认恒值为 `0.5,0,0`，不会替换场景的初始实际速度。`--q-velocity`、`--r-control` 仅配置速度模式的对角权重。

```csv
time_s,vx_body_mps,vy_body_mps,omega_radps
0.00,0.50,0.00,0.00
0.20,0.60,0.05,0.10
1.00,0.50,0.00,0.00
```

CSV字段顺序严格如上。时间单位秒，平移速度m/s，角速度rad/s；至少两行有限数据，时间严格递增，覆盖0到 `(steps+K-1)*dt`，`dt=0.01 s`。给定数据线性插值、不外推。pipeline内部参考形状 `[3,N]`，时间戳为 `j*dt`；每步送入C++ `[K+1][3]`。

Pipeline保存参考/实际体速度及分量误差、执行控制增量、预测序列、逐阶段完整任务代价、原生算法时间、原始状态/迭代数、锚点和备用情况、独立硬检查。`J_v` 对实际执行的 `nu[k+1]` 与 `ref[k+1]`、`u[k]` 每阶段只计一次，重叠预测窗口不重复累计。RSS正则、HPIPM内部目标和任务代价分开。位置模式保留原指标口径；不同目标的J不直接互相排名。失败调用和不可用/备用记录也应保留，任务前缀不能标作完整任务。

## C ABI与编译长度

[include/rss/pipeline_bridge.h](../include/rss/pipeline_bridge.h) 提供固定编译K、N=4的API。默认K20时配置/result/result_v2尺寸为256/1704/2728字节，矩阵和数组按行主序传递。

在绑定结果缓冲或solve之前查询 `rss_cpp_horizon()`、`rss_cpp_abi_info_json()`、`rss_cpp_result_size()`、`rss_cpp_result_v2_size()`。K6等其他长度的结构体尺寸不同，不能将旧缓冲传入K20。v2协议版本仍为2，但必须严格核查 `struct_size`。一个DLL仅对应一个编译K；外部C/C++使用者须用同一 `RSS_CPP_PREDICTION_HORIZON` 宏。

| 构造入口 | 任务和原生状态 | RSS外层预算 |
|---|---|---|
| `rss_cpp_create(config)` | Position6，SPEED_ABS | 兼容三轮 |
| `rss_cpp_create_with_outer_iterations(config,n)` | Position6，SPEED_ABS | n=1..3 |
| `rss_cpp_create_with_hpipm_mode(config,n,mode)` | Position6，显式HPIPM模式 | n=1..3 |
| `rss_cpp_create_with_tracking_mode(...)` | Position6或Velocity3 | n=1..3 |
| `rss_cpp_create_v2(...)` | Position6或Velocity3 | n=1..3 |

所有构造的NULL/default HPIPM模式均选SPEED_ABS。v2弃用的formulation参数仅允许NULL或 `reduced3`；`legacy6`明确拒绝。速度旧solve和v2入口都求解Velocity3；v2结果明确区分native_nx、raw_nu、派生pose。

`rss_cpp_solve` 返回0仅表示ABI调用完成；不等于SUCCESS或控制可执行。非有限输入返回负值，构造错误返回NULL，使用 `rss_cpp_last_error()` 读取原因。每次必须另外看 `rss_cpp_execution_info_json()` 的usable和checks_passed。

## 原生参数、执行和锚点

`config.solver_mode` 默认SPEED_ABS；构造前可显式设置ROBUST等。全部模式仅调用所选模式的 `d_ocp_qcqp_ipm_arg_set_default`，无迭代上限、停止容差、mu0或warm_start项目覆盖。历史 `solver_tolerance`、`solver_max_iterations` 字段保留但忽略。使用 `rss_cpp_hpipm_settings_json()` 或原生参数对象读取实际设置。

SPEED_ABS原生 iter_max=15、mu0=10、warm_start=0；ROBUST原生 iter_max=100、mu0=100、warm_start=0。不自动切换ROBUST，不启用AVX2。优化目标/KKT残差属于质量诊断，其未计算或非有限不能单独否决已经通过全部执行硬检查的控制。

执行要求输入、控制、原始预测状态和硬约束计算数值有效，并通过原物理约束、初值/预测动力学一致性及下一实际执行器转移检查。原物理检查采用独立重建状态，并核对求解器原始速度或状态。

| 数值判据 | 当前阈值与单位 |
|---|---|
| C++原轮速norm超限 | 1e-5 m/s |
| 旧轮速诊断 | 1e-6 m/s，单独记录 |
| 原始转向cone | 1e-6 (m/s)^2 |
| 初值/预测动力学逐分量一致性 | 1e-8，各分量原单位 |
| RSS保守凸转向锚点审查 | 1e-8 (m/s)^2 |
| 下一实际轮速及转率 | limit*(1+1e-6) |

不得混用各检查范围和量纲，也不得将新轮速门下的通过记为旧门通过。执行候选不要求SUCCESS或预测代价下降；凸代理检查仅作诊断和锚点资格。只有SUCCESS、执行硬检查和当前凸代理检查全部通过，才更新RSS锚点；不能更新时停止当前外层推进。

最终优先选择已经通过硬检查的优化候选。没有合格优化候选时，从当前状态独立验证零增量序列；它表示保持当前速度。备用也不合格时不可继续采用未经验证的控制。

`kind=1` 为SUCCESS优化候选，`kind=2`为未收敛但执行硬检查通过的优化候选，`kind=3`为经验证备用，`kind=0`为不可用。保留原始status，不能将kind2改记SUCCESS。`calculate()`、`allIterationsSolved()` 和每轮 `accepted` 描述RSS锚点流程，最终执行资格另看usable。

## F/Z与诊断

F在固定初值的首步增加数学冗余的转向线性行，原二次行保留。Z以零增量滚动状态作等价坐标平移 `z=w+shift`，控制平移为零。诊断的 `native_w` 是原生平移坐标；`raw_candidate.x`（位置）或 `raw_candidate.nu`（速度）已移回物理坐标。速度输出另标记重建位姿，不能混作原生状态。

profile保留逐次原始候选u、anchor、状态/速度、原始退出状态、迭代数、残差计算标志、F行、shift、native_w、目标偏移及系数恢复哈希。原生算法时间与Python转换/FFI时间分开；失败调用也属于任务的尝试总时间，任务未完成时应明确标记前缀或不完整总量。

匹配HPIPM基于802bbac257037ca890f42107b24de12ba3b21808，BLASFEO基于1fe2654d7a1c645b8c0bca4c20c4cc32267c2212。随附补丁明确包含RHS、Hessian、局部梯度G、T0、rqz阶段复制、active-mu、general/box mask初始化修复。预编译依赖和完整补丁源码归档在 [依赖包](../deps/speed_abs_native_20261209/README.md)；历史来源路径只作溯源记录，不参与构建。

## 构建、原生重建与分发

从仓库根执行：

```powershell
python -B cpp_ocp_qcqp/scripts/build_current.py
python -B cpp_ocp_qcqp/scripts/verify_current.py
```

需要Python3.12+、CMake3.20+、Ninja和MinGW-w64 GCC x64。随附静态库/对象为GCC15.2.0 ABI，不能混用MSVC；`--cxx`可指定匹配编译器。Ninja仅从PATH查找或以 `--ninja C:/tools/ninja.exe` 指定。

构建脚本核对依赖包SHA，执行六项CTest（候选检查、Planner、位置demo、速度demo、速度目标、C ABI）和全K映射检查，读取实际参数后安装 `build/current`。这些检查属于源码验证，不是闭环基准或硬件验收。`current_release.json`、`build_manifest.json`、build.log及映射表均为本次构建生成物。

仅验证、不安装：

```powershell
python -B cpp_ocp_qcqp/scripts/build_current.py --build-dir cpp_ocp_qcqp/build/check --no-install
```

安装只允许默认K20。其他K必须隔离，例如 `--horizon 6 --no-install --build-dir cpp_ocp_qcqp/build/k6`；CMake选项为 `RSS_CPP_PREDICTION_HORIZON`。变更K后所有调用者都须重新校核ABI。

从冻结完整原生源码重建到新目录：

```powershell
python -B cpp_ocp_qcqp/scripts/rebuild_native.py --work-dir cpp_ocp_qcqp/build/native_rebuilt --jobs 2
python -B cpp_ocp_qcqp/scripts/build_current.py --native-deps cpp_ocp_qcqp/build/native_rebuilt/install --build-dir cpp_ocp_qcqp/build/rebuilt_bridge --no-install
```

work/output须不存在。`rebuild_native.py --gcc`指定GCC，`--ninja`指定Ninja；无显式Ninja时须在PATH中。重建保留corrected object先于静态库的链接顺序；不能删掉覆盖对象后继续使用旧archive。不同编译器/依赖构建不保证二进制逐位相同，应重新通过硬检查。

部署bridge时将 `libwinpthread-1.dll` 放在同目录；libgcc/libstdc++静态链接。Windows Python loader应保留 `os.add_dll_directory` 返回句柄。随附源发布只携带匹配依赖输入，没有控制器二进制、历史实验或图。第三方许可见 [licenses](../licenses/README.md)。有限精度仿真与native检查不等于机器人实机保证；模型、测量、执行误差下的裕量及最坏时延须单独验证。
