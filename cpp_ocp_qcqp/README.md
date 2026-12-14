# C++ RSS OCP-QCQP：位置6维 / 速度3维

本目录提供当前 C++ 主线源码、C ABI、构建脚本和必要单元测试。位置跟踪使用六维原生状态，速度跟踪使用三维原生状态 `[vx, vy, omega]`；任务由 `RobotConfig::tracking_mode` 选择，默认仍为位置。六维速度求解路径已移除。

正式 C ABI 默认 `K=20`、`N=4`。HPIPM 默认选择 **SPEED_ABS**，保留显式 ROBUST、SPEED、BALANCE；任务模式与求解器模式分别选择。Planner 默认最多两轮 RSS 外层，兼容的 `rss_cpp_create` 构造保留三轮预算。物理约束、候选接收、RSS 锚点资格和经验证备用控制规则由两种任务共用。

## 构建

在仓库根目录运行；需要 Windows x64、Python 3.12+、CMake 3.20+、Ninja 和匹配的 MinGW-w64 GCC x64。随附依赖由 GCC 15.2.0 构建。`g++` 默认先查 `C:/msys64/ucrt64/bin`，再查 PATH；Ninja 仅从 PATH 或显式 `--ninja` 读取。

```powershell
python -B cpp_ocp_qcqp/scripts/build_current.py
python -B cpp_ocp_qcqp/scripts/verify_current.py
```

工具未在 PATH 时显式指定：

```powershell
python -B cpp_ocp_qcqp/scripts/build_current.py --cxx C:/msys64/ucrt64/bin/g++.exe --ninja C:/tools/ninja.exe
```

脚本先构建独立 staging，运行六项 CTest 和全预测长度 ABI/状态映射检查，再安装到 `cpp_ocp_qcqp/build/current/`。`--no-install` 只验证 staging；`--build-dir` 选择输出目录。源发布不包含控制器 DLL、旧版归档或实验结果；构建后生成 `current_release.json` 和 `build/current/build_manifest.json`，记录本次源码、依赖、runtime、实际参数和二进制哈希。

匹配原生输入完整放在 [deps/speed_abs_native_20261209](deps/speed_abs_native_20261209/README.md)。预编译库、corrected OCP object、头文件、runtime、补丁及完整源码归档均保留并核对 SHA；构建不读取研究目录。原生源码重建方法及参数见 [用户手册](docs/user-guide.md)。

## 直接运行两种任务

C++ demo 从 staging 输出运行：

```powershell
cpp_ocp_qcqp/build/staging_speed_abs_k20/rss_ocp_qcqp_demo.exe --tracking-mode position --hpipm-mode speed_abs
cpp_ocp_qcqp/build/staging_speed_abs_k20/rss_ocp_qcqp_demo.exe --tracking-mode velocity --hpipm-mode speed_abs
```

demo 分别使用静止位姿参考和恒定体速度参考，并打印实际 `native_state_dimension`、全部阶段 `native_nx`、原始求解状态与执行可用性。demo 显式请求三轮外层；库及正式 pipeline 默认两轮。

仓库根目录的统一 pipeline 可进行有限闭环仿真：

```powershell
python -m pipeline.main --seed 0 --algorithm proposed-2iter-cpp --K 20 --tracking-mode position --hpipm-mode speed_abs --steps 30 --quiet --out results/pipeline/position
python -m pipeline.main --seed 0 --algorithm proposed-2iter-cpp --K 20 --tracking-mode velocity --velocity-constant 0.5,0,0 --hpipm-mode speed_abs --steps 30 --quiet --out results/pipeline/velocity
```

省略 `--tracking-mode` 仍为位置；省略 `--hpipm-mode` 仍为 SPEED_ABS。用 `--hpipm-mode robust` 显式选择 ROBUST。时变速度使用 `--velocity-reference FILE.csv`，与 `--velocity-constant` 二选一；权重可用 `--q-velocity 1,1,1 --r-control 0.3,0.3,0.3`。

## 速度参考和代价

`nu=[vx,vy,omega]` 为体速度，单位 `m/s,m/s,rad/s`；控制为速度增量 `u[k]=nu[k+1]-nu[k]`。速度任务只优化：

\[
J_v=\sum_{k=0}^{K-1}\left[(\nu_{k+1}-\nu^{ref}_{k+1})^TQ_v(\nu_{k+1}-\nu^{ref}_{k+1})+u_k^TRu_k\right].
\]

C++ 参考形状为 `[K+1][3]`，第0行是当前时刻，第1..K行分别对应预测速度1..K；pipeline 保存为 `[3,N]` 并附时间戳。CSV 接口为已知体坐标系数据：

```csv
time_s,vx_body_mps,vy_body_mps,omega_radps
0.00,0.50,0.00,0.00
0.20,0.60,0.05,0.10
1.00,0.50,0.00,0.00
```

时间须有限、严格递增，覆盖 `t=0` 到 `(steps+K-1)*dt`；pipeline 对给定数据线性插值，不外推，`dt=0.01 s`。参考不会由位置接口或实际姿态隐式转换。世界系数据须由调用者按明确、已知的参考朝向先转换为体坐标系数据。

速度目标没有位置或朝向误差项。`Q_v=I` 是功能验证默认值；`R` 沿用 `0.3 I`，均不是调优结论。RSS 锚点正则项与完整任务 `J_v` 分开记录。HPIPM 内部目标省略参考/锚点常数，并处于平移坐标下，不能当作完整任务代价。闭环任务代价按实际执行阶段逐步累计，重叠预测窗口不重复累计；位置与速度任务代价不能直接用数值大小互相排名。

## 执行规则与输出

执行控制必须数值有效，且原始物理约束、初值/预测动力学、下一实际执行器转移均通过硬检查。不要求 HPIPM SUCCESS 或预测代价下降；原始退出状态和迭代数始终保留。RSS 凸代理检查用于诊断和锚点资格；仅 SUCCESS、执行硬检查、凸代理检查均通过才更新锚点。备用零增量也独立验证，它表示保持速度；没有经验证的控制时 `usable=false`，调用者必须停止采用本次控制。

C ABI、各阈值及单位、原始速度/重建位姿区别、时间和结果字段见 [用户手册](docs/user-guide.md)。有限精度数值检查不等于实机或最坏时延保证。第三方许可见 [licenses](licenses/README.md)；本目录未为项目自有代码新增许可声明。
