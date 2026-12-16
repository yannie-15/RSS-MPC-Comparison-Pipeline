# Planner 和 Backend 怎么配合

从这三行开始看。假设已经填好了四轮底盘的配置 `cfg`，准备好了当前位姿、参考轨迹和实测体速度。

```cpp
rss::PositionPlanner<20, 4> p6(cfg);       // 启动时创建一次
p6.calculate(pose, pose_ref, measured);     // 每个采样周期算一次
const float* next = p6.velocity();          // 读取下一步的体速度
```

**Planner 管一个控制周期，Backend 管每一轮要解的问题，HPIPM 负责数值求解。** 在这个例子里，`20` 表示向前预测 20 步，`4` 表示底盘有 4 个轮子。默认做两轮 RSS，两轮都在算同一段 20 步的运动。

| 跟踪任务 | 调用方创建的类 | 规划器内部的成员 `backend_` | 每一步预测什么 |
| --- | --- | --- | --- |
| P6 位置跟踪 | [`PositionPlanner<K, N>`](../include/rss/position_planner.hpp#L25) | [`PositionBackend<K, N>`](../include/rss/detail/position_backend.hpp#L25) | 世界系位姿误差 3 项和体速度 3 项 |
| V3 速度跟踪 | [`VelocityPlanner<K, N>`](../include/rss/velocity_planner.hpp#L25) | [`VelocityBackend<K, N>`](../include/rss/detail/velocity_backend.hpp#L25) | 体速度 `[vx, vy, ω]` 共 3 项 |

## 1. 创建一个 Planner，里面有什么

`PositionPlanner<20, 4>` 是类名，`p6` 是用这个类创建的对象。把它展开，可以看到下面这层关系。

```text
调用方
├─ cfg  RobotConfig<4>                     底盘参数和权重
└─ p6   PositionPlanner<20, 4>
   ├─ backend_  PositionBackend<20, 4>     负责建立和求解子问题
   │  ├─ config_ ──► cfg                   引用上面那份配置
   │  ├─ bias_、rotation_dt_               本周期的位姿参考和航向换算数据
   │  ├─ anchor_[21][3]                    本轮用来展开约束的 21 组体速度
   │  └─ HPIPM 对象和它们使用的内存
   ├─ u_[20][3]                            20 组速度增量
   └─ next_velocity_[3]                    给调用方读取的下一步体速度
```

下面是两个构造函数的开头。顺着 `config` 往下看，就知道谁在用这份配置。

```cpp
// position_planner.hpp
explicit PositionPlanner(const RobotConfig<N>& config) : backend_(config) {}

// position_backend.hpp
explicit PositionBackend(const RobotConfig<N>& config) : config_(config)
```

1. 调用方先创建 [`RobotConfig<N>`](../include/rss/position_planner.hpp#L12)，填好采样周期、各轮位置、轮速和转向速率上限、任务权重与正则权重。
2. [`backend_(config)`](../include/rss/position_planner.hpp#L27) 直接构造 `p6` 里面的后端。冒号后面的代码会先执行，所以 Planner 的构造函数体可以留空。
3. [`config_(config)`](../include/rss/detail/position_backend.hpp#L29) 让后端的只读引用 `config_` 指向调用方的 `cfg`。构造时，后端根据权重和轮位计算固定矩阵。求解时，它还会从 `cfg` 读取参数。

**让 `cfg` 一直有效，直到规划器销毁。** 最简单的做法是在同一作用域先创建配置，再创建规划器，期间保持配置不变。构造函数旁边的 `PositionPlanner(RobotConfig<N>&&) = delete` 禁止直接传入即将销毁的临时配置。

如果同时构造 `rss::VelocityPlanner<20, 4> v3(cfg);`，两个规划器可以共用这份配置。各自的后端、增量数组、求解内存和输出都独立。V3 用 `reference_[20][3]` 保存未来 20 组体速度参考。

在两个 Planner 的类定义里，`backend_` 和 `u_` 写在 `protected` 下，类本身和派生类可以用。`next_velocity_` 写在 `private` 下，调用方通过 `velocity()` 读取。

## 2. 调用一次 calculate()，谁先做什么

下面按 [P6 的 calculate()](../include/rss/position_planner.hpp#L31) 展开。[V3 的 calculate()](../include/rss/velocity_planner.hpp#L31) 按同样的顺序调用自己的后端。

```text
p6.calculate(pose, pose_ref, measured)
├─ backend_.prepareMpcStep(pose, pose_ref)     准备本周期的数据，只做一次
├─ 把 u_ 的 20 行全部清零                       第一轮从保持当前速度开始
├─ 第 1 轮  backend_.solveConvexSubproblem(measured, u_)
├─ 第 2 轮  backend_.solveConvexSubproblem(measured, u_)
└─ next_velocity_[j] = measured[j] + u_[0][j]  取末轮的第一组增量

p6.velocity()                                 直接返回 next_velocity_ 的首地址
```

**为什么两轮传入的参数写得一模一样，算出来却会变？** 看后端的函数声明。

```cpp
void solveConvexSubproblem(const float (&current_body_velocity)[3], float (&u)[K][3])
```

`current_body_velocity` 只读，两轮用的是同一次测量。`u` 是 Planner 里 `u_` 数组的引用，后端可以直接改里面的值。第一轮结束写入的 20 组增量，就是第二轮的起点。这个起点叫**锚点**。

[P6 求解函数](../include/rss/detail/position_backend.hpp#L108) 和 [V3 求解函数](../include/rss/detail/velocity_backend.hpp#L92) 每轮都做三件事。

1. 从实测体速度 `anchor_[0]` 出发，逐步累加传入的 `u[k]`，得到 `anchor_[1]` 到 `anchor_[K]`。这就是当前这套增量对应的整段速度。
2. 根据这段速度更新目标和动力学中随锚点变化的项，再调 `updateWheelConstraints()`，算出每个轮子在各步的轮速和转向约束。
3. 调 `solve()`，由 HPIPM 求出每一步的修正量 `du`。后端逐项执行 `u[k][j] += du[j]`，把修正加到原有增量上。

`calculate()` 返回 `void`，把下一步的 `[vx, vy, ω]` 存在 `next_velocity_` 里。[`velocity()`](../include/rss/position_planner.hpp#L42) 返回指向这三个数的只读指针。下次调用 `calculate()` 会覆盖它们，需要保留历史结果时先复制。规划器销毁后，这个指针也随之失效。

## 3. 用一组数看懂 u、du 和 velocity()

取 [README 四轮示例](../../README.md#4-运行四轮示例)的第一帧。车身位于目标线左侧 2 cm，实测前进速度为 0.6 m/s。下表记录了 P6 第一步的前进速度分量，单位均为 m/s。

| RSS 轮次 | 轮初增量 `u[0][0]` | 锚点速度 `anchor_[1][0]` | 本轮修正 `du[0]` | 写回的增量 `u[0][0]` |
| --- | ---: | ---: | ---: | ---: |
| 第 1 轮 | 0.000000 | 0.600000 | +0.017654 | +0.017654 |
| 第 2 轮 | +0.017654 | 0.617654 | −0.005647 | +0.012007 |

第二轮把第一轮计划增加的速度调小了。两轮算完，Planner 用实测值加上最终增量，得到 **`p6.velocity()[0]` ≈ 0.600000 + 0.012007 = 0.612007 m/s**。

配置里的两个权重也可以对着这张表理解。`R` 惩罚写回的速度增量，`proximal_weight` 惩罚本轮的修正量。前者衡量相邻两个采样时刻的速度变化，后者衡量相邻两轮对同一步计划的改动。

在第二轮刚结束时，`anchor_[1][0]` 仍是这一轮开始时的 0.617654。想读取最后的规划结果，就读 `velocity()`。到了下个采样周期，调用方传入新测量值和新参考，Planner 重新把 `u_` 清零。

## 4. P6 和 V3 分别怎样用参考

两个接口都接收 `K+1` 行参考。第 0 行对应现在，后端从第 1 行开始读取。假设采样周期为 10 ms，第 1 行就是 10 ms 后的目标。

| 看哪段代码 | P6 | V3 |
| --- | --- | --- |
| `prepareMpcStep()` | [读取当前位姿和参考位姿](../include/rss/detail/position_backend.hpp#L82)。把当前航向的旋转矩阵乘以采样周期，存入 `rotation_dt_`。用 `bias_` 保存起始位姿与首个目标的差、后续相邻目标的差 | [读取体速度参考](../include/rss/detail/velocity_backend.hpp#L85)。把输入的 `reference[1]` 到 `reference[K]` 依次存入 `reference_[0]` 到 `reference_[K-1]`。形参 `pose` 在 V3 中不参与计算 |
| `solveConvexSubproblem()` | 用 `bias_`、`rotation_dt_` 和本轮速度计算位姿误差方程中的常数项 `b`，用 `Q` 衡量位姿误差 | 用 `anchor_[k+1]` 与 `reference_[k]` 的差计算目标中的线性项 `q`，用 `Q_v` 衡量速度误差 |

读下标时可以先看第一步。P6 用当前实测速度预测第 1 步（10 ms）的位姿，第一组增量从第 2 步（20 ms）的位姿开始起作用。V3 直接用第一组增量预测 10 ms 后的体速度，与输入的 `reference[1]` 比较。

## 5. Backend 里剩下的成员做什么

### 车轮约束为什么分两次写

轮子装在哪里，在规划器创建时就知道。转向约束要围绕哪一组速度来展开，要等本轮的锚点算好才知道。

代码里的 `kMaximumConstraints = 3 * N` 是单个预测阶段的二次约束数量上限。中间阶段每个轮子有 1 条轮速约束和 2 条转向约束，四轮底盘就是 12 条。

| 成员函数 | 什么时候调用 | 具体工作 |
| --- | --- | --- |
| [`setWheelHessians()`](../include/rss/detail/position_backend.hpp#L155) | 后端构造时 | 由各轮安装位置算出轮速和转向约束里的固定二次项，写入问题对象 `qp_` |
| [`updateWheelConstraints()`](../include/rss/detail/position_backend.hpp#L213) | 每轮 RSS | 根据相邻两步的锚点速度更新约束的线性项和上界。成员数组 `qq_` 暂存当前阶段的状态线性项 |
| [`speedScaleSquared()`](../include/rss/detail/position_backend.hpp#L146) | 上面两个函数都会用 | 计算轮速约束两边共同的除数。轮速上限为正时取上限的平方，为零时取 1 |

### HPIPM 用哪几个对象

看 [`solve()`](../include/rss/detail/position_backend.hpp#L284) 里的这一行，就能找到求解器的输入和输出。

```cpp
s_ocp_qcqp_ipm_solve(&qp_, &solution_, &arg_, &workspace_);
```

| 后端成员 | 作用 | 对应的内存 |
| --- | --- | --- |
| `dim_` | 规定每一步有多少状态、控制量和约束，创建其他对象时确定它们的大小 | `dim_mem_` |
| `qp_` | 存放这一轮要求解的目标、预测动力学和各轮约束 | `problem_mem_` |
| `arg_` | 保存单精度 HPIPM 的 `SPEED_ABS` 原生默认参数 | `arg_mem_` |
| `solution_` | 存放本轮的解，后端从中读取每一步的 `du` | `sol_mem_` |
| `workspace_` | 存放 HPIPM 在内部迭代时用到的中间数据 | `ws_mem_` |

后端构造时为这五个对象分别申请内存。每轮 `solve()` 都在原有内存上重新初始化 `solution_` 和 `workspace_`。**两轮 RSS 之间传递计算结果靠的是 `u_`。**

HPIPM 内部保存着成员地址，因此后端和包含它的 Planner 都在原地构造和使用，不能复制或移动。规划器销毁时，成员 `backend_` 随之销毁，五个 `std::unique_ptr` 自动释放各自管理的内存。

`velocity()` 给出末轮的规划值。实际执行前，调用方还需独立核验数值、物理约束、预测动力学和下一步执行器限制。

[配置与调用](../../README.md) · [计算流程与公式](architecture.md)
