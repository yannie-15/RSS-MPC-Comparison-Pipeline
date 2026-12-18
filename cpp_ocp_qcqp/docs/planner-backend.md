# RSS-HPIPM（C++ 架构）

## 1. 当前文件组成

```text
include/
└─ rss/
   ├─ position_planner.hpp
   ├─ velocity_planner.hpp
   └─ detail/
      ├─ position_backend.hpp
      └─ velocity_backend.hpp
```

## 2. Planner 和 Backend 构造流程

```text
创建 RobotConfig<N> config
│
├─ 填写控制周期 control_period_s
├─ 填写 N 个轮位 wheel_positions_m
├─ 填写跟踪权重 Q 或 Q_v、增量权重 R
├─ 设置锚点正则权重 proximal_weight
├─ 填写轮速上限 max_wheel_speed_mps
└─ 填写转向角速度上限 max_wheel_steering_rate_rad_per_s
│
▼
构造 PositionPlanner<K, N>(config) 或 VelocityPlanner<K, N>(config, source)
│
├─ 构造 backend_(config)
│  ├─ P6 使用 PositionBackend<K, N>
│  ├─ V3 使用 VelocityBackend<K, N>
│  ├─ config_ 引用调用方的 config
│  ├─ 创建 HPIPM 对象，分配求解内存
│  └─ 写入固定的动力学、代价和车轮约束矩阵
│
├─ u_[K][3] 零初始化
├─ V3 保存可选的测速函数 velocity_source_
└─ next_velocity_[3] 零初始化
```

## 3. 每个 MPC 周期的调用链

P6 · [`PositionPlanner::calculate()`](../include/rss/position_planner.hpp#L31)

```cpp
void calculate(const float (&pose)[3], const float (&reference)[K + 1][3],
               const float (&velocity)[3])
{
    backend_.prepareMpcStep(pose, reference);
    backend_.solveRss(velocity, u_);
    for (int j = 0; j < 3; ++j)
        next_velocity_[j] = velocity[j] + u_[0][j];
}

const float* velocity() const noexcept { return next_velocity_; }
```

V3 · [绑定测速函数](../include/rss/velocity_planner.hpp#L38)后，每个周期读取一次实测体速度。

```cpp
void calculate(const float (&reference)[K + 1][3])
{
    float measured[3];
    std::fill_n(measured, 3, std::numeric_limits<float>::quiet_NaN());
    velocity_source_(measured);
    calculate(reference, measured);
}
```

V3 · [直接传入实测体速度](../include/rss/velocity_planner.hpp#L47)

```cpp
void calculate(const float (&reference)[K + 1][3], const float (&velocity)[3])
{
    backend_.prepareMpcStep(reference);
    backend_.solveRss(velocity, u_);
    for (int j = 0; j < 3; ++j)
        next_velocity_[j] = velocity[j] + u_[0][j];
}

const float* velocity() const noexcept { return next_velocity_; }
```

## 4. `RobotConfig<N>`　用户配置和轮位

定义在 [position_planner.hpp](../include/rss/position_planner.hpp#L11) 和 [velocity_planner.hpp](../include/rss/velocity_planner.hpp#L15)。

```cpp
template<int N>
struct RobotConfig {
    float control_period_s{};
    float wheel_positions_m[N][2]{};
    float Q[3][3]{};
    float Q_v[3][3]{{1.F, 0.F, 0.F}, {0.F, 1.F, 0.F}, {0.F, 0.F, 1.F}};
    float R[3][3]{};
    float max_wheel_speed_mps{};
    float max_wheel_steering_rate_rad_per_s{};
    float proximal_weight{0.01F};
};
```

| 字段 | 含义 |
| --- | --- |
| `control_period_s` | 控制周期，单位 s |
| `wheel_positions_m[i]` | 第 i 个轮心相对底盘旋转中心的车体系坐标 `[x, y]`，单位 m |
| `Q` | P6 世界系位姿 `[x, y, yaw]` 的跟踪误差权重 |
| `Q_v` | V3 车体系速度 `[vx, vy, ω]` 的跟踪误差权重 |
| `R` | 体速度增量 `[Δvx, Δvy, Δω]` 的权重 |
| `max_wheel_speed_mps` | 单轮线速度上限，单位 m/s |
| `max_wheel_steering_rate_rad_per_s` | 单轮转向角速度上限，单位 rad/s |
| `proximal_weight` | 本轮控制序列偏离锚点的惩罚权重 |

## 5. Planner　公共接口

- `K` 为预测步数。
- `N` 为车轮数。

[`PositionPlanner<K, N>`](../include/rss/position_planner.hpp#L25)

```cpp
explicit PositionPlanner(const RobotConfig<N>& config) : backend_(config) {}

detail::PositionBackend<K, N> backend_;
float u_[K][3]{};
float next_velocity_[3]{};
```

[`VelocityPlanner<K, N>`](../include/rss/velocity_planner.hpp#L29)

```cpp
explicit VelocityPlanner(const RobotConfig<N>& config,
                         std::function<void(float (&)[3])> source = {})
    : backend_(config), velocity_source_(std::move(source)) {}

detail::VelocityBackend<K, N> backend_;
float u_[K][3]{};
std::function<void(float (&)[3])> velocity_source_;
float next_velocity_[3]{};
```

| 成员 | 含义 |
| --- | --- |
| `backend_` | 构造本轮凸子问题并调用 HPIPM |
| `u_[k]` | 第 k 步的体速度增量。每个周期开始时清零，每轮求解后原地更新 |
| `velocity_source_` | V3 的测速函数。单参数调用需要绑定该函数，双参数调用直接使用传入的实测值 |
| `next_velocity_` | 实测体速度加上末轮的 `u_[0]`。`velocity()` 返回指向该数组的只读指针 |

## 6. Backend 的成员分类

### 6.1 配置和周期数据

```cpp
// P6、V3
const RobotConfig<N>& config_;  // 引用原配置，规划器使用期间保持有效且不变
float anchor_[K + 1][3]{};      // 从实测体速度出发，逐步累加 u_ 得到的速度

// P6
float rotation_dt_[3][3]{};     // 当前航向的旋转矩阵乘以控制周期
float bias_[K][3]{};            // 首步为当前位姿减参考位姿，后续为相邻参考位姿之差

// V3
float reference_[K][3]{};       // 输入 reference[1] 到 reference[K] 的体速度
```

### 6.2 HPIPM 对象

```cpp
s_ocp_qcqp_dim dim_{};           // 各阶段的状态、控制和约束维度
s_ocp_qcqp qp_{};                // 目标、动力学和约束
s_ocp_qcqp_sol solution_{};      // 本轮求解结果
s_ocp_qcqp_ipm_arg arg_{};       // 内点法参数
s_ocp_qcqp_ipm_ws workspace_{};  // 内点法工作区
```

```cpp
std::unique_ptr<std::uint8_t[]> dim_mem_, problem_mem_, arg_mem_, sol_mem_, ws_mem_;
```

```cpp
static constexpr int kMaximumConstraints = 3 * N;  // 中间阶段每个车轮 1 条轮速约束、2 条转向约束

// P6
float qq_[6 * kMaximumConstraints]{};  // 六维状态的约束线性项

// V3
float qq_[3 * kMaximumConstraints]{};  // 三维状态的约束线性项
```

## 7. Backend

**构造函数**　[`PositionBackend`](../include/rss/detail/position_backend.hpp#L29) · [`VelocityBackend`](../include/rss/detail/velocity_backend.hpp#L29)

1. 用 `config_(config)` 保存配置引用。
2. 创建 OCP-QCQP 维度对象 `dim_`。
3. 设置各阶段的 `nx`、`nu`、`ng`、`nq`。第 0 阶段代入已知初值，`nx = 0`。第 1 到 K 阶段，P6 的 `nx = 6`，V3 的 `nx = 3`。
4. 创建问题对象 `qp_` 并清零。
5. 创建 `arg_`，设置 `SPEED_ABS` 原生默认参数。
6. 为 `solution_` 和 `workspace_` 分配内存。
7. P6 写入固定矩阵 `B`，V3 写入固定矩阵 `A` 和 `B`。
8. 根据 `Q` 或 `Q_v`、`R` 和 `proximal_weight` 写入代价的二次项。
9. 调用 `setWheelHessians()`，根据轮位写入车轮约束的固定二次项 `Rq`、`Sq`、`Qq`。

### `prepareMpcStep()`

每个 MPC 周期开始时调用一次。

P6 · [`PositionBackend::prepareMpcStep()`](../include/rss/detail/position_backend.hpp#L82) 更新位姿偏差和动力学矩阵 `A`。

```cpp
void prepareMpcStep(const float (&current_pose_world)[3],
                    const float (&reference)[K + 1][3])
{
    for (int j = 0; j < 3; ++j) {
        bias_[0][j] = current_pose_world[j] - reference[1][j];
        for (int k = 1; k < K; ++k)
            bias_[k][j] = reference[k][j] - reference[k + 1][j];
    }

    const float c = std::cos(current_pose_world[2]) * config_.control_period_s;
    const float s = std::sin(current_pose_world[2]) * config_.control_period_s;
    rotation_dt_[0][0] = c;
    rotation_dt_[0][1] = -s;
    rotation_dt_[1][0] = s;
    rotation_dt_[1][1] = c;
    rotation_dt_[2][2] = config_.control_period_s;
    float A[6 * 6]{};
    for (int i = 0; i < 6; ++i) A[i + 6 * i] = 1.F;
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j)
            A[i + 6 * (3 + j)] = rotation_dt_[i][j];
    for (int k = 1; k < K; ++k) s_ocp_qcqp_set_A(k, A, &qp_);
}
```

V3 · [`VelocityBackend::prepareMpcStep()`](../include/rss/detail/velocity_backend.hpp#L85) 读取未来 K 步的体速度参考。

```cpp
void prepareMpcStep(const float (&reference)[K + 1][3])
{
    for (int k = 1; k <= K; ++k)
        std::copy_n(reference[k], 3, reference_[k - 1]);
}
```

### `solveRss()`

[P6](../include/rss/detail/position_backend.hpp#L107) 和 [V3](../include/rss/detail/velocity_backend.hpp#L91) 在后端固定执行两轮 RSS。

```cpp
void solveRss(const float (&velocity)[3], float (&u)[K][3])
{
    for (auto& increment : u) std::fill_n(increment, 3, 0.F);
    for (int round = 0; round < 2; ++round)
        solveConvexSubproblem(velocity, u);
}
```

### `solveConvexSubproblem()`

每轮 RSS 调用一次。`u` 引用 Planner 的 `u_`，传入本轮锚点增量，求解后加上修正量 `du`。

P6 · [`PositionBackend::solveConvexSubproblem()`](../include/rss/detail/position_backend.hpp#L115) 更新控制代价的线性项 `r` 和位姿误差方程的常数项 `b`。

```cpp
void solveConvexSubproblem(const float (&current_body_velocity)[3], float (&u)[K][3])
{
    std::copy_n(current_body_velocity, 3, anchor_[0]);
    for (int k = 0; k < K; ++k) {
        float r[3]{};
        for (int i = 0; i < 3; ++i) {
            anchor_[k + 1][i] = anchor_[k][i] + u[k][i];
            for (int j = 0; j < 3; ++j)
                r[i] += 2.F * config_.R[i][j] * u[k][j];
        }
        s_ocp_qcqp_set_r(k, r, &qp_);

        float b[6]{};
        for (int i = 0; i < 3; ++i) {
            b[i] = bias_[k][i];
            for (int j = 0; j < 3; ++j)
                b[i] += rotation_dt_[i][j] * anchor_[k][j];
        }
        s_ocp_qcqp_set_b(k, b, &qp_);
    }
    updateWheelConstraints();
    solve();
    for (int k = 0; k < K; ++k) {
        float du[3];
        s_ocp_qcqp_sol_get_u(k, &solution_, du);
        for (int j = 0; j < 3; ++j)
            u[k][j] += du[j];
    }
}
```

V3 · [`VelocityBackend::solveConvexSubproblem()`](../include/rss/detail/velocity_backend.hpp#L99) 更新控制代价的线性项 `r` 和速度跟踪代价的线性项 `q`。

```cpp
void solveConvexSubproblem(const float (&current_body_velocity)[3], float (&u)[K][3])
{
    std::copy_n(current_body_velocity, 3, anchor_[0]);
    for (int k = 0; k < K; ++k) {
        float r[3]{};
        for (int i = 0; i < 3; ++i) {
            anchor_[k + 1][i] = anchor_[k][i] + u[k][i];
            for (int j = 0; j < 3; ++j)
                r[i] += 2.F * config_.R[i][j] * u[k][j];
        }
        s_ocp_qcqp_set_r(k, r, &qp_);

        float q[3]{};
        for (int i = 0; i < 3; ++i)
            for (int j = 0; j < 3; ++j)
                q[i] += 2.F * config_.Q_v[i][j] * (anchor_[k + 1][j] - reference_[k][j]);
        s_ocp_qcqp_set_q(k + 1, q, &qp_);
    }
    updateWheelConstraints();
    solve();
    for (int k = 0; k < K; ++k) {
        float du[3];
        s_ocp_qcqp_sol_get_u(k, &solution_, du);
        for (int j = 0; j < 3; ++j)
            u[k][j] += du[j];
    }
}
```

[`updateWheelConstraints()`](../include/rss/detail/position_backend.hpp#L220) 根据 `anchor_` 更新轮速和转向约束的线性项及上界。[`solve()`](../include/rss/detail/position_backend.hpp#L291) 在已分配的内存上初始化解和工作区，调用 HPIPM。

```cpp
void solve()
{
    solution_ = {};
    workspace_ = {};
    s_ocp_qcqp_sol_create(&dim_, &solution_, sol_mem_.get());
    s_ocp_qcqp_ipm_ws_create(&dim_, &arg_, &workspace_, ws_mem_.get());
    s_ocp_qcqp_ipm_solve(&qp_, &solution_, &arg_, &workspace_);
}
```
