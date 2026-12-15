# RSS controller interface

The [C++ planner](../include/rss/planner.hpp) computes a sequence of body velocity increments for a steerable wheel platform. Construct one planner per control loop. Choose a tracking task, an HPIPM mode and a prediction horizon independently.

## Configure a planner

`rss::Planner<K, N>` uses a horizon of `K` control intervals and a layout of `N` wheels. The CMake target `rss_ocp_qcqp` supplies the headers, solver libraries and `RSS_CPP_PREDICTION_HORIZON` (default 20). With a 10 ms control period, the default window spans 200 ms.

Keep the configuration alive and unchanged for the lifetime of the planner. The solver retains a view of the wheel coordinates. A planner owns mutable solver storage, so serialize calls to each instance.

The following C++17 example requests a constant forward speed of 1 m/s. The [standalone example](../example/paper_demo.cpp) also demonstrates position tracking.

```cpp
#include "rss/planner.hpp"
#include <iostream>

int main()
{
    constexpr int K = RSS_CPP_PREDICTION_HORIZON;
    rss::RobotConfig<4> config{};
    config.tracking_mode = rss::TrackingMode::Velocity;
    config.solver_mode = SPEED_ABS;
    config.control_period_s = 0.01;
    config.max_wheel_speed_mps = 5.0;
    config.max_wheel_steering_rate_rad_per_s = 15.7079632679;
    for (int i = 0; i < 4; ++i) {
        config.wheel_positions_m[i][0] = (i == 0 || i == 3) ? 0.3275 : -0.3275;
        config.wheel_positions_m[i][1] = i < 2 ? 0.1675 : -0.1675;
    }
    for (int i = 0; i < 3; ++i) {
        config.Q[i][i] = i < 2 ? 30.0 : 1.0;
        config.R[i][i] = 0.3;
    }

    rss::Planner<K, 4> planner(config);
    double pose[3]{2.0, -1.0, 0.7};
    double velocity[3]{0.5, 0.0, 0.0};
    double reference[K + 1][3]{};
    for (auto& row : reference) row[0] = 1.0;

    planner.calculate(pose, reference, velocity);
    const auto& result = planner.executionDiagnostics();
    if (!result.usable) return 1;
    const double* next = planner.velocity();
    std::cout << result.status << ' ' << next[0] << ' '
              << next[1] << ' ' << next[2] << '\n';
}
```

## Supply a reference window

At time `t0`, pass the measured world pose, a reference array of shape `[K+1][3]` and the measured body velocity. Row `k` refers to `t0 + k * control_period_s`. Keep yaw continuous across the window. Both tasks evaluate the tracking error at stages 1 through K.

| Task | Reference row | Native state | Task weight |
|---|---|---|---|
| `TrackingMode::Position` (P6, default) | World pose in m, m, rad | World pose error and body velocity | `Q` |
| `TrackingMode::Velocity` (V3) | Body velocity in m/s, m/s, rad/s | Body velocity | `Q_v` (identity by default) |

For P6, set `config.tracking_mode = rss::TrackingMode::Position` before construction and fill the reference with world poses. The prediction uses the current yaw to rotate each stage's translational velocity into the world frame. V3 tracks only the supplied body velocity. The current pose provides the starting point for its reconstructed world trajectory.

Each control is `u[k] = nu[k+1] - nu[k]`, in m/s, m/s and rad/s. Set `R` to weight these increments. Use finite symmetric positive semidefinite weights. Each RSS subproblem also penalizes squared deviations from the anchor with `proximal_weight` (default 0.01). The [round diagnostics](../include/rss/diagnostics.hpp) report `task_cost` and `proximal_cost` separately. The native `hpipm_objective` uses translated coordinates and omits constant terms.

## Read the final round

`calculate()` returns `void`. Its optional fourth argument selects one to three RSS rounds, with two by default. Each step starts with a zero increment sequence. A round with finite controls supplies the next anchor, including when HPIPM reaches its iteration limit. A nonfinite control prevents further refinement.

Read `executionDiagnostics().usable` before accessing a result. It requires completion of the requested rounds and finite final controls and states. The returned pointers refer to planner storage. Copy any data you need before the next call.

| Accessor | Meaning |
|---|---|
| `velocity()` | Current body velocity plus the first control increment |
| `controlSequence()` | Final control sequence, shape `[K][3]` |
| `stateSequence()` | Shape `[K+1][6]`. The first three columns hold world pose error in P6 and reconstructed world pose in V3. The last three hold body velocity. |
| `executionRawVelocity()` | Predicted body velocities, shape `[K+1][3]`. Check `executionRawVelocityAvailable()` before reading. |
| `diagnostics()[i]` | Zero-based RSS round, with raw HPIPM status, iteration count, timing and `accepted` (all control increments finite) |
| `allIterationsSolved()` | Every requested round returned HPIPM `SUCCESS` |

`executionDiagnostics().kind` is 0 when the result is unavailable, 1 for a finite final result with `SUCCESS`, and 2 for a finite final result with another status. Inspect `status` for the HPIPM code. For example, a first round at `MAX_ITER` followed by a finite successful second round yields `kind == 1` and `allIterationsSolved() == false`.

**Integration boundary.** The optimization includes wheel speed limits, prediction dynamics and convex steering constraints. The planner reports numerical availability through `usable`. It performs no independent actuator feasibility check on the output. Physical deployment requires independent validation of actuator limits, model uncertainty and control deadlines.

## Use the C bridge

The [C interface](../include/rss/pipeline_bridge.h) exposes one four-wheel planner per handle. The [Python adapter](../../pipeline/cpp_algorithm.py) uses this interface through `ctypes`.

1. Query `rss_cpp_horizon()` and `rss_cpp_abi_info_json()` before binding arrays. The compiled horizon fixes the result layout. Check buffer sizes against `rss_cpp_config_size()`, `rss_cpp_result_size()` and `rss_cpp_result_v2_size()`. Use row-major double arrays.
2. Call `rss_cpp_create_with_tracking_mode(&config, 2, "speed_abs", "velocity", velocity_q)` for the velocity example. A null `velocity_q` selects the identity. For P6, pass `"position"` as the task. Valid solver names are `speed_abs`, `robust`, `speed` and `balance`. Each uses HPIPM's native defaults. Inspect `rss_cpp_hpipm_settings_json(handle)` for the active parameters.
3. Use `rss_cpp_solve` for P6 or `rss_cpp_solve_velocity` for V3. Both write to an `RssCppResult` buffer. To access V3's raw native velocities and reconstructed poses separately, initialize `RssCppResultV2` with `abi_version = 2` and `struct_size = sizeof(RssCppResultV2)`, then call `rss_cpp_solve_velocity_v2`.
4. A zero return code indicates a completed bridge call. Read `rss_cpp_execution_info_json(handle)` for numerical availability and solver status. For a null handle at creation or a negative solve return code, read `rss_cpp_last_error()`.
5. Reuse the handle for successive control periods. Release it with `rss_cpp_destroy(handle)`.

`total_calculate_time_seconds` measures the native planning step, including model preparation and all requested solver work. The per-round `solve_time_seconds` measures just the HPIPM call. Input conversion, foreign function calls and logging are outside the native planning timer.
