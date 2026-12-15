# RSS planner interface

A [Planner](../include/rss/planner.hpp) plans one control period per call. Choose the number of intervals `K` and wheels `N` at compile time. Choose the tracking task and HPIPM mode when constructing the planner.

## Run one planning step

This example starts at 0.5 m/s and requests 1 m/s along the body's forward axis. It prints the solver status and the next predicted body velocity. The [standalone example](../example/paper_demo.cpp) supports both tasks. Link the CMake target `rss_ocp_qcqp` to use the bundled headers and solver libraries.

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

    const int status = planner.calculate(pose, reference, velocity);
    const double* next = planner.velocity();
    std::cout << status << ' ' << next[0] << ' '
              << next[1] << ' ' << next[2] << '\n';
}
```

Keep `config` alive and unchanged while using the planner. The backend reads wheel coordinates and tracking weights from that object. Reuse one planner for consecutive steps and serialize calls on each instance.

## Fill the reference window

Pass the measured world pose `[x, y, yaw]`, the reference window `[K+1][3]` and the measured body velocity `[vx, vy, omega]` in that order. Row `k` represents time `t0 + k * control_period_s`. For a 10 ms period and 20 intervals, row 0 is the present, row 1 is 10 ms ahead and row 20 is 200 ms ahead.

| Task | Reference row | State returned by `planner.state(k)` | Weight |
| --- | --- | --- | --- |
| `TrackingMode::Position` (P6) | World pose in m, m, rad | `[ex, ey, e_yaw, vx, vy, omega]` | `Q` |
| `TrackingMode::Velocity` (V3) | Body velocity in m/s, m/s, rad/s | `[vx, vy, omega]` | `Q_v`, identity by default |

For P6, set `config.tracking_mode = rss::TrackingMode::Position` before constructing the planner. Supply world poses with continuous yaw. The first three state entries are predicted pose minus the corresponding reference. The prediction uses the measured yaw to express body velocity in world coordinates.

For V3, fill the rows with body velocities. The model starts from the measured velocity and predicts `v[k+1] = v[k] + u[k]`. It tracks rows 1 through K. The pose argument is unused in this model.

## Choose weights and iterations

- `Q` or `Q_v` weights the tracking error at stages 1 through K. `R` weights the K changes in body velocity. Use symmetric positive semidefinite matrices.
- `proximal_weight` defaults to 0.01. It penalizes the squared distance between the control sequence and the current RSS anchor.
- `planner.calculate(pose, reference, velocity, 3)` requests three RSS rounds. The fourth argument is a positive integer and defaults to two. The first anchor is a sequence of zero increments. Each following round uses the preceding solution.
- `solver_mode` selects the native HPIPM defaults for `SPEED_ABS` (default), `SPEED`, `BALANCE` or `ROBUST`. Each RSS round calls HPIPM once.

## Read the result

`calculate()` returns the final HPIPM status. For example, `SUCCESS` means the solver met its tolerances and `MAX_ITER` means it reached its iteration limit. See [HPIPM status definitions](../HPIPM-patched/include/hpipm_common.h).

| Accessor | What to read |
| --- | --- |
| `planner.velocity()` | Three components of the measured body velocity plus `u[0]` |
| `planner.controlSequence()[k]` | Increment `[Δvx, Δvy, Δomega]` at `0 <= k < K` |
| `planner.state(k)` | Native P6 or V3 state at `0 <= k <= K` |

The pointers refer to planner storage. Copy the values before the next call if you need to retain them. The optimization includes prediction dynamics, wheel speed limits and steering constraints. Hardware use requires independent validation of the predicted motion and the next actuator transition.

## Use the C bridge

The [C header](../include/rss/pipeline_bridge.h) defines the four-wheel interface used by the [Python adapter](../../pipeline/cpp_algorithm.py).

1. Read `rss_cpp_abi_info_json()` for schema 3, horizon and structure sizes. Build the caller and library for the same horizon.
2. Call `rss_cpp_create_with_tracking_mode(&config, rounds, "speed_abs", "velocity", velocity_q)`. Supply a row-major 3×3 velocity weight or a null pointer for identity. For P6, choose `"position"` and fill `config.q`.
3. Call `rss_cpp_solve_velocity` for V3 or `rss_cpp_solve` for P6. A return value of zero means the call completed. Read `result.status` for the final HPIPM status and `rss_cpp_last_error()` for a bridge error.
4. Release the handle with `rss_cpp_destroy()`.

The arrays are packed by row. `result.u` holds K triples. In `result.x`, P6 row `k` begins at index `6*k`. V3 row `k` begins at index `3*k`, so read only the first `3*(K+1)` doubles for V3. `total_calculate_time_seconds` measures the C++ `calculate()` call. Input conversion and result copying take place outside that interval.
