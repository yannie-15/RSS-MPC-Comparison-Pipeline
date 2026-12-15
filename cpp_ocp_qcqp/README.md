# RSS C++ planner

One call to `Planner<K, N>::calculate()` plans `K` intervals for a robot with `N` steerable wheels. With a 10 ms period and `K = 20`, the planner looks 200 ms ahead. It computes 20 changes in body velocity and 21 states, including the initial state.

[Build on Windows](../README.md#build-on-windows-x64) · [Interface guide](docs/user-guide.md) · [Standalone example](example/paper_demo.cpp)

## Choose a task

| Task | Input reference at each sample | Output of `planner.state(k)` |
| --- | --- | --- |
| `TrackingMode::Position` (P6, default) | World pose `[x, y, yaw]` | World pose error and body velocity `[ex, ey, e_yaw, vx, vy, omega]` |
| `TrackingMode::Velocity` (V3) | Body velocity `[vx, vy, omega]` | Body velocity `[vx, vy, omega]` |

## Plan one step

```cpp
const int status = planner.calculate(pose, reference, body_velocity);
const double* next = planner.velocity();
const auto u = planner.controlSequence();
const double* terminal = planner.state(K);
```

Each row of `u` is a change in body velocity. If the robot is moving forward at 0.5 m/s and the first increment is 0.1 m/s, `next[0]` is 0.6 m/s. At the next sampling instant, call `calculate()` with the new measurement and reference window.

- [Planner](include/rss/planner.hpp) chooses the task and runs two RSS rounds by default. The first round starts from zero increments. Each following round uses the preceding control sequence as its anchor.
- [Backend](include/rss/detail/hpipm_backend.hpp) sets the initial state, prediction dynamics and tracking cost. Each round updates the steering constraints and the penalty for deviating from the anchor, then calls HPIPM with wheel speed limits.

The result and the raw HPIPM status come from the final round. The default solver mode is `SPEED_ABS`. Each mode uses HPIPM's native settings. Hardware use requires independent verification of the motion and actuator commands.

## Build options

Use a separate build directory for each horizon. This example builds a six-step controller from the repository root.

```powershell
$originalPath = $env:Path
$env:Path = "C:\msys64\ucrt64\bin;" + $originalPath
cmake -S cpp_ocp_qcqp -B cpp_ocp_qcqp/build/k6 -G Ninja -DCMAKE_CXX_COMPILER=g++ -DCMAKE_BUILD_TYPE=Release -DRSS_CPP_PREDICTION_HORIZON=6
cmake --build cpp_ocp_qcqp/build/k6 --parallel 4
ctest --test-dir cpp_ocp_qcqp/build/k6 --output-on-failure
$env:Path = $originalPath
$env:RSS_CPP_BRIDGE_DLL = (Resolve-Path ./cpp_ocp_qcqp/build/k6/rss_cpp_bridge.dll).Path
python -m pipeline.main --seed 0 --K 6 --algorithm proposed-3iter-cpp --tracking-mode position --hpipm-mode robust
```

| CMake option | Default | Purpose |
| --- | --- | --- |
| `RSS_CPP_PREDICTION_HORIZON` | `20` | Prediction intervals in the demo and bridge |
| `RSS_BUILD_PIPELINE_BRIDGE` | `ON` | Build the four-wheel C ABI shared library |
| `RSS_BUILD_TESTS` | `ON` | Build and register the native CTest targets |
| `RSS_NATIVE_DEPENDENCY_DIR` | [HPIPM-patched](HPIPM-patched/README.md) | Matching headers, libraries, solver object and runtime |

The C ABI and the caller must use the same horizon. Keep `libwinpthread-1.dll` beside `rss_cpp_bridge.dll`. CMake copies the runtime when linking the target.
