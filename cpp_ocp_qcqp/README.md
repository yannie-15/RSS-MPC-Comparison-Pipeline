# RSS C++ controller

The `rss_ocp_qcqp` CMake target provides a C++17 planner with compile-time horizon `K` and wheel count `N`. The planner owns one HPIPM backend selected by `RobotConfig<N>::tracking_mode`. Each call to `calculate()` plans one MPC step.

[Build and run](../README.md#build-on-windows-x64) · [C++ and C interfaces](docs/user-guide.md) · [Standalone example](example/paper_demo.cpp)

## Prediction and control

Each control is a three-component increment in body velocity. Given the current velocity $\nu_0$, the next command is $\nu_1=\nu_0+u_0$. The planner returns the full horizon for inspection. A receding-horizon loop uses the first command and replans from the next measurement.

| Task | State in HPIPM | Tracking error at stage $j$ |
| --- | --- | --- |
| `TrackingMode::Position` | Six components | World position and yaw relative to the reference pose |
| `TrackingMode::Velocity` | Three components | Body velocity relative to the reference velocity |

The reference contains `K + 1` rows. Row 0 represents the current sample. The task cost uses rows 1 through K and all K velocity increments.

$$
J = \sum_{k=0}^{K-1} \left(e_{k+1}^{\mathsf T} Q_{\mathrm{task}} e_{k+1} + u_k^{\mathsf T} R u_k\right)
$$

The Python runner uses $Q=\mathrm{diag}(30,30,1)$ for position, $Q_v=I_3$ for velocity and $R=0.3I_3$. Set the matrices in `RobotConfig` when embedding the C++ planner. The velocity objective depends only on velocity errors and control increments.

At each MPC step the planner starts with a zero-increment anchor. Each RSS round constructs the convex steering constraints, applies wheel speed limits and solves the stage-structured QCQP. The subproblem includes a separate regularization term $\rho\sum_k\lVert u_k-\hat u_k\rVert^2$ with default $\rho=0.01$. A finite control sequence supplies the next anchor. The requested final round supplies the result.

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

## Result semantics

- `planner.executionDiagnostics().usable` reports the availability of a finite final result. Check it before reading a command.
- `planner.diagnostics()[i].status` is the HPIPM status for round `i`. `allIterationsSolved()` reports whether all requested rounds returned SUCCESS.
- `planner.velocity()` exposes the next body velocity. `controlSequence()` and `stateSequence()` expose the horizon buffers.
- A numerical result alone does not establish physical feasibility. Validate the actuator interface and command limits independently for hardware use.

See [the interface guide](docs/user-guide.md) for the output layout, object lifetime, status codes and timing boundaries.
