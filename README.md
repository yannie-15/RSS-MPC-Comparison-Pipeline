# RSS trajectory and velocity tracking

A C++17 model predictive controller for steerable-wheeled mobile robots. The controller solves a sequence of convex optimal control problems with HPIPM. A Python runner generates references, advances a four-wheel robot simulation and records every MPC step.

Choose a task independently of the HPIPM solver mode.

| Task | Optimization state | Reference at each sample |
| --- | --- | --- |
| `position` (P6) | World-frame pose error and body velocity | World pose `[x, y, yaw]` in m, m, rad |
| `velocity` (V3) | Body velocity | Body velocity `[vx, vy, omega]` in m/s, m/s, rad/s |

Both tasks optimize body velocity increments. The default run uses P6, a 20-step horizon, a 10 ms sampling period, two RSS rounds per control step and HPIPM `SPEED_ABS`.

## Build on Windows x64

Install CMake 3.20 or newer, Ninja and MinGW-w64 GCC (MSYS2 UCRT64). The [native package](cpp_ocp_qcqp/HPIPM-patched/README.md) includes the HPIPM and BLASFEO libraries, headers and runtime. Run these commands in PowerShell from the repository root. Adjust the UCRT64 path to match your installation.

```powershell
$originalPath = $env:Path
$env:Path = "C:\msys64\ucrt64\bin;" + $originalPath
cmake -S cpp_ocp_qcqp -B cpp_ocp_qcqp/build/release -G Ninja -DCMAKE_CXX_COMPILER=g++ -DCMAKE_BUILD_TYPE=Release
cmake --build cpp_ocp_qcqp/build/release --parallel 4
ctest --test-dir cpp_ocp_qcqp/build/release --output-on-failure
$env:Path = $originalPath
```

Try a single planning step with the [C++ example](cpp_ocp_qcqp/example/paper_demo.cpp).

```powershell
./cpp_ocp_qcqp/build/release/rss_ocp_qcqp_demo.exe --tracking-mode position
./cpp_ocp_qcqp/build/release/rss_ocp_qcqp_demo.exe --tracking-mode velocity
```

The example runs two RSS rounds and prints `tracking_mode`, `hpipm_status` and `body_velocity`.

## One planning step

Call `int status = planner.calculate(pose, reference, body_velocity);` once per control step. The optional fourth argument sets the number of RSS rounds and defaults to two. The first round starts with zero velocity increments. Each subsequent round uses the previous round's increments to update the steering constraints and the penalty for moving away from that plan. HPIPM solves each problem in the native state coordinates with wheel speed and steering constraints.

The return value is the native HPIPM status from the final round. The [C++ interface](cpp_ocp_qcqp/docs/user-guide.md) exposes the corresponding predictions through three accessors.

| Accessor | Contents |
| --- | --- |
| `planner.velocity()` | Next body velocity `[vx, vy, omega]` |
| `planner.controlSequence()` | `K` body velocity increments `[Δvx, Δvy, Δomega]` |
| `planner.state(k)` | State at stage `0..K`. P6 returns `[ex, ey, e_yaw, vx, vy, omega]`. V3 returns `[vx, vy, omega]` |

The Python runner calls the [C interface](cpp_ocp_qcqp/include/rss/pipeline_bridge.h). It creates a planner with `rss_cpp_create_with_tracking_mode`, calls `rss_cpp_solve` for position tracking or `rss_cpp_solve_velocity` for velocity tracking, then releases the planner with `rss_cpp_destroy`.

The status describes solver convergence. Hardware use requires independent verification of the predicted motion and the next actuator command.

## Run the closed-loop simulation

Use Python 3.12 and the same PowerShell session. Seed 0 provides a built-in 100-step scenario. The position task follows a planar Bézier curve with a heading reference.

```powershell
python -m pip install -r requirements.txt
$env:RSS_CPP_BRIDGE_DLL = (Resolve-Path ./cpp_ocp_qcqp/build/release/rss_cpp_bridge.dll).Path

python -m pipeline.main --seed 0 --tracking-mode position --hpipm-mode speed_abs
python -m pipeline.main --seed 0 --tracking-mode position --hpipm-mode robust
```

The default `proposed-2iter-cpp` runs two RSS rounds per step. Choose `--algorithm proposed-3iter-cpp` for three rounds or set a positive count with `--iters`. Each HPIPM mode uses its native parameter defaults. To change the compiled horizon, see [build options](cpp_ocp_qcqp/README.md#build-options). Run `python -m pipeline.main --help` for all options.

### Track a time-varying velocity

Save this example as `velocity.csv`. Each row gives time in seconds and a body-frame velocity. Positive angular velocity rotates the robot counterclockwise.

```csv
time_s,vx_body_mps,vy_body_mps,omega_radps
0.00,0.20,0.00,0.00
0.40,0.60,0.00,0.40
0.80,0.60,0.10,0.40
1.20,0.30,0.00,0.00
```

```powershell
python -m pipeline.main --seed 0 --tracking-mode velocity --velocity-reference velocity.csv --out results/turn
```

Timestamps must increase strictly and cover every prediction window. For `M` control steps and horizon `K`, the last required timestamp is `(M + K - 1) * dt`, or 1.19 s for the default run. The runner interpolates each component linearly. Use `--q-velocity 1,1,1` and `--r-control 0.3,0.3,0.3` to set the diagonal task and increment weights.

## Read the results

The runner prints the output directory. Use `--out` to choose a separate root for each run.

| File | Contents |
| --- | --- |
| `run_config.json` | Scenario, horizon, task and solver configuration |
| `simulation_data.npz` | Reference, executed controls, vehicle motion and stage costs |
| `metrics.json` | Tracking errors, cumulative task cost and timing summaries |
| `step_diagnostics.jsonl` | Per-step records from the Python simulation, including the final HPIPM status |

The Python runner advances the simulated robot and computes tracking errors and actuator statistics from the resulting trajectory.

## Project map

- [Planner](cpp_ocp_qcqp/include/rss/planner.hpp) — task configuration and the RSS loop
- [HPIPM backend](cpp_ocp_qcqp/include/rss/detail/hpipm_backend.hpp) — stage dynamics, costs and constraints
- [C interface](cpp_ocp_qcqp/include/rss/pipeline_bridge.h) and [Python bindings](pipeline/cpp_algorithm.py) — persistent planner access
- [Simulation](pipeline/simulator.py) and [metrics](pipeline/metrics.py) — closed-loop propagation and evaluation
- [Third-party notices](cpp_ocp_qcqp/licenses/README.md) — native libraries and toolchain components

The trajectory tracking formulation follows [*Exploit Agile Mobility of Steerable-Wheeled Mobile Robots: A Fast Motion Planning Approach*](https://www.roboticsproceedings.org/rss22/p188.pdf).
