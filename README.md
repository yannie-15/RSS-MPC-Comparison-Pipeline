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

The example prints the next body velocity, HPIPM status and native state dimensions. For direct integration, see the [C++ interface guide](cpp_ocp_qcqp/docs/user-guide.md).

## Run the closed-loop simulation

Use Python 3.12 and the same PowerShell session. Seed 0 provides a built-in 100-step scenario. The position task follows a planar Bézier curve with a heading reference. The velocity commands below request a forward speed of 0.5 m/s.

```powershell
python -m pip install -r requirements.txt
$env:RSS_CPP_BRIDGE_DLL = (Resolve-Path ./cpp_ocp_qcqp/build/release/rss_cpp_bridge.dll).Path

python -m pipeline.main --seed 0 --tracking-mode position --hpipm-mode speed_abs
python -m pipeline.main --seed 0 --tracking-mode position --hpipm-mode robust
python -m pipeline.main --seed 0 --tracking-mode velocity --velocity-constant 0.5,0,0 --hpipm-mode speed_abs
python -m pipeline.main --seed 0 --tracking-mode velocity --velocity-constant 0.5,0,0 --hpipm-mode robust
```

Use `--algorithm proposed-3iter-cpp` for three RSS rounds. The default is `proposed-2iter-cpp`. Each HPIPM mode uses its native parameter defaults. To change the compiled horizon, see [build options](cpp_ocp_qcqp/README.md#build-options). Run `python -m pipeline.main --help` for all options.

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
| `step_diagnostics.jsonl` | MPC inputs, predicted sequences, numerical availability and solver settings |
| `per_outer.jsonl` | HPIPM status, iteration count and diagnostic values for each RSS round |

The planner returns the requested final round. A finite result can accompany a nonzero HPIPM status. Check numerical availability and solver convergence separately. Wheel speed and steering constraints are part of the optimization model. The simulation reports actuator statistics after the rollout. Hardware integration requires independent validation of the command and actuator limits.

## Project map

- [Planner](cpp_ocp_qcqp/include/rss/planner.hpp) — task configuration and the RSS loop
- [HPIPM backend](cpp_ocp_qcqp/include/rss/detail/hpipm_backend.hpp) — stage dynamics, costs and constraints
- [C interface](cpp_ocp_qcqp/include/rss/pipeline_bridge.h) and [Python bindings](pipeline/cpp_algorithm.py) — persistent planner access
- [Simulation](pipeline/simulator.py) and [metrics](pipeline/metrics.py) — closed-loop propagation and evaluation
- [Third-party notices](cpp_ocp_qcqp/licenses/README.md) — native libraries and toolchain components

The trajectory tracking formulation follows [*Exploit Agile Mobility of Steerable-Wheeled Mobile Robots: A Fast Motion Planning Approach*](https://www.roboticsproceedings.org/rss22/p188.pdf).
