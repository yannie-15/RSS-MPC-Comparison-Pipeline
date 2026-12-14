# C++ RSS OCP QCQP: Position 6D / Velocity 3D

This branch contains the current C++ controller, C ABI bridge and a C++ only
Python runner. The default prediction horizon is **K=20**. Position tracking uses
the existing six state formulation; velocity tracking uses only the three body
velocity states `[vx, vy, omega]` in the optimization. Both use velocity increments
as controls and share the physical constraint and execution acceptance rules.

HPIPM defaults to **SPEED_ABS**. ROBUST remains explicitly selectable. Each mode
uses its native parameter defaults; no AVX2 is enabled. Native solve status,
candidate acceptance, anchor eligibility and independently checked fallback
remain distinct. See [project rules](AGENTS.md) and the
[controller guide](cpp_ocp_qcqp/docs/user-guide.md).

## Build

Windows x64, Python 3.12+, CMake, MinGW UCRT64 GCC and Ninja are required.
Add `C:/msys64/ucrt64/bin` and Ninja to PATH, or pass `--cxx` / `--ninja`.
The matched generic HPIPM/BLASFEO dependency package is included with source,
patches, provenance and third party license notices.

```powershell
python -m pip install -r requirements.txt
python cpp_ocp_qcqp/scripts/build_current.py
python cpp_ocp_qcqp/scripts/verify_current.py
```

The build runs the controller's native checks and installs the verified bridge
under `cpp_ocp_qcqp/build/current/`. Generated binaries and local build manifests
are not source files in this branch.

## Run

The built in seed 0 example requires no external scenario files. Run commands
from the repository root:

```powershell
python -m pipeline.main --seed 0 --algorithm proposed-2iter-cpp --K 20 --tracking-mode position --hpipm-mode speed_abs
python -m pipeline.main --seed 0 --algorithm proposed-2iter-cpp --K 20 --tracking-mode velocity --hpipm-mode speed_abs
python -m pipeline.main --seed 0 --algorithm proposed-2iter-cpp --K 20 --tracking-mode position --hpipm-mode robust
python -m pipeline.main --seed 0 --algorithm proposed-2iter-cpp --K 20 --tracking-mode velocity --hpipm-mode robust
```

The optional `proposed-3iter-cpp` entry selects three RSS outer iterations; it is
independent of task selection. Position is the default task. The velocity task
contains no position or heading penalty. Its default Qv is diag(1,1,1) for
functional reproducibility, not a claim of optimized tuning. The existing R is
retained. Task costs are accumulated once per executed stage; horizon objectives,
RSS regularization and the HPIPM objective without constants are separate fields.

Velocity references are known body frame data: vx/vy in m/s, omega in rad/s.
Constant references and timestamped CSV sequences are supported; see
`python -m pipeline.main --help` and the controller guide for exact arguments.
Reference trajectory derivatives are transformed using the reference heading,
not the robot's measured heading. Velocity tracking alone does not correct a
position offset; position and velocity tasks need not trace the same path.

Outputs are written locally under `results/` and are ignored by Git. This source
branch excludes the research test directory, scenario collection, historical
experiments, result tables and plots. The small `cpp_ocp_qcqp/tests/` directory
contains the native checks required by the supported build entry.

Finite precision simulation checks do not establish a hardware safety guarantee.
