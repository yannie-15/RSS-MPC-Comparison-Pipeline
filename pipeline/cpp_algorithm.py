"""Persistent ``ctypes`` bridge for the C++ RSS proposed controller.

The C ABI is intentionally small and fixed to the paper geometry
(``K=20`` by default and four wheels), with one through three explicitly selected outer
convexification iterations. One
``CppAlgorithmBridge`` queries the DLL horizon before selecting result layouts,
and owns one C++ planner for the lifetime of a
complete closed-loop problem; :mod:`pipeline.simulator` creates and closes it
once per call to ``simulate``.

The planner returns the last requested RSS round. A numerical result is
available even when HPIPM reports nonconvergence. No execution feasibility
checks are performed in this simulation path.

Timing fields are deliberately kept separate:

* ``iterations.solve_time`` is measured inside C++ around each HPIPM solve;
* ``cpp_calculate_time_s`` surrounds the complete ``Planner.calculate`` call
  in C++, including an early exit;
* ``cpp_prepare_time_s`` is its model/initial-state preparation subset;
* ``ffi_call_time_s`` surrounds the exported C function in Python and thus
  also includes the ABI copies; and
* ``data_conversion_time_s`` is Python-side input/output conversion only.

The native library loads when the bridge is instantiated.
"""

from __future__ import annotations

import ctypes
import json
import os
import time
from functools import lru_cache
from pathlib import Path
from typing import Iterable, Optional

import numpy as np

from pipeline.dynamics import rotation_matrix
from pipeline.params import CPP_DEFAULT_HORIZON


HORIZON = CPP_DEFAULT_HORIZON
WHEEL_COUNT = 4
DEFAULT_OUTER_ITERATIONS = 2
MAX_OUTER_ITERATIONS = 3
# Result-array capacity in the stable C ABI. This is deliberately distinct
# from the requested number of outer iterations.
ABI_DIAGNOSTIC_CAPACITY = 3


class _RssCppConfig(ctypes.Structure):
    _fields_ = [
        ('control_period_s', ctypes.c_double),
        ('wheel_positions_m', ctypes.c_double * (WHEEL_COUNT * 2)),
        ('q', ctypes.c_double * 9),
        ('r', ctypes.c_double * 9),
        ('max_wheel_speed_mps', ctypes.c_double),
        ('max_wheel_steering_rate_rad_per_s', ctypes.c_double),
        ('proximal_weight', ctypes.c_double),
        ('solver_tolerance', ctypes.c_double),
        ('solver_max_iterations', ctypes.c_int32),
    ]


class _RssCppIterationDiagnostics(ctypes.Structure):
    _fields_ = [
        ('status', ctypes.c_int32),
        ('iterations', ctypes.c_int32),
        ('max_residual_stationarity', ctypes.c_double),
        ('max_residual_equality', ctypes.c_double),
        ('max_residual_inequality', ctypes.c_double),
        ('max_residual_complementarity', ctypes.c_double),
        ('hpipm_objective', ctypes.c_double),
        ('solve_time_seconds', ctypes.c_double),
        ('solution_finite', ctypes.c_int32),
        ('accepted', ctypes.c_int32),
    ]


@lru_cache(maxsize=None)
def _result_types(horizon):
    """Build layouts only after querying the actual DLL's compile-time horizon."""
    if int(horizon) != horizon or horizon < 1:
        raise ValueError('Native horizon must be a positive integer')
    class Result(ctypes.Structure):
        _fields_ = [
            ('u', ctypes.c_double * (horizon * 3)),
            ('x', ctypes.c_double * ((horizon + 1) * 6)),
            ('diagnostic', _RssCppIterationDiagnostics * ABI_DIAGNOSTIC_CAPACITY),
            ('all_iterations_solved', ctypes.c_int32),
            ('total_calculate_time_seconds', ctypes.c_double),
            ('prepare_time_seconds', ctypes.c_double)]
    class ResultV2(ctypes.Structure):
        _fields_ = [
            ('abi_version', ctypes.c_uint32), ('struct_size', ctypes.c_uint32),
            ('compatibility', Result), ('native_state_dimension', ctypes.c_int32),
            ('raw_velocity_available', ctypes.c_int32),
            ('solver_raw_nu', ctypes.c_double * ((horizon+1)*3)),
            ('reconstructed_pose_world', ctypes.c_double * ((horizon+1)*3))]
    return Result, ResultV2


_RssCppResult, _RssCppResultV2 = _result_types(HORIZON)


def _query_native_horizon(library, requested):
    """Never infer a larger ABI layout from a Python constant or requested K."""
    getter = getattr(library, 'rss_cpp_horizon', None)
    if getter is None:
        raise RuntimeError('Missing rss_cpp_horizon. Build the C++ bridge with CMake.')
    getter.argtypes = []
    getter.restype = ctypes.c_int32
    horizon = int(getter())
    if horizon < 1 or horizon != requested:
        raise RuntimeError(f'C++ DLL horizon K={horizon} differs from requested K={requested}; select a matching build')
    return horizon, 'rss_cpp_horizon'


_DOUBLE_PTR = ctypes.POINTER(ctypes.c_double)


def _candidate_library_paths(repo_root: Path) -> Iterable[Path]:
    """Resolve the selected CMake build or the RSS_CPP_BRIDGE_DLL override."""
    explicit = os.environ.get('RSS_CPP_BRIDGE_DLL')
    if explicit:
        yield Path(explicit).expanduser()
        return

    project = repo_root / 'cpp_ocp_qcqp'
    if os.name == 'nt':
        name = 'rss_cpp_bridge.dll'
    elif sys_platform() == 'darwin':
        name = 'librss_cpp_bridge.dylib'
    else:
        name = 'librss_cpp_bridge.so'

    yield project / 'build' / 'release' / name
    yield project / 'build' / 'current' / name


def sys_platform() -> str:
    """Small indirection that keeps platform probing local and testable."""
    import sys
    return sys.platform


def _resolve_library(repo_root: Path, dll_path: Optional[os.PathLike]) -> Path:
    candidates = ([Path(dll_path).expanduser()] if dll_path is not None
                  else _candidate_library_paths(repo_root))
    checked = []
    for candidate in candidates:
        candidate = candidate.resolve()
        checked.append(str(candidate))
        if candidate.is_file():
            return candidate
    hint = '\n  '.join(checked) if checked else '(no candidates)'
    raise FileNotFoundError(
        'Current C++ controller not found. Build rss_cpp_bridge with CMake '
        '(see cpp_ocp_qcqp/README.md) and set RSS_CPP_BRIDGE_DLL to the '
        'built library. Checked:\n  ' + hint)


def _fill_array(target, values) -> None:
    flat = np.asarray(values, dtype=np.float64).reshape(-1)
    if len(target) != flat.size:
        raise ValueError(f'ABI array size mismatch: {flat.size} != {len(target)}')
    for index, value in enumerate(flat):
        target[index] = float(value)


def _weight_matrix(value, name: str) -> np.ndarray:
    """Accept diagonal triples or explicit symmetric PSD 3x3 matrices."""
    matrix = np.asarray(value, dtype=np.float64)
    if matrix.shape == (3,):
        matrix = np.diag(matrix)
    if matrix.shape != (3, 3) or not np.isfinite(matrix).all():
        raise ValueError(f'{name} must be a finite diagonal triple or 3x3 matrix')
    if not np.allclose(matrix, matrix.T, rtol=0., atol=1e-12):
        raise ValueError(f'{name} must be symmetric')
    if np.linalg.eigvalsh(matrix).min() < -1e-12:
        raise ValueError(f'{name} must be positive semidefinite')
    return matrix


def _native_quality_evaluation_flags(settings: dict) -> dict:
    """Describe native QCQP residual/objective computation without changing it.

    HPIPM's absolute QCQP branch uses the nested QP argument flags and only
    computes QCQP residuals/objective at exit when both flags are enabled.
    Its delta branch computes them during the iteration. Raw getter values
    remain available separately, including initialized zeros when uncomputed.
    """
    nested = settings.get('qp_arg')
    active = nested if isinstance(nested, dict) else settings
    absolute = active.get('abs_form')
    exit_flag, dual_flag = active.get('comp_res_exit'), active.get('comp_dual_sol_eq')
    computed = (None if absolute is None else
        (bool(exit_flag and dual_flag) if absolute else True))
    return dict(
        native_comp_res_exit=bool(settings.get('comp_res_exit')),
        native_comp_dual_sol_eq=bool(settings.get('comp_dual_sol_eq')),
        active_argument_source='qp_arg' if isinstance(nested, dict) else 'qcqp_arg',
        active_abs_form=None if absolute is None else bool(absolute),
        active_comp_res_exit=None if exit_flag is None else bool(exit_flag),
        active_comp_dual_sol_eq=None if dual_flag is None else bool(dual_flag),
        native_full_qcqp_residual_computed=computed,
        native_objective_computed=computed,
        independently_recomputed_kkt=False,
        raw_uncomputed_value_policy='retain raw getter; normalized value is null')


def _executed_body_velocity(initial_velocity: np.ndarray,
                            u: np.ndarray) -> np.ndarray:
    """Return the paper identity ``nu_1 = nu_0 + u_1`` in ABI precision."""
    velocity = np.asarray(initial_velocity, dtype=np.float64).reshape(3)
    controls = np.asarray(u, dtype=np.float64)
    if controls.ndim != 2 or controls.shape[0] != 3 or controls.shape[1] < 1:
        raise ValueError('Control sequence must have shape (3,K), K>=1')
    return np.add(velocity, controls[:, 0], dtype=np.float64)


class CppAlgorithmBridge:
    """Own one persistent C++ planner for one complete simulation problem."""

    def __init__(self, trajectory, params, verbose: bool = True,
                 repo_root=None, dll_path=None):
        if int(params.K) != params.K or int(params.K) < 1:
            raise ValueError('C++ prediction horizon must be a positive integer')
        if int(params.vehicle.num_wheels) != WHEEL_COUNT:
            raise ValueError(
                f'C++ bridge is fixed to {WHEEL_COUNT} wheels; received '
                f'{params.vehicle.num_wheels}')
        self.outer_iterations = int(params.max_iter)
        if not 1 <= self.outer_iterations <= MAX_OUTER_ITERATIONS:
            raise ValueError(
                'C++ proposed supports one through three outer iterations; '
                f'received --iters {params.max_iter}')

        rho_values = (list(params.rho_schedule)
                      if getattr(params, 'rho_schedule', None)
                      else [float(params.weights.rho)])
        if any(not np.isclose(value, rho_values[0], rtol=0.0, atol=0.0)
               for value in rho_values[1:]):
            raise ValueError(
                'C++ bridge ABI accepts one fixed proximal weight; a varying '
                '--rho schedule is only supported by proposed-3iter-python')

        self.verbose = bool(verbose)
        self.closed = False
        self._handle = None
        self._dll_directory = None
        self.solver_mode = str(params.solver.mode).lower()
        if self.solver_mode not in ('robust', 'speed_abs', 'speed', 'balance'):
            raise ValueError(f'Unsupported C++ HPIPM mode: {params.solver.mode}')
        # The C++ backend uses the selected HPIPM mode's complete defaults.
        # Legacy shared SolverSettings fields are not passed as overrides.
        self.requested_solver_settings = {
            'mode': self.solver_mode,
            'parameter_policy': 'hpipm_mode_defaults',
        }
        self.effective_solver_settings = {}
        self.tracking_mode = str(getattr(params, 'tracking_mode', 'position')).lower()
        if self.tracking_mode not in ('position', 'velocity'):
            raise ValueError('tracking_mode must be position or velocity')
        self.velocity_tracking = self.tracking_mode == 'velocity'
        self.native_dimensions = None
        self._params = params
        self.q_velocity = _weight_matrix(
            getattr(params.weights, 'q_velocity', (1., 1., 1.)), 'Q_v')
        configured_r = getattr(params.weights, 'r_control', None)
        self.r_control = _weight_matrix(
            configured_r if configured_r is not None else
            (float(params.weights.w_control),) * 3, 'R')
        repo_root = (Path(repo_root).resolve() if repo_root else
                     Path(__file__).resolve().parent.parent)
        self.dll_path = _resolve_library(repo_root, dll_path)

        if os.name == 'nt' and hasattr(os, 'add_dll_directory'):
            self._dll_directory = os.add_dll_directory(
                str(self.dll_path.parent))
        self._library = ctypes.CDLL(str(self.dll_path))
        self.horizon, self.native_horizon_source = _query_native_horizon(
            self._library, int(params.K))
        self._result_type, self._result_v2_type = _result_types(self.horizon)
        self.native_abi_info = None
        abi_getter = getattr(self._library, 'rss_cpp_abi_info_json', None)
        if abi_getter is not None:
            abi_getter.argtypes = []
            abi_getter.restype = ctypes.c_char_p
            self.native_abi_info = json.loads(abi_getter().decode('utf-8'))
        if ((self.native_abi_info or {}).get('execution_policy') != 'last_round' or
                self.native_abi_info.get('execution_checks_performed') is not False):
            raise RuntimeError('Selected DLL lacks the final-round policy. Rebuild rss_cpp_bridge.')
        wheel_getter = getattr(self._library, 'rss_cpp_wheel_count', None)
        if wheel_getter is not None:
            wheel_getter.argtypes = []
            wheel_getter.restype = ctypes.c_int32
            if int(wheel_getter()) != WHEEL_COUNT:
                raise RuntimeError('C++ DLL wheel count differs from the Python ABI')
        self._bind_functions()
        self._validate_abi_sizes()

        config = _RssCppConfig()
        config.control_period_s = float(params.dt)
        _fill_array(config.wheel_positions_m, params.vehicle.wheel_pos)
        _fill_array(config.q, np.diag([
            params.weights.w_pos,
            params.weights.w_pos,
            params.weights.w_psi,
        ]))
        _fill_array(config.r, self.r_control)
        config.max_wheel_speed_mps = float(params.vehicle.vimax)
        config.max_wheel_steering_rate_rad_per_s = float(
            params.vehicle.phidotmax)
        config.proximal_weight = float(rho_values[0])
        # Reserved ABI slots, never used as HPIPM parameter values.
        config.solver_tolerance = 0.0
        config.solver_max_iterations = 0
        if self.tracking_mode == 'velocity':
            native_q_velocity = (ctypes.c_double * 9)()
            _fill_array(native_q_velocity, self.q_velocity)
            if self._create_v2 is None or self._solve_velocity_v2 is None or self._dimensions_getter is None:
                self.close()
                raise RuntimeError('Loaded C++ bridge lacks three-state velocity v2 APIs; rebuild rss_cpp_bridge')
            self._handle = self._create_v2(ctypes.byref(config), self.outer_iterations,
                self.solver_mode.encode('ascii'), b'velocity', None, native_q_velocity)
        else:
            self._handle = self._create_with_hpipm_mode(
                ctypes.byref(config), self.outer_iterations,
                self.solver_mode.encode('ascii'))
        if not self._handle:
            error = self._last_error()
            self.close()
            raise RuntimeError(f'rss_cpp_create failed: {error}')
        settings = self._settings_getter(self._handle)
        if not settings:
            error = self._last_error()
            self.close()
            raise RuntimeError(f'Cannot read actual native HPIPM settings: {error}')
        self.effective_solver_settings = json.loads(settings.decode('utf-8'))
        if self._dimensions_getter is not None:
            raw_dimensions = self._dimensions_getter(self._handle)
            if not raw_dimensions:
                raise RuntimeError('Native dimension query failed: '+self._last_error())
            self.native_dimensions = json.loads(raw_dimensions.decode('utf-8'))
            expected = 3 if self.velocity_tracking else 6
            if (len(self.native_dimensions['stages']) != self.horizon+1 or
                    any(stage['nx'] != expected for stage in self.native_dimensions['stages'])):
                raise RuntimeError('Live HPIPM dimensions do not match requested formulation')
        if self.effective_solver_settings.get('mode') != self.solver_mode:
            self.close()
            raise RuntimeError('Native HPIPM mode differs from the requested mode')
        self.effective_solver_settings.update({
            'parameter_policy': 'hpipm_mode_defaults',
            'settings_source': 'rss_cpp_hpipm_settings_json',
            'precision': 'float64-hpipm/float64-abi',
            'profile': f'cpp-{self.solver_mode}-native-defaults',
        })
        if self.verbose:
            print(f'[cpp_ctypes] persistent Planner<{self.horizon},4> ready: '
                  f'{self.dll_path} (outer_iterations={self.outer_iterations})')

    def _bind_functions(self) -> None:
        library = self._library
        library.rss_cpp_config_size.argtypes = []
        library.rss_cpp_config_size.restype = ctypes.c_size_t
        library.rss_cpp_result_size.argtypes = []
        library.rss_cpp_result_size.restype = ctypes.c_size_t
        try:
            self._create_with_hpipm_mode = library.rss_cpp_create_with_hpipm_mode
            self._settings_getter = library.rss_cpp_hpipm_settings_json
        except AttributeError as error:
            self.close()
            raise RuntimeError(
                'Loaded C++ bridge lacks native-default HPIPM mode/settings APIs; '
                'rebuild rss_cpp_bridge before running this Python bridge.') from error
        self._create_with_hpipm_mode.argtypes = [
            ctypes.POINTER(_RssCppConfig), ctypes.c_int32, ctypes.c_char_p]
        self._create_with_hpipm_mode.restype = ctypes.c_void_p
        self._create_with_tracking_mode = getattr(
            library, 'rss_cpp_create_with_tracking_mode', None)
        if self._create_with_tracking_mode is not None:
            self._create_with_tracking_mode.argtypes = [
                ctypes.POINTER(_RssCppConfig), ctypes.c_int32,
                ctypes.c_char_p, ctypes.c_char_p, _DOUBLE_PTR]
            self._create_with_tracking_mode.restype = ctypes.c_void_p
        self._create_v2 = getattr(library, 'rss_cpp_create_v2', None)
        self._solve_velocity_v2 = getattr(library, 'rss_cpp_solve_velocity_v2', None)
        self._dimensions_getter = getattr(library, 'rss_cpp_dimensions_json', None)
        if self._create_v2 is not None:
            self._create_v2.argtypes = [ctypes.POINTER(_RssCppConfig), ctypes.c_int32,
                ctypes.c_char_p, ctypes.c_char_p, ctypes.c_char_p, _DOUBLE_PTR]
            self._create_v2.restype = ctypes.c_void_p
        if self._solve_velocity_v2 is not None:
            self._solve_velocity_v2.argtypes = [ctypes.c_void_p, _DOUBLE_PTR, _DOUBLE_PTR,
                _DOUBLE_PTR, ctypes.POINTER(self._result_v2_type)]
            self._solve_velocity_v2.restype = ctypes.c_int32
            library.rss_cpp_result_v2_size.restype = ctypes.c_size_t
            if int(library.rss_cpp_result_v2_size()) != ctypes.sizeof(self._result_v2_type):
                raise RuntimeError('v2 C ABI result size mismatch')
        if self._dimensions_getter is not None:
            self._dimensions_getter.argtypes = [ctypes.c_void_p]
            self._dimensions_getter.restype = ctypes.c_char_p
        self._settings_getter.argtypes = [ctypes.c_void_p]
        self._settings_getter.restype = ctypes.c_char_p
        library.rss_cpp_destroy.argtypes = [ctypes.c_void_p]
        library.rss_cpp_destroy.restype = None
        library.rss_cpp_solve.argtypes = [
            ctypes.c_void_p, _DOUBLE_PTR, _DOUBLE_PTR, _DOUBLE_PTR,
            ctypes.POINTER(self._result_type),
        ]
        library.rss_cpp_solve.restype = ctypes.c_int32
        self._solve_velocity = getattr(library, 'rss_cpp_solve_velocity', None)
        if self._solve_velocity is not None:
            self._solve_velocity.argtypes = library.rss_cpp_solve.argtypes
            self._solve_velocity.restype = ctypes.c_int32
        library.rss_cpp_last_error.argtypes = []
        library.rss_cpp_last_error.restype = ctypes.c_char_p
        try:
            self._execution_getter = library.rss_cpp_execution_info_json
        except AttributeError as error:
            self.close()
            raise RuntimeError('Loaded C++ bridge lacks execution metadata. Rebuild rss_cpp_bridge.') from error
        self._execution_getter.argtypes = [ctypes.c_void_p]
        self._execution_getter.restype = ctypes.c_char_p

    def _validate_abi_sizes(self) -> None:
        native_config = int(self._library.rss_cpp_config_size())
        native_result = int(self._library.rss_cpp_result_size())
        python_config = ctypes.sizeof(_RssCppConfig)
        python_result = ctypes.sizeof(self._result_type)
        if (native_config, native_result) != (python_config, python_result):
            raise RuntimeError(
                'C++ bridge ABI size mismatch (stale DLL/header?): '
                f'native config/result={native_config}/{native_result}, '
                f'ctypes={python_config}/{python_result}')

    def _last_error(self) -> str:
        raw = self._library.rss_cpp_last_error()
        return (raw.decode('utf-8', errors='replace') if raw else
                'no native error text')

    def control(self, path, k, last_body_velocity, state, params=None,
                verbose: bool = True):
        """Run position tracking using world-frame pose reference (3,N)."""
        if self.tracking_mode != 'position':
            raise ValueError('Velocity tracking requires control_velocity with explicit body-velocity data')
        return self._control_reference(path, k, last_body_velocity, state, params, verbose)

    def control_velocity(self, reference_body_velocity, k, last_body_velocity,
                         state, params=None, verbose: bool = True):
        """Run velocity tracking using body reference (3,N), [m/s,m/s,rad/s].

        k is one-based: reference column k-1 is current time; the first
        predicted velocity is compared with column k, one period later.
        """
        if self.tracking_mode != 'velocity':
            raise ValueError('control_velocity requires a velocity-tracking handle')
        return self._control_reference(reference_body_velocity, k,
            last_body_velocity, state, params, verbose)

    def calculate_velocity(self, state, velocity_ref, last_velocity, params=None):
        """Solve one explicit (3,K+1) body-reference window, times t0..tK."""
        if np.asarray(velocity_ref).shape != (3, self.horizon+1):
            raise ValueError('velocity_ref must have shape (3,K+1)')
        return self.control_velocity(velocity_ref, 1, last_velocity, state,
            self._params if params is None else params, verbose=False)

    def _control_reference(self, reference_data, k, last_body_velocity, state,
                           params=None, verbose: bool = True):
        if self.closed or not self._handle:
            raise RuntimeError('C++ planner bridge is closed')
        if params is None:
            raise ValueError('C++ controller requires AlgorithmParams')
        if int(params.K) != self.horizon:
            raise ValueError('Call parameters have a different horizon from the live C++ handle')

        conversion_start = time.perf_counter()
        path_array = np.asarray(reference_data, dtype=np.float64)
        if path_array.ndim != 2 or path_array.shape[0] != 3 or path_array.shape[1] == 0:
            raise ValueError(f'{self.tracking_mode} reference must have shape (3,N); got {path_array.shape}')
        if int(k) < 1:
            raise ValueError('k must be one-based and positive')
        if self.tracking_mode == 'velocity' and path_array.shape[1] < int(k) + self.horizon:
            raise ValueError('Velocity reference must supply current time plus the complete K-step prediction tail')
        indices = np.minimum(
            np.arange(int(k) - 1, int(k) - 1 + self.horizon + 1),
            path_array.shape[1] - 1)
        reference = np.ascontiguousarray(
            path_array[:, indices].T, dtype=np.float64)
        current = np.ascontiguousarray(state, dtype=np.float64).reshape(3)
        initial_velocity = np.ascontiguousarray(
            last_body_velocity, dtype=np.float64).reshape(3)
        input_conversion_time = time.perf_counter() - conversion_start

        native_result_v2 = None
        if self.velocity_tracking:
            native_result_v2 = self._result_v2_type()
            native_result_v2.abi_version = 2
            native_result_v2.struct_size = ctypes.sizeof(self._result_v2_type)
            native_result = native_result_v2.compatibility
        else:
            native_result = self._result_type()
        ffi_start = time.perf_counter()
        solve_function = (self._solve_velocity_v2 if self.velocity_tracking
                          else self._library.rss_cpp_solve)
        return_code = int(solve_function(
            self._handle,
            current.ctypes.data_as(_DOUBLE_PTR),
            reference.ctypes.data_as(_DOUBLE_PTR),
            initial_velocity.ctypes.data_as(_DOUBLE_PTR),
            ctypes.byref(native_result_v2 if native_result_v2 is not None else native_result)))
        ffi_call_time = time.perf_counter() - ffi_start
        if return_code < 0:
            raise RuntimeError(
                f'C++ {self.tracking_mode} solve failed ({return_code}): {self._last_error()}')

        native_execution = json.loads(self._execution_getter(self._handle).decode('utf-8'))

        output_conversion_start = time.perf_counter()
        u = np.ctypeslib.as_array(native_result.u).astype(
            np.float64, copy=True).reshape(self.horizon, 3).T
        x = np.ctypeslib.as_array(native_result.x).astype(
            np.float64, copy=True).reshape(self.horizon + 1, 6)
        output_conversion_time = time.perf_counter() - output_conversion_start
        postprocess_start = time.perf_counter()
        # Algorithm 1 executes nu_1 = nu_0 + u_1. Reconstruct it from the
        # double-precision ABI inputs/results so execution follows that paper
        # identity without an independent state-output quantization path.
        returned_state_body_velocity = x[1, 3:6].copy()
        body_velocity = _executed_body_velocity(initial_velocity, u)
        world_velocity = rotation_matrix(float(current[2])) @ body_velocity

        executed_diagnostics = [
            (outer, item) for outer, item in enumerate(
                list(native_result.diagnostic)[:self.outer_iterations], start=1)
            if int(item.status) != -1]
        native_outer_indices = [outer for outer, _ in executed_diagnostics]
        native_iterations = [item for _, item in executed_diagnostics]
        actual_outer_iterations = len(native_iterations)
        # Each executed RSS round makes one HPIPM call.
        actual_solver_attempt_count = actual_outer_iterations
        statuses = [int(item.status) for item in native_iterations]
        accepted = [bool(item.accepted) for item in native_iterations]
        solutions_finite = [bool(item.solution_finite)
                            for item in native_iterations]
        solve_times = [float(item.solve_time_seconds)
                       for item in native_iterations]
        def quality_diagnostic(value):
            if value is None:
                return None
            value = float(value)
            return value if np.isfinite(value) else None

        raw_objectives = [quality_diagnostic(item.hpipm_objective)
                      for item in native_iterations]
        hpipm_iterations = [int(item.iterations)
                            for item in native_iterations]
        raw_residual_stationarity = [quality_diagnostic(item.max_residual_stationarity)
                                 for item in native_iterations]
        raw_residual_equality = [quality_diagnostic(item.max_residual_equality)
                             for item in native_iterations]
        raw_residual_inequality = [quality_diagnostic(item.max_residual_inequality)
                               for item in native_iterations]
        raw_residual_complementarity = [
            quality_diagnostic(item.max_residual_complementarity)
            for item in native_iterations]
        evaluation_flags = _native_quality_evaluation_flags(self.effective_solver_settings)
        quality_computed = evaluation_flags['native_full_qcqp_residual_computed'] is True
        objectives = raw_objectives if quality_computed else [None] * actual_outer_iterations
        residual_stationarity = raw_residual_stationarity if quality_computed else [None] * actual_outer_iterations
        residual_equality = raw_residual_equality if quality_computed else [None] * actual_outer_iterations
        residual_inequality = raw_residual_inequality if quality_computed else [None] * actual_outer_iterations
        residual_complementarity = raw_residual_complementarity if quality_computed else [None] * actual_outer_iterations

        q_matrix = np.diag([
            params.weights.w_pos,
            params.weights.w_pos,
            params.weights.w_psi,
        ])
        r_matrix = self.r_control
        task_errors = (x[1:, 3:] - reference[1:] if self.tracking_mode == 'velocity'
                       else x[1:, 0:3])
        if self.tracking_mode == 'velocity':
            q_matrix = self.q_velocity
        # Availability means the requested final round supplied a numerical
        # command. HPIPM status and trajectory quality are recorded separately.
        output_usable = bool(
            native_execution['usable'] and native_execution['kind'] in (1, 2)
            and native_execution['outer'] == self.outer_iterations
            and actual_outer_iterations == self.outer_iterations
            and np.isfinite(u).all() and np.isfinite(body_velocity).all()
            and np.isfinite(world_velocity).all())
        approximate_output = output_usable and statuses[-1] != 0
        incumbent_type = ('none' if not output_usable else
                          'approximate' if approximate_output else 'strict')
        true_costs = [None] * actual_outer_iterations
        final_true_cost = first_stage_task_cost = None
        if output_usable:
            with np.errstate(over='ignore', invalid='ignore'):
                final_true_cost = quality_diagnostic(sum(
                    error @ q_matrix @ error for error in task_errors) + sum(
                        control @ r_matrix @ control for control in u.T))
                first_stage_task_cost = quality_diagnostic(
                    task_errors[0] @ q_matrix @ task_errors[0] + u[:, 0] @ r_matrix @ u[:, 0])
            true_costs[-1] = final_true_cost
        else:
            # The ABI may clear its output buffers on failure. Do not let
            # those placeholders become a zero-increment control or prediction.
            u.fill(np.nan)
            x.fill(np.nan)
            body_velocity.fill(np.nan)
            world_velocity.fill(np.nan)

        data_conversion_time = input_conversion_time + output_conversion_time
        python_postprocess_time = time.perf_counter() - postprocess_start
        all_outer_solved = bool(native_result.all_iterations_solved)
        cpp_calculate_time = float(native_result.total_calculate_time_seconds)
        ctypes_minus_cpp = float(ffi_call_time - cpp_calculate_time)
        diagnostics = {
            'backend': 'cpp-ctypes',
            'dll_path': str(self.dll_path),
            'step': int(k),
            'max_iter': self.outer_iterations,
            'outer_iterations_requested': self.outer_iterations,
            'actual_outer_iterations': actual_outer_iterations,
            'abi_diagnostic_capacity': ABI_DIAGNOSTIC_CAPACITY,
            'prediction_horizon': self.horizon,
            'native_horizon_source': self.native_horizon_source,
            'native_abi_info': self.native_abi_info,
            'input_current_pose': current.astype(float).tolist(),
            'input_reference': reference.astype(float).tolist(),
            'tracking_mode': self.tracking_mode,
            'schema_version': 2 if self.velocity_tracking else 1,
            'state_model': 'body_velocity3' if self.velocity_tracking else 'pose_error_velocity6',
            'native_dimensions': self.native_dimensions,
            'native_state_dimension': (self.native_dimensions or {}).get('native_state_dimension'),
            'compatibility_state_dimension': 6,
            'input_reference_kind': ('body_velocity' if self.tracking_mode == 'velocity'
                                     else 'world_pose'),
            'reference_timestamps_s': ((np.arange(self.horizon+1) + int(k)-1)
                                        * float(params.dt)).tolist(),
            'prediction_state_kind': ('world_pose_and_body_velocity'
                if self.tracking_mode == 'velocity' else 'world_pose_error_and_body_velocity'),
            'input_body_velocity': initial_velocity.astype(float).tolist(),
            'returned_u': u.tolist() if output_usable else None,
            'returned_x': x.tolist() if output_usable else None,
            'returned_state_body_velocity': returned_state_body_velocity.tolist() if output_usable else None,
            'executed_body_velocity': body_velocity.tolist() if output_usable else None,
            'iterations': {
                'outer': native_outer_indices,
                'status': [
                    'SUCCESS' if status == 0 else
                    (f'NotConverged({status})' if status in (1, 2) else f'SolverStatus({status})')
                    for status in statuses
                ],
                'hpipm_status': statuses,
                'hpipm_iters': hpipm_iterations,
                'optval': objectives,
                'raw_optval': raw_objectives,
                'objective_computed': [evaluation_flags['native_objective_computed']] * actual_outer_iterations,
                'residuals_computed': [evaluation_flags['native_full_qcqp_residual_computed']] * actual_outer_iterations,
                'true_cost': true_costs,
                'solve_time': solve_times,
                'solver_name': (
                    ['HPIPM-OCPQCQP-C++'] * actual_outer_iterations),
                'residual_stationarity': residual_stationarity,
                'residual_equality': residual_equality,
                'residual_inequality': residual_inequality,
                'residual_complementarity': residual_complementarity,
                'raw_residual_stationarity': raw_residual_stationarity,
                'raw_residual_equality': raw_residual_equality,
                'raw_residual_inequality': raw_residual_inequality,
                'raw_residual_complementarity': raw_residual_complementarity,
                'solution_finite': solutions_finite,
                'accepted': accepted,
                'rho': ([float(params.weights.rho)] *
                        actual_outer_iterations),
            },
            'solver_call_count': actual_solver_attempt_count,
            'optimization_solve_count': actual_solver_attempt_count,
            'actual_solver_attempt_count': actual_solver_attempt_count,
            'rss_subproblem_count': actual_outer_iterations,
            'total_solve_time': float(sum(
                value for value in solve_times if np.isfinite(value))),
            'cpp_calculate_time_s': float(
                native_result.total_calculate_time_seconds),
            'cpp_total_time_s': cpp_calculate_time,
            # Unified paper-facing timing metric.  The C++ timer surrounds
            # Planner.calculate in native code and therefore includes model
            # preparation plus all executed HPIPM/SCP refinements, while
            # excluding ctypes/Python conversion and post-processing.
            'algorithm_step_time_s': cpp_calculate_time,
            'algorithm_time_scope': (
                'C++ native Planner.calculate: input arrays ready to native '
                'control/state result ready; excludes ctypes/Python/FFI/I/O'),
            'algorithm_time_source': (
                'std::chrono around Planner.calculate in pipeline_bridge.cpp'),
            'cpp_prepare_time_s': float(native_result.prepare_time_seconds),
            'ffi_call_time_s': float(ffi_call_time),
            'ctypes_call_time_s': float(ffi_call_time),
            'ctypes_minus_cpp_time_s': ctypes_minus_cpp,
            'call_and_conversion_overhead_estimate_s': float(
                ctypes_minus_cpp + data_conversion_time),
            'data_conversion_time_s': float(data_conversion_time),
            'python_postprocess_time_s': float(python_postprocess_time),
            'requested_solver_settings': self.requested_solver_settings.copy(),
            'effective_solver_settings': self.effective_solver_settings.copy(),
            'all_outer_solved': all_outer_solved,
            'native_all_iterations_solved': all_outer_solved,
            'execution_policy': native_execution['execution_policy'],
            'execution_checks_performed': native_execution['execution_checks_performed'],
            'independent_execution_check': None,
            'selected_solver_status': statuses[-1] if output_usable else None,
            'selected_optimized_solver_success': output_usable and statuses[-1] == 0,
            'residual_evaluation_flags': evaluation_flags,
            'final_true_cost': final_true_cost,
            'task_cost_horizon': final_true_cost,
            'task_cost_first_stage': first_stage_task_cost,
            'task_cost_includes_reference_constant': True,
            'task_cost_excludes_anchor_regularization': True,
            'selected_anchor_regularization': native_execution.get(
                'selected_anchor_regularization') if output_usable else None,
            'hpipm_objective_convention': ('Native HPIPM objective of the translated '
                'subproblem. Reference and proximal constants are omitted. '
                'See iterations.translation_objective_offset.'),
            'incumbent_type': incumbent_type,
            'has_strict_incumbent': incumbent_type == 'strict',
            'step_approximate': approximate_output,
            'step_failed': not output_usable,
            'failure_reason': ('' if output_usable else
                'No numerical output from the requested final RSS round'),
            'native_execution': native_execution,
        }
        objective_rows = {int(row['outer']): row for row in
            native_execution.get('iterations_objective', [])}
        for field in ('task_cost', 'proximal_cost', 'reference_objective_constant',
                      'proximal_objective_constant', 'translation_objective_offset'):
            diagnostics['iterations'][field] = [quality_diagnostic(
                objective_rows.get(outer, {}).get(field)) for outer in native_outer_indices]
        if self.tracking_mode == 'velocity':
            diagnostics.update(
                input_reference_body_velocity=reference.tolist(),
                predicted_body_velocity_error=task_errors.tolist() if output_usable else None,
                velocity_component_units=['m/s', 'm/s', 'rad/s'],
                q_velocity=self.q_velocity.tolist(), r_control=self.r_control.tolist())
        if self.velocity_tracking:
            diagnostics.update(
                solver_raw_nu=native_execution.get('raw_nu'),
                solver_raw_nu_available=bool(native_execution.get('raw_velocity_available')),
                reconstructed_pose_world=x[:, :3].tolist() if output_usable else None,
                prediction_state_kind='compatibility_world_pose_reconstructed_and_body_velocity',
                raw_prediction_state_kind='native_body_velocity_only',
                pose_reconstruction_scope='native controller before complete calculate timer ends; never a solver pose state')
        if verbose and (int(k) == 1 or int(k) % 25 == 0):
            print(
                f'[cpp step={k}] hpipm={solve_times}, '
                f'calculate={native_result.total_calculate_time_seconds:.6f}s, '
                f'ffi={ffi_call_time:.6f}s, statuses={statuses}')
        return u, world_velocity, body_velocity, diagnostics

    def close(self) -> None:
        """Destroy the native planner (idempotent)."""
        if getattr(self, '_handle', None):
            self._library.rss_cpp_destroy(self._handle)
            self._handle = None
        if getattr(self, '_dll_directory', None) is not None:
            self._dll_directory.close()
            self._dll_directory = None
        self.closed = True

    def __enter__(self):
        return self

    def __exit__(self, exc_type, exc_value, traceback):
        self.close()
        return False

    def __del__(self):
        try:
            self.close()
        except Exception:
            pass

