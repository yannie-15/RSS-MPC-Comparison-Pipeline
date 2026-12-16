"""Persistent C++ RSS planner for one simulation.

The bridge reads the final RSS round only. HPIPM status is reported separately
from the availability of a numerical result. No physical checks run here.
"""

from __future__ import annotations

import ctypes
import json
import os
import sys
from functools import lru_cache
from pathlib import Path
from typing import Iterable, Optional

import numpy as np

from pipeline.dynamics import rotation_matrix


WHEEL_COUNT = 4
_FLOAT_PTR = ctypes.POINTER(ctypes.c_float)


class _RssCppConfig(ctypes.Structure):
    _fields_ = [
        ('control_period_s', ctypes.c_float),
        ('wheel_positions_m', ctypes.c_float * (WHEEL_COUNT * 2)),
        ('q', ctypes.c_float * 9),
        ('r', ctypes.c_float * 9),
        ('max_wheel_speed_mps', ctypes.c_float),
        ('max_wheel_steering_rate_rad_per_s', ctypes.c_float),
        ('proximal_weight', ctypes.c_float),
    ]


@lru_cache(maxsize=None)
def _result_type(horizon):
    class Result(ctypes.Structure):
        _fields_ = [
            ('u', ctypes.c_float * (horizon * 3)),
            ('x', ctypes.c_float * ((horizon + 1) * 6)),
            ('status', ctypes.c_int32),
            ('total_calculate_time_seconds', ctypes.c_float),
            ('rounds_completed', ctypes.c_int32),
        ]
    return Result


def _candidate_library_paths(repo_root: Path) -> Iterable[Path]:
    """Resolve the selected CMake build or the RSS_CPP_BRIDGE_DLL override."""
    explicit = os.environ.get('RSS_CPP_BRIDGE_DLL')
    if explicit:
        yield Path(explicit).expanduser()
        return

    project = repo_root / 'cpp_ocp_qcqp'
    if os.name == 'nt':
        name = 'rss_cpp_bridge.dll'
    elif sys.platform == 'darwin':
        name = 'librss_cpp_bridge.dylib'
    else:
        name = 'librss_cpp_bridge.so'

    yield project / 'build' / 'single' / name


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
    flat = np.asarray(values, dtype=np.float32).reshape(-1)
    if len(target) != flat.size:
        raise ValueError(f'ABI array size mismatch: {flat.size} != {len(target)}')
    for index, value in enumerate(flat):
        target[index] = float(value)


def _weight_matrix(value):
    matrix = np.asarray(value, dtype=np.float32)
    if matrix.shape == (3,):
        return np.diag(matrix)
    if matrix.shape != (3, 3):
        raise ValueError('Expected three diagonal weights or a 3x3 matrix')
    return matrix


class CppAlgorithmBridge:
    """Own one native planner and its fixed-horizon result layout."""

    def __init__(self, trajectory, params, verbose: bool = True,
                 repo_root=None, dll_path=None):
        self._handle = self._dll_directory = None
        self._params = params
        self.horizon = int(params.K)
        self.outer_iterations = int(params.max_iter)
        if self.horizon < 1 or self.horizon != params.K:
            raise ValueError('C++ prediction horizon must be a positive integer')
        if params.vehicle.num_wheels != WHEEL_COUNT:
            raise ValueError(f'C++ bridge requires {WHEEL_COUNT} wheels')
        if self.outer_iterations != params.max_iter or not 1 <= self.outer_iterations <= 2**31 - 1:
            raise ValueError('C++ outer iterations must be a positive int32')
        self.tracking_mode = str(getattr(params, 'tracking_mode', 'position')).lower()
        if self.tracking_mode not in ('position', 'velocity'):
            raise ValueError('tracking_mode must be position or velocity')
        self.velocity_tracking = self.tracking_mode == 'velocity'
        self.nx = 3 if self.velocity_tracking else 6

        rho = getattr(params, 'rho_schedule', None) or [params.weights.rho]
        if any(value != rho[0] for value in rho[1:]):
            raise ValueError('C++ bridge accepts one fixed proximal weight')
        config = _RssCppConfig()
        config.control_period_s = params.dt
        _fill_array(config.wheel_positions_m, params.vehicle.wheel_pos)
        weights = params.weights
        _fill_array(config.q, np.diag([weights.w_pos, weights.w_pos, weights.w_psi]))
        r = getattr(weights, 'r_control', None)
        _fill_array(config.r, _weight_matrix(r if r is not None else (weights.w_control,) * 3))
        config.max_wheel_speed_mps = params.vehicle.vimax
        config.max_wheel_steering_rate_rad_per_s = params.vehicle.phidotmax
        config.proximal_weight = rho[0]
        velocity_q = None
        if self.velocity_tracking:
            velocity_q = (ctypes.c_float * 9)()
            _fill_array(velocity_q, _weight_matrix(getattr(weights, 'q_velocity', (1., 1., 1.))))

        root = Path(repo_root).resolve() if repo_root else Path(__file__).resolve().parent.parent
        self.dll_path = _resolve_library(root, dll_path)
        if os.name == 'nt' and hasattr(os, 'add_dll_directory'):
            self._dll_directory = os.add_dll_directory(str(self.dll_path.parent))
        try:
            self._library = ctypes.CDLL(str(self.dll_path))
            self._bind_functions()
            self._handle = self._library.rss_cpp_create_f32(
                ctypes.byref(config), self.outer_iterations,
                self.tracking_mode.encode('ascii'), velocity_q)
            if not self._handle:
                raise RuntimeError(f'Cannot create C++ planner: {self._last_error()}')
        except Exception:
            self.close()
            raise
        if verbose:
            print(f'[cpp_ctypes] {self.tracking_mode} K={self.horizon} SPEED_ABS float32: '
                  f'{self.dll_path} (outer_iterations={self.outer_iterations})')

    def _bind_functions(self):
        lib = self._library
        if not hasattr(lib, 'rss_cpp_create_f32'):
            raise RuntimeError('C++ bridge ABI v4 required. Rebuild rss_cpp_bridge.')
        lib.rss_cpp_abi_info_json.argtypes = []
        lib.rss_cpp_abi_info_json.restype = ctypes.c_char_p
        info = json.loads(lib.rss_cpp_abi_info_json())
        if (info.get('schema_version') != 4 or info.get('scalar_type') != 'float32'
                or info.get('hpipm_mode') != 'speed_abs'):
            raise RuntimeError('C++ ABI v4 requires float32 and SPEED_ABS. Rebuild rss_cpp_bridge.')
        for getter in (lib.rss_cpp_horizon, lib.rss_cpp_wheel_count):
            getter.argtypes, getter.restype = [], ctypes.c_int32
        if (lib.rss_cpp_horizon(), lib.rss_cpp_wheel_count()) != (self.horizon, WHEEL_COUNT):
            raise RuntimeError('C++ DLL horizon or wheel count differs from the requested model')
        self._result_type = _result_type(self.horizon)
        for getter, layout in ((lib.rss_cpp_config_size, _RssCppConfig),
                               (lib.rss_cpp_result_size, self._result_type)):
            getter.argtypes, getter.restype = [], ctypes.c_size_t
            if getter() != ctypes.sizeof(layout):
                raise RuntimeError('C++ ABI size mismatch. Rebuild rss_cpp_bridge.')
        lib.rss_cpp_create_f32.argtypes = [
            ctypes.POINTER(_RssCppConfig), ctypes.c_int32,
            ctypes.c_char_p, _FLOAT_PTR]
        lib.rss_cpp_create_f32.restype = ctypes.c_void_p
        lib.rss_cpp_destroy.argtypes = [ctypes.c_void_p]
        lib.rss_cpp_destroy.restype = None
        self._solve = lib.rss_cpp_solve_velocity if self.velocity_tracking else lib.rss_cpp_solve
        self._solve.argtypes = [ctypes.c_void_p, _FLOAT_PTR, _FLOAT_PTR,
                                _FLOAT_PTR, ctypes.POINTER(self._result_type)]
        self._solve.restype = ctypes.c_int32
        lib.rss_cpp_last_error.argtypes = []
        lib.rss_cpp_last_error.restype = ctypes.c_char_p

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
        if not self._handle:
            raise RuntimeError('C++ planner bridge is closed')
        if params is None:
            raise ValueError('C++ controller requires AlgorithmParams')
        if int(params.K) != self.horizon:
            raise ValueError('Call parameters have a different horizon from the live C++ handle')

        path_array = np.asarray(reference_data)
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
            path_array[:, indices].T, dtype=np.float32)
        pose = np.asarray(state).reshape(3)
        current = np.ascontiguousarray(pose, dtype=np.float32)
        initial_velocity = np.ascontiguousarray(
            last_body_velocity, dtype=np.float32).reshape(3)

        result = self._result_type()
        code = self._solve(self._handle, current.ctypes.data_as(_FLOAT_PTR),
                           reference.ctypes.data_as(_FLOAT_PTR),
                           initial_velocity.ctypes.data_as(_FLOAT_PTR), ctypes.byref(result))
        if code not in (0, -2):
            raise RuntimeError(f'C++ {self.tracking_mode} solve failed ({code}): {self._last_error()}')

        u = np.ctypeslib.as_array(result.u).reshape(self.horizon, 3).T
        # V3 fills a packed (K+1,3) prefix of the shared P6-sized buffer.
        x = np.ctypeslib.as_array(result.x)[:(self.horizon + 1) * self.nx].reshape(-1, self.nx)
        body_velocity = initial_velocity + u[:, 0]
        # The Python plant rotates the float32 command at its own measured yaw.
        world_velocity = rotation_matrix(float(pose[2])) @ body_velocity
        available = code == 0 and all(np.isfinite(a).all() for a in (u, x, body_velocity, world_velocity))
        diagnostics = {
            'backend': 'cpp-ctypes',
            'input_body_velocity': initial_velocity.tolist(),
            'native_state_dimension': self.nx,
            'hpipm_status': result.status,
            'solver_call_count': result.rounds_completed,
            'algorithm_step_time_s': result.total_calculate_time_seconds,
            'algorithm_time_source': 'C++ planner.calculate',
            'effective_solver_settings': {'mode': 'speed_abs', 'precision': 'float32'},
            'execution_policy': 'last_round',
            'execution_checks_performed': False,
            'step_failed': not available,
        }
        if available:
            diagnostics['returned_u'] = u.tolist()
            diagnostics['solver_raw_nu' if self.velocity_tracking else 'returned_x'] = x.tolist()
        else:
            diagnostics['failure_reason'] = 'No finite C++ result'
            u.fill(np.nan)
            body_velocity.fill(np.nan)
            world_velocity.fill(np.nan)
        if verbose and (int(k) == 1 or int(k) % 25 == 0):
            print(f'[cpp step={k}] calculate={result.total_calculate_time_seconds:.6f}s, '
                  f'hpipm_status={result.status}')
        return u, world_velocity, body_velocity, diagnostics

    def close(self) -> None:
        """Destroy the native planner (idempotent)."""
        if getattr(self, '_handle', None):
            self._library.rss_cpp_destroy(self._handle)
            self._handle = None
        if getattr(self, '_dll_directory', None) is not None:
            self._dll_directory.close()
            self._dll_directory = None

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

