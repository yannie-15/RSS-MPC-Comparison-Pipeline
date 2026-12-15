"""C++ RSS 单场景运行器，默认 K=20、dt=0.01 s、两轮 RSS。

python -m pipeline.main --seed 0 --tracking-mode position
python -m pipeline.main --seed 0 --tracking-mode velocity --velocity-constant 0.5,0,0

仅提供 proposed-2iter-cpp 与 proposed-3iter-cpp 两个原生入口。seed=0
使用内置场景；位置与速度参考分别处理，结果默认保存到 results/pipeline。
"""

import argparse
import json
import sys
import time
from pathlib import Path

# 支持 `python pipeline/main.py` 与 `python -m pipeline.main` 两种启动方式
if __package__ in (None, ''):
    sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from pipeline.params import (DT, AlgorithmParams, CostWeights, RunConfig,
                             CPP_DEFAULT_HPIPM_MODE,
                             cpp_solver_settings, prediction_horizon)
from pipeline.trajectory_generator import make_trajectory
from pipeline.simulator import (simulate, ALGORITHMS, CPP_ALGORITHMS,
                                CPP_ALGORITHM_OUTER_ITERATIONS)
from pipeline.metrics import compute_metrics
from pipeline.plotting import plot_results


def _parse_rho(text: str) -> list:
    """解析 --rho: 单值 '0.01' -> [0.01]; 逐迭代序列 '0.01,0' -> [0.01, 0.0]."""
    parts = [p.strip() for p in str(text).split(',') if p.strip() != '']
    if not parts:
        raise argparse.ArgumentTypeError('--rho 不能为空')
    try:
        vals = [float(p) for p in parts]
    except ValueError:
        raise argparse.ArgumentTypeError(f'--rho 数值无法解析: {text}')
    if any(v < 0 for v in vals):
        raise argparse.ArgumentTypeError('--rho 需为非负数')
    return vals


def _triple(text):
    import numpy as np
    try:
        values = tuple(float(x) for x in text.split(','))
    except ValueError as exc:
        raise argparse.ArgumentTypeError('Expected three comma-separated numbers') from exc
    if len(values) != 3 or not np.isfinite(values).all():
        raise argparse.ArgumentTypeError('Expected three finite comma-separated numbers')
    return values


def _json_safe(value):
    """Convert numpy/non-finite values to strict JSON values for raw JSONL."""
    import numpy as np
    if isinstance(value, dict):
        return {str(key): _json_safe(item) for key, item in value.items()}
    if isinstance(value, (list, tuple)):
        return [_json_safe(item) for item in value]
    if isinstance(value, np.ndarray):
        return _json_safe(value.tolist())
    if isinstance(value, np.generic):
        return _json_safe(value.item())
    if isinstance(value, float) and not np.isfinite(value):
        return None
    return value


def _write_jsonl(path: Path, rows) -> None:
    """Write progress-friendly line-delimited raw records."""
    with open(path, 'w', encoding='utf-8', newline='\n') as stream:
        for row in rows:
            stream.write(json.dumps(
                _json_safe(row), ensure_ascii=False, separators=(',', ':')))
            stream.write('\n')


def _per_outer_rows(result):
    """Flatten each step's solver diagnostics to one raw row per solve/outer."""
    rows = []
    for step, diagnostic in enumerate(result.stepDiagnostics, start=1):
        if not isinstance(diagnostic, dict):
            continue
        iteration_data = diagnostic.get('iterations')
        if isinstance(iteration_data, dict):
            sequence_lengths = [
                len(value) for value in iteration_data.values()
                if isinstance(value, (list, tuple))
            ]
            outer_count = max(sequence_lengths, default=1)
        else:
            iteration_data = {}
            outer_count = 1
        for outer in range(outer_count):
            row = {
                'seed': int(result.seed_id),
                'algorithm': result.algorithm,
                'step': step,
                'outer': outer + 1,
                'step_total_solve_time_s': diagnostic.get(
                    'total_solve_time'),
                'algorithm_step_time_s': diagnostic.get(
                    'algorithm_step_time_s'),
                'algorithm_time_source': diagnostic.get(
                    'algorithm_time_source'),
                'cpp_calculate_time_s': diagnostic.get(
                    'cpp_calculate_time_s'),
                'cpp_prepare_time_s': diagnostic.get(
                    'cpp_prepare_time_s'),
                'ffi_call_time_s': diagnostic.get('ffi_call_time_s'),
                'ctypes_call_time_s': diagnostic.get(
                    'ctypes_call_time_s'),
                'ctypes_minus_cpp_time_s': diagnostic.get(
                    'ctypes_minus_cpp_time_s'),
                'call_and_conversion_overhead_estimate_s': diagnostic.get(
                    'call_and_conversion_overhead_estimate_s'),
                'data_conversion_time_s': diagnostic.get(
                    'data_conversion_time_s'),
                'python_postprocess_time_s': diagnostic.get(
                    'python_postprocess_time_s'),
                'step_failed': diagnostic.get('step_failed', False),
                'step_approximate': diagnostic.get(
                    'step_approximate', False),
            }
            if 'execution_policy' in diagnostic:
                row['execution_policy'] = diagnostic['execution_policy']
                row['execution_checks_performed'] = diagnostic['execution_checks_performed']
            for key, value in iteration_data.items():
                if isinstance(value, (list, tuple)):
                    row[key] = value[outer] if outer < len(value) else None
                elif outer == 0:
                    row[key] = value
            rows.append(row)
    return rows


def _record_run_exception(run_dir: Path, *, seed_id: int, algorithm: str,
                          stage: str, error: Exception,
                          started_at: float) -> dict:
    """Persist an initialization/pipeline exception and return a failed run."""
    import traceback
    elapsed = time.perf_counter() - started_at
    payload = {
        'seed_id': int(seed_id),
        'algorithm': algorithm,
        'stage': stage,
        'exception_type': type(error).__name__,
        'error': str(error),
        'traceback': traceback.format_exc(),
        'elapsed_s': float(elapsed),
    }
    with open(run_dir / 'failure.json', 'w', encoding='utf-8') as stream:
        json.dump(_json_safe(payload), stream, ensure_ascii=False, indent=2)
    print(f'[{algorithm}] FAILED during {stage}: {error}')
    return {
        'run_dir': str(run_dir),
        'metrics': {},
        'figures': [],
        'success': False,
        'wall_time_s': elapsed,
        'failure_reason': str(error),
        'failure_stage': stage,
    }


def _resolve_outer_iterations(algorithm: str, iters) -> int:
    """Resolve an omitted outer count without contradicting an algorithm name."""
    algorithm = str(algorithm).lower()
    if iters is None:
        return int(CPP_ALGORITHM_OUTER_ITERATIONS.get(algorithm, 3))
    return int(iters)


def _resolve_hpipm_iteration_limit(algorithm: str, value) -> int:
    """The solver reads the iteration budget from its HPIPM mode."""
    algorithm = str(algorithm).lower()
    if algorithm not in CPP_ALGORITHMS:
        raise ValueError('Unsupported C++ algorithm')
    if value is not None:
        raise ValueError('C++ HPIPM uses the selected mode defaults; '
                         '--hpipm-iter-max overrides are not supported')
    return 0  # Reserved ABI slot, not a native HPIPM iteration limit.


def _resolve_hpipm_mode(algorithm: str, value):
    if str(algorithm).lower() not in CPP_ALGORITHMS:
        raise ValueError('Unsupported C++ algorithm')
    resolved = str(value or CPP_DEFAULT_HPIPM_MODE).lower()
    if resolved not in ('robust', 'speed_abs', 'speed', 'balance'):
        raise ValueError(f'不支持 C++ HPIPM 模式: {resolved}')
    return resolved


def run(seed_id: int, algorithm: str, K: int = None, iters=None,
        out_root=None, verbose: bool = True,
        vimax: float = None, phidotmax: float = None,
        rho: list = None, integrator: str = 'euler',
        algorithm_warmup_calls: int = 0,
        hpipm_iter_max: int = None, hpipm_mode: str = None,
        tracking_mode: str = 'position', velocity_constant=None,
        velocity_reference=None, q_velocity=None, r_control=None,
        steps: int = None) -> dict:
    """单次完整 pipeline 运行, 返回 {'run_dir', 'metrics', 'success', ...}.

    iters: proposed 算法的 SCP 外层迭代数 (每步 HPIPM 求解次数)。省略时
        `proposed-2iter-cpp` 自动取 2、`proposed-3iter-cpp` 自动取 3。
    hpipm_mode: C++ 所选 HPIPM 模式（默认 speed_abs），完整采用该模式原生默认参数。
    hpipm_iter_max: C++ 使用模式原生迭代上限。
    vimax/phidotmax: 覆盖约束值 (轮速上限 m/s / 转向速率上限 rad/s);
        默认 None = 用场景值 (seed=0 即论文基准 5 / 5π).
    rho: 控制正则化 rho 序列; None = 各算法默认值, [v] = 常数,
        C++ 只接受固定 rho；传入序列时各项必须完全相同。
    integrator: 真实动力学 (plant) 积分方式 ('euler' 默认 |
        'ode45' scipy RK45 高保真积分), 所有注册算法统一生效,
        算法内部预测模型不变; 非默认时结果目录加 _ode45 后缀.
    """
    pipeline_start = time.perf_counter()
    algorithm = algorithm.lower()
    if algorithm not in ALGORITHMS:
        raise ValueError(f'不支持算法: {algorithm} (可用: {list(ALGORITHMS)})')
    K = prediction_horizon(algorithm, K)
    iters = _resolve_outer_iterations(algorithm, iters)
    hpipm_iter_max = _resolve_hpipm_iteration_limit(
        algorithm, hpipm_iter_max)
    is_cpp_algo = algorithm in CPP_ALGORITHMS
    if tracking_mode not in ('position', 'velocity'):
        raise ValueError('tracking_mode must be position or velocity')
    if tracking_mode == 'velocity' and not is_cpp_algo:
        raise ValueError('Velocity tracking requires proposed-2iter-cpp or proposed-3iter-cpp')
    if tracking_mode == 'position' and any(v is not None for v in
            (velocity_constant, velocity_reference, q_velocity, r_control)):
        raise ValueError('Velocity reference/weights require --tracking-mode velocity')
    hpipm_mode = _resolve_hpipm_mode(algorithm, hpipm_mode)
    backend = 'cpp-ctypes'
    if is_cpp_algo:
        expected_outer_iterations = CPP_ALGORITHM_OUTER_ITERATIONS[algorithm]
        if int(iters) != expected_outer_iterations:
            raise ValueError(
                f'{algorithm} requires --iters {expected_outer_iterations}; '
                f'received {iters}. Choose the matching C++ algorithm entry.')
    if out_root is None:
        root = Path(__file__).resolve().parent.parent
        out_root = root / 'results' / 'pipeline'
    out_root = Path(out_root)
    run_name = f'seed{seed_id}_K{K}'
    if tracking_mode == 'velocity':
        run_name += '_velocity3'
    if steps is not None:
        run_name += f'_steps{steps}'
    # 原生入口名称已明确 outer 预算。
    if vimax is not None:
        run_name += f'_vimax{vimax:g}'
    if phidotmax is not None:
        run_name += f'_phidot{phidotmax:g}'
    if rho:
        run_name += '_rho' + '_'.join(f'{v:g}' for v in rho)
    if integrator != 'euler':
        run_name += '_ode45'
    if is_cpp_algo:
        run_name += f'_hpipm_{hpipm_mode}_defaults'
    run_dir = out_root / algorithm / run_name
    if tracking_mode == 'velocity' and run_dir.exists():
        # Preserve all earlier attempts, including failed and unavailable runs.
        repeat = 2
        while run_dir.exists():
            run_dir = out_root / algorithm / f'{run_name}_run{repeat:03d}'
            repeat += 1
    run_dir.mkdir(parents=True, exist_ok=True)

    phase_timings = {}
    core_start = time.perf_counter()

    # 1. 轨迹生成 (K 与 seed_id 传入, 所有算法同源)
    trajectory_start = time.perf_counter()
    try:
        trajectory = make_trajectory(seed_id, K, DT)
        if steps is not None:
            if int(steps) != steps or steps < 1:
                raise ValueError('--steps must be a positive integer')
            if tracking_mode == 'position' and steps > trajectory.num_steps:
                raise ValueError('Position --steps may only truncate the original scenario')
            trajectory.num_steps = int(steps)
        if tracking_mode == 'velocity':
            from pipeline.velocity_tracking import configure_velocity_reference
            configure_velocity_reference(trajectory, K, DT, velocity_constant, velocity_reference)
    except Exception as exc:  # preserve evidence and let a batch continue
        return _record_run_exception(
            run_dir, seed_id=seed_id, algorithm=algorithm,
            stage='trajectory_generation', error=exc,
            started_at=pipeline_start)
    phase_timings['trajectory_generation_s'] = (
        time.perf_counter() - trajectory_start)
    # 1.1 约束值覆盖 (vimax/phidotmax; 默认用场景值)
    if vimax is not None:
        trajectory.vehicle.vimax = float(vimax)
    if phidotmax is not None:
        trajectory.vehicle.phidotmax = float(phidotmax)
    # 2. C++ 闭环仿真；固定 rho 由原生桥接独立核对。
    # vehicle 用 (可能被 --vimax/--phidotmax 覆盖后的) 场景车辆参数,
    # 保证 compute_metrics/plotting 的约束口径与闭环一致
    weights = CostWeights()
    rho_schedule = None
    if rho:
        rho_schedule = [float(v) for v in rho]
        weights = CostWeights(rho=rho_schedule[0])
    if q_velocity is not None:
        weights.q_velocity = tuple(q_velocity)
    if r_control is not None:
        weights.r_control = tuple(r_control)
    if tracking_mode == 'velocity' or r_control is not None:
        from pipeline.velocity_tracking import diagonal_weights
        diagonal_weights(weights)
    # Legacy numeric slots are unused; actual values come from native defaults.
    solver_settings = cpp_solver_settings(hpipm_mode, integrator)
    params = AlgorithmParams(K=K, dt=DT, max_iter=iters,
                             weights=weights, rho_schedule=rho_schedule,
                             vehicle=trajectory.vehicle,
                             solver=solver_settings, tracking_mode=tracking_mode)
    timing_progress_path = run_dir / 'timing_progress.jsonl'
    rollout_started_path = run_dir / 'formal_rollout_started.json'
    rollout_completed_path = run_dir / 'formal_rollout_completed.json'
    for stale_marker in (rollout_started_path, rollout_completed_path):
        if stale_marker.exists():
            stale_marker.unlink()
    simulation_start = time.perf_counter()
    try:
        with open(timing_progress_path, 'w', encoding='utf-8',
                  newline='\n') as timing_progress:
            def persist_step_timing(record):
                payload = {
                    'schema_version': 1,
                    'seed': int(seed_id),
                    'algorithm': algorithm,
                    **record,
                }
                timing_progress.write(json.dumps(
                    _json_safe(payload), ensure_ascii=False,
                    separators=(',', ':')) + '\n')
                timing_progress.flush()

            def persist_phase_marker(path, record):
                with open(path, 'w', encoding='utf-8') as marker_stream:
                    json.dump(_json_safe({
                        'schema_version': 1,
                        'seed': int(seed_id),
                        'algorithm': algorithm,
                        **record,
                    }), marker_stream, ensure_ascii=False, indent=2)
                    marker_stream.write('\n')
                    marker_stream.flush()

            result = simulate(
                trajectory, algorithm, params, verbose=verbose,
                algorithm_warmup_calls=algorithm_warmup_calls,
                step_timing_callback=persist_step_timing,
                warmup_completed_callback=lambda record: persist_phase_marker(
                    rollout_started_path, record),
                rollout_completed_callback=lambda record: persist_phase_marker(
                    rollout_completed_path, record))
    except Exception as exc:  # bridge initialization / unrecoverable setup
        return _record_run_exception(
            run_dir, seed_id=seed_id, algorithm=algorithm,
            stage='simulation_initialization', error=exc,
            started_at=pipeline_start)
    phase_timings['simulation_total_s'] = (
        time.perf_counter() - simulation_start)
    phase_timings.update(result.timings)
    traj_num_steps = trajectory.num_steps
    traj_source = trajectory.source
    traj_name = trajectory.scenario_name

    # Legacy wall_time_s was trajectory generation plus closed-loop simulation.
    wall_time = time.perf_counter() - core_start

    # ================= 3. 评估 =================
    metrics_start = time.perf_counter()
    metrics = compute_metrics(result, params)
    phase_timings['metrics_s'] = time.perf_counter() - metrics_start
    problem_e2e_time = time.perf_counter() - pipeline_start
    metrics['backend'] = backend
    metrics['problemEndToEndTime'] = float(problem_e2e_time)

    # ================= 4. 结果落盘 =================
    # 4.1 运行参数记录 (seed_id / 算法 / K / dt / 场景 / 全部算法参数)
    run_config = RunConfig(
        seed_id=seed_id,
        algorithm=algorithm,
        K=K,
        dt=DT,
        num_steps=traj_num_steps,
        trajectory_source=traj_source,
        scenario_name=traj_name,
        algorithm_params=params,
    )
    # 4.2 画图。画图失败不丢弃已经完成的数值实验。
    artifact_errors = []
    plotting_start = time.perf_counter()
    try:
        if tracking_mode == 'velocity':
            from pipeline.velocity_tracking import plot_velocity_results
            figures = plot_velocity_results(result, params, run_dir / 'figures', metrics)
        else:
            figures = plot_results(result, params, run_dir / 'figures', metrics)
    except Exception as exc:  # noqa: BLE001 - preserve run data
        figures = []
        artifact_errors.append({
            'stage': 'plotting', 'type': type(exc).__name__,
            'error': str(exc),
        })
        print(f'[{algorithm}] 绘图失败（数值结果已保留）: {exc}')
    phase_timings['plotting_s'] = time.perf_counter() - plotting_start

    # 4.3 原始数组和逐步/逐 outer 诊断。JSONL 可流式读取，失败步保留。
    raw_write_start = time.perf_counter()
    np_save(run_dir / 'simulation_data.npz', result, metrics)
    _write_jsonl(
        run_dir / 'step_diagnostics.jsonl',
        ({
            'seed': int(seed_id), 'algorithm': algorithm, 'step': index,
            'diagnostics': diagnostic,
        } for index, diagnostic in enumerate(result.stepDiagnostics, start=1)))
    _write_jsonl(run_dir / 'per_outer.jsonl', _per_outer_rows(result))
    phase_timings['raw_artifact_serialization_s'] = (
        time.perf_counter() - raw_write_start)
    phase_timings['pipeline_to_metadata_write_s'] = (
        time.perf_counter() - pipeline_start)

    metrics['pipelinePhases'] = phase_timings.copy()
    metrics['artifactInclusiveRuntime'] = float(
        phase_timings['pipeline_to_metadata_write_s'])
    metrics['artifactErrors'] = artifact_errors

    config_payload = run_config.to_dict()
    config_payload['tracking_mode'] = tracking_mode
    if tracking_mode == 'velocity':
        config_payload['velocity_reference'] = trajectory.velocity_reference_metadata
    first_diagnostic = (result.stepDiagnostics[0]
                        if result.stepDiagnostics else {})
    config_payload['run_info'] = {
        'backend': backend,
        'integrator': integrator,
        'wall_time_s': wall_time,
        'problem_end_to_end_s': problem_e2e_time,
        'artifact_inclusive_runtime_s': metrics['artifactInclusiveRuntime'],
        'timings': phase_timings,
        'algorithm_warmup_calls': int(algorithm_warmup_calls),
        'solved_count': result.solvedCount,
        'success': result.success,
        'failure_reason': result.failureReason,
        'first_fail_step': result.firstFailStep,
        'artifact_errors': artifact_errors,
        'requested_backend_solver_settings': first_diagnostic.get(
            'requested_solver_settings'),
        'effective_backend_solver_settings': first_diagnostic.get(
            'effective_solver_settings'),
        'native_dimensions': first_diagnostic.get('native_dimensions'),
        'native_state_dimension': first_diagnostic.get('native_state_dimension'),
        'state_model': first_diagnostic.get('state_model'),
        'prediction_state_kind': first_diagnostic.get('prediction_state_kind'),
        'timing_scope_note': (
            'algorithmStepTimes is the paper-facing native algorithm metric; '
            'it excludes Python/FFI/file I/O. '
            'artifact_inclusive_runtime_s ends immediately before writing '
            'metrics.json and run_config.json; compilation is excluded'),
    }
    if is_cpp_algo:
        config_payload['run_info']['solver_parameter_policy'] = 'hpipm_mode_defaults'
        config_payload['run_info']['execution_policy'] = first_diagnostic.get('execution_policy')
        config_payload['run_info']['execution_checks_performed'] = first_diagnostic.get('execution_checks_performed')
        config_payload['run_info']['legacy_solver_slots_are_unused_placeholders'] = [
            'tol', 'iter_max', 'mu0', 'warm_start']
    if result.backendSource is not None:
        config_payload['run_info']['backend_source'] = result.backendSource
    with open(run_dir / 'metrics.json', 'w', encoding='utf-8') as stream:
        json.dump(metrics, stream, ensure_ascii=False, indent=2)
    with open(run_dir / 'run_config.json', 'w', encoding='utf-8') as stream:
        json.dump(config_payload, stream, ensure_ascii=False, indent=2)

    # ================= 5. 汇总打印 =================
    n_valid = int((~result.stepFailed).sum()) if result.solvedCount > 0 else 0
    if result.success:
        error_summary = (f'v_RMSE={metrics["translationalVelocityRMSE_m_per_s"]:.6f} m/s, '
                         f'omega_RMSE={metrics["angularVelocityRMSE_rad_per_s"]:.6f} rad/s, '
                         if tracking_mode == 'velocity' else f'RMSE={metrics["rmse"]:.6f}, ')
        print(f'[{result.algorithm}: {result.scenario_name}] ' + error_summary +
              f'medianSolveTime={metrics["medianSolveTime"]:.4f}s, '
              f'J={metrics["J"]:.4f}, '
              f'validSteps={n_valid}/{result.solvedCount}')
    else:
        print(f'[{result.algorithm}: {result.scenario_name}] '
              f'FAILED at step {result.firstFailStep}/{result.num_steps}: '
              f'{result.failureReason}')
    print(f'结果目录: {run_dir}')

    return {
        'run_dir': str(run_dir),
        'metrics': metrics,
        'figures': [str(p) for p in figures],
        'success': result.success,
        'wall_time_s': wall_time,
        'problem_end_to_end_s': problem_e2e_time,
        'artifact_inclusive_runtime_s': metrics['artifactInclusiveRuntime'],
        'backend': backend,
        'failure_reason': result.failureReason,
    }


def np_save(path, result, metrics=None):
    """SimResult 数组字段存 npz (诊断 dict 不序列化, 只存数值数组)."""
    import numpy as np
    payload = {
        'tracking_mode': result.tracking_mode,
        'prediction_horizon': result.prediction_horizon,
        'states': result.states,
        'worldVelocities': result.worldVelocities,
        'bodyVelocities': result.bodyVelocities,
        'executedU': result.executedU,
        'wheelSpeeds': result.wheelSpeeds,
        'wheelAngles': result.wheelAngles,
        'path': result.path,
        'solveTimes': result.solveTimes,
        'algorithmStepTimes': result.algorithmStepTimes,
        'iterations': result.iterations,
        'stepFailed': result.stepFailed,
        'stepFinite': result.stepFinite,
        'stepApproximate': result.stepApproximate,
        'wheelViolPerStep': result.wheelViolPerStep,
        'coneViolPerStep': result.coneViolPerStep,
        'incumbentTypes': np.array(result.incumbentTypes, dtype=object),
        'stageCosts': (np.asarray(result.stageCosts, dtype=float)
                       if result.stageCosts is not None else
                       np.zeros(0, dtype=float)),
    }
    if result.tracking_mode == 'velocity':
        m = result.solvedCount
        payload.update(
            reference_body_velocity=result.reference_body_velocity,
            velocity_reference_times_s=result.velocity_reference_times_s,
            executed_velocity_times_s=np.arange(1, m+1)*result.dt,
            velocity_errors=result.bodyVelocities-result.reference_body_velocity[:, 1:m+1],
            cumulativeTaskCosts=np.cumsum(result.stageCosts))
        payload['attemptedNativeAlgorithmStepTimes_s'] = np.asarray([
            d.get('algorithm_step_time_s', np.nan) for d in result.stepDiagnostics])
        for key in ('returned_x', 'returned_u', 'raw_x'):
            arrays = [(d.get('native_execution') or {}).get(key) if key == 'raw_x'
                      else d.get(key) for d in result.stepDiagnostics]
            example = next((a for a in arrays if a is not None), None)
            if example is not None:
                # Keep earlier predictions if the final call produced no output.
                missing = np.full(np.shape(example), np.nan)
                payload['predicted_'+key] = np.asarray(
                    [a if a is not None else missing for a in arrays], dtype=float)
        if result.tracking_mode == 'velocity':
            available = np.asarray([bool(d.get('solver_raw_nu_available')) for d in result.stepDiagnostics])
            raw_nu = np.full((len(available), result.prediction_horizon+1, 3), np.nan)
            poses = np.full((len(available), result.prediction_horizon+1, 3), np.nan)
            native_nx = np.full(len(available), -1, dtype=int)
            for i, diagnostic in enumerate(result.stepDiagnostics):
                if available[i]: raw_nu[i] = np.asarray(diagnostic['solver_raw_nu'], dtype=float)
                if diagnostic.get('reconstructed_pose_world') is not None:
                    poses[i] = diagnostic['reconstructed_pose_world']
                if diagnostic.get('native_state_dimension') is not None:
                    native_nx[i] = diagnostic['native_state_dimension']
            payload.update(solver_raw_nu=raw_nu, solver_raw_nu_available=available,
                reconstructed_pose_world=poses, native_state_dimension=native_nx)
    if metrics is not None:
        payload['windowCosts6'] = np.asarray(
            metrics.get('windowCosts6', []), dtype=float)
        payload['windowSolveTimes6'] = np.asarray(
            metrics.get('windowSolveTimes6', []), dtype=float)
        payload['windowAlgorithmTimes6'] = np.asarray(
            metrics.get('windowAlgorithmTimes6', []), dtype=float)
    # 每步每轮代价（multi-iter 收敛轨迹）：供“不同 rho 对多轮迭代代价/速度的影响”分析。
    # stepDiagnostics[k]['iterations']['optval'] 是长度为 max_iter 的列表（每轮 OCP 最优代价）。
    if getattr(result, 'stepDiagnostics', None):
        iters_list = [
            diagnostic['iterations']
            for diagnostic in result.stepDiagnostics
            if isinstance(diagnostic, dict) and
            isinstance(diagnostic.get('iterations'), dict)
        ]
        if iters_list:
            lengths = [
                len(value)
                for iteration in iters_list for value in iteration.values()
                if isinstance(value, (list, tuple))
            ]
            width = max(lengths, default=1)

            def iteration_matrix(key, *, numeric=True):
                rows = []
                for iteration in iters_list:
                    values = iteration.get(key, [])
                    if not isinstance(values, (list, tuple)):
                        values = [values]
                    fill = float('nan') if numeric else None
                    row = list(values[:width]) + [fill] * max(
                        0, width - len(values))
                    if numeric:
                        row = [fill if value is None else value
                               for value in row]
                    rows.append(row)
                return np.asarray(rows, dtype=float if numeric else object)

            payload['iterOptval'] = iteration_matrix('optval')
            payload['iterStatus'] = iteration_matrix(
                'status', numeric=False)
            payload['iterSolveTime'] = iteration_matrix('solve_time')
            payload['iterTrueCost'] = iteration_matrix('true_cost')
            payload['iterHpipmStatus'] = iteration_matrix('hpipm_status')
            payload['iterHpipmIterations'] = iteration_matrix('hpipm_iters')
    np.savez(path, **payload)


def main(argv=None):
    parser = argparse.ArgumentParser(
        description='RSS MPC pipeline: main(seed_id, algorithm, K, iters), '
                    'dt=0.01s 固定')
    parser.add_argument('--seed', type=int, default=0,
                        help='场景 seed_id (0=paper_fixed 固定场景, >=1=scenario_bank)')
    parser.add_argument('--tracking-mode', choices=['position', 'velocity'], default='position')
    parser.add_argument('--velocity-constant', type=_triple, default=None,
                        help='Known body vx,vy,omega (m/s,m/s,rad/s); velocity default 0.5,0,0')
    parser.add_argument('--velocity-reference', default=None,
                        help='CSV: time_s,vx_body_mps,vy_body_mps,omega_radps (known body data)')
    parser.add_argument('--q-velocity', type=_triple, default=None, help='Q_v diagonal; default 1,1,1 (functional, not tuned)')
    parser.add_argument('--r-control', type=_triple, default=None, help='R diagonal; default existing 0.3,0.3,0.3')
    parser.add_argument('--steps', type=int, default=None, help='Finite rollout length; position may truncate only')
    parser.add_argument('--algorithm', default='proposed-2iter-cpp',
                        choices=sorted(ALGORITHMS.keys()),
                        help='C++ RSS 原生入口：proposed-2iter-cpp 默认两轮；'
                             'proposed-3iter-cpp 显式三轮')
    parser.add_argument('--K', type=int, default=None,
                        help='MPC 预测时域 K；省略时默认20；'
                             'C++ 必须与所加载DLL的实际horizon一致')
    parser.add_argument('--iters', type=int, default=None,
                        help='SCP outer 次数；省略时由算法名自动确定：'
                             'proposed-2iter-cpp=2，proposed-3iter-cpp=3；显式值与 C++ '
                             '入口名冲突时报错')
    parser.add_argument('--hpipm-iter-max', type=int, default=None,
                        help=argparse.SUPPRESS)
    parser.add_argument('--hpipm-mode', default=None,
                        choices=['robust', 'speed_abs', 'speed', 'balance'],
                        help='C++ HPIPM 模式（默认 speed_abs）；全部求解参数使用模式默认值')
    parser.add_argument('--vimax', type=float, default=None,
                        help='覆盖最大轮速约束 vimax (m/s); 默认用场景值 '
                             '(seed=0 为论文基准 5)')
    parser.add_argument('--phidotmax', type=float, default=None,
                        help='覆盖最大转向角速率约束 phidotmax (rad/s); '
                             '默认用场景值 (seed=0 为论文基准 5π)')
    parser.add_argument('--rho', type=_parse_rho, default=None,
                        help='RSS 固定正则化 rho (如0.01)；若传逗号序列，各项须完全相同')
    parser.add_argument('--integrator', default='euler',
                        choices=['euler', 'ode45', 'rk45'],
                        help='真实动力学 (plant) 状态推进方式, 所有注册算法统一'
                             '生效, 算法内部预测模型不变: euler = 定步长'
                             '显式欧拉 (默认); '
                             'ode45 = scipy RK45 (Dormand-Prince 4(5)) '
                             '单步高保真积分；rk45 为 ode45 的同义入口')
    parser.add_argument('--algorithm-warmup-calls', type=int, default=0,
                        help=('正式闭环前用完全相同的第1步输入预热原生算法；'
                              '预热输出丢弃且不计入两个主时间指标'))
    parser.add_argument('--out', default=None,
                        help='结果输出根目录 (默认 results/pipeline)')
    parser.add_argument('--quiet', action='store_true',
                        help='关闭算法 per-iteration 打印')
    args = parser.parse_args(argv)
    if args.algorithm in CPP_ALGORITHMS and args.hpipm_iter_max is not None:
        parser.error('C++ uses the selected HPIPM mode defaults; omit --hpipm-iter-max')

    # dt (tau) = 0.01 s
    integrator = args.integrator
    if integrator == 'rk45':
        integrator = 'ode45'
    outcome = run(args.seed, args.algorithm, args.K, iters=args.iters,
                  out_root=args.out, verbose=not args.quiet,
                  vimax=args.vimax, phidotmax=args.phidotmax, rho=args.rho,
                  integrator=integrator,
                   algorithm_warmup_calls=args.algorithm_warmup_calls,
                   hpipm_iter_max=args.hpipm_iter_max,
                   hpipm_mode=args.hpipm_mode, tracking_mode=args.tracking_mode,
                   velocity_constant=args.velocity_constant, velocity_reference=args.velocity_reference,
                   q_velocity=args.q_velocity, r_control=args.r_control, steps=args.steps)
    if not outcome.get('success', False):
        # All available diagnostics/artifacts have already been persisted by
        # run(); the non-zero process status lets batch runners distinguish a
        # recorded solver/setup failure from a successful case.
        raise SystemExit(1)
    return outcome


if __name__ == '__main__':
    main()
