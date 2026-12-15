"""闭环轨迹、耗时和求解状态统计。

位置任务 J 使用 RSS 式 (21)，以每个控制前的参考误差和到达该状态的控制增量计费。
首个增量取零。速度任务使用执行后的体速度与下一时刻速度参考。
"""

from collections import Counter
import numpy as np

from pipeline.dynamics import compute_wheel_outputs
from pipeline.params import (AlgorithmParams, CPP_ALGORITHM_NAMES, NEXT_ACTUATOR_RELATIVE_FACTOR,
                             WHEEL_ORIENTATION_TINY_SPEED, original_constraint_tolerances)
from pipeline.simulator import SimResult


def wrap_angle(a):
    """角度归一化到 [-pi, pi)."""
    return np.mod(a + np.pi, 2.0 * np.pi) - np.pi


def compute_metrics(result: SimResult, params: AlgorithmParams) -> dict:
    metrics = _compute_shared_metrics(result, params)
    if params.tracking_mode == 'velocity':
        from pipeline.velocity_tracking import add_velocity_metrics
        add_velocity_metrics(metrics, result, params)
    return metrics


def _compute_shared_metrics(result: SimResult, params: AlgorithmParams) -> dict:
    """闭环仿真结果 -> 完整指标 dict (含求解时长统计)."""
    path = result.path
    states = result.states
    num_ref = path.shape[1]
    num_steps = result.solvedCount
    planned_steps = result.num_steps
    wheelSpeeds = result.wheelSpeeds
    wheelAngles = result.wheelAngles
    executedU = result.executedU
    solveTimes = result.solveTimes
    if result.algorithmStepTimes is None:
        algorithm_step_times = np.asarray(solveTimes, dtype=np.float64)
        algorithm_time_fallback = True
    else:
        algorithm_step_times = np.asarray(
            result.algorithmStepTimes, dtype=np.float64).reshape(-1)
        algorithm_time_fallback = False

    vimax = float(params.vehicle.vimax)
    phidotmax = float(params.vehicle.phidotmax)
    dt = float(params.dt)
    w_pos = float(params.weights.w_pos)
    w_psi = float(params.weights.w_psi)
    w_control = float(params.weights.w_control)
    physical_tolerances = original_constraint_tolerances(result.algorithm)

    metrics = {}

    # ================= 空仿真 (第一步即失败) =================
    if num_steps == 0:
        metrics.update({
            'rmse': float('nan'), 'maxPositionError': float('nan'),
            'meanPositionError': float('nan'), 'finalPositionError': float('nan'),
            'rmseOrientation': float('nan'), 'maxOrientationError': float('nan'),
            'meanSolveTime': float('nan'), 'maxSolveTime': float('nan'),
            'totalSolveTime': float('nan'),
            'wheelSpeedViolationRatio': float('nan'),
            'maxWheelSpeedViolation': float('nan'),
            'steeringRateViolationRatio': float('nan'),
            'maxSteeringRateViolation': float('nan'),
            'meanWheelSpeedChange': float('nan'),
            'maxWheelSpeedChange': float('nan'),
            'pathLength': _path_length(path), 'numSteps': 0,
            'J': float('nan'),
            'J_position': float('nan'), 'J_heading': float('nan'),
            'J_control': float('nan'),
            'J_control_legacy_outgoing': float('nan'),
            'J_total_legacy_outgoing': float('nan'),
            'J_total': float('nan'), 'trajectoryCost': float('nan'),
            'successRate': 0.0, 'validStepRate': 0.0,
            'rolloutCompletionRate': 0.0, 'rolloutCompleted': False,
            'allSolverStepsStrict': False,
            'allReturnedIncumbentsUsable': False,
            'originalConstraintSatisfied': False,
            'originalConstraintTolerance': (
                physical_tolerances['wheel_excess_m_per_s']
                if physical_tolerances['wheel_excess_m_per_s'] == physical_tolerances['cone_excess_m2_per_s2']
                else None),
            'realizedWheelSpeedConstraintSatisfied': False,
            'realizedSteeringRateConstraintSatisfied': False,
            'realizedActuatorConstraintsSatisfied': False,
            'medianSolveTime': float('nan'), 'q1SolveTime': float('nan'),
            'q3SolveTime': float('nan'), 'meanSolveTimePostWarmup': float('nan'),
            'warmupExcluded': 0,
            'algorithmStepTimeCount': 0,
            'algorithmTimingComplete': False,
            'algorithmTaskTotalTime': float('nan'),
            'meanAlgorithmStepTime': float('nan'),
            'medianAlgorithmStepTime': float('nan'),
            'stdAlgorithmStepTime': float('nan'),
            'p95AlgorithmStepTime': float('nan'),
            'minAlgorithmStepTime': float('nan'),
            'maxAlgorithmStepTime': float('nan'),
            'algorithmStepOver10msCount': 0,
            'algorithmStepOver10msRate': float('nan'),
            'algorithmTimeFallbackToLegacySolveTime': algorithm_time_fallback,
            'maxWheelViol': 0.0, 'maxConeViol': 0.0,
            'cntWheelViol': 0, 'cntConeViol': 0,
            'cntStrictIncumbent': 0, 'cntApproximateIncumbent': 0,
            'cntNoneIncumbent': 0,
            'stageCosts': [],
            'windowMetrics6': _window_metrics_6(
                np.zeros(0, dtype=float), np.zeros(0, dtype=float)),
            'windowCosts6': [0.0] * 6,
            'windowSolveTimes6': [0.0] * 6,
            'windowAlgorithmTimes6': [0.0] * 6,
        })
        result.stageCosts = np.zeros(0, dtype=float)
        _add_execution_policy_metrics(metrics, result)
        return metrics

    # ================= 1. 位置跟踪精度 =================
    # states[:, i] 是第 i 步控制前的状态, 对应参考 path[:, i] (1-based 语义)
    position_errors = np.zeros(num_steps)
    for i in range(num_steps):
        ref_idx = min(i + 1, num_ref)
        position_errors[i] = np.linalg.norm(
            states[0:2, i] - path[0:2, ref_idx - 1])

    metrics['rmse'] = float(np.sqrt(np.mean(position_errors ** 2)))
    metrics['maxPositionError'] = float(np.max(position_errors))
    metrics['meanPositionError'] = float(np.mean(position_errors))
    metrics['finalPositionError'] = float(position_errors[-1])

    # ================= 2. 姿态跟踪精度 =================
    orientation_errors = np.zeros(num_steps)
    for i in range(num_steps):
        ref_idx = min(i + 1, num_ref)
        orientation_errors[i] = abs(wrap_angle(states[2, i] - path[2, ref_idx - 1]))

    metrics['rmseOrientation'] = float(np.sqrt(np.mean(orientation_errors ** 2)))
    metrics['maxOrientationError'] = float(np.max(orientation_errors))

    # ================= 3. 求解时间 (computeMetrics 语义) =================
    valid_times = solveTimes[solveTimes > 0] if solveTimes.size else solveTimes
    if valid_times.size > 0:
        metrics['meanSolveTime'] = float(np.mean(valid_times))
        metrics['maxSolveTime'] = float(np.max(valid_times))
        metrics['totalSolveTime'] = float(np.sum(valid_times))
    else:
        metrics['meanSolveTime'] = float('nan')
        metrics['maxSolveTime'] = float('nan')
        metrics['totalSolveTime'] = float('nan')

    # ================= 4. 约束违反率 =================
    if wheelSpeeds is not None and wheelSpeeds.size > 0:
        speed_violations = int(np.sum(wheelSpeeds > vimax * NEXT_ACTUATOR_RELATIVE_FACTOR))
        metrics['wheelSpeedViolationRatio'] = speed_violations / wheelSpeeds.size
        metrics['maxWheelSpeedViolation'] = float(
            max(0.0, np.max(wheelSpeeds) - vimax))
    else:
        metrics['wheelSpeedViolationRatio'] = float('nan')
        metrics['maxWheelSpeedViolation'] = float('nan')

    # The first executed command follows the measured initial velocity.
    # Include this transition in the offline C++ steering-rate statistics.
    angles = wheelAngles
    speeds = wheelSpeeds
    if result.algorithm in CPP_ALGORITHM_NAMES:
        initial = result.stepDiagnostics[0].get('input_body_velocity') if result.stepDiagnostics else None
        metrics['offlineSteeringRateIncludesInitialVelocity'] = initial is not None
        if initial is not None:
            speed0, angle0 = compute_wheel_outputs(np.asarray(initial), params.vehicle.wheel_pos)
            angles = np.column_stack((angle0, wheelAngles))
            speeds = np.column_stack((speed0, wheelSpeeds))
    if angles is not None and angles.shape[1] > 1:
        d_angles = np.diff(angles, axis=1)
        d_angles = np.mod(d_angles + np.pi, 2 * np.pi) - np.pi
        phidot = d_angles / dt
        if result.algorithm in CPP_ALGORITHM_NAMES:
            defined = ((speeds[:, :-1] > WHEEL_ORIENTATION_TINY_SPEED)
                       & (speeds[:, 1:] > WHEEL_ORIENTATION_TINY_SPEED))
            metrics['undefinedWheelOrientationTransitionCount'] = int(np.sum(~defined))
            phidot = phidot[defined]
    else:
        phidot = np.empty(0)
    if phidot.size:
        phidot_violations = int(np.sum(np.abs(phidot) > phidotmax * NEXT_ACTUATOR_RELATIVE_FACTOR))
        metrics['steeringRateViolationRatio'] = phidot_violations / phidot.size
        metrics['maxSteeringRateViolation'] = float(
            max(0.0, np.max(np.abs(phidot)) - phidotmax))
    else:
        metrics['steeringRateViolationRatio'] = float('nan')
        metrics['maxSteeringRateViolation'] = float('nan')

    # ================= 5. 控制平滑度 =================
    if wheelSpeeds is not None and wheelSpeeds.shape[1] > 1:
        speed_diff = np.diff(wheelSpeeds, axis=1)
        metrics['meanWheelSpeedChange'] = float(np.mean(np.abs(speed_diff)))
        metrics['maxWheelSpeedChange'] = float(np.max(np.abs(speed_diff)))
    else:
        metrics['meanWheelSpeedChange'] = float('nan')
        metrics['maxWheelSpeedChange'] = float('nan')

    # ================= 6. 路径信息 =================
    metrics['pathLength'] = _path_length(path)
    metrics['numSteps'] = num_steps

    # ================= 7. RSS 式 (21) 的 J 分解 =================
    # 第 k 步先评价当前状态，再求新的 outgoing 控制。
    # 因此当前状态对应的 u_in 是上一 MPC 步输出：k=0 时为 0，k>0 时为
    # executedU[:, k-1]；最后一次 outgoing 控制尚未产生被评价状态，不计入 J。
    J_position = 0.0
    J_heading = 0.0
    J_control = 0.0
    J_control_legacy_outgoing = 0.0
    stage_costs = np.zeros(num_steps, dtype=np.float64)
    for k in range(num_steps):
        ref_idx = min(k + 1, num_ref)
        e = states[:, k] - path[:, ref_idx - 1]
        e[2] = wrap_angle(e[2])
        position_cost = w_pos * (e[0] ** 2 + e[1] ** 2)
        heading_cost = w_psi * e[2] ** 2
        incoming_control_cost = 0.0
        J_position += position_cost
        J_heading += heading_cost
        if k > 0:
            u_in = executedU[:, k - 1]
            incoming_control_cost = w_control * float(u_in @ u_in)
            J_control += incoming_control_cost
        stage_costs[k] = (
            position_cost + heading_cost + incoming_control_cost)
        u_out = executedU[:, k]
        J_control_legacy_outgoing += w_control * float(u_out @ u_out)

    J = J_position + J_heading + J_control
    J_total_legacy_outgoing = (
        J_position + J_heading + J_control_legacy_outgoing)
    metrics['J_position'] = J_position
    metrics['J_heading'] = J_heading
    metrics['J_control'] = J_control
    metrics['J'] = J
    metrics['J_control_legacy_outgoing'] = J_control_legacy_outgoing
    metrics['J_total_legacy_outgoing'] = J_total_legacy_outgoing
    metrics['J_total'] = J
    metrics['trajectoryCost'] = J
    # Raw per-step executed-stage cost.  Its control term is incoming u, so
    # contiguous windows partition J exactly without double-counting MPC
    # prediction overlap.  No extra terminal cost is added by this metric.
    result.stageCosts = stage_costs.copy()
    metrics['stageCosts'] = stage_costs.tolist()
    window_metrics = _window_metrics_6(stage_costs, solveTimes)
    metrics['windowMetrics6'] = window_metrics
    metrics['windowCosts6'] = [item['cost'] for item in window_metrics]
    metrics['windowSolveTimes6'] = [item['solveTime']
                                    for item in window_metrics]
    algorithm_window_metrics = _window_metrics_6(
        stage_costs, algorithm_step_times)
    metrics['windowAlgorithmTimes6'] = [
        item['solveTime'] for item in algorithm_window_metrics]

    # ================= 8. 闭环完成率 =================
    # Completion and native solver convergence are reported independently.
    completion_rate = num_steps / planned_steps if planned_steps > 0 else 0.0
    metrics['successRate'] = completion_rate
    metrics['rolloutCompletionRate'] = completion_rate
    metrics['rolloutCompleted'] = bool(
        result.success and planned_steps > 0 and num_steps == planned_steps)
    n_valid_steps = int(np.sum(~result.stepFailed))
    metrics['validStepRate'] = n_valid_steps / max(num_steps, 1)

    # ================= 9. 耗时统计 (warm-up 排除, P1-4) =================
    n_warmup = min(5, max(1, int(np.floor(num_steps * 0.05))))
    if num_steps > n_warmup:
        post_warmup_times = solveTimes[n_warmup:]
        metrics['meanSolveTime'] = float(np.mean(solveTimes))
        metrics['maxSolveTime'] = float(np.max(solveTimes))
        metrics['totalSolveTime'] = float(np.sum(solveTimes))
        metrics['medianSolveTime'] = float(np.median(post_warmup_times))
        metrics['q1SolveTime'] = float(np.percentile(post_warmup_times, 25))
        metrics['q3SolveTime'] = float(np.percentile(post_warmup_times, 75))
        metrics['meanSolveTimePostWarmup'] = float(np.mean(post_warmup_times))
    else:
        metrics['meanSolveTime'] = float(np.mean(solveTimes))
        metrics['maxSolveTime'] = float(np.max(solveTimes))
        metrics['totalSolveTime'] = float(np.sum(solveTimes))
        metrics['medianSolveTime'] = float(np.median(solveTimes))
        metrics['q1SolveTime'] = float(np.percentile(solveTimes, 25))
        metrics['q3SolveTime'] = float(np.percentile(solveTimes, 75))
        metrics['meanSolveTimePostWarmup'] = metrics['meanSolveTime']
    metrics['warmupExcluded'] = n_warmup

    # ================= 9.1 统一的完整原生算法计时 =================
    # Algorithm timing includes all formal control steps.
    finite_algorithm_times = algorithm_step_times[
        np.isfinite(algorithm_step_times) & (algorithm_step_times >= 0.0)]
    metrics['algorithmStepTimeCount'] = int(finite_algorithm_times.size)
    metrics['algorithmTimeFallbackToLegacySolveTime'] = algorithm_time_fallback
    algorithm_timing_complete = bool(
        result.success and num_steps == planned_steps
        and algorithm_step_times.size == num_steps
        and finite_algorithm_times.size == num_steps
        and np.all(algorithm_step_times >= 0.0))
    metrics['algorithmTimingComplete'] = algorithm_timing_complete
    if finite_algorithm_times.size:
        metrics['algorithmTaskTotalTime'] = (
            float(np.sum(finite_algorithm_times))
            if algorithm_timing_complete else float('nan'))
        metrics['meanAlgorithmStepTime'] = float(
            np.mean(finite_algorithm_times))
        metrics['medianAlgorithmStepTime'] = float(
            np.median(finite_algorithm_times))
        metrics['stdAlgorithmStepTime'] = float(
            np.std(finite_algorithm_times, ddof=1)
            if finite_algorithm_times.size > 1 else 0.0)
        metrics['p95AlgorithmStepTime'] = float(
            np.percentile(finite_algorithm_times, 95))
        metrics['minAlgorithmStepTime'] = float(
            np.min(finite_algorithm_times))
        metrics['maxAlgorithmStepTime'] = float(
            np.max(finite_algorithm_times))
        over_10ms = int(np.sum(finite_algorithm_times > 0.010))
        metrics['algorithmStepOver10msCount'] = over_10ms
        metrics['algorithmStepOver10msRate'] = (
            over_10ms / finite_algorithm_times.size)
    else:
        metrics['algorithmTaskTotalTime'] = float('nan')
        metrics['meanAlgorithmStepTime'] = float('nan')
        metrics['medianAlgorithmStepTime'] = float('nan')
        metrics['stdAlgorithmStepTime'] = float('nan')
        metrics['p95AlgorithmStepTime'] = float('nan')
        metrics['minAlgorithmStepTime'] = float('nan')
        metrics['maxAlgorithmStepTime'] = float('nan')
        metrics['algorithmStepOver10msCount'] = 0
        metrics['algorithmStepOver10msRate'] = float('nan')

    # ================= 10. 原始约束违反量汇总 =================
    wheel_viol = result.wheelViolPerStep
    cone_viol = result.coneViolPerStep
    if wheel_viol.size > 0:
        metrics['maxWheelViol'] = float(np.max(wheel_viol))
        metrics['stepWheelMax'] = int(np.argmax(wheel_viol)) + 1
        metrics['maxConeViol'] = float(np.max(cone_viol))
        metrics['stepConeMax'] = int(np.argmax(cone_viol)) + 1
        metrics['cntWheelViol'] = int(np.sum(wheel_viol > physical_tolerances['wheel_excess_m_per_s']))
        metrics['cntConeViol'] = int(np.sum(cone_viol > physical_tolerances['cone_excess_m2_per_s2']))
        metrics['cntStrictIncumbent'] = sum(
            1 for s in result.incumbentTypes if s == 'strict')
        metrics['cntApproximateIncumbent'] = sum(
            1 for s in result.incumbentTypes if s == 'approximate')
        metrics['cntNoneIncumbent'] = sum(
            1 for s in result.incumbentTypes if s == 'none')
    else:
        metrics['maxWheelViol'] = 0.0
        metrics['stepWheelMax'] = 0
        metrics['maxConeViol'] = 0.0
        metrics['stepConeMax'] = 0
        metrics['cntWheelViol'] = 0
        metrics['cntConeViol'] = 0
        metrics['cntStrictIncumbent'] = 0
        metrics['cntApproximateIncumbent'] = 0
        metrics['cntNoneIncumbent'] = 0

    metrics['allSolverStepsStrict'] = bool(
        metrics['rolloutCompleted'] and
        metrics['cntStrictIncumbent'] == num_steps)
    metrics['allReturnedIncumbentsUsable'] = bool(
        metrics['rolloutCompleted'] and
        metrics['cntNoneIncumbent'] == 0)
    wheel_tol = physical_tolerances['wheel_excess_m_per_s']
    cone_tol = physical_tolerances['cone_excess_m2_per_s2']
    metrics['originalConstraintTolerance'] = wheel_tol if wheel_tol == cone_tol else None
    metrics['originalConstraintSatisfied'] = bool(
        metrics['rolloutCompleted'] and
        metrics['maxWheelViol'] <= wheel_tol and
        metrics['maxConeViol'] <= cone_tol)
    _add_execution_policy_metrics(metrics, result)
    return metrics


def _add_execution_policy_metrics(metrics, result):
    """Summarize recorded outcomes and offline violations in their own units."""
    tolerances = original_constraint_tolerances(result.algorithm)
    wheel_tol, cone_tol = (tolerances['wheel_excess_m_per_s'],
                           tolerances['cone_excess_m2_per_s2'])
    wheel = np.asarray(result.wheelViolPerStep if result.wheelViolPerStep is not None else [])
    cone = np.asarray(result.coneViolPerStep if result.coneViolPerStep is not None else [])
    metrics['oldThresholdDiagnostic'] = dict(role='shared 1e-6 gate, diagnostic only',
        originalConstraintTolerance=1e-6,
        originalConstraintSatisfied=bool(metrics['rolloutCompleted'] and
            metrics['maxWheelViol'] <= 1e-6 and metrics['maxConeViol'] <= 1e-6),
        cntWheelViol=int(np.sum(wheel > 1e-6)),cntConeViol=int(np.sum(cone > 1e-6)))
    metrics['originalConstraintTolerance'] = wheel_tol if wheel_tol == cone_tol else None
    metrics['originalWheelExcessTolerance_m_per_s'] = wheel_tol
    metrics['originalConeExcessTolerance_m2_per_s2'] = cone_tol
    metrics['cntWheelViol'] = int(np.sum(wheel > wheel_tol))
    metrics['cntConeViol'] = int(np.sum(cone > cone_tol))
    metrics['originalConstraintSatisfied'] = bool(metrics['rolloutCompleted'] and
        metrics['maxWheelViol'] <= wheel_tol and metrics['maxConeViol'] <= cone_tol)
    # C++ selects the requested final round. Report every HPIPM attempt,
    # including failed steps, separately from outputs used by the simulator.
    attempts = result.stepDiagnostics
    diagnostics = attempts[:result.solvedCount]
    selected = [d['native_execution'] for d in diagnostics
                if isinstance(d.get('native_execution'), dict)]
    optimized = [e for e in selected if e.get('kind') in (1, 2)]
    statuses = [status for d in attempts for status in
                d.get('iterations', {}).get('hpipm_status', [])]
    metrics.update(
        executionPolicy=next((d['execution_policy'] for d in attempts if 'execution_policy' in d), None),
        executionChecksPerformed=False, executionChecksPassed=None,
        constraintMetricScope='offline_executed_trajectory',
        realizedActuatorChecksComplete=False, realizedActuatorConstraintsSatisfied=None,
        realizedWheelSpeedConstraintSatisfied=None, realizedSteeringRateConstraintSatisfied=None,
        hpipmStatusCounts=dict(Counter(map(str, statuses))),
        selectedHpipmStatusCounts=dict(Counter(str(e['status']) for e in optimized)),
        optimizedControlStepCount=len(optimized),
        selectedSolverSuccessOptimizedStepCount=sum(e['status'] == 0 for e in optimized),
        selectedNonzeroStatusOptimizedStepCount=sum(e['status'] != 0 for e in optimized),
        validatedFallbackStepCount=0,
        unavailableStepCount=sum(bool(d.get('step_failed')) for d in attempts),
        allSolverStepsStrict=bool(metrics['rolloutCompleted'] and len(diagnostics) == result.solvedCount
                                  and all(d.get('all_outer_solved') is True for d in diagnostics)))
    if (not result.solvedCount or wheel.size != result.solvedCount or cone.size != result.solvedCount
            or not np.isfinite(wheel).all() or not np.isfinite(cone).all()):
        metrics['originalConstraintSatisfied'] = None
        metrics['oldThresholdDiagnostic']['originalConstraintSatisfied'] = None


def _path_length(path: np.ndarray) -> float:
    """参考路径长度 (XY 平面折线段长度和)."""
    d = np.diff(path[0:2, :], axis=1)
    return float(np.sum(np.sqrt(np.sum(d ** 2, axis=0))))


def _window_metrics_6(stage_costs: np.ndarray,
                      solve_times: np.ndarray) -> list[dict]:
    """Partition executed steps into six contiguous ``array_split`` windows."""
    stage_costs = np.asarray(stage_costs, dtype=np.float64).reshape(-1)
    solve_times = np.asarray(solve_times, dtype=np.float64).reshape(-1)
    if stage_costs.size != solve_times.size:
        raise ValueError(
            'stage_costs and solve_times must have identical lengths: '
            f'{stage_costs.size} != {solve_times.size}')

    windows = []
    for window_index, indices in enumerate(
            np.array_split(np.arange(stage_costs.size), 6), start=1):
        if indices.size:
            window_times = solve_times[indices]
            all_times_finite = bool(np.all(np.isfinite(window_times)))
            solve_time = (float(np.sum(window_times)) if all_times_finite
                          else float('nan'))
            finite_sum = float(np.sum(
                window_times[np.isfinite(window_times)]))
            start_step = int(indices[0]) + 1
            end_step = int(indices[-1]) + 1
        else:
            all_times_finite = True
            solve_time = 0.0
            finite_sum = 0.0
            start_step = None
            end_step = None
        windows.append({
            'window': window_index,
            'startStep': start_step,
            'endStep': end_step,
            'stepCount': int(indices.size),
            'cost': float(np.sum(stage_costs[indices])),
            'solveTime': solve_time,
            'finiteSolveTimeSum': finite_sum,
            'allSolveTimesFinite': all_times_finite,
        })
    return windows
