"""评估指标计算.

复刻两处 MATLAB 逻辑 (合并):
    - core/computeMetrics.m            : 跟踪精度/约束违反率/平滑度/路径信息
    - others/paper_reproduction/run_paper_baseline_case.m 指标段:
        RSS 式 (21) 的 J 分解 (J_position/J_heading/J_control/J),
        warm-up 排除后的耗时统计, successRate/validStepRate,
        约束违反量汇总 (原始双线性约束)

J = sum_k [w_pos*(ex^2+ey^2) + w_psi*e_psi^2 + w_control*||u_in,k||^2]
其中 u_in,k 是把系统带到第 k 个被评价状态的控制；首项为零，最后一次
刚求出的 outgoing 控制不计入 100 步轨迹指标。该索引与 RSS 0121/main.m
一致，且 J 不包含 SCP 正则项 rho*||u-u_hat||^2。
权重取 params.weights (与 MATLAB 硬编码 [30,30,1]/0.3 一致, 因 config 默认相同).
"""

from collections import Counter
import numpy as np

from pipeline.params import AlgorithmParams, CPP_ALGORITHM_NAMES, original_constraint_tolerances
from pipeline.simulator import SimResult


def wrap_angle(a):
    """角度归一化到 (-pi, pi] (MATLAB mod 语义)."""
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
        # Backward-compatible fallback for older in-memory tests only.  New
        # pipeline artifacts always persist the dedicated unified timer.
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
            # 过渡兼容字段；正式报告统一读取 J。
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
        _add_execution_policy_metrics(metrics, result, params)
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
        speed_violations = int(np.sum(wheelSpeeds > vimax * (1 + 1e-6)))
        metrics['wheelSpeedViolationRatio'] = speed_violations / wheelSpeeds.size
        metrics['maxWheelSpeedViolation'] = float(
            max(0.0, np.max(wheelSpeeds) - vimax))
    else:
        metrics['wheelSpeedViolationRatio'] = float('nan')
        metrics['maxWheelSpeedViolation'] = float('nan')

    if wheelAngles is not None and wheelAngles.shape[1] > 1:
        d_angles = np.diff(wheelAngles, axis=1)
        d_angles = np.mod(d_angles + np.pi, 2 * np.pi) - np.pi
        phidot = d_angles / dt
        phidot_violations = int(np.sum(np.abs(phidot) > phidotmax * (1 + 1e-6)))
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
    # RSS 0121/main.m 在第 k 步先评价当前状态，再求新的 outgoing 控制。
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
    # 仅为旧消费者保留；新代码、rho 研究和报告必须使用 J。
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
    # Historical key ``successRate`` is retained for artifact compatibility,
    # but it means completed MPC steps / planned steps.  It is not the paper's
    # qualitative "Feasibility" column and says nothing by itself about
    # solver convergence or actuator-constraint satisfaction.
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
    # 这是论文速度比较的主口径。固定输入实验在正式测量前单独预热；闭环
    # 数据中的每个正式控制步都保留，不再事后删除前 5 步。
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

    # Keep four notions separate.  This prevents a positive fmincon exit flag
    # (or a 100-step roll-out) from being reported as physical success.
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
    metrics['realizedWheelSpeedConstraintSatisfied'] = bool(
        metrics['rolloutCompleted'] and
        metrics['wheelSpeedViolationRatio'] == 0.0)
    metrics['realizedSteeringRateConstraintSatisfied'] = bool(
        metrics['rolloutCompleted'] and
        metrics['steeringRateViolationRatio'] == 0.0)
    metrics['realizedActuatorConstraintsSatisfied'] = bool(
        metrics['realizedWheelSpeedConstraintSatisfied'] and
        metrics['realizedSteeringRateConstraintSatisfied'])

    _add_execution_policy_metrics(metrics, result, params)
    return metrics


def _add_execution_policy_metrics(metrics, result, params):
    """Apply algorithm-specific units and retain the old shared gate diagnostic."""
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
    if result.algorithm not in CPP_ALGORITHM_NAMES:
        return
    diagnostics = result.stepDiagnostics[:result.solvedCount]
    selected = [d['native_execution'] for d in diagnostics if isinstance(d,dict)
                and isinstance(d.get('native_execution'),dict)]
    optimized = [e for e in selected if e.get('kind') in (1,2)]
    metrics['selectedHpipmStatusCounts'] = dict(Counter(str(e.get('status')) for e in selected))
    metrics['optimizedControlStepCount'] = len(optimized)
    metrics['validatedFallbackStepCount'] = sum(e.get('kind') == 3 for e in selected)
    metrics['selectedSolverSuccessOptimizedStepCount'] = sum(e.get('status') == 0 for e in optimized)
    metrics['selectedNonzeroStatusOptimizedStepCount'] = sum(e.get('status') != 0 for e in optimized)
    old_checks = [d.get('old_threshold_diagnostic',{}) for d in diagnostics]
    metrics['oldSelectedHorizonChecksComplete'] = bool(len(old_checks) == result.solvedCount
        and all('execution_hard_pass' in c for c in old_checks))
    metrics['oldSelectedHorizonDiagnosticFailureCount'] = sum(c.get('execution_hard_pass') is False for c in old_checks)
    # Legacy wheelAngles starts at the first command and misses initial nu0.
    # C++ records an independent actual transition check at every control step.
    checks = [d.get('executed_actuator_check',{}) for d in diagnostics]
    complete = bool(result.solvedCount > 0 and len(checks) == result.solvedCount
                    and all(c.get('evaluated') is True for c in checks))
    metrics['realizedActuatorChecksComplete'] = complete
    if complete:
        speed_pass = [ok for c in checks for ok in c['wheel_speed_pass']]
        rate_pass = [ok for c in checks for ok in c['steering_rate_or_zero_hold_pass']]
        speeds = [speed for c in checks for speed in c['next_wheel_speeds_m_per_s']]
        rates = [rate for c in checks for rate in c['steering_rates_rad_per_s'] if rate is not None]
        metrics['wheelSpeedViolationRatio'] = sum(not ok for ok in speed_pass)/len(speed_pass)
        metrics['steeringRateViolationRatio'] = sum(not ok for ok in rate_pass)/len(rate_pass)
        metrics['maxWheelSpeedViolation'] = max(0.,max(speeds)-params.vehicle.vimax)
        metrics['maxSteeringRateViolation'] = max(0.,max(rates)-params.vehicle.phidotmax) if rates else float('nan')
        metrics['undefinedWheelOrientationTransitionCount'] = sum(sum(c['orientation_undefined']) for c in checks)
    else:
        metrics['wheelSpeedViolationRatio'] = float('nan')
        metrics['steeringRateViolationRatio'] = float('nan')
    metrics['realizedWheelSpeedConstraintSatisfied'] = bool(metrics['rolloutCompleted'] and complete and metrics['wheelSpeedViolationRatio'] == 0.)
    metrics['realizedSteeringRateConstraintSatisfied'] = bool(metrics['rolloutCompleted'] and complete and metrics['steeringRateViolationRatio'] == 0.)
    metrics['realizedActuatorConstraintsSatisfied'] = bool(metrics['realizedWheelSpeedConstraintSatisfied'] and metrics['realizedSteeringRateConstraintSatisfied'])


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
