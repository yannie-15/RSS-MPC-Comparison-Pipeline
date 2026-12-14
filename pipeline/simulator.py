"""C++ RSS 的闭环仿真器：原始 plant 动力学与独立执行检查。

两个入口共用持久 C++ Planner<K,4>，分别最多进行两轮或三轮 RSS。
位置任务使用六维原生状态，速度任务使用三维原生状态；Python 负责
参考输入、plant 推进、结果记录和独立检查，优化控制计算在 C++ 内完成。
"""

from dataclasses import dataclass, field
from typing import Callable, Dict, List, Optional
import time
import numpy as np

from pipeline.params import (AlgorithmParams, DT,
                             cpp_solver_settings, original_constraint_tolerances,
                             prediction_horizon,
                             NEXT_ACTUATOR_RELATIVE_FACTOR,
                             WHEEL_ORIENTATION_TINY_SPEED)
from pipeline.dynamics import (compute_wheel_outputs, propagate_state,
                               propagate_state_ode45, wheel_matrices)
from pipeline.trajectory_generator import Trajectory

# 两个原生入口共用同一 C++ 控制器，名称明确各自的外层预算。
CPP_ALGORITHM_OUTER_ITERATIONS = {
    'proposed-2iter-cpp': 2,
    'proposed-3iter-cpp': 3,
}
# Compatibility export for older callers: zero means no caller-supplied cap.
# Actual limits are obtained from HPIPM's selected-mode parameter object.
CPP_ALGORITHM_INNER_ITERATION_LIMITS = {
    name: 0 for name in CPP_ALGORITHM_OUTER_ITERATIONS
}
CPP_ALGORITHMS = tuple(CPP_ALGORITHM_OUTER_ITERATIONS)
ALGORITHMS: Dict[str, Optional[Callable]] = {name: None for name in CPP_ALGORITHMS}


@dataclass
class SimResult:
    """闭环仿真输出与完整每步诊断。"""
    algorithm: str
    scenario_name: str
    seed_id: int
    path: np.ndarray                    # (3, N) 参考轨迹
    num_steps: int                      # 计划步数
    dt: float
    states: np.ndarray = None           # (3, M+1) 世界系位姿序列
    worldVelocities: np.ndarray = None  # (3, M)
    bodyVelocities: np.ndarray = None   # (3, M)
    executedU: np.ndarray = None        # (3, M)
    wheelSpeeds: np.ndarray = None      # (num_wheels, M)
    wheelAngles: np.ndarray = None      # (num_wheels, M)
    solveTimes: np.ndarray = None       # (M,) 每步 SCP 总求解时长
    algorithmStepTimes: np.ndarray = None  # (M,) 完整原生算法时间（统一主指标）
    iterations: np.ndarray = None       # (M,) 真实 solver 调用数
    stepFailed: np.ndarray = None       # (M,) bool
    stepFinite: np.ndarray = None       # (M,) bool
    stepApproximate: np.ndarray = None  # (M,) bool
    incumbentTypes: List[str] = field(default_factory=list)
    wheelViolPerStep: np.ndarray = None  # (M,) 原始轮速约束违反
    coneViolPerStep: np.ndarray = None   # (M,) 原始转向锥约束违反
    stageCosts: np.ndarray = None        # (M,) incoming-u 逐步实际执行代价
    stepDiagnostics: List[dict] = field(default_factory=list)  # 每步完整诊断
    timings: dict = field(default_factory=dict)  # bridge/closed-loop phase timing
    success: bool = True
    failureReason: str = ''
    firstFailStep: int = 0
    solvedCount: int = 0
    backendSource: Optional[dict] = None  # optional source import provenance
    tracking_mode: str = 'position'
    reference_body_velocity: np.ndarray = None
    velocity_reference_times_s: np.ndarray = None
    prediction_horizon: int = 6

    @property
    def numWheels(self) -> int:
        return int(self.wheelSpeeds.shape[0])


def simulate(trajectory: Trajectory, algorithm: str,
             params: Optional[AlgorithmParams] = None,
             verbose: bool = True,
             algorithm_warmup_calls: int = 0,
             step_timing_callback: Optional[Callable[[dict], None]] = None,
             warmup_completed_callback: Optional[Callable[[dict], None]] = None,
             rollout_completed_callback: Optional[Callable[[dict], None]] = None,
             step_observer: Optional[Callable[[str, dict], None]] = None,
             ) -> SimResult:
    """闭环仿真入口.

    输入:
        trajectory : trajectory_generator.make_trajectory 输出 (含场景/轮子参数)
        algorithm  : 注册算法名（正式 4 算法及 proposed 回归变体）
        params     : AlgorithmParams (None 则默认; vehicle 会被场景参数覆盖)
        verbose    : 透传给控制函数的打印开关

    仿真器使用原始动力学 (propagate_state / compute_wheel_outputs) 推进闭环,
    算法只提供每步控制增量; 场景的轮子参数 (wheel_pos/vimax/phidotmax)
    覆盖 params.vehicle, 保证与参考场景一致.
    params.solver.integrator='ode45' 时状态推进改用 scipy RK45
    (dynamics.propagate_state_ode45)；默认使用原有 Euler plant。
    """
    algorithm = algorithm.lower()
    if algorithm not in ALGORITHMS:
        raise ValueError(
            f'不支持算法: {algorithm} (可用: {list(ALGORITHMS)})')
    control_fn = ALGORITHMS[algorithm]
    bridge = None
    # Resolve defaults before constructing the persistent native bridge.
    if params is None:
        params = AlgorithmParams(
            K=prediction_horizon(algorithm),
            max_iter=CPP_ALGORITHM_OUTER_ITERATIONS.get(
                algorithm, AlgorithmParams().max_iter),
            solver=cpp_solver_settings())

    # 场景参数覆盖: 轨迹生成器给出的车辆 (轮子) 参数优先 (CLI --vimax/--phidotmax
    # 的覆盖已写入 trajectory.vehicle; 在创建 C++ 桥接前生效)
    params = AlgorithmParams(
        K=params.K, dt=params.dt, vehicle=trajectory.vehicle,
        weights=params.weights, solver=params.solver, max_iter=params.max_iter,
        rho_schedule=params.rho_schedule, tracking_mode=params.tracking_mode)

    if params.tracking_mode not in ('position', 'velocity'):
        raise ValueError('tracking_mode must be position or velocity')
    if params.tracking_mode == 'velocity':
        if algorithm not in CPP_ALGORITHMS:
            raise ValueError('velocity tracking currently requires a C++ RSS algorithm')
        from pipeline.velocity_tracking import validate_velocity_reference
        validate_velocity_reference(trajectory, params)

    bridge_init_time = 0.0
    if control_fn is None:
        bridge_init_start = time.perf_counter()
        if algorithm in CPP_ALGORITHMS:
            expected_outer_iterations = (
                CPP_ALGORITHM_OUTER_ITERATIONS[algorithm])
            if int(params.max_iter) != expected_outer_iterations:
                raise ValueError(
                    f'{algorithm} requires --iters '
                    f'{expected_outer_iterations}; received '
                    f'{params.max_iter}. Use the entry whose name matches '
                    'the requested refinement count.')
            from pipeline.cpp_algorithm import CppAlgorithmBridge
            bridge = CppAlgorithmBridge(
                trajectory, params, verbose=verbose)
            control_fn = (bridge.control_velocity if params.tracking_mode == 'velocity'
                          else bridge.control)
        bridge_init_time = time.perf_counter() - bridge_init_start
    backend_source = getattr(bridge, 'backend_source', None)

    # ================= ode45 积分模式 (真实动力学高保真积分) =================
    # plant 侧积分模式 (算法求解与内部预测模型零改动): 默认 euler 保持 golden
    # 口径; ode45 时状态推进改用 dynamics.propagate_state_ode45
    # (scipy RK45 单步积分论文式 (1), 步内 nu 零阶保持).
    use_ode45 = params.solver.integrator == 'ode45'

    dt = float(params.dt)
    num_steps = int(trajectory.num_steps)
    num_wheels = trajectory.vehicle.num_wheels
    wheel_pos = np.asarray(trajectory.vehicle.wheel_pos, dtype=np.float64)

    path = np.asarray(trajectory.path, dtype=np.float64)
    controller_reference = (trajectory.reference_body_velocity
                            if params.tracking_mode == 'velocity' else path)

    state = np.asarray(trajectory.initial_state, dtype=np.float64).flatten()
    last_body_velocity = np.asarray(trajectory.initial_velocity,
                                    dtype=np.float64).flatten()

    # ================= 预分配 =================
    states = np.zeros((3, num_steps + 1))
    worldVelocities = np.zeros((3, num_steps))
    bodyVelocities = np.zeros((3, num_steps))
    wheelSpeeds = np.zeros((num_wheels, num_steps))
    wheelAngles = np.zeros((num_wheels, num_steps))
    executedU = np.zeros((3, num_steps))

    solveTimes = np.zeros(num_steps)
    algorithmStepTimes = np.full(num_steps, np.nan, dtype=np.float64)
    stepIterations = np.zeros(num_steps, dtype=np.int64)
    stepFinite = np.ones(num_steps, dtype=bool)
    stepFailed = np.zeros(num_steps, dtype=bool)
    stepApproximate = np.zeros(num_steps, dtype=bool)
    stepSolverCallCount = np.zeros(num_steps, dtype=np.int64)
    stepWheelViol = np.zeros(num_steps)
    stepConeViol = np.zeros(num_steps)
    stepIncumbentType: List[str] = [''] * num_steps
    stepDiagnostics: List[dict] = []

    success = True
    failure_reason = ''
    solved_count = 0
    first_fail_step = 0

    states[:, 0] = state

    # ================= 原生算法预热（不推进 plant、不计入主指标） =================
    # 预热调用使用第 1 步完全相同的输入，输出被丢弃，闭环初态随后保持不变。
    # C++ Planner.calculate 每次都会重置 anchor/result，不传递预热优化解。
    warmup_times: List[float] = []
    warmup_controls: List[np.ndarray] = []
    warmup_start = time.perf_counter()
    try:
        for _ in range(max(0, int(algorithm_warmup_calls))):
            warm_u, warm_world, warm_body, warm_diag = control_fn(
                controller_reference, 1, last_body_velocity.copy(), state.copy(), params, False)
            warm_first = np.asarray(warm_u, dtype=np.float64)[:, 0]
            if not (np.all(np.isfinite(warm_first))
                    and np.all(np.isfinite(warm_world))
                    and np.all(np.isfinite(warm_body))):
                raise RuntimeError('algorithm warm-up returned NaN/Inf')
            warmup_controls.append(warm_first.copy())
            warmup_times.append(float(
                warm_diag.get('algorithm_step_time_s', float('nan'))))
    except Exception:
        if bridge is not None:
            bridge.close()
        raise
    warmup_wall_time = time.perf_counter() - warmup_start
    if warmup_controls:
        warmup_control_max_range = float(np.max(
            np.ptp(np.vstack(warmup_controls), axis=0)))
    else:
        warmup_control_max_range = 0.0
    if warmup_completed_callback is not None:
        warmup_completed_callback({
            'algorithm_warmup_calls': int(max(0, algorithm_warmup_calls)),
            'algorithm_warmup_wall_s': float(warmup_wall_time),
            'algorithm_warmup_native_times_s': warmup_times,
            'algorithm_warmup_control_max_range': warmup_control_max_range,
        })

    # ================= 闭环仿真 =================
    closed_loop_start = time.perf_counter()
    for k in range(1, num_steps + 1):
        try:
            if step_observer is not None:
                step_observer('started', {'step': k, 'pose_before': state.copy(),
                    'body_velocity_before': last_body_velocity.copy()})
            # ---- 调用算法 (传入 path/步号/车体速度/位姿/参数) ----
            u_full, world_velocity, body_velocity, diagnostics = control_fn(
                controller_reference, k, last_body_velocity, state, params, verbose)

            if not isinstance(diagnostics, dict):
                raise TypeError('控制器 diagnostics 必须为 dict')
            u = u_full[:, 0]
            solve_time = float(diagnostics.get('total_solve_time', float('nan')))
            algorithm_step_time = float(diagnostics.get(
                'algorithm_step_time_s', float('nan')))
            iter_num = int(diagnostics.get('solver_call_count', 0))

            solveTimes[k - 1] = solve_time
            algorithmStepTimes[k - 1] = algorithm_step_time
            stepIterations[k - 1] = iter_num
            stepSolverCallCount[k - 1] = iter_num

            # Stream one compact timing record before any failure-triggered
            # break. The batch runner can retain completed calls even when an
            # external deadline kills a long interior-point run.
            if step_timing_callback is not None:
                step_timing_callback({
                    'step': int(k),
                    'algorithm_step_time_s': algorithm_step_time,
                    'legacy_solver_core_time_s': solve_time,
                    'solver_call_count': iter_num,
                    'step_failed': bool(diagnostics.get(
                        'step_failed', False)),
                    'step_approximate': bool(diagnostics.get(
                        'step_approximate', False)),
                    'algorithm_time_source': diagnostics.get(
                        'algorithm_time_source'),
                    'algorithm_time_scope': diagnostics.get(
                        'algorithm_time_scope'),
                })

            # ---- 统一复核实际执行的一步物理约束 ----
            # solver 自报的是完整预测序列且各实现口径可能不同；这里对所有
            # 算法用同一原始双线性公式复核 nu_0 -> nu_1，并将二者分开保存。
            solver_wheel = diagnostics.get('orig_wheel_viol_final')
            solver_cone = diagnostics.get('orig_cone_viol_final')
            executed_wheel, executed_cone = _executed_constraint_violation(
                last_body_velocity, body_velocity, params)
            if solver_wheel is not None:
                diagnostics['solver_reported_orig_wheel_viol_final'] = solver_wheel
            if solver_cone is not None:
                diagnostics['solver_reported_orig_cone_viol_final'] = solver_cone
            diagnostics['executed_wheel_violation'] = executed_wheel
            diagnostics['executed_cone_violation'] = executed_cone
            physical_tolerances = original_constraint_tolerances(algorithm)
            diagnostics['executed_feasibility_tolerance'] = (
                physical_tolerances['wheel_excess_m_per_s']
                if physical_tolerances['wheel_excess_m_per_s'] == physical_tolerances['cone_excess_m2_per_s2']
                else None)
            diagnostics['executed_wheel_excess_tolerance_m_per_s'] = physical_tolerances['wheel_excess_m_per_s']
            diagnostics['executed_cone_excess_tolerance_m2_per_s2'] = physical_tolerances['cone_excess_m2_per_s2']
            diagnostics['executed_physical_feasible_old_threshold_diagnostic'] = bool(
                np.isfinite([executed_wheel, executed_cone]).all() and
                executed_wheel <= 1.0e-6 and executed_cone <= 1.0e-6)
            diagnostics['executed_physical_feasible'] = bool(
                np.isfinite([executed_wheel, executed_cone]).all() and
                executed_wheel <= physical_tolerances['wheel_excess_m_per_s'] and
                executed_cone <= physical_tolerances['cone_excess_m2_per_s2'])
            if algorithm in CPP_ALGORITHMS:
                actuator_check = _executed_actuator_check(
                    last_body_velocity, body_velocity, u_full, params)
                diagnostics['executed_actuator_check'] = actuator_check
                if not (diagnostics['executed_physical_feasible'] and actuator_check['passed']):
                    diagnostics['step_failed'] = True
                    diagnostics['failure_reason'] = 'Independent actual C++ execution transition failed a physical/actuator hard check'
            stepWheelViol[k - 1] = executed_wheel
            stepConeViol[k - 1] = executed_cone
            stepDiagnostics.append(diagnostics)

            # ---- 记录 solver incumbent 类型（与物理复核保持独立） ----
            if 'incumbent_type' in diagnostics:
                stepIncumbentType[k - 1] = diagnostics['incumbent_type']
            if diagnostics.get('step_approximate', False):
                stepApproximate[k - 1] = True

            # ---- 检查 step_failed: 不得忽略 ----
            if diagnostics.get('step_failed', False):
                stepFailed[k - 1] = True
                stepFinite[k - 1] = False
                if first_fail_step == 0:
                    first_fail_step = k
                success = False
                failure_reason = str(diagnostics.get(
                    'failure_reason', 'diagnostics.step_failed=true'))
                if step_observer is not None:
                    step_observer('completed', {'step': k, 'executed': False,
                        'pose_before': state.copy(), 'pose_after': state.copy(),
                        'diagnostics': diagnostics})
                print(f'[{algorithm}: step {k}] STEP FAILED: {failure_reason}')
                break

            # ---- 记录实际求解次数；不能更新锚点时外层允许提前结束 ----
            if iter_num != params.max_iter:
                print(f'[{algorithm}: step {k}] 警告: solver_call_count='
                      f'{iter_num} (预期 {params.max_iter})')

            # ---- 解有限性检查 ----
            step_ok = True
            fail_reason = ''
            if not np.all(np.isfinite(world_velocity)):
                step_ok = False
                fail_reason = 'worldVelocity contains NaN/Inf'
            if not np.all(np.isfinite(u)):
                step_ok = False
                if not fail_reason:
                    fail_reason = 'u contains NaN/Inf'
            stepFinite[k - 1] = step_ok

            if not step_ok:
                stepFailed[k - 1] = True
                print(f'[Step {k}: {algorithm}] 求解器诊断: {fail_reason}')
                # 仍继续执行, 但记录为失败步

            # ---- 执行控制: 轮子正运动学 (原始动力学) ----
            wheel_speed, wheel_angle = compute_wheel_outputs(body_velocity,
                                                             wheel_pos)

            executedU[:, k - 1] = u
            states[:, k - 1] = state
            worldVelocities[:, k - 1] = world_velocity
            bodyVelocities[:, k - 1] = body_velocity
            wheelSpeeds[:, k - 1] = wheel_speed
            wheelAngles[:, k - 1] = wheel_angle
            solved_count += 1

            # ---- 推进状态 (原始动力学: Euler 默认 / ode45 高保真) ----
            if use_ode45:
                # ode45 分支: 接收车体系速度 nu (步内零阶保持, 论文式 1);
                # 积分在算法 solveTimes 计时区间之外, 不污染耗时统计
                state = propagate_state_ode45(state, body_velocity, dt)
            else:
                # 默认 Euler (golden 基准口径): 接收世界速度 R(psi)*nu
                state = propagate_state(state, world_velocity, dt)
            last_body_velocity = body_velocity
            states[:, k] = state
            if step_observer is not None:
                step_observer('completed', {'step': k, 'executed': True,
                    'pose_before': states[:, k-1].copy(), 'pose_after': state.copy(),
                    'diagnostics': diagnostics})

        except Exception as exc:   # noqa: BLE001 - persist failed calls
            import traceback
            stepFailed[k - 1] = True
            stepFinite[k - 1] = False
            if first_fail_step == 0:
                first_fail_step = k
            success = False
            failure_reason = ''.join(
                traceback.format_exception_only(type(exc), exc)).strip()
            if len(stepDiagnostics) < k:
                stepDiagnostics.append({
                    'backend': 'cpp-ctypes',
                    'step': int(k),
                    'step_failed': True,
                    'step_approximate': False,
                    'incumbent_type': 'none',
                    'failure_reason': failure_reason,
                    'exception_type': type(exc).__name__,
                    'exception_traceback': traceback.format_exc(),
                })
            print(f'[{algorithm}: step {k}] EXCEPTION: {exc}')
            if step_observer is not None:
                step_observer('exception', {'step': k, 'executed': False,
                    'pose_before': state.copy(), 'pose_after': state.copy(),
                    'diagnostics': stepDiagnostics[-1]})
            traceback.print_exc()
            break

    closed_loop_time = time.perf_counter() - closed_loop_start
    if rollout_completed_callback is not None:
        rollout_completed_callback({
            'closed_loop_s': float(closed_loop_time),
            'solved_count': int(solved_count),
            'planned_steps': int(num_steps),
            'success': bool(success),
            'failure_reason': failure_reason,
        })

    # ================= 关闭 C++ bridge 会话 =================
    bridge_close_start = time.perf_counter()
    if bridge is not None:
        bridge.close()
    bridge_close_time = time.perf_counter() - bridge_close_start

    # ================= 截断到实际完成步数 =================
    if solved_count == 0:
        states = states[:, :1]
        worldVelocities = np.zeros((3, 0))
        bodyVelocities = np.zeros((3, 0))
        executedU = np.zeros((3, 0))
        wheelSpeeds = np.zeros((num_wheels, 0))
        wheelAngles = np.zeros((num_wheels, 0))
        solveTimes = np.zeros(0)
        algorithmStepTimes = np.zeros(0)
        stepIterations = stepIterations[:0]
        stepFinite = stepFinite[:0]
        stepFailed = stepFailed[:0]
        stepApproximate = stepApproximate[:0]
        stepWheelViol = stepWheelViol[:0]
        stepConeViol = stepConeViol[:0]
        stepIncumbentType = []
    else:
        states = states[:, :solved_count + 1]
        worldVelocities = worldVelocities[:, :solved_count]
        bodyVelocities = bodyVelocities[:, :solved_count]
        executedU = executedU[:, :solved_count]
        wheelSpeeds = wheelSpeeds[:, :solved_count]
        wheelAngles = wheelAngles[:, :solved_count]
        solveTimes = solveTimes[:solved_count]
        algorithmStepTimes = algorithmStepTimes[:solved_count]
        stepIterations = stepIterations[:solved_count]
        stepFinite = stepFinite[:solved_count]
        stepFailed = stepFailed[:solved_count]
        stepApproximate = stepApproximate[:solved_count]
        stepWheelViol = stepWheelViol[:solved_count]
        stepConeViol = stepConeViol[:solved_count]
        stepIncumbentType = stepIncumbentType[:solved_count]

    n_valid_steps = int(np.sum(~stepFailed)) if solved_count > 0 else 0

    return SimResult(
        algorithm=algorithm,
        scenario_name=trajectory.scenario_name,
        seed_id=trajectory.seed_id,
        path=path,
        num_steps=num_steps,
        dt=dt,
        states=states,
        worldVelocities=worldVelocities,
        bodyVelocities=bodyVelocities,
        executedU=executedU,
        wheelSpeeds=wheelSpeeds,
        wheelAngles=wheelAngles,
        solveTimes=solveTimes,
        algorithmStepTimes=algorithmStepTimes,
        iterations=stepIterations,
        stepFailed=stepFailed,
        stepFinite=stepFinite,
        stepApproximate=stepApproximate,
        incumbentTypes=stepIncumbentType,
        wheelViolPerStep=stepWheelViol,
        coneViolPerStep=stepConeViol,
        stepDiagnostics=stepDiagnostics,
        timings={
            'bridge_init_s': float(bridge_init_time),
            'algorithm_warmup_calls': int(max(0, algorithm_warmup_calls)),
            'algorithm_warmup_wall_s': float(warmup_wall_time),
            'algorithm_warmup_native_times_s': warmup_times,
            'algorithm_warmup_control_max_range': warmup_control_max_range,
            'closed_loop_s': float(closed_loop_time),
            'bridge_close_s': float(bridge_close_time),
        },
        success=success,
        failureReason=failure_reason,
        firstFailStep=first_fail_step,
        solvedCount=solved_count,
        backendSource=backend_source,
        tracking_mode=params.tracking_mode,
        reference_body_velocity=getattr(trajectory, 'reference_body_velocity', None),
        velocity_reference_times_s=getattr(trajectory, 'velocity_reference_times_s', None),
        prediction_horizon=params.K,
    )


def _executed_actuator_check(previous_velocity, current_velocity, controls,
                             params: AlgorithmParams) -> dict:
    """Independently validate the actual transition, including the first step."""
    result = dict(evaluated=False, passed=False,
                  relative_factor=NEXT_ACTUATOR_RELATIVE_FACTOR)
    try:
        previous = np.asarray(previous_velocity, dtype=np.float64).reshape(3)
        current = np.asarray(current_velocity, dtype=np.float64).reshape(3)
        controls = np.asarray(controls, dtype=np.float64)
        if controls.shape != (3, params.K) or not all(np.isfinite(a).all() for a in (previous,current,controls)):
            raise ValueError('Actual actuator inputs or controls are invalid')
        if not np.array_equal(current, previous + controls[:, 0]):
            raise ValueError('Actual command differs from nu0 + u0')
        dt, vmax, phidot = float(params.dt), float(params.vehicle.vimax), float(params.vehicle.phidotmax)
        if not (np.isfinite([dt,vmax,phidot]).all() and dt > 0 and vmax > 0 and phidot >= 0):
            raise ValueError('Actual actuator limits are invalid')
        matrices = np.asarray(wheel_matrices(params.vehicle.wheel_pos))
        with np.errstate(over='ignore',invalid='ignore',divide='ignore'):
            old = matrices @ previous
            new = matrices @ current
            old_speeds = np.hypot(old[:,0],old[:,1])
            speeds = np.hypot(new[:,0],new[:,1])
            delta = (np.arctan2(new[:,1],new[:,0])-np.arctan2(old[:,1],old[:,0])+np.pi) % (2*np.pi)-np.pi
            rates = np.abs(delta)/dt
        if not all(np.isfinite(a).all() for a in (old,new,old_speeds,speeds,rates)):
            raise ValueError('Actual actuator calculation is nonfinite')
        tiny = (old_speeds <= WHEEL_ORIENTATION_TINY_SPEED) | (speeds <= WHEEL_ORIENTATION_TINY_SPEED)
        zero_hold = bool(np.all(controls == 0.))
        speed_pass = speeds <= vmax * NEXT_ACTUATOR_RELATIVE_FACTOR
        rate_pass = np.where(tiny,zero_hold,rates <= phidot * NEXT_ACTUATOR_RELATIVE_FACTOR)
        result.update(evaluated=True,passed=bool(np.all(speed_pass & rate_pass)),
            wheel_speed_pass=speed_pass.tolist(),steering_rate_or_zero_hold_pass=rate_pass.tolist(),
            next_wheel_speeds_m_per_s=speeds.tolist(),
            steering_rates_rad_per_s=[None if tiny[i] else float(rates[i]) for i in range(len(tiny))],
            orientation_undefined=tiny.tolist(),zero_increment_sequence=zero_hold)
    except (ValueError,TypeError,OverflowError) as error:
        result['invalid_reason']=str(error)
    return result


def _executed_constraint_violation(previous_velocity: np.ndarray,
                                   current_velocity: np.ndarray,
                                   params: AlgorithmParams):
    """Original physical constraints for one actually executed transition.

    Wheel: ``max_n ||H_n nu_1|| - vmax``.  Steering cone: the exact paper
    constraint ``-(H_n nu_0)' R_i (H_n nu_1)`` for both rotations.
    Returned violations are clipped below at zero.
    """
    previous = np.asarray(previous_velocity, dtype=np.float64).reshape(3)
    current = np.asarray(current_velocity, dtype=np.float64).reshape(3)
    if not (np.all(np.isfinite(previous)) and np.all(np.isfinite(current))):
        return float('inf'), float('inf')

    matrices = wheel_matrices(params.vehicle.wheel_pos)
    wheel_violation = max(
        [0.0] + [float(np.linalg.norm(matrix @ current) -
                       params.vehicle.vimax) for matrix in matrices])

    angle = float(params.dt * params.vehicle.phidotmax)
    rotation_1 = np.array([
        [np.sin(angle), -np.cos(angle)],
        [np.cos(angle), np.sin(angle)],
    ], dtype=np.float64)
    rotations = (rotation_1, rotation_1.T)
    cone_violation = 0.0
    for matrix in matrices:
        old_wheel = matrix @ previous
        new_wheel = matrix @ current
        for rotation in rotations:
            cone_violation = max(
                cone_violation,
                -float(old_wheel @ rotation @ new_wheel))
    return float(wheel_violation), float(cone_violation)
