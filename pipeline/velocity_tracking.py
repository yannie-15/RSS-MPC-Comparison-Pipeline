"""Known body-frame velocity references and executed-stage evaluation.

Sample j has timestamp j*dt. At MPC call k (one-based), row k-1 is
current time; predictions 1..K track samples k..k+K-1. No world-to-body
conversion or use of pose-reference data takes place here.
"""
from pathlib import Path
import numpy as np


def diagonal_weights(weights):
    q = np.asarray(weights.q_velocity, dtype=float)
    r = np.asarray(weights.r_control if weights.r_control is not None
                   else [weights.w_control] * 3, dtype=float)
    if (q.shape != (3,) or r.shape != (3,) or
            not np.isfinite(np.r_[q, r]).all() or np.any(q < 0) or np.any(r < 0)):
        raise ValueError('Q_v and R diagonals must be three finite nonnegative values')
    return q, r


def configure_velocity_reference(trajectory, K, dt, constant=None, csv_path=None):
    """CSV columns: time_s,vx_body_mps,vy_body_mps,omega_radps.

    Piecewise linear interpolation uses only supplied known data, with no
    extrapolation. CSV must cover through (num_steps+K-1)*dt.
    """
    if constant is not None and csv_path is not None:
        raise ValueError('Choose either constant velocity or velocity CSV')
    times = np.arange(trajectory.num_steps + K, dtype=float) * dt
    if csv_path is not None:
        source = Path(csv_path).resolve()
        data = np.genfromtxt(source, delimiter=',', names=True, encoding='utf-8-sig')
        names = ('time_s', 'vx_body_mps', 'vy_body_mps', 'omega_radps')
        if data.dtype.names != names:
            raise ValueError('Velocity CSV header must be ' + ','.join(names))
        data = np.atleast_1d(data)
        raw_times = np.asarray(data[names[0]], dtype=float)
        values = np.vstack([data[name] for name in names[1:]])
        if (len(raw_times) < 2 or not np.isfinite(raw_times).all()
                or not np.isfinite(values).all() or np.any(np.diff(raw_times) <= 0)
                or raw_times[0] > 0 or raw_times[-1] < times[-1]):
            raise ValueError('CSV requires finite increasing timestamps covering t=0 through (steps+K-1)*dt')
        reference = np.vstack([np.interp(times, raw_times, row) for row in values])
        metadata = dict(kind='csv', source=str(source), interpolation='piecewise_linear_no_extrapolation')
    else:
        value = np.asarray(constant if constant is not None else [.5, 0., 0.], dtype=float)
        if value.shape != (3,) or not np.isfinite(value).all():
            raise ValueError('Constant body velocity must contain three finite values')
        reference = np.repeat(value[:, None], len(times), axis=1)
        metadata = dict(kind='constant', value=value.tolist())
    trajectory.reference_body_velocity = reference
    trajectory.velocity_reference_times_s = times
    trajectory.velocity_reference_metadata = dict(
        **metadata, frame='body', components=['vx', 'vy', 'omega'],
        units=['m/s', 'm/s', 'rad/s'], timestamp_origin='initial MPC state t=0',
        shape=list(reference.shape), pose_reference_used=False)


def validate_velocity_reference(trajectory, params):
    diagonal_weights(params.weights)
    ref = np.asarray(trajectory.reference_body_velocity, dtype=float)
    times = np.asarray(trajectory.velocity_reference_times_s, dtype=float)
    needed = trajectory.num_steps + params.K
    if (ref.ndim != 2 or ref.shape[0] != 3 or ref.shape[1] < needed
            or times.shape != (ref.shape[1],) or not np.isfinite(ref).all()
            or not np.isfinite(times).all()
            or not np.allclose(times, np.arange(len(times))*params.dt, rtol=0, atol=1e-12)):
        raise ValueError('Velocity reference requires finite (3,N), N>=steps+K, timestamps j*dt in seconds')


def add_velocity_metrics(metrics, result, params):
    """Replace legacy pose-task metrics; retain shared constraint/timing data."""
    for key in ('rmse', 'maxPositionError', 'meanPositionError', 'finalPositionError',
                'rmseOrientation', 'maxOrientationError', 'pathLength',
                'J_position', 'J_heading', 'J_control_legacy_outgoing',
                'J_total_legacy_outgoing'):
        metrics.pop(key, None)
    m = result.solvedCount
    q, r = diagonal_weights(params.weights)
    ref = result.reference_body_velocity[:, 1:m+1]
    error = result.bodyVelocities - ref
    tracking = np.sum(q[:, None]*error**2, axis=0)
    control = np.sum(r[:, None]*result.executedU**2, axis=0)
    stage = tracking + control
    result.stageCosts = stage
    from pipeline.metrics import _window_metrics_6
    windows = _window_metrics_6(stage, result.solveTimes)
    native_windows = _window_metrics_6(stage, result.algorithmStepTimes)
    attempted_times = np.asarray([d.get('algorithm_step_time_s', np.nan)
                                  for d in result.stepDiagnostics], dtype=float)
    metrics.update(
        tracking_mode='velocity', velocityFrame='body',
        velocityErrorUnits=['m/s', 'm/s', 'rad/s'],
        velocityComponentRMSE=(np.sqrt(np.mean(error**2, axis=1)).tolist()
                               if m else [None]*3),
        translationalVelocityRMSE_m_per_s=(float(np.sqrt(np.mean(np.sum(error[:2]**2, axis=0))))
                                          if m else None),
        angularVelocityRMSE_rad_per_s=(float(np.sqrt(np.mean(error[2]**2))) if m else None),
        J_v=float(stage.sum()), J=float(stage.sum()), J_total=float(stage.sum()),
        trajectoryCost=float(stage.sum()), J_velocity=float(tracking.sum()),
        J_control=float(control.sum()), stageCosts=stage.tolist(),
        cumulativeTaskCosts=np.cumsum(stage).tolist(),
        taskCostScope='executed nu[k+1] vs known ref[k+1], u[k], each executed step once; excludes RSS regularization',
        taskCostComplete=bool(result.success and m == result.num_steps),
        objectiveComparisonNote='Position and velocity task costs have different definitions; do not rank modes by J',
        hpipmObjectiveScope='HPIPM internal objective of affine-translated subproblem; reference/anchor constants omitted and translation offset separate; diagnostic only',
        weightBasis='Q_v identity functional default, R existing 0.3 I unless explicitly configured; not tuned',
        windowMetrics6=windows, windowCosts6=[w['cost'] for w in windows],
        windowSolveTimes6=[w['solveTime'] for w in windows],
        windowAlgorithmTimes6=[w['solveTime'] for w in native_windows],
        attemptedAlgorithmStepCount=len(attempted_times),
        attemptedNativeAlgorithmTotalTime_s=(float(attempted_times.sum())
            if np.isfinite(attempted_times).all() else None),
        executedNativeAlgorithmTotalTime_s=float(np.sum(result.algorithmStepTimes)),
        fullTaskNativeAlgorithmTotalTime_s=(float(attempted_times.sum())
            if result.success and np.isfinite(attempted_times).all() else None))


def plot_velocity_results(result, params, out_dir, metrics=None):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    out_dir = Path(out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    m = result.solvedCount
    t = np.arange(1, m+1)*result.dt
    ref = result.reference_body_velocity[:, 1:m+1]
    labels = ['vx (m/s)', 'vy (m/s)', 'omega (rad/s)']
    files = []
    fig, axes = plt.subplots(3, 2, figsize=(10, 7), sharex=True)
    for i in range(3):
        axes[i, 0].plot(t, ref[i], '--', label='Reference')
        axes[i, 0].plot(t, result.bodyVelocities[i], label='Actual')
        axes[i, 0].set_ylabel(labels[i]); axes[i, 0].grid(True)
        axes[i, 1].plot(t, result.bodyVelocities[i]-ref[i])
        axes[i, 1].set_ylabel('Error '+labels[i]); axes[i, 1].grid(True)
    axes[0, 0].legend(); axes[-1, 0].set_xlabel('Time (s)'); axes[-1, 1].set_xlabel('Time (s)')
    fig.tight_layout(); f = out_dir/'body_velocity_tracking.png'; fig.savefig(f, dpi=150); plt.close(fig); files.append(f)
    fig, axes = plt.subplots(3, 1, figsize=(9, 7))
    checks = [d.get('independent_execution_check', {}).get('passed', {}) for d in result.stepDiagnostics]
    # Include rejected/unavailable attempts; do not hide a failed final call.
    td = np.arange(len(checks))*result.dt
    for name in ('finite', 'initial_conditions', 'local_prediction_equations',
                 'original_wheel_speed', 'original_steering_cone', 'next_wheel_speed', 'next_steering_rate'):
        axes[0].step(td, [float(c.get(name, False)) for c in checks], where='post', label=name)
    axes[0].set_ylabel('Independent check pass'); axes[0].legend(fontsize=7, ncol=3)
    axes[1].plot(t, result.wheelViolPerStep, label='Wheel excess (m/s)')
    axes[1].plot(t, result.coneViolPerStep, label='Cone excess ((m/s)^2)')
    axes[1].legend(fontsize=8); axes[1].set_ylabel('Separate quantities')
    axes[2].plot(t, result.algorithmStepTimes*1000, label='Native algorithm time (ms)')
    axes[2].legend(); axes[2].set_xlabel('Time (s)')
    for ax in axes: ax.grid(True)
    fig.tight_layout(); f = out_dir/'checks_and_timing.png'; fig.savefig(f, dpi=150); plt.close(fig); files.append(f)
    return files
