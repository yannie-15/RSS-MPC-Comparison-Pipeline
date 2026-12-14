"""C++ RSS 的参考输入、闭环仿真与结果保存。

默认原生入口 proposed-2iter-cpp：K=20、最多两轮 RSS、SPEED_ABS 原生默认参数。
proposed-3iter-cpp 提供明确的三轮预算。位置任务使用六维状态，速度任务
使用三维状态；通过 tracking-mode 切换，结果保存到 results/pipeline。
"""

from pipeline.params import DT, VehicleParams, CostWeights, AlgorithmParams, RunConfig
from pipeline.dynamics import (
    rotation_matrix,
    propagate_state,
    compute_wheel_outputs,
    wheel_matrices,
)

__all__ = [
    'DT', 'VehicleParams', 'CostWeights', 'AlgorithmParams', 'RunConfig',
    'rotation_matrix', 'propagate_state',
    'compute_wheel_outputs', 'wheel_matrices',
]
