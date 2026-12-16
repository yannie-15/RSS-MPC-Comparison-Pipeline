"""C++ RSS 的参考输入、闭环仿真与结果保存。

默认入口 proposed-2iter-cpp 使用 K=20、两轮 RSS 和单精度 SPEED_ABS。
proposed-3iter-cpp 默认运行三轮。通过 --tracking-mode 选择位置或速度跟踪。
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
