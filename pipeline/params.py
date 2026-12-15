"""C++ RSS 仿真参数与任务权重。"""

from dataclasses import dataclass, field, asdict
import numpy as np

# tau: 离散化步长 (论文 IV-A: 0.01 s), 固定常量
DT = 0.01

CPP_DEFAULT_HPIPM_MODE = 'speed_abs'
CPP_DEFAULT_HORIZON = 20
CPP_ALGORITHM_NAMES = ('proposed-2iter-cpp', 'proposed-3iter-cpp')
NEXT_ACTUATOR_RELATIVE_FACTOR = 1.0 + 1e-6
WHEEL_ORIENTATION_TINY_SPEED = 1e-12


def original_constraint_tolerances(algorithm: str) -> dict:
    """Physical excess tolerances with separate units for each quantity."""
    return {
        'wheel_excess_m_per_s': (
            1e-5 if str(algorithm).lower() in CPP_ALGORITHM_NAMES else 1e-6),
        'cone_excess_m2_per_s2': 1e-6,
    }


def prediction_horizon(algorithm: str, value=None) -> int:
    """Use the default horizon for both tracking tasks."""
    if value is None:
        return CPP_DEFAULT_HORIZON
    horizon = int(value)
    if horizon != value or horizon < 1:
        raise ValueError('K must be a positive integer')
    return horizon


@dataclass
class VehicleParams:
    """车辆几何与轮速、转向速率上限。"""
    Lx: float = 0.655
    Ly: float = 0.335
    vimax: float = 5.0          # z_max: 最大轮速 (m/s), 论文 (20b)
    phidotmax: float = 5.0 * np.pi  # omega_max: 最大转向角速率 (rad/s), 论文 (5)
    wheel_pos: np.ndarray = field(default=None, repr=False)  # (N,2) 各轮位置 [dx, dy]

    def __post_init__(self):
        if self.wheel_pos is None:
            a = self.Lx / 2.0
            b = self.Ly / 2.0
            self.wheel_pos = np.array([
                [a, b],
                [-a, b],
                [-a, -b],
                [a, -b],
            ], dtype=np.float64)

    @property
    def num_wheels(self) -> int:
        return int(self.wheel_pos.shape[0])

    def to_dict(self) -> dict:
        return {
            'Lx': float(self.Lx),
            'Ly': float(self.Ly),
            'vimax': float(self.vimax),
            'phidotmax': float(self.phidotmax),
            'wheel_pos': self.wheel_pos.tolist(),
        }


@dataclass
class CostWeights:
    """代价函数权重 (论文公式 18) 与 RSS 正则化 (论文 17)."""
    w_pos: float = 30.0     # Q 位置分量
    w_psi: float = 1.0      # Q 姿态分量
    w_control: float = 0.3  # R 对角元
    rho: float = 0.01       # RSS 强凸正则化
    # Functional defaults, not tuned: body vx/vy (m/s), yaw rate (rad/s).
    q_velocity: tuple = (1.0, 1.0, 1.0)
    r_control: tuple = None  # None selects w_control * I.

    def to_dict(self) -> dict:
        return asdict(self)


@dataclass
class SolverSettings:
    """HPIPM uses native defaults for the selected mode. Numeric slots are reserved."""
    mode: str = CPP_DEFAULT_HPIPM_MODE
    tol: float = 0.
    iter_max: int = 0
    mu0: float = 0.
    warm_start: int = 0
    integrator: str = 'euler'

    def to_dict(self) -> dict:
        return asdict(self)


def cpp_solver_settings(mode=None, integrator: str = 'euler') -> SolverSettings:
    return SolverSettings(mode=str(mode or CPP_DEFAULT_HPIPM_MODE).lower(), integrator=integrator)


@dataclass
class AlgorithmParams:
    """每步求解参数；main.py 明确填入所选 C++ 入口的 K、outer 和模式。"""
    K: int = CPP_DEFAULT_HORIZON
    dt: float = DT                              # 离散化步长 (固定 0.01)
    vehicle: VehicleParams = field(default_factory=VehicleParams)
    weights: CostWeights = field(default_factory=CostWeights)
    solver: SolverSettings = field(default_factory=SolverSettings)
    # 每个 C++ 入口会按名称显式设置 outer 预算，避免名称与行为错配。
    max_iter: int = 2
    # C++ 桥只接受一个固定值或完全相同的重复值。
    rho_schedule: list = None
    tracking_mode: str = 'position'

    def to_dict(self) -> dict:
        return {
            'K': int(self.K),
            'dt': float(self.dt),
            'max_iter': int(self.max_iter),
            'vehicle': self.vehicle.to_dict(),
            'weights': self.weights.to_dict(),
            'solver': self.solver.to_dict(),
            'rho_schedule': (list(self.rho_schedule)
                             if self.rho_schedule else None),
            'tracking_mode': self.tracking_mode,
        }


@dataclass
class RunConfig:
    """单次 pipeline 运行的完整配置 (写入 run_config.json)."""
    seed_id: int                                # 场景 seed (seedid)
    algorithm: str                              # ALGORITHMS 注册表中的公开算法名
    K: int                                      # 预测时域
    dt: float = DT                              # 固定 0.01
    num_steps: int = 0                          # 闭环仿真总步数 (场景决定)
    trajectory_source: str = ''                 # 场景来源 ('scenario_bank' / 'paper_fixed')
    scenario_name: str = ''
    algorithm_params: AlgorithmParams = field(default_factory=AlgorithmParams)

    def to_dict(self) -> dict:
        return {
            'seed_id': int(self.seed_id),
            'algorithm': self.algorithm,
            'K': int(self.K),
            'dt': float(self.dt),
            'num_steps': int(self.num_steps),
            'trajectory_source': self.trajectory_source,
            'scenario_name': self.scenario_name,
            'algorithm_params': self.algorithm_params.to_dict(),
        }
