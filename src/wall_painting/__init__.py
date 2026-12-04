"""Source-grounded educational robotics reconstruction, not physical robot software."""
from .kinematics import LEGACY_DH_SI, forward_kinematics, joint_positions, geometric_jacobian
from .coverage import Wall, raster_path, idealized_coverage
from .pose_ik import pose_ik, PoseIKResult
from .task import TaskSettings, TaskResult, simulate_task
from .tracking import position_only_joint_samples, TrackingResult

__version__ = '1.0.0'
__all__ = [
    'LEGACY_DH_SI', 'forward_kinematics', 'joint_positions',
    'geometric_jacobian', 'Wall', 'raster_path', 'idealized_coverage',
    'pose_ik', 'PoseIKResult', 'TaskSettings', 'TaskResult', 'simulate_task',
    'position_only_joint_samples', 'TrackingResult',
]
