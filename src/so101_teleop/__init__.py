"""
SO101 Minimal Teleoperation Package

Lightweight inverse kinematics and teleoperation for SO101 robot arm.
"""

__version__ = "0.1.0"

from .kinematics import SO101Kinematics
from .robot import SO101Robot, RobotConfig
from .utils import apply_joint_calibration, JOINT_CALIBRATION

__all__ = [
    "SO101Kinematics",
    "SO101Robot", 
    "RobotConfig",
    "apply_joint_calibration",
    "JOINT_CALIBRATION",
]
