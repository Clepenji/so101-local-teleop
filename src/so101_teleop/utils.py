"""
Utilities for SO101 teleoperation.

Joint calibration and helper functions.
"""

from typing import Dict, Any, Optional

# Default joint calibration values
# Format: {'joint_name': {'offset': zero_position_offset, 'scale': scale_factor}}
JOINT_CALIBRATION = {
    'shoulder_pan': {'offset': 6.0, 'scale': 1.0},
    'shoulder_lift': {'offset': 2.0, 'scale': 0.97},
    'elbow_flex': {'offset': 0.0, 'scale': 1.05},
    'wrist_flex': {'offset': 0.0, 'scale': 0.94},
    'wrist_roll': {'offset': 0.0, 'scale': 0.5},
    'gripper': {'offset': 0.0, 'scale': 1.0},
}

# Joint name aliases (for compatibility with different naming conventions)
JOINT_ALIASES = {
    'joint1': 'shoulder_pan',
    'joint2': 'shoulder_lift', 
    'joint3': 'elbow_flex',
    'joint4': 'wrist_flex',
    'joint5': 'wrist_roll',
    'joint6': 'gripper',
}

# Default zero positions for all joints
ZERO_POSITIONS = {
    'shoulder_pan': 0.0,
    'shoulder_lift': 0.0,
    'elbow_flex': 0.0,
    'wrist_flex': 0.0,
    'wrist_roll': 0.0,
    'gripper': 0.0,
}

# Default home position (safe rest position)
HOME_POSITIONS = {
    'shoulder_pan': 0.0,
    'shoulder_lift': 45.0,
    'elbow_flex': -90.0,
    'wrist_flex': 45.0,
    'wrist_roll': 0.0,
    'gripper': 0.0,
}


def apply_joint_calibration(
    joint_name: str, 
    raw_position: float,
    calibration: Dict[str, Dict[str, float]] = None
) -> float:
    """
    Apply calibration offset and scale to a raw joint position.
    
    Args:
        joint_name: Name of the joint (e.g., 'shoulder_lift')
        raw_position: Raw position value from the motor
        calibration: Optional custom calibration dict, defaults to JOINT_CALIBRATION
        
    Returns:
        Calibrated position value
    """
    if calibration is None:
        calibration = JOINT_CALIBRATION
    
    # Handle aliases
    if joint_name in JOINT_ALIASES:
        joint_name = JOINT_ALIASES[joint_name]
    
    if joint_name in calibration:
        offset = calibration[joint_name]['offset']
        scale = calibration[joint_name]['scale']
        return (raw_position - offset) * scale
    
    return raw_position


def inverse_joint_calibration(
    joint_name: str,
    calibrated_position: float,
    calibration: Dict[str, Dict[str, float]] = None
) -> float:
    """
    Convert calibrated position back to raw motor position.
    
    Args:
        joint_name: Name of the joint
        calibrated_position: Calibrated position value
        calibration: Optional custom calibration dict
        
    Returns:
        Raw position value for the motor
    """
    if calibration is None:
        calibration = JOINT_CALIBRATION
    
    if joint_name in JOINT_ALIASES:
        joint_name = JOINT_ALIASES[joint_name]
    
    if joint_name in calibration:
        offset = calibration[joint_name]['offset']
        scale = calibration[joint_name]['scale']
        return (calibrated_position / scale) + offset
    
    return calibrated_position


def normalize_joint_name(name: str) -> str:
    """
    Normalize joint name to standard format.
    
    Args:
        name: Joint name in any format (may include .pos suffix)
        
    Returns:
        Normalized joint name
    """
    # Remove common suffixes
    name = name.removesuffix('.pos').removesuffix('.vel').removesuffix('.torque')
    
    # Handle aliases
    if name in JOINT_ALIASES:
        return JOINT_ALIASES[name]
    
    return name


def clamp(value: float, min_val: float, max_val: float) -> float:
    """Clamp a value to a range."""
    return max(min_val, min(max_val, value))


def lerp(start: float, end: float, t: float) -> float:
    """Linear interpolation between two values."""
    return start + (end - start) * clamp(t, 0.0, 1.0)


class PController:
    """
    Simple proportional controller for smooth joint movements.
    
    Example:
        controller = PController(kp=0.5, max_output=10.0)
        output = controller.compute(current=30.0, target=45.0)
    """
    
    def __init__(self, kp: float = 0.5, max_output: float = None):
        """
        Initialize P controller.
        
        Args:
            kp: Proportional gain
            max_output: Maximum output magnitude (optional)
        """
        self.kp = kp
        self.max_output = max_output
    
    def compute(self, current: float, target: float) -> float:
        """
        Compute control output.
        
        Args:
            current: Current position
            target: Target position
            
        Returns:
            New position to command
        """
        error = target - current
        output = self.kp * error
        
        if self.max_output is not None:
            output = clamp(output, -self.max_output, self.max_output)
        
        return current + output
    
    def is_at_target(self, current: float, target: float, threshold: float = 1.0) -> bool:
        """Check if current position is close enough to target."""
        return abs(target - current) < threshold
