"""
SO101 Inverse and Forward Kinematics

Analytical kinematics solver for SO101 2-link robot arm.
Optimized for minimal memory footprint.

Usage:
    from so101_teleop.kinematics import SO101Kinematics
    
    kin = SO101Kinematics()
    shoulder_lift, elbow_flex = kin.inverse_kinematics(x=0.15, y=0.12)
    x, y = kin.forward_kinematics(shoulder_lift, elbow_flex)
"""

import math
from typing import Tuple, Optional


class SO101Kinematics:
    """
    Kinematics solver for SO101 robot arm.
    
    The SO101 has a 2-link arm structure where:
    - Link 1 (upper arm): shoulder_lift joint, length l1 = 0.1159m
    - Link 2 (forearm): elbow_flex joint, length l2 = 0.1350m
    
    All public methods use degrees for joint angles.
    Workspace is in the XY plane (vertical plane when base is at 0).
    """

    # Default link lengths (meters)
    DEFAULT_L1 = 0.1159  # Upper arm length
    DEFAULT_L2 = 0.1350  # Forearm length
    
    # Joint offsets for proper URDF alignment
    # These account for mechanical offsets in the actual robot
    THETA1_OFFSET = math.atan2(0.028, 0.11257)
    THETA2_OFFSET = math.atan2(0.0052, 0.1349) + math.atan2(0.028, 0.11257)
    
    # Joint limits (radians, before conversion)
    JOINT2_MIN = -0.1
    JOINT2_MAX = 3.45
    JOINT3_MIN = -0.2
    JOINT3_MAX = math.pi

    def __init__(self, l1: float = None, l2: float = None):
        """
        Initialize kinematics solver.
        
        Args:
            l1: Upper arm length in meters (default: 0.1159m)
            l2: Forearm length in meters (default: 0.1350m)
        """
        self.l1 = l1 if l1 is not None else self.DEFAULT_L1
        self.l2 = l2 if l2 is not None else self.DEFAULT_L2
        
        # Pre-compute workspace limits
        self._r_max = self.l1 + self.l2
        self._r_min = abs(self.l1 - self.l2)

    def inverse_kinematics(
        self, 
        x: float, 
        y: float, 
        l1: float = None, 
        l2: float = None
    ) -> Tuple[float, float]:
        """
        Calculate inverse kinematics for end-effector position.
        
        Uses geometric solution with law of cosines. Automatically
        clamps target to reachable workspace if out of range.
        
        Args:
            x: End-effector X coordinate (meters, horizontal)
            y: End-effector Y coordinate (meters, vertical)
            l1: Override upper arm length (optional)
            l2: Override forearm length (optional)
            
        Returns:
            Tuple of (shoulder_lift_deg, elbow_flex_deg) joint angles in degrees
            
        Example:
            >>> kin = SO101Kinematics()
            >>> shoulder, elbow = kin.inverse_kinematics(0.15, 0.12)
        """
        # Use provided or default link lengths
        l1 = l1 if l1 is not None else self.l1
        l2 = l2 if l2 is not None else self.l2
        
        r_max = l1 + l2
        r_min = abs(l1 - l2)
        
        # Calculate distance to target
        r = math.sqrt(x * x + y * y)
        
        # Clamp to reachable workspace
        if r > r_max:
            scale = r_max / r
            x *= scale
            y *= scale
            r = r_max
        elif r < r_min and r > 0:
            scale = r_min / r
            x *= scale
            y *= scale
            r = r_min
        elif r == 0:
            # Handle origin case - return a safe default
            return 0.0, 0.0
        
        # Law of cosines for elbow angle (theta2)
        cos_theta2 = -(r * r - l1 * l1 - l2 * l2) / (2 * l1 * l2)
        cos_theta2 = max(-1.0, min(1.0, cos_theta2))  # Numerical safety
        
        theta2 = math.pi - math.acos(cos_theta2)
        
        # Shoulder angle (theta1) using atan2
        beta = math.atan2(y, x)
        gamma = math.atan2(l2 * math.sin(theta2), l1 + l2 * math.cos(theta2))
        theta1 = beta + gamma
        
        # Convert to URDF joint angles with offsets
        joint2 = theta1 + self.THETA1_OFFSET
        joint3 = theta2 + self.THETA2_OFFSET
        
        # Clamp to joint limits
        joint2 = max(self.JOINT2_MIN, min(self.JOINT2_MAX, joint2))
        joint3 = max(self.JOINT3_MIN, min(self.JOINT3_MAX, joint3))
        
        # Convert to degrees and apply coordinate transformation
        joint2_deg = 90.0 - math.degrees(joint2)
        joint3_deg = math.degrees(joint3) - 90.0
        
        return joint2_deg, joint3_deg

    def forward_kinematics(
        self, 
        shoulder_lift_deg: float, 
        elbow_flex_deg: float,
        l1: float = None, 
        l2: float = None
    ) -> Tuple[float, float]:
        """
        Calculate end-effector position from joint angles.
        
        Args:
            shoulder_lift_deg: Shoulder lift angle in degrees
            elbow_flex_deg: Elbow flex angle in degrees
            l1: Override upper arm length (optional)
            l2: Override forearm length (optional)
            
        Returns:
            Tuple of (x, y) end-effector position in meters
            
        Example:
            >>> kin = SO101Kinematics()
            >>> x, y = kin.forward_kinematics(30.0, -15.0)
        """
        l1 = l1 if l1 is not None else self.l1
        l2 = l2 if l2 is not None else self.l2
        
        # Calculate offsets (same as in IK)
        theta1_offset = math.atan2(0.028, 0.11257)
        theta2_offset = math.atan2(0.0052, 0.1349) + theta1_offset
        
        # Inverse coordinate transformation (from degrees to radians)
        joint2_rad = math.radians(90.0 - shoulder_lift_deg)
        joint3_rad = math.radians(elbow_flex_deg + 90.0)
        
        # Convert joint angles back to theta1 and theta2
        theta1 = joint2_rad - theta1_offset
        theta2 = joint3_rad - theta2_offset
        
        # Forward kinematics calculation
        # theta2 represents elbow bend where 0 = extended, pi = folded
        # Second link angle relative to first is (pi - theta2), so absolute angle is theta1 + pi - theta2
        x = l1 * math.cos(theta1) + l2 * math.cos(theta1 - theta2)
        y = l1 * math.sin(theta1) + l2 * math.sin(theta1 - theta2)
        
        return x, y
    
    def move_to_xy(self, x: float, y: float) -> dict:
        """
        Get joint angles to move end-effector to specific XY coordinate.
        
        This is a convenience wrapper around inverse_kinematics that
        returns a dictionary suitable for sending to the robot.
        
        Args:
            x: Target X coordinate in meters
            y: Target Y coordinate in meters
            
        Returns:
            Dictionary with joint positions: 
            {'shoulder_lift': deg, 'elbow_flex': deg, 'wrist_flex': deg}
            
        Example:
            >>> kin = SO101Kinematics()
            >>> joints = kin.move_to_xy(0.15, 0.12)
            >>> robot.set_joint_positions(joints)
        """
        shoulder_lift, elbow_flex = self.inverse_kinematics(x, y)
        wrist_flex = self.compute_wrist_compensation(shoulder_lift, elbow_flex)
        
        return {
            'shoulder_lift': shoulder_lift,
            'elbow_flex': elbow_flex,
            'wrist_flex': wrist_flex,
        }

    def get_workspace_bounds(self) -> dict:
        """
        Get the reachable workspace boundaries.
        
        Returns:
            Dictionary with 'r_min', 'r_max', 'x_range', 'y_range'
        """
        return {
            'r_min': self._r_min,
            'r_max': self._r_max,
            'x_range': (-self._r_max, self._r_max),
            'y_range': (-self._r_max, self._r_max),
        }

    def is_reachable(self, x: float, y: float) -> bool:
        """
        Check if a point is within the reachable workspace.
        
        Args:
            x: X coordinate in meters
            y: Y coordinate in meters
            
        Returns:
            True if the point is reachable
        """
        r = math.sqrt(x * x + y * y)
        return self._r_min <= r <= self._r_max

    def compute_wrist_compensation(
        self, 
        shoulder_lift_deg: float, 
        elbow_flex_deg: float,
        pitch_offset: float = 0.0
    ) -> float:
        """
        Compute wrist_flex angle to maintain end-effector orientation.
        
        This keeps the gripper pointing in a consistent direction
        as the arm moves.
        
        Args:
            shoulder_lift_deg: Current shoulder_lift angle
            elbow_flex_deg: Current elbow_flex angle
            pitch_offset: Additional pitch adjustment in degrees
            
        Returns:
            Recommended wrist_flex angle in degrees
        """
        return -shoulder_lift_deg - elbow_flex_deg + pitch_offset


# Convenience functions for direct use without class instantiation
_default_kin = None

def _get_default_kin() -> SO101Kinematics:
    """Lazy initialization of default kinematics instance."""
    global _default_kin
    if _default_kin is None:
        _default_kin = SO101Kinematics()
    return _default_kin


def inverse_kinematics(x: float, y: float) -> Tuple[float, float]:
    """
    Quick inverse kinematics using default parameters.
    
    Args:
        x: End-effector X coordinate (meters)
        y: End-effector Y coordinate (meters)
        
    Returns:
        Tuple of (shoulder_lift_deg, elbow_flex_deg)
    """
    return _get_default_kin().inverse_kinematics(x, y)


def forward_kinematics(shoulder_lift_deg: float, elbow_flex_deg: float) -> Tuple[float, float]:
    """
    Quick forward kinematics using default parameters.
    
    Args:
        shoulder_lift_deg: Shoulder lift angle in degrees
        elbow_flex_deg: Elbow flex angle in degrees
        
    Returns:
        Tuple of (x, y) in meters
    """
    return _get_default_kin().forward_kinematics(shoulder_lift_deg, elbow_flex_deg)
