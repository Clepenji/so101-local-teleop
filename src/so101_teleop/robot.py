"""
Minimal SO101 Robot Interface

Provides a lightweight wrapper around the LeRobot SO101 driver,
or can operate in standalone mode with direct serial communication.

For constrained hardware, the standalone mode avoids heavy LeRobot dependencies.
"""

import time
import logging
from dataclasses import dataclass, field
from typing import Dict, Optional, Any, List

from .utils import (
    apply_joint_calibration,
    normalize_joint_name,
    JOINT_CALIBRATION,
    ZERO_POSITIONS,
)

logger = logging.getLogger(__name__)


@dataclass
class RobotConfig:
    """Configuration for SO101 robot."""
    port: str = "/dev/ttyACM0"
    baudrate: int = 1000000
    use_degrees: bool = True
    control_freq: int = 50  # Hz
    
    # Joint names in order (motor IDs 1-6)
    joint_names: List[str] = field(default_factory=lambda: [
        'shoulder_pan',
        'shoulder_lift', 
        'elbow_flex',
        'wrist_flex',
        'wrist_roll',
        'gripper',
    ])
    
    # Use LeRobot backend if available, otherwise fallback to direct serial
    use_lerobot: bool = True
    
    # Calibration (can be overridden)
    calibration: Dict[str, Dict[str, float]] = field(default_factory=lambda: JOINT_CALIBRATION.copy())


class SO101Robot:
    """
    Minimal SO101 robot interface.
    
    Supports two modes:
    1. LeRobot mode: Uses lerobot.robots.so101_follower (full featured)
    2. Standalone mode: Direct Feetech servo communication (minimal dependencies)
    
    Example:
        config = RobotConfig(port="/dev/ttyACM0")
        robot = SO101Robot(config)
        robot.connect()
        
        # Read joint positions
        positions = robot.get_joint_positions()
        
        # Move to target
        robot.set_joint_positions({'shoulder_lift': 30.0, 'elbow_flex': -45.0})
        
        robot.disconnect()
    """
    
    def __init__(self, config: RobotConfig = None):
        """
        Initialize robot interface.
        
        Args:
            config: Robot configuration (uses defaults if None)
        """
        self.config = config or RobotConfig()
        self._robot = None
        self._standalone = None
        self._connected = False
        self._use_lerobot = False
        
    def connect(self) -> bool:
        """
        Connect to the robot.
        
        Returns:
            True if connection successful
        """
        if self._connected:
            logger.warning("Robot already connected")
            return True
        
        # Try LeRobot backend first
        if self.config.use_lerobot:
            try:
                self._connect_lerobot()
                self._use_lerobot = True
                self._connected = True
                logger.info("Connected using LeRobot backend")
                return True
            except ImportError as e:
                logger.warning(f"LeRobot not available: {e}")
            except Exception as e:
                logger.warning(f"LeRobot connection failed: {e}")
        
        # Fallback to direct Feetech communication
        try:
            self._connect_feetech()
            self._use_lerobot = False
            self._connected = True
            logger.info("Connected using direct Feetech backend")
            return True
        except Exception as e:
            logger.error(f"Failed to connect: {e}")
            return False
    
    def _connect_lerobot(self):
        """Connect using LeRobot backend."""
        from lerobot.robots.so101_follower import SO101Follower
        from lerobot.robots.so101_follower.config_so101_follower import SO101FollowerConfig
        
        robot_config = SO101FollowerConfig(
            port=self.config.port,
            use_degrees=self.config.use_degrees,
            cameras={},  # No cameras for minimal setup
        )
        self._robot = SO101Follower(robot_config)
        self._robot.connect()
    
    def _connect_feetech(self):
        """Connect using standalone Feetech servo communication."""
        from .standalone import StandaloneRobot
        
        self._standalone = StandaloneRobot(
            port=self.config.port,
            baudrate=self.config.baudrate,
        )
        if not self._standalone.connect():
            raise ConnectionError("Failed to connect to motors")
        self._standalone.enable_torques()
    
    def disconnect(self):
        """Disconnect from the robot."""
        if not self._connected:
            return
        
        try:
            if self._use_lerobot and self._robot:
                self._robot.disconnect()
            elif self._standalone:
                self._standalone.disconnect()
        except Exception as e:
            logger.error(f"Error during disconnect: {e}")
        finally:
            self._connected = False
            self._robot = None
            self._standalone = None
    
    def is_connected(self) -> bool:
        """Check if robot is connected."""
        return self._connected
    
    def get_observation(self) -> Dict[str, float]:
        """
        Get full observation from robot (LeRobot compatible format).
        
        Returns:
            Dictionary with keys like 'joint_name.pos'
        """
        if not self._connected:
            raise RuntimeError("Robot not connected")
        
        if self._use_lerobot:
            return self._robot.get_observation()
        
        # Standalone read
        positions = self._standalone.get_positions()
        obs = {}
        for name, pos in positions.items():
            obs[f"{name}.pos"] = pos
        return obs
    
    def get_joint_positions(self, apply_calibration: bool = False) -> Dict[str, float]:
        """
        Get current joint positions.
        
        Args:
            apply_calibration: Whether to apply calibration offsets
            
        Returns:
            Dictionary of {joint_name: position_degrees}
        """
        obs = self.get_observation()
        positions = {}
        
        for key, value in obs.items():
            if key.endswith('.pos'):
                name = normalize_joint_name(key)
                if apply_calibration:
                    value = apply_joint_calibration(name, value, self.config.calibration)
                positions[name] = value
        
        return positions
    
    def send_action(self, action: Dict[str, float]):
        """
        Send action to robot (LeRobot compatible format).
        
        Args:
            action: Dictionary with keys like 'joint_name.pos'
        """
        if not self._connected:
            raise RuntimeError("Robot not connected")
        
        if self._use_lerobot:
            self._robot.send_action(action)
        else:
            # Convert to position dict and send via standalone
            positions = {}
            for key, value in action.items():
                name = normalize_joint_name(key)
                positions[name] = value
            self._standalone.set_positions(positions)
    
    def set_joint_positions(self, positions: Dict[str, float]):
        """
        Set target joint positions.
        
        Args:
            positions: Dictionary of {joint_name: target_position}
        """
        action = {f"{name}.pos": pos for name, pos in positions.items()}
        self.send_action(action)
    
    def move_to_position(
        self, 
        target: Dict[str, float],
        duration: float = 2.0,
        kp: float = 0.5
    ):
        """
        Smoothly move to target position using P control.
        
        Args:
            target: Target positions {joint_name: degrees}
            duration: Time to reach target (seconds)
            kp: Proportional gain
        """
        if not self._connected:
            raise RuntimeError("Robot not connected")
        
        control_period = 1.0 / self.config.control_freq
        total_steps = int(duration * self.config.control_freq)
        
        for step in range(total_steps):
            current = self.get_joint_positions()
            
            action = {}
            total_error = 0
            
            for name, target_pos in target.items():
                if name in current:
                    current_pos = current[name]
                    error = target_pos - current_pos
                    total_error += abs(error)
                    
                    new_pos = current_pos + kp * error
                    action[f"{name}.pos"] = new_pos
            
            self.send_action(action)
            
            # Early termination if close enough
            if total_error < 2.0:
                break
            
            time.sleep(control_period)
    
    def move_to_zero(self, duration: float = 3.0):
        """Move all joints to zero position."""
        self.move_to_position(ZERO_POSITIONS, duration=duration)
    
    def calibrate(self):
        """
        Run calibration routine.
        
        Only available with LeRobot backend.
        """
        if self._use_lerobot and self._robot:
            self._robot.calibrate()
        else:
            logger.warning("Calibration only available with LeRobot backend")

    def __enter__(self):
        """Context manager entry."""
        self.connect()
        return self
    
    def __exit__(self, exc_type, exc_val, exc_tb):
        """Context manager exit."""
        self.disconnect()
        return False
