"""
Keyboard Teleoperation Controller

Lightweight keyboard controller for SO101 robot.
Uses pynput for key detection.
"""

import logging
from typing import Dict, Optional, Callable, Any
from dataclasses import dataclass, field

logger = logging.getLogger(__name__)


@dataclass
class KeyboardConfig:
    """Configuration for keyboard teleop."""
    # Key mappings
    key_bindings: Dict[str, str] = field(default_factory=lambda: {
        # End-effector control
        'move_x_neg': 'w',
        'move_x_pos': 's',
        'move_y_neg': 'e', 
        'move_y_pos': 'd',
        # Joint control
        'shoulder_pan_neg': 'q',
        'shoulder_pan_pos': 'a',
        'pitch_neg': 'f',
        'pitch_pos': 'r',
        'wrist_roll_neg': 't',
        'wrist_roll_pos': 'g',
        'gripper_neg': 'y',
        'gripper_pos': 'h',
        # System
        'quit': 'x',
        'emergency_stop': 'escape',
    })
    
    # Step sizes
    xy_step: float = 0.004  # meters per keypress
    joint_step: float = 1.0  # degrees per keypress
    gripper_step: float = 5.0  # percent per keypress


class KeyboardTeleop:
    """
    Non-blocking keyboard teleop controller.
    
    Example:
        config = KeyboardConfig()
        teleop = KeyboardTeleop(config)
        teleop.start()
        
        while True:
            action = teleop.get_action()
            if action and 'quit' in action:
                break
            # Process action...
            
        teleop.stop()
    """
    
    def __init__(self, config: KeyboardConfig = None):
        """
        Initialize keyboard teleop.
        
        Args:
            config: Keyboard configuration
        """
        self.config = config or KeyboardConfig()
        self._listener = None
        self._pressed_keys = set()
        self._running = False
        
        # Reverse mapping for quick lookup
        self._key_to_action = {}
        for action, key in self.config.key_bindings.items():
            self._key_to_action[key.lower()] = action
    
    def start(self):
        """Start keyboard listener."""
        if self._running:
            return
        
        try:
            from pynput import keyboard
            
            def on_press(key):
                try:
                    k = key.char.lower() if hasattr(key, 'char') and key.char else str(key)
                    self._pressed_keys.add(k)
                except AttributeError:
                    pass
            
            def on_release(key):
                try:
                    k = key.char.lower() if hasattr(key, 'char') and key.char else str(key)
                    self._pressed_keys.discard(k)
                except AttributeError:
                    pass
                
                # Check for escape
                if key == keyboard.Key.esc:
                    self._pressed_keys.add('escape')
            
            self._listener = keyboard.Listener(on_press=on_press, on_release=on_release)
            self._listener.start()
            self._running = True
            logger.info("Keyboard teleop started")
            
        except ImportError:
            logger.error("pynput not installed. Run: pip install pynput")
            raise
    
    def stop(self):
        """Stop keyboard listener."""
        if self._listener:
            self._listener.stop()
            self._listener = None
        self._running = False
        self._pressed_keys.clear()
    
    def get_action(self) -> Optional[Dict[str, Any]]:
        """
        Get current action based on pressed keys.
        
        Returns:
            Dictionary of actions, or None if no keys pressed
        """
        if not self._pressed_keys:
            return None
        
        action = {}
        
        for key in list(self._pressed_keys):
            if key in self._key_to_action:
                action_name = self._key_to_action[key]
                action[action_name] = True
        
        return action if action else None
    
    def get_ee_delta(self) -> tuple:
        """
        Get end-effector position delta based on pressed keys.
        
        Returns:
            Tuple of (dx, dy) in meters
        """
        action = self.get_action() or {}
        
        dx = 0.0
        dy = 0.0
        
        if action.get('move_x_neg'):
            dx -= self.config.xy_step
        if action.get('move_x_pos'):
            dx += self.config.xy_step
        if action.get('move_y_neg'):
            dy -= self.config.xy_step
        if action.get('move_y_pos'):
            dy += self.config.xy_step
        
        return dx, dy
    
    def get_joint_deltas(self) -> Dict[str, float]:
        """
        Get joint position deltas based on pressed keys.
        
        Returns:
            Dictionary of {joint_name: delta_degrees}
        """
        action = self.get_action() or {}
        deltas = {}
        
        if action.get('shoulder_pan_neg'):
            deltas['shoulder_pan'] = -self.config.joint_step
        elif action.get('shoulder_pan_pos'):
            deltas['shoulder_pan'] = self.config.joint_step
        
        if action.get('pitch_neg'):
            deltas['pitch'] = -self.config.joint_step
        elif action.get('pitch_pos'):
            deltas['pitch'] = self.config.joint_step
        
        if action.get('wrist_roll_neg'):
            deltas['wrist_roll'] = -self.config.joint_step
        elif action.get('wrist_roll_pos'):
            deltas['wrist_roll'] = self.config.joint_step
        
        if action.get('gripper_neg'):
            deltas['gripper'] = -self.config.gripper_step
        elif action.get('gripper_pos'):
            deltas['gripper'] = self.config.gripper_step
        
        return deltas
    
    def should_quit(self) -> bool:
        """Check if quit key is pressed."""
        action = self.get_action() or {}
        return action.get('quit', False) or action.get('emergency_stop', False)
    
    def __enter__(self):
        """Context manager entry."""
        self.start()
        return self
    
    def __exit__(self, exc_type, exc_val, exc_tb):
        """Context manager exit."""
        self.stop()
        return False


def print_controls(config: KeyboardConfig = None):
    """Print keyboard control instructions."""
    config = config or KeyboardConfig()
    bindings = config.key_bindings
    
    print("\n" + "=" * 50)
    print("SO101 Keyboard Teleoperation Controls")
    print("=" * 50)
    print("\nEnd-Effector Control:")
    print(f"  {bindings['move_x_neg'].upper()}/{bindings['move_x_pos'].upper()}: Move X (forward/back)")
    print(f"  {bindings['move_y_neg'].upper()}/{bindings['move_y_pos'].upper()}: Move Y (up/down)")
    print("\nJoint Control:")
    print(f"  {bindings['shoulder_pan_neg'].upper()}/{bindings['shoulder_pan_pos'].upper()}: Shoulder pan")
    print(f"  {bindings['pitch_neg'].upper()}/{bindings['pitch_pos'].upper()}: Pitch adjustment")
    print(f"  {bindings['wrist_roll_neg'].upper()}/{bindings['wrist_roll_pos'].upper()}: Wrist roll")
    print(f"  {bindings['gripper_neg'].upper()}/{bindings['gripper_pos'].upper()}: Gripper")
    print("\nSystem:")
    print(f"  {bindings['quit'].upper()}: Quit (returns to start position)")
    print(f"  ESC: Emergency stop")
    print("=" * 50 + "\n")
