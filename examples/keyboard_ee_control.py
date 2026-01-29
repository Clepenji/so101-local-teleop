#!/usr/bin/env python3
"""
Keyboard End-Effector Control for SO101 Robot

Control the robot's end-effector position in Cartesian space
using inverse kinematics. The IK automatically computes joint
angles for shoulder_lift and elbow_flex.

Usage:
    python keyboard_ee_control.py --port /dev/ttyACM0
"""

import argparse
import time
import logging
import sys

# Add parent directory for imports if running directly
sys.path.insert(0, str(__file__).rsplit('/', 2)[0] + '/src')

from so101_teleop import SO101Robot, RobotConfig, SO101Kinematics
from so101_teleop.keyboard_teleop import KeyboardTeleop, KeyboardConfig
from so101_teleop.utils import PController, apply_joint_calibration, JOINT_CALIBRATION

logging.basicConfig(level=logging.INFO, format='%(asctime)s - %(levelname)s - %(message)s')
logger = logging.getLogger(__name__)


# Default initial end-effector position (from zero joint configuration)
DEFAULT_X = 0.1629
DEFAULT_Y = 0.1131


def main():
    parser = argparse.ArgumentParser(description='SO101 End-Effector Control with IK')
    parser.add_argument('--port', default='/dev/ttyACM0', help='Serial port')
    parser.add_argument('--freq', type=int, default=50, help='Control frequency (Hz)')
    parser.add_argument('--kp', type=float, default=0.5, help='P controller gain')
    parser.add_argument('--xy-step', type=float, default=0.004, help='XY step size (meters)')
    parser.add_argument('--no-calibration', action='store_true', help='Skip calibration prompt')
    args = parser.parse_args()
    
    # Configure robot
    robot_config = RobotConfig(
        port=args.port,
        control_freq=args.freq,
    )
    
    # Configure keyboard
    key_config = KeyboardConfig(
        key_bindings={
            # End-effector XY control
            'move_x_neg': 'w',  # Forward (away from base)
            'move_x_pos': 's',  # Backward (toward base)
            'move_y_neg': 'e',  # Down
            'move_y_pos': 'd',  # Up
            # Other joints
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
            'go_zero': 'z',
        },
        xy_step=args.xy_step,
        joint_step=1.0,
        gripper_step=5.0,
    )
    
    print("\n" + "=" * 50)
    print("SO101 End-Effector Control (with IK)")
    print("=" * 50)
    print("\nControls:")
    print("  W/S: End-effector X (forward/back)")
    print("  E/D: End-effector Y (down/up)")
    print("  Q/A: Shoulder pan (base rotation)")
    print("  R/F: Pitch adjustment")
    print("  T/G: Wrist roll")
    print("  Y/H: Gripper open/close")
    print("  Z: Go to zero position")
    print("  X: Exit (returns to start)")
    print("=" * 50)
    
    robot = None
    keyboard = None
    
    try:
        # Initialize kinematics
        kin = SO101Kinematics()
        workspace = kin.get_workspace_bounds()
        print(f"\nWorkspace: r_min={workspace['r_min']:.4f}m, r_max={workspace['r_max']:.4f}m")
        
        # Connect robot
        print(f"\nConnecting to robot on {args.port}...")
        robot = SO101Robot(robot_config)
        if not robot.connect():
            print("Failed to connect to robot!")
            return 1
        print("Robot connected!")
        
        # Calibration prompt
        if not args.no_calibration:
            response = input("\nRun calibration? (y/n): ").strip().lower()
            if response in ['y', 'yes']:
                print("Starting calibration...")
                robot.calibrate()
                print("Calibration complete!")
        
        # Read initial joint positions and save for return
        start_positions = robot.get_joint_positions()
        print(f"\nStarting positions: {start_positions}")
        
        # Move to zero position first
        print("\nMoving to zero position...")
        robot.move_to_zero(duration=3.0)
        print("At zero position")
        
        # Initialize target positions
        target_positions = {
            'shoulder_pan': 0.0,
            'shoulder_lift': 0.0,
            'elbow_flex': 0.0,
            'wrist_flex': 0.0,
            'wrist_roll': 0.0,
            'gripper': 0.0,
        }
        
        # Initialize end-effector position
        current_x = DEFAULT_X
        current_y = DEFAULT_Y
        pitch_offset = 0.0  # For wrist_flex compensation
        
        print(f"\nInitial EE position: x={current_x:.4f}m, y={current_y:.4f}m")
        
        # Start keyboard listener
        keyboard = KeyboardTeleop(key_config)
        keyboard.start()
        
        # Control loop
        control_period = 1.0 / args.freq
        p_controller = PController(kp=args.kp)
        
        print("\nControl loop started. Press X to exit.\n")
        
        step_count = 0
        while True:
            # Check for quit
            if keyboard.should_quit():
                print("\nExiting...")
                break
            
            # Get keyboard action
            action = keyboard.get_action() or {}
            
            # Check for zero position
            if action.get('go_zero'):
                print("Moving to zero position...")
                current_x, current_y = DEFAULT_X, DEFAULT_Y
                pitch_offset = 0.0
                target_positions = {k: 0.0 for k in target_positions}
            
            # Process end-effector XY commands
            if action.get('move_x_neg'):
                current_x -= key_config.xy_step
            if action.get('move_x_pos'):
                current_x += key_config.xy_step
            if action.get('move_y_neg'):
                current_y -= key_config.xy_step
            if action.get('move_y_pos'):
                current_y += key_config.xy_step
            
            # Clamp to workspace
            import math
            r = math.sqrt(current_x**2 + current_y**2)
            if r > workspace['r_max']:
                scale = workspace['r_max'] / r * 0.99
                current_x *= scale
                current_y *= scale
            elif r < workspace['r_min'] and r > 0:
                scale = workspace['r_min'] / r * 1.01
                current_x *= scale
                current_y *= scale
            
            # Compute IK for shoulder_lift and elbow_flex
            shoulder_lift, elbow_flex = kin.inverse_kinematics(current_x, current_y)
            target_positions['shoulder_lift'] = shoulder_lift
            target_positions['elbow_flex'] = elbow_flex
            
            # Compute wrist compensation to maintain EE orientation
            target_positions['wrist_flex'] = kin.compute_wrist_compensation(
                shoulder_lift, elbow_flex, pitch_offset
            )
            
            # Process other joint commands
            if action.get('shoulder_pan_neg'):
                target_positions['shoulder_pan'] -= key_config.joint_step
            if action.get('shoulder_pan_pos'):
                target_positions['shoulder_pan'] += key_config.joint_step
            
            if action.get('pitch_neg'):
                pitch_offset -= key_config.joint_step
            if action.get('pitch_pos'):
                pitch_offset += key_config.joint_step
            
            if action.get('wrist_roll_neg'):
                target_positions['wrist_roll'] -= key_config.joint_step
            if action.get('wrist_roll_pos'):
                target_positions['wrist_roll'] += key_config.joint_step
            
            if action.get('gripper_neg'):
                target_positions['gripper'] = max(0, target_positions['gripper'] - key_config.gripper_step)
            if action.get('gripper_pos'):
                target_positions['gripper'] = min(100, target_positions['gripper'] + key_config.gripper_step)
            
            # Get current positions (with calibration)
            current_positions = {}
            obs = robot.get_observation()
            for key, value in obs.items():
                if key.endswith('.pos'):
                    name = key.removesuffix('.pos')
                    current_positions[name] = apply_joint_calibration(name, value)
            
            # P control
            robot_action = {}
            for joint_name, target in target_positions.items():
                if joint_name in current_positions:
                    current = current_positions[joint_name]
                    new_pos = p_controller.compute(current, target)
                    robot_action[f"{joint_name}.pos"] = new_pos
            
            # Send to robot
            robot.send_action(robot_action)
            
            # Status update
            step_count += 1
            if step_count % (args.freq * 2) == 0:  # Every 2 seconds
                print(f"EE: x={current_x:.4f}, y={current_y:.4f} | "
                      f"IK: lift={shoulder_lift:.1f}°, elbow={elbow_flex:.1f}° | "
                      f"pitch={pitch_offset:.1f}°")
            
            time.sleep(control_period)
        
        # Return to start
        print("\nReturning to start position...")
        robot.move_to_position(start_positions, duration=3.0)
        print("Done!")
        
    except KeyboardInterrupt:
        print("\nInterrupted by user")
    except Exception as e:
        logger.error(f"Error: {e}")
        import traceback
        traceback.print_exc()
        return 1
    finally:
        if keyboard:
            keyboard.stop()
        if robot:
            robot.disconnect()
    
    return 0


if __name__ == "__main__":
    sys.exit(main())
