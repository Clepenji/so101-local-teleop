#!/usr/bin/env python3
"""
Keyboard Joint Control for SO101 Robot

Simple joint-space teleoperation using keyboard.
Minimal dependencies, suitable for constrained hardware.

Usage:
    python keyboard_joint_control.py --port /dev/ttyACM0
"""

import argparse
import time
import logging
import sys

# Add parent directory for imports if running directly
sys.path.insert(0, str(__file__).rsplit('/', 2)[0] + '/src')

from so101_teleop import SO101Robot, RobotConfig
from so101_teleop.keyboard_teleop import KeyboardTeleop, KeyboardConfig, print_controls
from so101_teleop.utils import PController, ZERO_POSITIONS, apply_joint_calibration

logging.basicConfig(level=logging.INFO, format='%(asctime)s - %(levelname)s - %(message)s')
logger = logging.getLogger(__name__)


def main():
    parser = argparse.ArgumentParser(description='SO101 Keyboard Joint Control')
    parser.add_argument('--port', default='/dev/ttyACM0', help='Serial port')
    parser.add_argument('--freq', type=int, default=50, help='Control frequency (Hz)')
    parser.add_argument('--kp', type=float, default=0.5, help='P controller gain')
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
            # Joint control (in order)
            'joint1_neg': '1',
            'joint1_pos': 'q',
            'joint2_neg': '2',
            'joint2_pos': 'w',
            'joint3_neg': '3',
            'joint3_pos': 'e',
            'joint4_neg': '4',
            'joint4_pos': 'r',
            'joint5_neg': '5',
            'joint5_pos': 't',
            'joint6_neg': '6',
            'joint6_pos': 'y',
            'quit': 'x',
            'emergency_stop': 'escape',
            'go_zero': 'z',
        },
        joint_step=2.0,  # degrees per keypress
        gripper_step=5.0,
    )
    
    print("\n" + "=" * 50)
    print("SO101 Joint Control")
    print("=" * 50)
    print("\nControls:")
    print("  1/Q: Joint 1 (shoulder_pan) -/+")
    print("  2/W: Joint 2 (shoulder_lift) -/+")
    print("  3/E: Joint 3 (elbow_flex) -/+")
    print("  4/R: Joint 4 (wrist_flex) -/+")
    print("  5/T: Joint 5 (wrist_roll) -/+")
    print("  6/Y: Joint 6 (gripper) -/+")
    print("  Z: Go to zero position")
    print("  X: Exit")
    print("=" * 50)
    
    robot = None
    keyboard = None
    
    try:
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
        
        # Get starting positions
        start_positions = robot.get_joint_positions()
        print(f"\nStarting positions: {start_positions}")
        
        # Initialize targets
        target_positions = start_positions.copy()
        
        # Start keyboard listener
        keyboard = KeyboardTeleop(key_config)
        keyboard.start()
        
        # Control loop
        control_period = 1.0 / args.freq
        p_controller = PController(kp=args.kp)
        
        joint_map = {
            'joint1': 'shoulder_pan',
            'joint2': 'shoulder_lift',
            'joint3': 'elbow_flex',
            'joint4': 'wrist_flex',
            'joint5': 'wrist_roll',
            'joint6': 'gripper',
        }
        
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
                target_positions = ZERO_POSITIONS.copy()
            
            # Process joint commands
            for i in range(1, 7):
                neg_key = f'joint{i}_neg'
                pos_key = f'joint{i}_pos'
                joint_name = joint_map[f'joint{i}']
                
                if action.get(neg_key):
                    step = -key_config.gripper_step if joint_name == 'gripper' else -key_config.joint_step
                    target_positions[joint_name] = target_positions.get(joint_name, 0) + step
                elif action.get(pos_key):
                    step = key_config.gripper_step if joint_name == 'gripper' else key_config.joint_step
                    target_positions[joint_name] = target_positions.get(joint_name, 0) + step
            
            # Get current positions
            current_positions = robot.get_joint_positions()
            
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
                print(f"Targets: {target_positions}")
            
            time.sleep(control_period)
        
        # Return to start
        print("\nReturning to start position...")
        robot.move_to_position(start_positions, duration=2.0)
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
