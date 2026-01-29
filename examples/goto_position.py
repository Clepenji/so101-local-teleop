#!/usr/bin/env python3
"""
Move to Specific XY Coordinate

Move the SO101 end-effector to a specific XY position using inverse kinematics.

Usage:
    python goto_position.py --port /dev/ttyACM0 --x 0.15 --y 0.12
    
    # Or interactively:
    python goto_position.py --port /dev/ttyACM0
"""

import argparse
import time
import sys

sys.path.insert(0, str(__file__).rsplit('/', 2)[0] + '/src')

from so101_teleop import SO101Robot, RobotConfig, SO101Kinematics
from so101_teleop.utils import PController


def move_to_xy(robot, kin, x, y, duration=2.0, kp=0.5):
    """
    Move end-effector to specific XY coordinate.
    
    Args:
        robot: Connected SO101Robot instance
        kin: SO101Kinematics instance
        x: Target X in meters
        y: Target Y in meters
        duration: Movement duration in seconds
        kp: P controller gain
    """
    # Check if reachable
    if not kin.is_reachable(x, y):
        print(f"Warning: ({x}, {y}) is outside workspace, will be clamped")
    
    # Get joint angles from IK
    joints = kin.move_to_xy(x, y)
    
    print(f"Moving to ({x:.4f}, {y:.4f}) m")
    print(f"  shoulder_lift: {joints['shoulder_lift']:.2f}°")
    print(f"  elbow_flex: {joints['elbow_flex']:.2f}°")
    print(f"  wrist_flex: {joints['wrist_flex']:.2f}°")
    
    # Move robot
    robot.move_to_position(joints, duration=duration)
    
    # Verify with FK
    x_actual, y_actual = kin.forward_kinematics(joints['shoulder_lift'], joints['elbow_flex'])
    print(f"Target position: ({x_actual:.4f}, {y_actual:.4f}) m")


def main():
    parser = argparse.ArgumentParser(description='Move SO101 to XY coordinate')
    parser.add_argument('--port', default='/dev/ttyACM0', help='Serial port')
    parser.add_argument('--x', type=float, help='Target X coordinate (meters)')
    parser.add_argument('--y', type=float, help='Target Y coordinate (meters)')
    parser.add_argument('--duration', type=float, default=2.0, help='Movement duration (seconds)')
    args = parser.parse_args()
    
    # Initialize
    kin = SO101Kinematics()
    config = RobotConfig(port=args.port)
    robot = SO101Robot(config)
    
    # Show workspace
    bounds = kin.get_workspace_bounds()
    print(f"\nWorkspace: r_min={bounds['r_min']:.4f}m, r_max={bounds['r_max']:.4f}m")
    print("(X and Y should satisfy: r_min <= sqrt(x² + y²) <= r_max)\n")
    
    try:
        print(f"Connecting to robot on {args.port}...")
        if not robot.connect():
            print("Failed to connect!")
            return 1
        print("Connected!\n")
        
        # If coordinates provided on command line, move once and exit
        if args.x is not None and args.y is not None:
            move_to_xy(robot, kin, args.x, args.y, args.duration)
        else:
            # Interactive mode
            print("Interactive mode - enter coordinates to move to")
            print("Enter 'q' to quit\n")
            
            while True:
                try:
                    user_input = input("Enter X Y (meters): ").strip()
                    
                    if user_input.lower() == 'q':
                        break
                    
                    parts = user_input.split()
                    if len(parts) != 2:
                        print("Enter two numbers separated by space (e.g., '0.15 0.12')")
                        continue
                    
                    x, y = float(parts[0]), float(parts[1])
                    move_to_xy(robot, kin, x, y, args.duration)
                    print()
                    
                except ValueError:
                    print("Invalid input")
                except KeyboardInterrupt:
                    break
        
        print("\nDone!")
        
    except Exception as e:
        print(f"Error: {e}")
        return 1
    finally:
        robot.disconnect()
    
    return 0


if __name__ == "__main__":
    sys.exit(main())
