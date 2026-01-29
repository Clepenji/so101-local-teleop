#!/usr/bin/env python3
"""
Robot Calibration Script

Run calibration for SO101 robot. This is needed once per robot
to establish motor zero positions.

Usage:
    python calibrate_robot.py --port /dev/ttyACM0
"""

import argparse
import sys

# Add parent directory for imports if running directly
sys.path.insert(0, str(__file__).rsplit('/', 2)[0] + '/src')

from so101_teleop import SO101Robot, RobotConfig


def main():
    parser = argparse.ArgumentParser(description='SO101 Robot Calibration')
    parser.add_argument('--port', default='/dev/ttyACM0', help='Serial port')
    args = parser.parse_args()
    
    print("\n" + "=" * 50)
    print("SO101 Robot Calibration")
    print("=" * 50)
    print("\nThis will calibrate the robot motors.")
    print("Make sure the robot is in a safe position before proceeding.")
    
    confirm = input("\nProceed with calibration? (yes/no): ").strip().lower()
    if confirm not in ['yes', 'y']:
        print("Calibration cancelled.")
        return 0
    
    config = RobotConfig(port=args.port)
    robot = SO101Robot(config)
    
    try:
        print(f"\nConnecting to robot on {args.port}...")
        if not robot.connect():
            print("Failed to connect!")
            return 1
        
        print("Connected. Starting calibration...")
        print("\nFollow the on-screen instructions to move joints to their limits.\n")
        
        robot.calibrate()
        
        print("\nCalibration complete!")
        print("The calibration file has been saved.")
        
        # Show current positions
        positions = robot.get_joint_positions()
        print("\nCurrent joint positions:")
        for name, pos in positions.items():
            print(f"  {name}: {pos:.2f}°")
        
    except Exception as e:
        print(f"\nError during calibration: {e}")
        import traceback
        traceback.print_exc()
        return 1
    finally:
        robot.disconnect()
    
    return 0


if __name__ == "__main__":
    sys.exit(main())
