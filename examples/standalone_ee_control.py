#!/usr/bin/env python3
"""
Standalone End-Effector Control (No LeRobot Required)

Control the SO101 robot using inverse kinematics without
any LeRobot dependencies. Maximum portability for
constrained hardware.

Dependencies:
    pip install pyserial pynput

Usage:
    python standalone_ee_control.py --port /dev/ttyACM0
"""

import argparse
import time
import sys

# Add parent directory for imports
sys.path.insert(0, str(__file__).rsplit('/', 2)[0] + '/src')

from so101_teleop.kinematics import SO101Kinematics
from so101_teleop.standalone import StandaloneRobot
from so101_teleop.utils import PController


# Default initial end-effector position
DEFAULT_X = 0.1629
DEFAULT_Y = 0.1131


def main():
    parser = argparse.ArgumentParser(description='SO101 Standalone EE Control')
    parser.add_argument('--port', default='/dev/ttyACM0', help='Serial port')
    parser.add_argument('--freq', type=int, default=30, help='Control frequency (Hz)')
    parser.add_argument('--kp', type=float, default=0.5, help='P controller gain')
    args = parser.parse_args()
    
    print("\n" + "=" * 50)
    print("SO101 Standalone End-Effector Control")
    print("(No LeRobot Dependencies)")
    print("=" * 50)
    print("\nControls:")
    print("  W/S: End-effector X (forward/back)")
    print("  E/D: End-effector Y (down/up)")
    print("  Q/A: Shoulder pan (base rotation)")
    print("  T/G: Wrist roll")
    print("  Y/H: Gripper")
    print("  X or ESC: Exit")
    print("=" * 50)
    
    # Initialize
    kin = SO101Kinematics()
    robot = StandaloneRobot(port=args.port)
    
    # Start keyboard listener
    try:
        from pynput import keyboard
    except ImportError:
        print("\nError: pynput not installed. Run: pip install pynput")
        return 1
    
    pressed_keys = set()
    should_quit = [False]
    
    def on_press(key):
        try:
            k = key.char.lower() if hasattr(key, 'char') and key.char else None
            if k:
                pressed_keys.add(k)
        except:
            pass
    
    def on_release(key):
        try:
            k = key.char.lower() if hasattr(key, 'char') and key.char else None
            if k:
                pressed_keys.discard(k)
        except:
            pass
        if key == keyboard.Key.esc:
            should_quit[0] = True
    
    listener = keyboard.Listener(on_press=on_press, on_release=on_release)
    listener.start()
    
    try:
        print(f"\nConnecting to robot on {args.port}...")
        if not robot.connect():
            print("Failed to connect!")
            return 1
        print("Connected!")
        
        # Enable torques
        robot.enable_torques()
        time.sleep(0.1)
        
        # Get starting positions
        start_positions = robot.get_positions()
        print(f"Starting positions: {start_positions}")
        
        # Initialize targets
        targets = {name: 0.0 for name in start_positions}
        current_x, current_y = DEFAULT_X, DEFAULT_Y
        pitch_offset = 0.0
        
        # Control parameters
        control_period = 1.0 / args.freq
        p_ctrl = PController(kp=args.kp)
        xy_step = 0.003
        joint_step = 1.0
        
        print("\nControl loop started. Press X or ESC to exit.\n")
        
        step = 0
        while not should_quit[0]:
            # Check quit key
            if 'x' in pressed_keys:
                break
            
            # Process XY movement
            if 'w' in pressed_keys:
                current_x -= xy_step
            if 's' in pressed_keys:
                current_x += xy_step
            if 'e' in pressed_keys:
                current_y -= xy_step
            if 'd' in pressed_keys:
                current_y += xy_step
            
            # Clamp to workspace
            import math
            r = math.sqrt(current_x**2 + current_y**2)
            r_max = kin._r_max * 0.99
            r_min = kin._r_min * 1.01
            if r > r_max:
                current_x *= r_max / r
                current_y *= r_max / r
            elif r < r_min and r > 0:
                current_x *= r_min / r
                current_y *= r_min / r
            
            # IK
            shoulder_lift, elbow_flex = kin.inverse_kinematics(current_x, current_y)
            targets['shoulder_lift'] = shoulder_lift
            targets['elbow_flex'] = elbow_flex
            targets['wrist_flex'] = kin.compute_wrist_compensation(
                shoulder_lift, elbow_flex, pitch_offset
            )
            
            # Other joints
            if 'q' in pressed_keys:
                targets['shoulder_pan'] -= joint_step
            if 'a' in pressed_keys:
                targets['shoulder_pan'] += joint_step
            if 't' in pressed_keys:
                targets['wrist_roll'] -= joint_step
            if 'g' in pressed_keys:
                targets['wrist_roll'] += joint_step
            if 'y' in pressed_keys:
                targets['gripper'] = max(0, targets.get('gripper', 0) - 5)
            if 'h' in pressed_keys:
                targets['gripper'] = min(100, targets.get('gripper', 0) + 5)
            
            # Read current and apply P control
            current = robot.get_positions()
            commands = {}
            for name, target in targets.items():
                if name in current:
                    commands[name] = p_ctrl.compute(current[name], target)
            
            # Send to robot
            robot.set_positions(commands)
            
            # Status
            step += 1
            if step % (args.freq * 2) == 0:
                print(f"EE: ({current_x:.4f}, {current_y:.4f}) | "
                      f"IK: lift={shoulder_lift:.1f}°, elbow={elbow_flex:.1f}°")
            
            time.sleep(control_period)
        
        # Return to start
        print("\nReturning to start position...")
        for _ in range(int(2.0 * args.freq)):
            current = robot.get_positions()
            commands = {}
            for name, target in start_positions.items():
                if name in current:
                    commands[name] = p_ctrl.compute(current[name], target)
            robot.set_positions(commands)
            time.sleep(control_period)
        
        print("Done!")
        
    except KeyboardInterrupt:
        print("\nInterrupted")
    except Exception as e:
        print(f"\nError: {e}")
        import traceback
        traceback.print_exc()
        return 1
    finally:
        listener.stop()
        robot.disconnect()
    
    return 0


if __name__ == "__main__":
    sys.exit(main())
