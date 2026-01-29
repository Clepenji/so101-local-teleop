#!/usr/bin/env python3
"""
Standalone IK Demo

Demonstrates the inverse kinematics without requiring robot hardware.
Useful for testing and understanding the kinematics.

Usage:
    python ik_demo.py
"""

import sys
sys.path.insert(0, str(__file__).rsplit('/', 2)[0] + '/src')

from so101_teleop import SO101Kinematics


def main():
    print("\n" + "=" * 50)
    print("SO101 Inverse Kinematics Demo")
    print("=" * 50)
    
    # Create kinematics solver
    kin = SO101Kinematics()
    
    # Show workspace info
    bounds = kin.get_workspace_bounds()
    print(f"\nWorkspace bounds:")
    print(f"  Min reach (r_min): {bounds['r_min']:.4f} m")
    print(f"  Max reach (r_max): {bounds['r_max']:.4f} m")
    
    # Test some positions
    test_positions = [
        (0.15, 0.12),   # Typical working position
        (0.20, 0.10),   # Extended forward
        (0.10, 0.18),   # High position
        (0.25, 0.00),   # Maximum reach horizontal
    ]
    
    print("\n" + "-" * 50)
    print("Forward/Inverse Kinematics Tests:")
    print("-" * 50)
    
    for x, y in test_positions:
        # Check reachability
        reachable = kin.is_reachable(x, y)
        
        # Inverse kinematics
        shoulder_lift, elbow_flex = kin.inverse_kinematics(x, y)
        
        # Forward kinematics (verify)
        x_fk, y_fk = kin.forward_kinematics(shoulder_lift, elbow_flex)
        
        # Calculate error
        error = ((x - x_fk)**2 + (y - y_fk)**2)**0.5
        
        print(f"\nTarget: ({x:.4f}, {y:.4f}) m {'[REACHABLE]' if reachable else '[OUT OF RANGE]'}")
        print(f"  IK result: shoulder_lift={shoulder_lift:.2f}°, elbow_flex={elbow_flex:.2f}°")
        print(f"  FK verify: ({x_fk:.4f}, {y_fk:.4f}) m")
        print(f"  Round-trip error: {error*1000:.3f} mm")
        
        # Wrist compensation
        wrist = kin.compute_wrist_compensation(shoulder_lift, elbow_flex)
        print(f"  Wrist compensation: {wrist:.2f}°")
    
    # Interactive mode
    print("\n" + "=" * 50)
    print("Interactive Mode")
    print("Enter X Y coordinates (in meters), or 'q' to quit")
    print("=" * 50)
    
    while True:
        try:
            user_input = input("\nEnter X Y (e.g., '0.15 0.12'): ").strip()
            
            if user_input.lower() == 'q':
                break
            
            parts = user_input.split()
            if len(parts) != 2:
                print("Please enter two numbers separated by space")
                continue
            
            x, y = float(parts[0]), float(parts[1])
            
            if not kin.is_reachable(x, y):
                print(f"Warning: ({x}, {y}) is outside workspace, will be clamped")
            
            shoulder_lift, elbow_flex = kin.inverse_kinematics(x, y)
            x_fk, y_fk = kin.forward_kinematics(shoulder_lift, elbow_flex)
            wrist = kin.compute_wrist_compensation(shoulder_lift, elbow_flex)
            
            print(f"IK Solution:")
            print(f"  shoulder_lift: {shoulder_lift:.2f}°")
            print(f"  elbow_flex: {elbow_flex:.2f}°")
            print(f"  wrist_flex (compensation): {wrist:.2f}°")
            print(f"  Actual position: ({x_fk:.4f}, {y_fk:.4f}) m")
            
        except ValueError:
            print("Invalid input. Enter two numbers like: 0.15 0.12")
        except KeyboardInterrupt:
            break
    
    print("\nDemo complete!")
    return 0


if __name__ == "__main__":
    sys.exit(main())
