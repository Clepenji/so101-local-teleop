
# so101-local-teleop
This repository can be used to run the so101 arm via teleop with minimal instalation. It was developed from Xlerobot project using Claude Opus 4.5. It was developed for Qualcomm Uno Q challenge




A lightweight, stripped-down teleoperation system for SO101 robot arm with inverse kinematics support.
Optimized for resource-constrained hardware (2GB RAM, 8GB storage).

## Features

- **Inverse Kinematics**: Analytical 2-link IK for SO101 arm (shoulder_lift + elbow_flex)
- **Forward Kinematics**: Calculate end-effector position from joint angles
- **Keyboard Teleoperation**: End-effector control with keyboard
- **P-Control**: Smooth joint position control
- **Minimal Dependencies**: Only essential packages required

## Directory Structure

```
so101_teleop/
├── README.md
├── requirements.txt
├── setup.py
├── src/
│   └── so101_teleop/
│       ├── __init__.py
│       ├── kinematics.py      # IK/FK for SO101
│       ├── robot.py           # Minimal robot interface
│       ├── keyboard_teleop.py # Keyboard controller
│       └── utils.py           # Utilities
└── examples/
    ├── keyboard_joint_control.py
    ├── keyboard_ee_control.py
    └── calibrate_robot.py
```

## Installation

### Minimal Install (Recommended for constrained hardware)
```bash
pip install -e .
```

### With LeRobot integration (if you need full robot hardware support)
```bash
pip install -e ".[lerobot]"
```

## Quick Start

### 1. Calibrate your robot (first time only)
```bash
python examples/calibrate_robot.py --port /dev/ttyACM0
```

### 2. Run keyboard teleoperation
```bash
# Joint-space control
python examples/keyboard_joint_control.py --port /dev/ttyACM0

# End-effector (Cartesian) control with IK
python examples/keyboard_ee_control.py --port /dev/ttyACM0
```

## Keyboard Controls (EE Mode)

| Key | Action |
|-----|--------|
| W/S | Move end-effector X (forward/back) |
| E/D | Move end-effector Y (up/down) |
| Q/A | Rotate shoulder_pan (base rotation) |
| R/F | Adjust pitch (wrist_flex compensation) |
| T/G | Rotate wrist_roll |
| Y/H | Open/close gripper |
| X | Exit (returns to start position) |

## Using the Kinematics Module Standalone

```python
from so101_teleop.kinematics import SO101Kinematics

# Create kinematics solver
kin = SO101Kinematics()

# Inverse kinematics: position -> joint angles
x, y = 0.15, 0.12  # target end-effector position (meters)
shoulder_lift, elbow_flex = kin.inverse_kinematics(x, y)
print(f"Joint angles: shoulder_lift={shoulder_lift:.2f}°, elbow_flex={elbow_flex:.2f}°")

# Forward kinematics: joint angles -> position
x, y = kin.forward_kinematics(shoulder_lift, elbow_flex)
print(f"End-effector position: x={x:.4f}m, y={y:.4f}m")
```

## Memory Optimization Tips

1. **Disable cameras** if not needed - saves significant RAM
2. **Use headless OpenCV** - no GUI overhead
3. **Run at lower control frequency** (30Hz instead of 50Hz) if needed
4. **Avoid importing unused modules** - this package is already minimal

## Hardware Requirements

- SO101 robot arm (or SO100 compatible)
- USB connection to motor controller
- Minimum 512MB RAM for basic operation
- ~50MB storage for this package

## Joint Calibration

Edit calibration values in your script if needed:

```python
JOINT_CALIBRATION = {
    'shoulder_pan': {'offset': 6.0, 'scale': 1.0},
    'shoulder_lift': {'offset': 2.0, 'scale': 0.97},
    'elbow_flex': {'offset': 0.0, 'scale': 1.05},
    'wrist_flex': {'offset': 0.0, 'scale': 0.94},
    'wrist_roll': {'offset': 0.0, 'scale': 0.5},
    'gripper': {'offset': 0.0, 'scale': 1.0},
}
```

## License

Apache-2.0 (derived from XLeRobot project)

## Credits

Based on the XLeRobot project inverse kinematics implementation.

