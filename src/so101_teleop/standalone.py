"""
Standalone Feetech Motor Bus Interface

Direct communication with Feetech STS3215 servos without LeRobot.
Minimal memory footprint for constrained hardware.

Based on Feetech servo protocol.
"""

import serial
import struct
import time
from typing import Dict, List, Optional


# Feetech STS3215 Register Addresses
class FeetechRegisters:
    # EEPROM (read-only after lock)
    MODEL_NUMBER = 0x00
    FIRMWARE_VERSION = 0x02
    ID = 0x03
    BAUD_RATE = 0x04
    RETURN_DELAY = 0x05
    MIN_POSITION = 0x09
    MAX_POSITION = 0x0B
    MAX_TEMPERATURE = 0x0D
    MAX_VOLTAGE = 0x0E
    MIN_VOLTAGE = 0x0F
    
    # RAM (read/write)
    TORQUE_ENABLE = 0x28
    GOAL_POSITION = 0x2A
    GOAL_SPEED = 0x2C
    LOCK = 0x30
    PRESENT_POSITION = 0x38
    PRESENT_SPEED = 0x3A
    PRESENT_LOAD = 0x3C
    PRESENT_VOLTAGE = 0x3E
    PRESENT_TEMPERATURE = 0x3F
    OPERATING_MODE = 0x21


# Protocol constants
HEADER = 0xFF
BROADCAST_ID = 0xFE

# Instruction set
INST_PING = 0x01
INST_READ = 0x02
INST_WRITE = 0x03
INST_REG_WRITE = 0x04
INST_ACTION = 0x05
INST_SYNC_READ = 0x82
INST_SYNC_WRITE = 0x83


class FeetechServo:
    """
    Low-level Feetech servo communication.
    
    Optimized for minimal memory usage.
    """
    
    def __init__(self, port: str, baudrate: int = 1000000, timeout: float = 0.05):
        """
        Initialize servo bus.
        
        Args:
            port: Serial port (e.g., '/dev/ttyACM0')
            baudrate: Communication speed (default 1000000)
            timeout: Read timeout in seconds
        """
        self.port = port
        self.baudrate = baudrate
        self.timeout = timeout
        self._serial = None
        
    def connect(self):
        """Open serial connection."""
        if self._serial and self._serial.is_open:
            return
        
        self._serial = serial.Serial(
            port=self.port,
            baudrate=self.baudrate,
            timeout=self.timeout,
            bytesize=serial.EIGHTBITS,
            parity=serial.PARITY_NONE,
            stopbits=serial.STOPBITS_ONE,
        )
        # Clear buffers
        self._serial.reset_input_buffer()
        self._serial.reset_output_buffer()
        time.sleep(0.1)
        
    def disconnect(self):
        """Close serial connection."""
        if self._serial:
            self._serial.close()
            self._serial = None
    
    def _checksum(self, packet: bytes) -> int:
        """Calculate packet checksum."""
        return (~sum(packet[2:])) & 0xFF
    
    def _send_packet(self, motor_id: int, instruction: int, params: bytes = b''):
        """Send instruction packet."""
        length = len(params) + 2
        packet = bytes([HEADER, HEADER, motor_id, length, instruction]) + params
        packet += bytes([self._checksum(packet)])
        self._serial.write(packet)
        
    def _receive_packet(self) -> Optional[bytes]:
        """Receive status packet."""
        # Look for header
        header_count = 0
        while header_count < 2:
            byte = self._serial.read(1)
            if not byte:
                return None
            if byte[0] == HEADER:
                header_count += 1
            else:
                header_count = 0
        
        # Read ID and length
        id_len = self._serial.read(2)
        if len(id_len) < 2:
            return None
            
        motor_id = id_len[0]
        length = id_len[1]
        
        # Read rest of packet
        remaining = self._serial.read(length)
        if len(remaining) < length:
            return None
            
        # Verify checksum
        packet = bytes([HEADER, HEADER, motor_id, length]) + remaining
        if self._checksum(packet[:-1]) != packet[-1]:
            return None
            
        return packet
    
    def ping(self, motor_id: int) -> bool:
        """
        Ping a motor to check if it's present.
        
        Args:
            motor_id: Motor ID (1-253)
            
        Returns:
            True if motor responds
        """
        self._serial.reset_input_buffer()
        self._send_packet(motor_id, INST_PING)
        response = self._receive_packet()
        return response is not None
    
    def read_position(self, motor_id: int) -> Optional[int]:
        """
        Read current position (raw value 0-4095).
        
        Args:
            motor_id: Motor ID
            
        Returns:
            Position value or None if read failed
        """
        self._serial.reset_input_buffer()
        params = bytes([FeetechRegisters.PRESENT_POSITION, 2])
        self._send_packet(motor_id, INST_READ, params)
        
        response = self._receive_packet()
        if response and len(response) >= 7:
            return struct.unpack('<H', response[5:7])[0]
        return None
    
    def write_position(self, motor_id: int, position: int):
        """
        Write goal position.
        
        Args:
            motor_id: Motor ID
            position: Target position (0-4095)
        """
        position = max(0, min(4095, int(position)))
        params = bytes([FeetechRegisters.GOAL_POSITION]) + struct.pack('<H', position)
        self._send_packet(motor_id, INST_WRITE, params)
        
    def set_torque(self, motor_id: int, enable: bool):
        """Enable or disable torque."""
        params = bytes([FeetechRegisters.TORQUE_ENABLE, 1 if enable else 0])
        self._send_packet(motor_id, INST_WRITE, params)
    
    def sync_read_positions(self, motor_ids: List[int]) -> Dict[int, int]:
        """
        Read positions from multiple motors simultaneously.
        
        Args:
            motor_ids: List of motor IDs
            
        Returns:
            Dictionary of {motor_id: position}
        """
        # For STS3215, we need to read one by one (sync read may not be supported)
        positions = {}
        for motor_id in motor_ids:
            pos = self.read_position(motor_id)
            if pos is not None:
                positions[motor_id] = pos
        return positions
    
    def sync_write_positions(self, positions: Dict[int, int]):
        """
        Write positions to multiple motors.
        
        Args:
            positions: Dictionary of {motor_id: position}
        """
        # Build sync write packet
        params = bytes([FeetechRegisters.GOAL_POSITION, 2])  # Start address, data length
        for motor_id, position in positions.items():
            position = max(0, min(4095, int(position)))
            params += bytes([motor_id]) + struct.pack('<H', position)
        
        self._send_packet(BROADCAST_ID, INST_SYNC_WRITE, params)


class StandaloneRobot:
    """
    Standalone SO101 robot control without LeRobot dependency.
    
    Directly communicates with Feetech servos.
    Minimal memory footprint.
    
    Example:
        robot = StandaloneRobot(port='/dev/ttyACM0')
        robot.connect()
        
        # Read positions (in degrees)
        positions = robot.get_positions()
        
        # Move joints
        robot.set_positions({'shoulder_lift': 30.0, 'elbow_flex': -45.0})
        
        robot.disconnect()
    """
    
    # Motor configuration
    MOTOR_IDS = {
        'shoulder_pan': 1,
        'shoulder_lift': 2,
        'elbow_flex': 3,
        'wrist_flex': 4,
        'wrist_roll': 5,
        'gripper': 6,
    }
    
    # Position conversion: 4095 steps = 360 degrees (for STS3215)
    STEPS_PER_DEGREE = 4095.0 / 360.0
    CENTER_POSITION = 2047  # Midpoint
    
    def __init__(self, port: str = '/dev/ttyACM0', baudrate: int = 1000000):
        """
        Initialize robot.
        
        Args:
            port: Serial port
            baudrate: Communication speed
        """
        self._servo = FeetechServo(port, baudrate)
        self._connected = False
        
    def connect(self) -> bool:
        """Connect to robot."""
        try:
            self._servo.connect()
            
            # Verify motors are present
            for name, motor_id in self.MOTOR_IDS.items():
                if not self._servo.ping(motor_id):
                    print(f"Warning: Motor {name} (ID {motor_id}) not responding")
            
            self._connected = True
            return True
        except Exception as e:
            print(f"Connection failed: {e}")
            return False
    
    def disconnect(self):
        """Disconnect from robot."""
        if self._connected:
            # Disable torques
            for motor_id in self.MOTOR_IDS.values():
                try:
                    self._servo.set_torque(motor_id, False)
                except:
                    pass
            self._servo.disconnect()
            self._connected = False
    
    def _raw_to_degrees(self, raw: int) -> float:
        """Convert raw position to degrees."""
        return (raw - self.CENTER_POSITION) / self.STEPS_PER_DEGREE
    
    def _degrees_to_raw(self, degrees: float) -> int:
        """Convert degrees to raw position."""
        return int(degrees * self.STEPS_PER_DEGREE + self.CENTER_POSITION)
    
    def get_positions(self) -> Dict[str, float]:
        """
        Get current joint positions in degrees.
        
        Returns:
            Dictionary of {joint_name: degrees}
        """
        motor_ids = list(self.MOTOR_IDS.values())
        raw_positions = self._servo.sync_read_positions(motor_ids)
        
        positions = {}
        for name, motor_id in self.MOTOR_IDS.items():
            if motor_id in raw_positions:
                positions[name] = self._raw_to_degrees(raw_positions[motor_id])
        
        return positions
    
    def set_positions(self, positions: Dict[str, float]):
        """
        Set joint positions in degrees.
        
        Args:
            positions: Dictionary of {joint_name: degrees}
        """
        raw_positions = {}
        for name, degrees in positions.items():
            if name in self.MOTOR_IDS:
                motor_id = self.MOTOR_IDS[name]
                raw_positions[motor_id] = self._degrees_to_raw(degrees)
        
        self._servo.sync_write_positions(raw_positions)
    
    def enable_torques(self):
        """Enable torques on all motors."""
        for motor_id in self.MOTOR_IDS.values():
            self._servo.set_torque(motor_id, True)
    
    def disable_torques(self):
        """Disable torques on all motors."""
        for motor_id in self.MOTOR_IDS.values():
            self._servo.set_torque(motor_id, False)
    
    def __enter__(self):
        self.connect()
        return self
    
    def __exit__(self, exc_type, exc_val, exc_tb):
        self.disconnect()
        return False
