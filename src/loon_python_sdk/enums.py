from dataclasses import dataclass, field
from enum import IntEnum
from typing import Dict, List, Optional


class MsgType(IntEnum):
    PING = 0x00
    PONG = 0x01
    ACK = 0x02
    LOG = 0x03
    STATUS_REQUEST = 0x04  # ESP32 replies with an immediate ARM_TELEMETRY frame
    POSE_CMD = 0x10
    JOINT_ANGLES_CMD = 0x11
    MOTOR_ENABLE = 0x20
    MOTOR_ZERO = 0x21
    MOTOR_SET_PID = 0x22
    MOTOR_POSITION = 0x23
    CONFIG_HOMING = 0x24
    EXECUTE_HOMING = 0x25
    HOME_ARM = 0x26
    MOTOR_JOG = 0x2D  # run toward a target at a speed; ACK only on failure
    MOTOR_SET_CURRENT = 0x27
    MOTOR_GET_PID = 0x28  # ESP32 reads the motor driver's gains and replies with PID_REPORT
    MOTOR_SAVE_PID = 0x29  # apply gains and save them to the ESP32's loon_config.json
    STEP_TEST = 0x2A  # ACK now, STEP_TEST_DATA chunks when the capture finishes
    # All motors + the FK pose in one frame, broadcast every ~200ms.
    ARM_TELEMETRY = 0x30
    PID_REPORT = 0x32
    STEP_TEST_DATA = 0x33


class StepTestStatus(IntEnum):
    OK = 0
    BUSY = 1
    BAD_PARAMS = 2
    MOTOR_ERROR = 3
    ABORTED = 4  # a motor was disabled (e.g. E-stop) during the capture


class TransportType(IntEnum):
    WEBSOCKET = 0
    SERIAL = 1


class MotorConnectionStatus(IntEnum):
    OFFLINE = 0
    ONLINE = 1
    ERROR = 2

class MotorIds(IntEnum):
    BASE = 1
    SHOULDER = 2
    ELBOW = 3
    WRIST = 4
    END = 5

@dataclass
class MotorTelemetry:
    can_id: int
    enabled: bool
    status: int  # MotorConnectionStatus
    position_deg: float
    target_position_deg: float
    speed_rpm: float
    kp: float
    ki: float
    kd: float
    reversed: bool
    working_current_ma: int = 0


@dataclass
class PoseTelemetry:
    x: float
    y: float
    z: float
    roll: float
    pitch: float
    yaw: float
    grip: float


@dataclass
class ArmTelemetry:
    """One ARM_TELEMETRY snapshot: every motor plus the FK pose computed from
    those same motor positions, taken at the same instant on the ESP32."""

    timestamp_ms: int  # ESP32 millis() when the snapshot was taken
    firmware_version: int
    motors: Dict[int, MotorTelemetry] = field(default_factory=dict)  # keyed by CAN id
    pose: Optional[PoseTelemetry] = None


# The motor drivers (MKS SERVO42D/57D, vFOC mode) take integer gains 0-1024.
PID_GAIN_MAX = 1024


@dataclass
class PidGains:
    """A motor driver's position-loop gains. Factory defaults are the
    MKS values Kp 220, Ki 100, Kd 270, Kv 320."""

    kp: int = 220
    ki: int = 100
    kd: int = 270
    kv: int = 320


@dataclass
class StepResponse:
    """One step test: the motor was commanded from start_deg to target_deg
    and its position sampled as fast as the CAN bus allows."""

    can_id: int
    status: StepTestStatus
    start_deg: float
    target_deg: float
    times_ms: List[float] = field(default_factory=list)  # since the move command
    positions_deg: List[float] = field(default_factory=list)
