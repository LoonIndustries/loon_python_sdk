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
    MOTOR_POSITION = 0x23
    EXECUTE_HOMING = 0x25
    HOME_ARM = 0x26
    STOP_ARM = 0x27  # emergency stop: freezes the arm until RELEASE_STOP; ACK
    RELEASE_STOP = 0x28  # ACK
    MOTOR_JOG = 0x2D  # run toward a target at a speed; ACK only on failure
    MOTOR_READ = 0x2E  # read a position right now; ESP32 replies with MOTOR_READING
    # All motors + the FK pose in one frame, broadcast every ~200ms.
    ARM_TELEMETRY = 0x30
    MOTOR_READING = 0x35
    CONFIG_GET = 0x40  # one motor's config; ESP32 replies with CONFIG_DATA
    CONFIG_SET = 0x41  # replace one motor's config; ACK
    CONFIG_DATA = 0x42
    WIFI_GET = 0x43  # ESP32 replies with WIFI_DATA
    WIFI_SET = 0x44  # the network to join from the next boot; ACK
    WIFI_DATA = 0x45


class TransportType(IntEnum):
    WEBSOCKET = 0
    SERIAL = 1


class MotorConnectionStatus(IntEnum):
    OFFLINE = 0
    ONLINE = 1
    ERROR = 2
    STOPPED = 3  # online, but the emergency stop is on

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
    kv: int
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


@dataclass
class MotorConfig:
    """One motor's settings on the ESP32. Mirrors MotorConfig in the
    firmware's include/config.h, in the same order."""

    home_offset: int  # encoder counts (0x4000 = 360 deg); mechanical-limit homing only
    # How far gravity makes the joint sag, in degrees:
    #   gravity[0]*cos(upper arm) + gravity[1]*cos(forearm) + gravity[2]*cos(hand)
    # with link angles from horizontal. Moves aim past the target by that much.
    # All zeros = no correction. Only motors 2-4 use it, and they need ki = 0.
    gravity: List[float]
    kp: int  # position-loop gains, 0-1024
    ki: int
    kd: int
    kv: int
    velocity: int  # normal movement speed, RPM
    working_current_ma: int  # maximum operating current
    home_speed: int  # RPM
    home_current: int  # mA; mechanical-limit homing only
    accel: int  # 0-255, 0 = no ramp
    work_mode: int  # 5 = bus FOC; only takes effect at boot
    home_trig: int
    home_dir: int  # 0 = CW, 1 = CCW
    home_limit_enable: int
    home_mode: int  # 0 = origin switch, 1 = mechanical limit, 2 = single lap
    reversed: bool
    over_current_protect: bool
