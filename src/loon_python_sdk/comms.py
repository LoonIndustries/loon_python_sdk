import struct
from typing import Callable

from loon_python_sdk.enums import MotorConfig, MsgType

START_BYTE = 0x7E
MAX_PAYLOAD = 200

def checksum(data: bytes) -> int:
    return sum(data) & 0xFF


def encode_frame(msg_type: int, payload: bytes = b"") -> bytes:
    if len(payload) > MAX_PAYLOAD:
        raise ValueError(f"payload too large ({len(payload)} > {MAX_PAYLOAD})")
    body = bytes([msg_type & 0xFF, len(payload)]) + payload
    return bytes([START_BYTE]) + body + bytes([checksum(body)])


def decode_frame(data: bytes):
    if len(data) < 4:
        raise ValueError(f"frame too short ({len(data)} bytes)")
    if data[0] != START_BYTE:
        raise ValueError(f"bad start byte: 0x{data[0]:02X}")
    msg_type = data[1]
    size = data[2]
    if len(data) != 3 + size + 1:
        raise ValueError(f"length mismatch: expected {3 + size + 1}, got {len(data)}")
    payload = data[3:3 + size]
    expected = checksum(data[1:3 + size])
    actual = data[3 + size]
    if expected != actual:
        raise ValueError(f"checksum mismatch: expected 0x{expected:02X}, got 0x{actual:02X}")
    return msg_type, payload


class StreamFrameDecoder:
    """Extracts frames from a raw byte stream (serial). The ESP32's plain-text
    debug log shares the UART with the binary frames, so anything that isn't a
    valid frame is passed to on_text_line one line at a time.

    Mirrors the firmware's FrameParser: scan for START_BYTE, validate SIZE and
    checksum, and on failure treat one byte as text and rescan. A stray START_BYTE
    ('~') in log text can hold back decoding until enough bytes arrive to reject
    it -- at most ~200 bytes, i.e. less than one telemetry period on a live link."""

    def __init__(
        self,
        on_frame: Callable[[bytes], None],
        on_text_line: Callable[[str], None] = lambda _line: None,
    ):
        self._buf = bytearray()
        self._text = bytearray()
        self._on_frame = on_frame
        self._on_text_line = on_text_line

    def _emit_text(self, data) -> None:
        for b in data:
            if b == 0x0A:  # newline
                self._on_text_line(self._text.decode(errors="replace").rstrip("\r"))
                self._text.clear()
            else:
                self._text.append(b)

    def feed(self, data: bytes) -> None:
        """Feed newly received bytes; calls on_frame with each complete raw frame."""
        self._buf += data
        while True:
            start = self._buf.find(START_BYTE)
            if start < 0:
                self._emit_text(self._buf)
                self._buf.clear()
                return
            if start > 0:
                self._emit_text(self._buf[:start])
                del self._buf[:start]
            if len(self._buf) < 3:
                return  # need START+TYPE+SIZE
            size = self._buf[2]
            if size > MAX_PAYLOAD:
                self._emit_text(self._buf[:1])
                del self._buf[:1]
                continue
            frame_len = 3 + size + 1
            if len(self._buf) < frame_len:
                return  # wait for the rest of the frame
            if checksum(self._buf[1:3 + size]) != self._buf[3 + size]:
                self._emit_text(self._buf[:1])
                del self._buf[:1]
                continue
            frame = bytes(self._buf[:frame_len])
            del self._buf[:frame_len]
            self._on_frame(frame)


# ---- payload helpers (match include/comm.h struct layouts, little-endian) ----

POSE_WIRE_FMT = "<7f"
POSE_WIRE_SIZE = struct.calcsize(POSE_WIRE_FMT)  # 28 bytes (PoseCommand_t)


def pack_pose(x, y, z, roll, pitch, yaw, grip):
    return struct.pack(POSE_WIRE_FMT, x, y, z, roll, pitch, yaw, grip)


def parse_pose(payload: bytes) -> dict:
    """Decode a PoseWire (include/comm.h: 7 little-endian floats)."""
    if len(payload) != POSE_WIRE_SIZE:
        raise ValueError(f"expected {POSE_WIRE_SIZE} bytes for a pose, got {len(payload)}")
    x, y, z, roll, pitch, yaw, grip = struct.unpack(POSE_WIRE_FMT, payload)
    return {
        "x": x,
        "y": y,
        "z": z,
        "roll": roll,
        "pitch": pitch,
        "yaw": yaw,
        "grip": grip,
    }


def pack_joint_angles(base, shoulder, elbow, wrist, twist, claw):
    return struct.pack("<7f", base, shoulder, elbow, wrist, twist, claw, 0.0)  # trailing padding float


def pack_motor_enable(can_id, enabled):
    return struct.pack("<BB", can_id, 1 if enabled else 0)


def pack_motor_zero(can_id):
    return struct.pack("<B", can_id)


def pack_motor_read(can_id):
    return struct.pack("<B", can_id)


def parse_motor_reading(payload: bytes) -> tuple:
    """Decode MotorReadingWire (include/comm.h) into (can_id, ESP32 time in us, position_deg)."""
    return struct.unpack("<BIf", payload)


def pack_motor_position(can_id, degrees, velocity_rpm=0, accel=0):
    """Mirrors MotorPositionCmd in include/comm.h."""
    return struct.pack("<BfHB", can_id, degrees, velocity_rpm, accel)


def pack_motor_jog(can_id, target_deg, speed_deg_s):
    """Mirrors MotorJogCmd in include/comm.h."""
    return struct.pack("<Bff", can_id, target_deg, speed_deg_s)


def pack_homing_cmd(can_id):
    return struct.pack("<B", can_id)


MOTOR_STATE_WIRE_FMT = "<BBB6fHBH"
MOTOR_STATE_WIRE_SIZE = struct.calcsize(MOTOR_STATE_WIRE_FMT)  # 32 bytes
ACK_FMT = "<BB32s"
MOTOR_STATUS_NAMES = {0: "offline", 1: "online", 2: "error"}


def parse_motor_states(payload: bytes) -> list:
    """Decode a packed array of MotorStateWire (include/comm.h) into a list of
    dicts, one per motor."""
    count = len(payload) // MOTOR_STATE_WIRE_SIZE
    motors = []
    for i in range(count):
        chunk = payload[i * MOTOR_STATE_WIRE_SIZE:(i + 1) * MOTOR_STATE_WIRE_SIZE]
        can_id, enabled, status, pos, target, speed, kp, ki, kd, kv, reversed_, workingCurrentMa = struct.unpack(MOTOR_STATE_WIRE_FMT, chunk)
        motors.append({
            "can_id": can_id,
            "enabled": bool(enabled),
            "status": status,
            "position_deg": pos,
            "target_position_deg": target,
            "speed_rpm": speed,
            "kp": kp,
            "ki": ki,
            "kd": kd,
            "kv": kv,
            "reversed": bool(reversed_),
            "working_current_ma": workingCurrentMa
        })
    return motors


# Mirrors ArmTelemetryWire in include/comm.h:
#   uint32 timestampMs, uint8 motorCount, uint8 firmwareVersion,
#   MotorStateWire motors[motorCount], PoseWire pose
ARM_TELEMETRY_HEADER_FMT = "<IBB"
ARM_TELEMETRY_HEADER_SIZE = struct.calcsize(ARM_TELEMETRY_HEADER_FMT)  # 6 bytes


def parse_arm_telemetry(payload: bytes) -> dict:
    """Decode an ARM_TELEMETRY payload into
    {"timestamp_ms", "firmware_version", "motors": [motor dicts], "pose": pose dict}."""
    if len(payload) < ARM_TELEMETRY_HEADER_SIZE:
        raise ValueError(f"arm telemetry too short ({len(payload)} bytes)")
    timestamp_ms, motor_count, firmware_version = struct.unpack_from(ARM_TELEMETRY_HEADER_FMT, payload)
    motors_end = ARM_TELEMETRY_HEADER_SIZE + motor_count * MOTOR_STATE_WIRE_SIZE
    expected = motors_end + POSE_WIRE_SIZE
    if len(payload) != expected:
        raise ValueError(
            f"arm telemetry with {motor_count} motors should be {expected} bytes, got {len(payload)}"
        )
    return {
        "timestamp_ms": timestamp_ms,
        "firmware_version": firmware_version,
        "motors": parse_motor_states(payload[ARM_TELEMETRY_HEADER_SIZE:motors_end]),
        "pose": parse_pose(payload[motors_end:]),
    }


# Mirrors MotorConfig in include/config.h.
MOTOR_CONFIG_FMT = "I3f8H6B2?"


def pack_config_set(can_id: int, config: MotorConfig, save: bool) -> bytes:
    """Mirrors ConfigSetCmd in include/comm.h."""
    c = config
    return struct.pack(
        "<BB" + MOTOR_CONFIG_FMT, can_id, 1 if save else 0,
        c.home_offset, *c.gravity,
        c.kp, c.ki, c.kd, c.kv, c.velocity, c.working_current_ma, c.home_speed, c.home_current,
        c.accel, c.work_mode, c.home_trig, c.home_dir, c.home_limit_enable, c.home_mode,
        c.reversed, c.over_current_protect,
    )


def parse_config_data(payload: bytes) -> tuple:
    """Decode a CONFIG_DATA frame (ConfigDataWire) into (can_id, MotorConfig)."""
    can_id, home_offset, g0, g1, g2, *rest = struct.unpack("<B" + MOTOR_CONFIG_FMT, payload)
    return can_id, MotorConfig(home_offset, [g0, g1, g2], *rest)


def pack_wifi_set(ssid: str, password: str) -> bytes:
    """Mirrors WifiConfig in include/config.h."""
    name, secret = ssid.encode(), password.encode()
    if len(name) > 32 or b"\0" in name:
        raise ValueError("a WiFi network name has at most 32 bytes")
    if (secret and not 8 <= len(secret) <= 64) or b"\0" in secret:
        raise ValueError("a WiFi password has 8 to 64 characters, or none for an open network")
    return struct.pack("<33s65s", name, secret)


def parse_wifi_data(payload: bytes) -> str:
    """Decode WifiDataWire (include/comm.h) into the network's name."""
    return payload.split(b"\x00", 1)[0].decode(errors="replace")


def parse_ack(payload: bytes) -> tuple:
    """Decode an ACK into (acked_type, success, message)."""
    acked_type, success, message = struct.unpack(ACK_FMT, payload)
    return acked_type, bool(success), message.split(b"\x00", 1)[0].decode(errors="replace")


def describe_payload(msg_type: int, payload: bytes) -> str:
    try:
        t = MsgType(msg_type)
    except ValueError:
        return f"unknown type 0x{msg_type:02X}, {len(payload)} bytes: {payload.hex()}"

    if t == MsgType.PONG:
        return "PONG (heartbeat)"
    if t == MsgType.ACK:
        acked_type, success, text = parse_ack(payload)
        try:
            acked_name = MsgType(acked_type).name
        except ValueError:
            acked_name = f"0x{acked_type:02X}"
        status = "OK" if success else "FAIL"
        return f"ACK[{acked_name}] {status}" + (f" ({text})" if text else "")
    if t == MsgType.LOG:
        return f"LOG: {payload.decode(errors='replace')}"
    if t == MsgType.ARM_TELEMETRY:
        telemetry = parse_arm_telemetry(payload)
        p = telemetry["pose"]
        lines = [
            f"  t={telemetry['timestamp_ms']}ms fw=v{telemetry['firmware_version']} "
            f"pose: pos=({p['x']:.2f}, {p['y']:.2f}, {p['z']:.2f}) "
            f"rot=({p['roll']:.2f}, {p['pitch']:.2f}, {p['yaw']:.2f}) grip={p['grip']:.2f}"
        ]
        for m in telemetry["motors"]:
            lines.append(
                f"  motor {m['can_id']}: {'enabled' if m['enabled'] else 'disabled'}, "
                f"{MOTOR_STATUS_NAMES.get(m['status'], m['status'])}, "
                f"pos={m['position_deg']:.2f} target={m['target_position_deg']:.2f} speed={m['speed_rpm']:.2f} "
                f"pid=({m['kp']:.0f},{m['ki']:.0f},{m['kd']:.0f},{m['kv']})"
                f" current={m['working_current_ma']}mA"
                f"{' REVERSED' if m['reversed'] else ''}"
            )
        return "ARM_TELEMETRY:\n" + "\n".join(lines)
    if t == MsgType.WIFI_DATA:
        return f"WIFI_DATA {parse_wifi_data(payload)!r}"
    if t == MsgType.CONFIG_DATA:
        can_id, config = parse_config_data(payload)
        return f"CONFIG_DATA motor {can_id}: {config}"
    if t == MsgType.MOTOR_READING:
        can_id, t_us, position = parse_motor_reading(payload)
        return f"MOTOR_READING motor {can_id}: {position:.2f} at {t_us} us"
    return f"{t.name}, {len(payload)} bytes: {payload.hex()}"


