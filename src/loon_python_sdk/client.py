import struct
import threading
import time
from dataclasses import replace
from typing import Callable, Dict, List, Optional, Tuple

from loon_python_sdk.comms import (
    decode_frame,
    describe_payload,
    encode_frame,
    pack_config_set,
    pack_homing_cmd,
    pack_homing_config,
    pack_joint_angles,
    pack_motor_current,
    pack_motor_enable,
    pack_motor_pid,
    pack_motor_jog,
    pack_motor_position,
    pack_motor_read,
    pack_motor_zero,
    pack_pid_gains,
    pack_pose,
    pack_step_test,
    parse_ack,
    parse_arm_telemetry,
    parse_config_data,
    parse_motor_reading,
    parse_pid_gains,
    parse_step_chunk,
)
from loon_python_sdk.enums import (
    PID_GAIN_MAX,
    ArmTelemetry,
    MotorConfig,
    MotorIds,
    MotorTelemetry,
    MsgType,
    PidGains,
    PoseTelemetry,
    StepResponse,
    StepTestStatus,
)
from loon_python_sdk.transport import SerialTransport, Transport, WebSocketTransport


class Loon5Arm:
    """High-level client for communicating with the Loon 5 robotic arm.

    Provides high-level commands for joint positioning, Cartesian pose control (IK),
    homing, motor PID tuning, telemetry tracking, and heartbeat monitoring across
    different communication transports (WebSocket or Serial).
    """

    def __init__(
        self,
        transport: Optional[Transport] = None,
        on_telemetry: Optional[Callable[[ArmTelemetry], None]] = None,
        on_message: Optional[Callable[[str], None]] = None,
    ):
        """Initialize a Loon robot arm client.

        Args:
            transport: The underlying communication transport (WebSocketTransport or
                SerialTransport). If None, can be configured later or initialized via
                factory classmethods `from_websocket()` or `from_serial()`.
            on_telemetry: Optional callback invoked with an ArmTelemetry snapshot
                (every motor's state plus the forward-kinematics pose) each time an
                ARM_TELEMETRY frame arrives (~5 times/sec).
            on_message: Optional callback receiving human-readable text for
                everything else the arm reports: ACKs, LOG messages, and (serial
                only, when show_device_log is set) ESP32 debug text. Defaults to
                print().

            Both callbacks run on the transport's background receiver thread;
            callers sharing state across threads (e.g. a GUI or game loop) need
            their own locking.
        """
        self.transport = transport
        self.on_telemetry = on_telemetry
        self.on_message: Callable[[str], None] = on_message or print
        self.telemetry: Dict[int, dict] = {}
        self.pose_telemetry: Optional[dict] = None
        self.telemetry_timestamp_ms: Optional[int] = None  # ESP32 millis() of the last snapshot
        self.firmware_version: Optional[int] = None
        self._telemetry_lock = threading.Lock()
        self.started: bool = False
        self._last_rx_time: Optional[float] = None  # time.monotonic() of the last valid frame
        self._first_frame = threading.Event()
        # Requests waiting for a reply (see _request()).
        self._waiters: List["_Waiter"] = []
        self._waiters_lock = threading.Lock()
        # One config change at a time: each is a read, an edit and a write.
        self._config_lock = threading.RLock()

        # Telemetry (~5/sec) and heartbeat (~1/3sec) are broadcast continuously by the
        # ESP32 and quickly bury any other output, so they're hidden by default.
        self.show_telemetry: bool = False
        self.show_heartbeat: bool = False
        # Serial only: the ESP32's plain-text debug log shares the UART.
        self.show_device_log: bool = False
    def __enter__(self):
        self.start();
        return self;
    def __exit__(self, exc_type, exc_val, exc_tb):
        self.close();

    @classmethod
    def from_websocket(cls, url: str, **callbacks) -> "Loon5Arm":
        """Create a client using the WebSocket (WiFi) transport.

        Args:
            url: WebSocket URL of the ESP32 (e.g., 'ws://192.168.4.1:80/ws').
            **callbacks: on_telemetry and/or on_message (see the constructor).

        Returns:
            A configured client ready to be started via `client.start()`.
        """
        instance = None
        transport = WebSocketTransport(
            url, on_frame_received=lambda frame: instance._handle_frame(frame)
        )
        instance = cls(transport, **callbacks)
        return instance

    @classmethod
    def from_serial(cls, port: str, baudrate: int = 115200, **callbacks) -> "Loon5Arm":
        """Create a client using the Serial (USB) transport.

        Args:
            port: Serial device path or COM port (e.g., '/dev/ttyUSB0' or 'COM3').
            baudrate: Communication baud rate in bits/sec (default: 115200).
            **callbacks: on_telemetry and/or on_message (see the constructor).

        Returns:
            A configured client ready to be started via `client.start()`.
        """
        instance = None
        transport = SerialTransport(
            port=port,
            baudrate=baudrate,
            on_frame_received=lambda frame: instance._handle_frame(frame),
            on_text_line=lambda line: instance._handle_device_log(line),
        )
        instance = cls(transport, **callbacks)
        return instance

    def start(self, timeout: float = 10.0) -> None:
        """Start the transport background communication thread and connect.

        Args:
            timeout: Maximum seconds to wait for connection confirmation before
                raising a RuntimeError.

        Raises:
            RuntimeError: If no transport is attached, or if connection fails.
        """
        if self.transport is None:
            raise RuntimeError("No transport configured for client.")
        deadline = time.monotonic() + timeout
        self.transport.start(timeout=timeout)
        self.started = True

        # Wait for the ESP32 to answer. Over serial the firmware doesn't
        # broadcast telemetry until it has heard from the host, and the board
        # may still be booting, so keep pinging until the first frame arrives.
        while not self._first_frame.is_set():
            if time.monotonic() >= deadline:
                self.close()
                raise RuntimeError("no response from the arm (is the firmware running?)")
            self.ping()
            self._first_frame.wait(timeout=0.5)

    # The ESP32 broadcasts telemetry every ~200ms and a heartbeat every 3s.
    CONNECTION_TIMEOUT_S = 5.0

    def is_connected(self) -> bool:
        """True if a valid frame has arrived from the arm in the last few seconds."""
        last = self._last_rx_time
        return (
            self.started
            and last is not None
            and time.monotonic() - last < self.CONNECTION_TIMEOUT_S
        )

    def _handle_device_log(self, line: str) -> None:
        """Internal callback for ESP32 debug text received over serial."""
        if self.show_device_log and line.strip():
            self.on_message(f"[esp32] {line}")

    def _handle_frame(self, message: bytes) -> None:
        """Internal callback invoked when raw binary frames are received from transport.

        Decodes the frame boundary, parses telemetry and status packets, updates
        internal telemetry cache, triggers user callbacks, and prints console messages.

        Args:
            message: Raw bytes containing a single validated packet.
        """
        try:
            msg_type, payload = decode_frame(message)
        except ValueError as e:
            self.on_message(f"[recv] malformed frame ({e}): {message.hex()}")
            return

        self._last_rx_time = time.monotonic()
        self._first_frame.set()

        with self._waiters_lock:
            waiters = list(self._waiters)
        for waiter in waiters:
            waiter.offer(msg_type, payload)

        # Arm telemetry broadcasts: every motor (CAN status, angles, speeds,
        # PID gains) plus the FK pose, in one snapshot.
        if msg_type == MsgType.ARM_TELEMETRY:
            try:
                parsed = parse_arm_telemetry(payload)
            except ValueError as e:
                self.on_message(f"[recv] bad ARM_TELEMETRY ({e})")
                return
            with self._telemetry_lock:
                for m in parsed["motors"]:
                    self.telemetry[m["can_id"]] = m
                self.pose_telemetry = parsed["pose"]
                self.telemetry_timestamp_ms = parsed["timestamp_ms"]
                self.firmware_version = parsed["firmware_version"]
            if self.on_telemetry is not None:
                self.on_telemetry(self.get_telemetry())
            if not self.show_telemetry:
                return

        # Suppress heartbeat pong prints unless explicitly enabled
        if msg_type == MsgType.PONG and not self.show_heartbeat:
            return
        # Polling read_position() makes hundreds of these.
        if msg_type == MsgType.MOTOR_READING and not self.show_telemetry:
            return
        # Step test samples arrive in dozens of chunks; step_test() collects them.
        if msg_type == MsgType.STEP_TEST_DATA and not self.show_telemetry:
            return

        self.on_message(f"[recv] {describe_payload(msg_type, payload)}")

    def send(self, msg_type: int, payload: bytes = b"") -> None:
        """Encode and transmit a binary command frame to the robot controller.

        Frames follow the wire protocol format:
            [START 0x7E][TYPE 1B][SIZE 1B][PAYLOAD 0-200B][CHECKSUM 1B]

        Args:
            msg_type: Packet command identifier (from MsgType enum or integer).
            payload: Binary payload bytes (little-endian encoded).

        Raises:
            RuntimeError: If client transport is not configured.
            ValueError: If payload length exceeds MAX_PAYLOAD (200 bytes).
        """
        if self.transport is None:
            raise RuntimeError("No transport configured for client.")
        frame = encode_frame(msg_type, payload)
        self.transport.send_bytes(frame)

    def home_arm(self) -> None:
        """Execute automated sequential homing of arm motors 2, 3, and 4.

        Sends MsgType.HOME_ARM (0x26). The ESP32 executes homing in the background:
        Motor 2 (Shoulder) -> Motor 3 (Elbow) -> Motor 4 (Wrist) in order.
        An immediate ACK indicates the routine started; watch console LOG messages
        for intermediate motor completion and the final result.
        """
        self.send(MsgType.HOME_ARM)

    def home_motor(self, can_id: int) -> None:
        """Execute homing sequence for a single specified motor.

        Sends MsgType.EXECUTE_HOMING (0x25) with target CAN ID.

        Args:
            can_id: CAN bus identifier of the motor to home (e.g., 2, 3, or 4).
        """
        self.send(MsgType.EXECUTE_HOMING, pack_homing_cmd(can_id))

    def config_homing(
        self,
        can_id: int,
        direction: int,
        speed: int,
        mode: int,
        offset: int,
        current: int,
    ) -> None:
        """Configure homing parameters for a motor before homing is executed.

        Sends MsgType.CONFIG_HOMING (0x24) to program the motor's homing behavior.

        Args:
            can_id: CAN bus ID of the target motor.
            direction: Search direction (0 = Clockwise, 1 = Counter-Clockwise).
            speed: Homing seek speed in RPM (0 to 3000 RPM).
            mode: Homing mode (0 = origin-switch, 1 = mechanical-limit, 2 = single-lap).
            offset: Origin offset count from triggered position.
            current: Zero-return threshold current in mA (for stall/limit detection).
        """
        self.send(
            MsgType.CONFIG_HOMING,
            pack_homing_config(can_id, direction, speed, mode, offset, current),
        )

    def set_pose(
        self,
        x: float,
        y: float = 0.0,
        z: float = 0.0,
        roll: float = 0.0,
        pitch: float = 0.0,
        yaw: float = 0.0,
        grip: float = 0.0,
    ) -> None:
        """Command end-effector Cartesian pose using the ESP32 on-board Inverse Kinematics (IK).

        Sends MsgType.POSE_CMD (0x10). The controller's IK solver computes target
        joint angles to position and orient the gripper tool center point (TCP).

        Args:
            x: Forward Cartesian position from base center.
            y: Lateral Cartesian position (set to 0.0 to prevent base rotation if wired).
            z: Vertical Cartesian height position.
            roll: Tool wrist roll angle (degrees).
            pitch: Tool wrist pitch angle (degrees).
            yaw: Tool wrist yaw angle (degrees).
            grip: Claw gripper position value (0 = closed, higher = open).
        """
        self.send(MsgType.POSE_CMD, pack_pose(x, y, z, roll, pitch, yaw, grip))

    def set_angle(self, can_id: int, degrees: float, velocity_rpm: int = 0, accel: int = 0) -> None:
        """Command an individual motor directly to an absolute target angle.

        Sends MsgType.MOTOR_POSITION (0x23).

        Args:
            can_id: Target motor CAN bus identifier (1 to 5).
            degrees: Target position in degrees.
            velocity_rpm: Move speed; 0 uses the motor's configured one.
            accel: Move acceleration (1-255); 0 uses the configured one.
        """
        self.send(MsgType.MOTOR_POSITION, pack_motor_position(can_id, degrees, velocity_rpm, accel))

    def read_position(self, can_id: int, timeout: float = 0.5) -> Tuple[float, int]:
        """Read a motor's position right now, instead of waiting for telemetry.

        Sends MsgType.MOTOR_READ (0x2E) and waits for MOTOR_READING (0x35).

        Returns:
            (position in joint degrees, ESP32 time of the reading in
            microseconds, which wraps at 2**32).

        Raises:
            RuntimeError: The motor did not reply.
            TimeoutError: The arm did not reply.
        """

        def handle(msg_type, payload):
            error = self._failed_ack(msg_type, payload, MsgType.MOTOR_READ)
            if error:
                raise RuntimeError(f"read position of motor {int(can_id)}: {error}")
            if msg_type != MsgType.MOTOR_READING:
                return None
            got_id, t_us, position = parse_motor_reading(payload)
            return (position, t_us) if got_id == can_id else None

        return self._request(MsgType.MOTOR_READ, pack_motor_read(can_id), handle, timeout)

    # The ESP32 stops a jog that is not repeated within this long (kJogTimeoutMs).
    JOG_TIMEOUT_S = 0.5

    def jog(self, can_id: int, target_deg: float, speed_deg_s: float) -> None:
        """Run one motor toward target_deg at speed_deg_s, for gamepad-style
        control. One command per change instead of a stream of positions, so
        the motor keeps a smooth speed.

        Sends MsgType.MOTOR_JOG (0x2D). The speed is capped at the motor's
        configured velocity. Call it again at least every JOG_TIMEOUT_S while
        the motor should keep going (repeats cost no CAN traffic); otherwise
        the ESP32 stops it. Use stop_jog() to stop. set_angle(),
        set_joint_angles() and disabling the motor also end a jog.

        Args:
            can_id: Motor CAN id (1-5).
            target_deg: Where to stop at the latest, usually the joint limit in
                the direction of travel (joint degrees).
            speed_deg_s: Joint speed in degrees per second, > 0.
        """
        self.send(MsgType.MOTOR_JOG, pack_motor_jog(can_id, target_deg, max(0.0, speed_deg_s)))

    def stop_jog(self, can_id: int) -> None:
        """Decelerate a jogging motor to a stop where it is."""
        self.send(MsgType.MOTOR_JOG, pack_motor_jog(can_id, 0.0, 0.0))

    def set_joint_angles(
        self,
        base: float = 0.0,
        shoulder: float = 0.0,
        elbow: float = 0.0,
        wrist: float = 0.0,
        twist: float = 0.0,
        claw: float = 0.0,
    ) -> None:
        """Command all five motor joints and the claw at once, bypassing IK.

        Sends MsgType.JOINT_ANGLES_CMD (0x11).

        Args:
            base: Base rotation joint angle in degrees (Joint 1).
            shoulder: Shoulder pitch joint angle in degrees (Joint 2).
            elbow: Elbow pitch joint angle in degrees (Joint 3).
            wrist: Wrist pitch joint angle in degrees (Joint 4).
            twist: Wrist roll/twist joint angle in degrees (Joint 5).
            claw: Claw opening. The claw is a servo, not a CAN motor: it is sent
                in the same command but has no motor telemetry of its own.
        """
        self.send(
            MsgType.JOINT_ANGLES_CMD,
            pack_joint_angles(base, shoulder, elbow, wrist, twist, claw),
        )

    def set_angles(
        self,
        base: float = 0.0,
        shoulder: float = 0.0,
        elbow: float = 0.0,
        wrist: float = 0.0,
        twist: float = 0.0,
        claw: float = 0.0,
    ) -> None:
        """Convenience alias for `set_joint_angles()`."""
        self.set_joint_angles(base, shoulder, elbow, wrist, twist, claw)

    def set_pid(
        self, can_id: int, kp: float, ki: float, kd: float, kv: Optional[float] = None
    ) -> None:
        """Change a motor's gains on the fly, until it reboots. Use save_pid()
        to keep them.

        Sends MsgType.MOTOR_SET_PID (0x22). Gains are integers 0-1024 in the
        motor driver (MKS defaults: Kp 220, Ki 100, Kd 270, Kv 320).

        Args:
            can_id: CAN bus identifier of the motor.
            kp: Proportional gain (stiffness, rise time).
            ki: Integral gain (removes steady-state error and gravity droop).
            kd: Derivative gain (damps oscillation and overshoot).
            kv: Velocity-loop gain; None keeps the motor's current Kv.
        """
        self.send(MsgType.MOTOR_SET_PID, pack_motor_pid(can_id, kp, ki, kd, kv))

    def set_working_current(self, can_id: int, milliamps: int) -> None:
        """Set a motor's operating current limit.

        Sends MsgType.MOTOR_SET_CURRENT (0x27). The motor stores it in its own
        flash. 42D/28D/35D motors accept up to 3000 mA, 57D up to 5200 mA.

        Args:
            can_id: CAN bus identifier of the motor.
            milliamps: Operating current limit in mA.
        """
        self.send(MsgType.MOTOR_SET_CURRENT, pack_motor_current(can_id, milliamps))

    def enable_motor(self, can_id: int, enabled: bool = True) -> None:
        """Enable or disable drive torque for a motor.

        Sends MsgType.MOTOR_ENABLE (0x20).

        Args:
            can_id: CAN bus identifier of the motor.
            enabled: True to engage active torque control, False to freewheel.
        """
        self.send(MsgType.MOTOR_ENABLE, pack_motor_enable(can_id, enabled))

    def zero_motor(self, can_id: int) -> None:
        """Set a motor's current position as its zero.

        Sends MsgType.MOTOR_ZERO (0x21).

        Args:
            can_id: CAN bus identifier of the motor.
        """
        self.send(MsgType.MOTOR_ZERO, pack_motor_zero(can_id))

    def send_log(self, text: str) -> None:
        """Send a text message to the ESP32, which prints it on its serial console.

        Sends MsgType.LOG (0x03).

        Raises:
            ValueError: The text is longer than 200 bytes (UTF-8).
        """
        self.send(MsgType.LOG, text.encode())

    def get_motor_telemetry(self, can_id: int) -> Optional[MotorTelemetry]:
        """Return the latest telemetry for a specific motor, or None if not yet received.

        Args:
            can_id: CAN bus identifier of the motor.

        Returns:
            MotorTelemetry dataclass for the requested motor, or None if no
            telemetry frame has been received for that CAN ID yet.
        """
        with self._telemetry_lock:
            data = self.telemetry.get(can_id)
            return MotorTelemetry(**data) if data is not None else None

    def get_arm_telemetry(self) -> Dict[int, MotorTelemetry]:
        """Return the latest telemetry for all motors that have reported in.

        Returns:
            Dictionary mapping each motor's CAN ID to its latest MotorTelemetry.
        """
        with self._telemetry_lock:
            return {
                can_id: MotorTelemetry(**data)
                for can_id, data in self.telemetry.items()
            }

    def request_telemetry(self) -> None:
        """Ask the ESP32 for an immediate telemetry snapshot.

        Sends MsgType.STATUS_REQUEST (0x04); the ESP32 replies with an
        ARM_TELEMETRY (0x30) frame. Telemetry is also broadcast every ~200ms,
        so this is only needed for an update sooner than that.
        """
        self.send(MsgType.STATUS_REQUEST)

    def request_pose(self) -> None:
        """Alias of `request_telemetry()`: the FK pose comes in ARM_TELEMETRY."""
        self.request_telemetry()

    def get_telemetry(self) -> Optional[ArmTelemetry]:
        """Return the latest full snapshot (all motors + FK pose), or None if no
        ARM_TELEMETRY frame has been received yet."""
        with self._telemetry_lock:
            if self.telemetry_timestamp_ms is None:
                return None
            return ArmTelemetry(
                timestamp_ms=self.telemetry_timestamp_ms,
                firmware_version=self.firmware_version,
                motors={
                    can_id: MotorTelemetry(**data)
                    for can_id, data in self.telemetry.items()
                },
                pose=PoseTelemetry(**self.pose_telemetry)
                if self.pose_telemetry is not None
                else None,
            )

    def get_pose_telemetry(self) -> Optional[PoseTelemetry]:
        """Return the latest FK pose telemetry, or None if not yet received.

        Returns:
            PoseTelemetry dataclass with (x, y, z, roll, pitch, yaw, grip),
            or None if no ARM_TELEMETRY frame has been received yet.
        """
        with self._telemetry_lock:
            return (
                PoseTelemetry(**self.pose_telemetry)
                if self.pose_telemetry is not None
                else None
            )


    # ---- request/reply ----

    def _request(self, msg_type: int, payload: bytes, handler, timeout: float):
        """Send a command and block until `handler` finishes with a reply.

        handler(msg_type, payload) is called with every frame that arrives
        until it returns something other than None (the result) or raises (the
        error). It runs on the receiver thread.
        """
        waiter = _Waiter(handler)
        with self._waiters_lock:
            self._waiters.append(waiter)
        try:
            self.send(msg_type, payload)
            if not waiter.done.wait(timeout):
                raise TimeoutError(f"no reply to {MsgType(msg_type).name} within {timeout:.1f}s")
            if waiter.error is not None:
                raise waiter.error
            return waiter.result
        finally:
            with self._waiters_lock:
                self._waiters.remove(waiter)

    @staticmethod
    def _failed_ack(msg_type: int, payload: bytes, request: MsgType) -> Optional[str]:
        """The firmware's failure message if this frame is a failed ACK of `request`."""
        if msg_type != MsgType.ACK:
            return None
        acked, ok, text = parse_ack(payload)
        if acked == request and not ok:
            return text or "failed"
        return None

    # ---- config ----

    def get_motor_config(self, can_id: int, timeout: float = 2.0) -> MotorConfig:
        """One motor's settings, as the arm is using them.

        Sends MsgType.CONFIG_GET (0x40) and waits for CONFIG_DATA (0x42).

        Raises:
            RuntimeError: The motor id is invalid.
            TimeoutError: The arm did not reply.
        """

        def handle(msg_type, payload):
            error = self._failed_ack(msg_type, payload, MsgType.CONFIG_GET)
            if error:
                raise RuntimeError(f"get config of motor {int(can_id)}: {error}")
            if msg_type != MsgType.CONFIG_DATA:
                return None
            got_id, config = parse_config_data(payload)
            return config if got_id == can_id else None

        return self._request(MsgType.CONFIG_GET, bytes([can_id]), handle, timeout)

    def set_motor_config(
        self, can_id: int, config: MotorConfig, save: bool = True, timeout: float = 3.0
    ) -> None:
        """Replace all of one motor's settings and send them to the motor. Get
        them with get_motor_config() first and edit what you want to change, or
        use update_motor_config().

        Args:
            can_id: CAN bus identifier of the motor.
            config: The new settings.
            save: Also store them in the ESP32's loon_config.json. If False,
                they last until the ESP32 reboots.
            timeout: Seconds to wait for the arm.

        Don't call this from an on_telemetry/on_message callback: it waits for
        a reply that arrives on the same thread.

        Sends MsgType.CONFIG_SET (0x41) and waits for its ACK.

        Raises:
            ValueError: A value has the wrong type or doesn't fit its field.
            RuntimeError: The arm refused a value (then nothing changed), the motor
                didn't reply, or saving failed.
            TimeoutError: The arm did not reply.
        """

        def handle(msg_type, payload):
            if msg_type != MsgType.ACK:
                return None
            acked, ok, text = parse_ack(payload)
            if acked != MsgType.CONFIG_SET:
                return None
            if not ok:
                raise RuntimeError(f"set config of motor {int(can_id)}: {text}")
            return True

        try:
            payload = pack_config_set(can_id, config, save)
        except struct.error as e:
            raise ValueError(f"invalid config for motor {int(can_id)}: {e}") from None
        with self._config_lock:
            self._request(MsgType.CONFIG_SET, payload, handle, timeout)

    def update_motor_config(self, can_id: int, save: bool = True, **changes) -> None:
        """Change some of one motor's settings (MotorConfig field names) and
        keep the rest, e.g. update_motor_config(2, velocity=300)."""
        with self._config_lock:
            self.set_motor_config(can_id, replace(self.get_motor_config(can_id), **changes), save)

    def get_config(self) -> Dict[int, MotorConfig]:
        """Every motor's settings, keyed by CAN id."""
        return {int(m): self.get_motor_config(m) for m in MotorIds}

    # ---- PID tuning ----

    def read_pid(self, can_id: int, timeout: float = 2.0) -> PidGains:
        """Read the gains the motor driver is actually using.

        Sends MsgType.MOTOR_GET_PID (0x28) and waits for PID_REPORT (0x32).

        Raises:
            RuntimeError: The motor did not respond.
            TimeoutError: The arm did not reply.
        """

        def handle(msg_type, payload):
            error = self._failed_ack(msg_type, payload, MsgType.MOTOR_GET_PID)
            if error:
                raise RuntimeError(f"read PID of motor {can_id}: {error}")
            if msg_type == MsgType.PID_REPORT:
                g = parse_pid_gains(payload)
                if g["can_id"] == can_id:
                    return PidGains(g["kp"], g["ki"], g["kd"], g["kv"])
            return None

        return self._request(MsgType.MOTOR_GET_PID, bytes([can_id]), handle, timeout)

    def save_pid(self, can_id: int, gains: PidGains, timeout: float = 3.0) -> None:
        """Apply gains and save them in the ESP32's loon_config.json, so they
        are applied again at every boot.

        Sends MsgType.MOTOR_SAVE_PID (0x29) and waits for its ACK.

        Raises:
            ValueError: A gain is outside 0-1024.
            RuntimeError: The motor or the config save failed.
            TimeoutError: The arm did not reply.
        """
        _check_gains(gains)

        def handle(msg_type, payload):
            if msg_type != MsgType.ACK:
                return None
            acked, ok, text = parse_ack(payload)
            if acked != MsgType.MOTOR_SAVE_PID:
                return None
            if not ok:
                raise RuntimeError(f"save PID of motor {can_id}: {text}")
            return True

        self._request(
            MsgType.MOTOR_SAVE_PID,
            pack_pid_gains(can_id, gains.kp, gains.ki, gains.kd, gains.kv),
            handle,
            timeout,
        )

    def step_test(
        self,
        can_id: int,
        step_deg: float,
        duration_ms: int = 1000,
        velocity_rpm: int = 0,
        accel: int = 0,
        return_to_start: bool = True,
        timeout: Optional[float] = None,
    ) -> StepResponse:
        """Move one motor by step_deg and record its position as fast as the
        CAN bus allows (every few ms, up to 600 samples), for PID tuning.

        The motor moves! The ESP32 holds the CAN bus for the whole capture, so
        the other motors' telemetry pauses. Disabling a motor (E-stop) aborts it.

        Sends MsgType.STEP_TEST (0x2A); the ESP32 ACKs, runs the test, then
        sends the samples in several STEP_TEST_DATA (0x33) frames.

        Args:
            can_id: Motor to test (1-5).
            step_deg: Move size in joint degrees, relative to where the motor
                is now; 0 < |step_deg| <= 90.
            duration_ms: Capture window, 1-5000 ms.
            velocity_rpm: Move speed; 0 uses the motor's configured speed and
                acceleration. To see the position loop rather than the speed
                ramp, use a high speed.
            accel: Move acceleration (0-255), used only when velocity_rpm is set.
            return_to_start: Move back to the start position afterwards.
            timeout: Seconds to wait for the result; default duration + 5 s.

        Returns:
            The StepResponse. Its status is OK, ABORTED or MOTOR_ERROR; with
            MOTOR_ERROR or ABORTED it holds the samples taken until then.

        Raises:
            RuntimeError: The ESP32 refused the test (another one running,
                bad parameters).
            TimeoutError: The result did not arrive in time.
        """
        if timeout is None:
            timeout = duration_ms / 1000.0 + 5.0
        chunks: Dict[int, list] = {}

        def handle(msg_type, payload):
            error = self._failed_ack(msg_type, payload, MsgType.STEP_TEST)
            if error:
                raise RuntimeError(f"step test of motor {can_id}: {error}")
            if msg_type != MsgType.STEP_TEST_DATA:
                return None
            chunk = parse_step_chunk(payload)
            if chunk["can_id"] != can_id:
                return None
            chunks[chunk["first"]] = chunk["samples"]
            if sum(len(c) for c in chunks.values()) < chunk["total"]:
                return None
            samples = [s for first in sorted(chunks) for s in chunks[first]]
            return StepResponse(
                can_id=can_id,
                status=StepTestStatus(chunk["status"]),
                start_deg=chunk["start_deg"],
                target_deg=chunk["target_deg"],
                times_ms=[t_us / 1000.0 for t_us, _ in samples],
                positions_deg=[p for _, p in samples],
            )

        return self._request(
            MsgType.STEP_TEST,
            pack_step_test(can_id, step_deg, duration_ms, velocity_rpm, accel, return_to_start),
            handle,
            timeout,
        )

    def ping(self) -> None:
        """Send a PING heartbeat request (MsgType.PING / 0x00) to verify link connectivity.

        The ESP32 responds with a PONG packet upon receipt.
        """
        self.send(MsgType.PING)

    def close(self) -> None:
        """Close the active communication transport and release underlying resources."""
        if self.transport is not None:
            self.transport.close()
            self.started = False


def _check_gains(gains: PidGains) -> None:
    for name in ("kp", "ki", "kd", "kv"):
        value = getattr(gains, name)
        if not 0 <= value <= PID_GAIN_MAX:
            raise ValueError(f"{name}={value} is outside 0-{PID_GAIN_MAX}")


class _Waiter:
    """One pending request: see Loon5Arm._request()."""

    def __init__(self, handler):
        self.handler = handler
        self.done = threading.Event()
        self.result = None
        self.error: Optional[BaseException] = None

    def offer(self, msg_type: int, payload: bytes) -> None:
        if self.done.is_set():
            return
        try:
            result = self.handler(msg_type, payload)
        except Exception as e:  # finishes the request with this error
            self.error = e
            self.done.set()
            return
        if result is not None:
            self.result = result
            self.done.set()
