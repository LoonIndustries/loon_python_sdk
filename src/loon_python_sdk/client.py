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
    pack_joint_angles,
    pack_motor_enable,
    pack_motor_jog,
    pack_motor_position,
    pack_motor_read,
    pack_motor_zero,
    pack_pose,
    pack_wifi_set,
    parse_ack,
    parse_arm_telemetry,
    parse_config_data,
    parse_motor_reading,
    parse_wifi_data,
)
from loon_python_sdk.enums import (
    ArmTelemetry,
    MotorConfig,
    MotorConnectionStatus,
    MotorIds,
    MotorTelemetry,
    MsgType,
    PoseTelemetry,
)
from loon_python_sdk.transport import SerialTransport, Transport, WebSocketTransport
from loon_python_sdk.update import (
    FirmwarePackage,
    FirmwareUpdateError,
    ReconnectError,
    install_over_usb,
    install_over_wifi,
)


class Loon5Arm:
    """High-level client for communicating with the Loon 5 robotic arm.

    Provides high-level commands for joint positioning, Cartesian pose control (IK),
    homing, motor settings, telemetry tracking, and heartbeat monitoring across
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
        self._first_frame.clear()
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
        """Execute automated sequential homing of arm motors 2, 3, 4, and 1.

        Sends MsgType.HOME_ARM (0x26). The ESP32 executes homing in the background:
        Motor 2 (Shoulder) -> Motor 3 (Elbow) -> Motor 4 (Wrist) in order.
        The ACK only says whether it started (it fails with "already homing" if
        it is running). When it ends, the ESP32 sends the LOG message "arm homing
        complete" or "arm homing failed or cancelled". Disabling a motor or
        emergency_stop() cancels it; home again afterwards.
        """
        self.send(MsgType.HOME_ARM)

    def home_motor(self, can_id: int) -> None:
        """Execute homing sequence for a single specified motor.

        Sends MsgType.EXECUTE_HOMING (0x25) with target CAN ID.

        Args:
            can_id: CAN bus identifier of the motor to home (e.g., 2, 3, or 4).
        """
        self.send(MsgType.EXECUTE_HOMING, pack_homing_cmd(can_id))

    def set_pose(
        self,
        x: float,
        y: float = 0.0,
        z: float = 0.0,
        roll: float = 0.0,
        pitch: float = 0.0,
        yaw: float = 0.0,
        grip: float = 0.0,
        straight_only: bool = False,
    ) -> None:
        """Move the tool to a pose in a straight line, using the ESP32's on-board
        Inverse Kinematics (IK).

        Sends MsgType.POSE_CMD (0x10). What is the same as now stays the same on
        the way, and so does anything that is NaN. If there is no straight path,
        the joints turn directly to the pose, and the tool may swing widely. The
        ACK fails, and nothing moves, if the pose is out of reach. Send new poses during a move to steer it.

        Args:
            x: Forward Cartesian position from base center.
            y: Lateral Cartesian position.
            z: Vertical Cartesian height position.
            roll: Tool wrist roll angle (degrees).
            pitch: Tool angle above horizontal (degrees), in the direction the
                base faces.
            yaw: Ignored: the arm can't turn its tool sideways.
            grip: Claw gripper position value (0 = closed, higher = open).
            straight_only: Refuse the move if there is no straight path, e.g.
                for a gamepad, where a small step should never be a big swing.
        """
        self.send(MsgType.POSE_CMD, pack_pose(x, y, z, roll, pitch, yaw, grip) + bytes([bool(straight_only)]))

    def update_pose(self, straight_only: bool = False, **changes: float) -> None:
        """Like set_pose(), but only for what should change: update_pose(z=150)
        moves the tool straight up or down to that height.

        Args:
            straight_only: As in set_pose().
            changes: Any of x, y, z, roll, pitch, yaw and grip.
        """
        fields = ("x", "y", "z", "roll", "pitch", "yaw", "grip")
        unknown = set(changes) - set(fields)
        if unknown:
            raise TypeError(f"not part of a pose: {', '.join(sorted(unknown))}")
        self.set_pose(*(changes.get(name, float("nan")) for name in fields), straight_only=straight_only)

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
            base: Base rotation joint angle in degrees (Joint 1), -172 to 172.
                The arm refuses the whole command beyond that.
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

    def enable_motor(self, can_id: int, enabled: bool = True) -> None:
        """Enable or disable drive torque for a motor.

        Sends MsgType.MOTOR_ENABLE (0x20).

        Args:
            can_id: CAN bus identifier of the motor.
            enabled: True to engage active torque control, False to freewheel.
        """
        self.send(MsgType.MOTOR_ENABLE, pack_motor_enable(can_id, enabled))

    def emergency_stop(self, timeout: float = 3.0) -> None:
        """Freeze the arm: every motor stops where it is and keeps holding, and
        homing is cancelled. The arm then refuses to move, for every connected
        client, until clear_emergency_stop(). Telemetry shows the motors as
        STOPPED meanwhile.

        Sends MsgType.STOP_ARM (0x27) and waits for its ACK.

        Raises:
            RuntimeError: A motor may not have stopped.
            TimeoutError: The arm did not reply.
        """
        self._acked(MsgType.STOP_ARM, "emergency stop", timeout)

    def clear_emergency_stop(self, timeout: float = 3.0) -> None:
        """Let the arm move again. Nothing moves by itself.

        Sends MsgType.RELEASE_STOP (0x28) and waits for its ACK.

        Raises:
            RuntimeError: The arm refused.
            TimeoutError: The arm did not reply.
        """
        self._acked(MsgType.RELEASE_STOP, "clear emergency stop", timeout)

    def _acked(self, msg_type: MsgType, what: str, timeout: float) -> None:
        def handle(received, payload):
            if received != MsgType.ACK:
                return None
            acked, ok, text = parse_ack(payload)
            if acked != msg_type:
                return None
            if not ok:
                raise RuntimeError(f"{what}: {text}")
            return True

        self._request(msg_type, b"", handle, timeout)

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

    # ---- WiFi ----

    def get_wifi(self, timeout: float = 2.0) -> str:
        """The name of the WiFi network the arm is set to join, or "" for
        none. The arm doesn't give out the password.

        Sends MsgType.WIFI_GET (0x43) and waits for WIFI_DATA (0x45).

        Raises:
            RuntimeError: The arm's firmware doesn't have this yet.
            TimeoutError: The arm did not reply.
        """

        def handle(msg_type, payload):
            error = self._failed_ack(msg_type, payload, MsgType.WIFI_GET)
            if error:
                raise RuntimeError(f"get WiFi network: {error}")
            return parse_wifi_data(payload) if msg_type == MsgType.WIFI_DATA else None

        return self._request(MsgType.WIFI_GET, b"", handle, timeout)

    def set_wifi(self, ssid: str, password: str = "", timeout: float = 3.0) -> None:
        """Save the WiFi network the arm joins, from its next restart. The arm's
        own network stays on.

        Sends MsgType.WIFI_SET (0x44) and waits for its ACK.

        Args:
            ssid: The network's name (2.4 GHz only); "" for none.
            password: "" for an open network.

        Raises:
            ValueError: The name or password has an impossible length.
            RuntimeError: The arm couldn't save it.
            TimeoutError: The arm did not reply.
        """

        def handle(msg_type, payload):
            if msg_type != MsgType.ACK:
                return None
            acked, ok, text = parse_ack(payload)
            if acked != MsgType.WIFI_SET:
                return None
            if not ok:
                raise RuntimeError(f"set WiFi network: {text}")
            return True

        self._request(MsgType.WIFI_SET, pack_wifi_set(ssid, password), handle, timeout)

    # ---- firmware ----

    # The arm restarts a second after accepting an update. Reconnecting sooner
    # would reach the old firmware.
    RESTART_WAIT_S = 5.0
    # New firmware that doesn't start properly is replaced by the old after 60 s.
    RECONNECT_TIMEOUT_S = 90.0
    # A motor holding still can read a little above 0.
    MOVING_RPM = 3.0

    def update_firmware(
        self, package, on_progress: Optional[Callable[[str, float], None]] = None
    ) -> int:
        """Install a firmware package (loon-firmware.zip) over
        whichever connection this client uses, then reconnect and check that the
        arm runs it. The arm's settings are kept.

        The arm restarts, so rest it on something first. Takes up to a few
        minutes; run it on a thread of its own in a GUI, not in an on_telemetry
        or on_message callback. Don't send other commands meanwhile, except
        enable_motor(id, False) over WiFi (over USB the connection is closed).

        Over USB this also repairs an arm that doesn't start: call it without
        start(), which would fail.

        Args:
            package: Path of the file, or a FirmwarePackage.
            on_progress: Called with ("installing", 0.0 to 1.0) and then
                ("restarting", 1.0), on the calling thread.

        Returns:
            The version the arm runs now.

        Raises:
            ValueError: The file isn't a firmware package. Nothing was changed.
            ReconnectError: Installed, but the arm can't be reached any more.
            FirmwareUpdateError: Anything else. Over WiFi, the arm still has its
                old firmware. Over USB, try again.
        """
        if not isinstance(package, FirmwarePackage):
            package = FirmwarePackage(package)
        progress = on_progress or (lambda _stage, _fraction: None)

        def installing(fraction):
            progress("installing", fraction)

        if isinstance(self.transport, WebSocketTransport):
            # The arm itself checks that it is standing still.
            install_over_wifi(self.transport.url, package, installing)
            self.close()
        elif isinstance(self.transport, SerialTransport):
            if self.started and any(
                m.status in (MotorConnectionStatus.ONLINE, MotorConnectionStatus.STOPPED) and abs(m.speed_rpm) > self.MOVING_RPM
                for m in self.get_arm_telemetry().values()
            ):
                raise FirmwareUpdateError("the arm is moving")
            self.close()
            install_over_usb(self.transport.port, package, installing)
        else:
            raise FirmwareUpdateError("this connection can't update the firmware")

        progress("restarting", 1.0)
        time.sleep(self.RESTART_WAIT_S)
        version = self._reconnect()
        if version != package.version:
            raise FirmwareUpdateError(
                f"the arm runs version {version}: version {package.version} did not start properly"
            )
        return version

    def _reconnect(self) -> int:
        """Connects again after a restart; returns the firmware version."""
        deadline = time.monotonic() + self.RECONNECT_TIMEOUT_S
        while True:
            try:
                self.start(timeout=5.0)
                return self._request(
                    MsgType.STATUS_REQUEST,
                    b"",
                    lambda msg_type, payload: parse_arm_telemetry(payload)["firmware_version"]
                    if msg_type == MsgType.ARM_TELEMETRY
                    else None,
                    timeout=2.0,
                )
            except Exception as e:  # each transport has its own errors
                self.close()
                if time.monotonic() >= deadline:
                    raise ReconnectError(f"installed, but the arm didn't come back: {e}") from e
                time.sleep(1.0)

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
