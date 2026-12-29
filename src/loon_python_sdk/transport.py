from abc import ABC, abstractmethod
import threading
from typing import Callable, Optional

from loon_python_sdk.comms import StreamFrameDecoder

try:
    import websocket
except ImportError:
    websocket = None

try:
    import serial
except ImportError:
    serial = None


class Transport(ABC):
    """Abstract base class defining the communication transport interface."""

    def __init__(self, on_frame_received: Callable[[bytes], None]):
        """Initialize transport with an incoming frame callback.

        Args:
            on_frame_received: Callback function receiving raw packet bytes when a
                valid frame arrives from the hardware.
        """
        self.on_frame_received = on_frame_received

    @abstractmethod
    def start(self, timeout: float = 10.0) -> None:
        """Establish connection and launch background receive worker thread.

        Args:
            timeout: Maximum seconds to wait for connection.
        """
        pass

    @abstractmethod
    def send_bytes(self, data: bytes) -> None:
        """Transmit raw framed bytes over the transport connection.

        Args:
            data: Raw binary frame to send.
        """
        pass

    @abstractmethod
    def close(self) -> None:
        """Disconnect and stop background listener threads."""
        pass


class WebSocketTransport(Transport):
    """WebSocket transport client communicating with ESP32 over WiFi/TCP."""

    def __init__(self, url: str, on_frame_received: Callable[[bytes], None]):
        """Initialize WebSocket transport.

        Args:
            url: Full WebSocket URL (e.g. 'ws://192.168.4.1:80/ws').
            on_frame_received: Callback invoked when a frame arrives.
        """
        super().__init__(on_frame_received)
        if websocket is None:
            raise ImportError(
                "websocket-client is required for WebSocketTransport. "
                "Run: pip install websocket-client"
            )
        self.url = url
        self._connected = threading.Event()
        self.ws: Optional["websocket.WebSocketApp"] = None

    def start(self, timeout: float = 10.0) -> None:
        """Launch background WebSocket thread and block until connected or timeout.

        Args:
            timeout: Maximum wait time in seconds for the connection handshake.
        """
        # Made here rather than once, so a closed transport can be started again.
        self._connected.clear()
        self.ws = websocket.WebSocketApp(
            self.url,
            on_open=self._on_open,
            on_message=self._on_message,
            on_error=self._on_error,
            on_close=self._on_close,
        )
        threading.Thread(
            target=self.ws.run_forever, daemon=True, name="WebSocketThread"
        ).start()
        if not self._connected.wait(timeout=timeout):
            self.ws.close()
            raise RuntimeError(f"could not connect to {self.url}")

    # A closed connection can still call back after the next one has started.

    def _on_open(self, ws) -> None:
        """Internal callback invoked when WebSocket connection is opened."""
        if ws is not self.ws:
            return
        print(f"[connected] {self.url}")
        self._connected.set()

    def _on_message(self, _ws, message) -> None:
        """Internal callback invoked when a WebSocket message is received."""
        if isinstance(message, str):
            message = message.encode()
        self.on_frame_received(message)

    def _on_error(self, _ws, error) -> None:
        """Internal callback invoked on WebSocket errors."""
        print(f"[error] {error}")

    def _on_close(self, ws, status_code, msg) -> None:
        """Internal callback invoked when WebSocket closes."""
        if ws is not self.ws:
            return
        print(f"[closed] {status_code} {msg}")
        self._connected.clear()

    def send_bytes(self, data: bytes) -> None:
        """Send raw binary frame over WebSocket as binary opcode."""
        if self.ws is None:
            raise RuntimeError("not connected")
        self.ws.send(data, opcode=websocket.ABNF.OPCODE_BINARY)

    def close(self) -> None:
        """Close WebSocket connection and terminate thread."""
        if self.ws is not None:
            self.ws.close()


class SerialTransport(Transport):
    """Serial UART transport communicating with ESP32 over USB-to-UART or COM port.

    The ESP32's plain-text debug log shares this UART with the binary frames;
    the stream is decoded with StreamFrameDecoder, and non-frame text is passed
    line by line to on_text_line (dropped by default).

    The firmware holds back its telemetry/heartbeat broadcasts on serial until it
    has received a valid frame from the host -- Loon5Arm.start() pings to open
    the stream.
    """

    def __init__(
        self,
        port: str,
        baudrate: int = 115200,
        on_frame_received: Optional[Callable[[bytes], None]] = None,
        on_text_line: Optional[Callable[[str], None]] = None,
    ):
        """Initialize Serial transport.

        Args:
            port: Serial device path (e.g. '/dev/ttyUSB0' or 'COM3').
            baudrate: Baud rate in bits/second (default: 115200).
            on_frame_received: Callback invoked with each complete, checksum-valid frame.
            on_text_line: Optional callback invoked with each line of ESP32 debug text.
        """
        super().__init__(on_frame_received or (lambda _: None))
        if serial is None:
            raise ImportError(
                "pyserial is required for SerialTransport. "
                "Run: pip install pyserial"
            )
        self.port = port
        self.baudrate = baudrate
        self.ser: Optional["serial.Serial"] = None
        self._decoder = StreamFrameDecoder(
            lambda frame: self.on_frame_received(frame),
            on_text_line or (lambda _line: None),
        )
        self._running = False
        self._write_lock = threading.Lock()
        self._thread: Optional[threading.Thread] = None

    def start(self, timeout: float = 10.0) -> None:
        """Open the serial port and start the reader thread.

        Args:
            timeout: Unused; opening a serial port doesn't wait on the device.
        """
        ser = serial.Serial()
        ser.port = self.port
        ser.baudrate = self.baudrate
        ser.timeout = 0.05
        # Keep DTR/RTS deasserted: on ESP32 dev boards they're wired to EN/IO0,
        # and toggling them on open would reset the chip.
        ser.dtr = False
        ser.rts = False
        try:
            ser.open()
        except serial.SerialException as e:
            raise RuntimeError(f"could not open {self.port}: {e}") from e
        self.ser = ser
        self._running = True
        self._thread = threading.Thread(
            target=self._read_loop, daemon=True, name="SerialThread"
        )
        self._thread.start()
        print(f"[connected] Serial on {self.port} @ {self.baudrate} baud")

    def _read_loop(self) -> None:
        """Reader thread: feeds every received byte to the stream decoder."""
        while self._running and self.ser is not None and self.ser.is_open:
            try:
                data = self.ser.read(self.ser.in_waiting or 1)
            except Exception as e:
                if self._running:
                    print(f"[serial error] {e}")
                break
            if data:
                self._decoder.feed(data)

    def send_bytes(self, data: bytes) -> None:
        """Send a raw binary frame over the serial port."""
        with self._write_lock:
            if self.ser is not None and self.ser.is_open:
                self.ser.write(data)

    def close(self) -> None:
        """Stop the reader thread and close the serial port."""
        self._running = False
        if self._thread is not None and self._thread is not threading.current_thread():
            self._thread.join(timeout=1.0)
        if self.ser is not None and self.ser.is_open:
            self.ser.close()
