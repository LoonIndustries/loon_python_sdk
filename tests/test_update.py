"""update_firmware() against a fake arm: a real HTTP + websocket server that
restarts. Run: python -m unittest discover tests"""
import base64, hashlib, json, os, socket, struct, sys, tempfile, threading, time, types, unittest, zipfile
from unittest import mock

from loon_python_sdk import FirmwarePackage, FirmwareUpdateError, Loon5Arm, ReconnectError, UsbUpdateNeeded
from loon_python_sdk import update
from loon_python_sdk.comms import decode_frame, encode_frame
from loon_python_sdk.enums import MsgType
from loon_python_sdk.transport import SerialTransport

FIRMWARE = b"\xe9" + os.urandom(300_000)


def make_package(folder, version="1.1.0"):
    path = os.path.join(folder, "fw.zip")
    with zipfile.ZipFile(path, "w") as z:
        z.writestr("manifest.json", json.dumps(
            {"version": version, "flash": {"bootloader.bin": 0x1000, "firmware.bin": 0x10000}}))
        z.writestr("bootloader.bin", b"boot" * 1000)
        z.writestr("firmware.bin", FIRMWARE)
    return path


def answer(msg_type, version):
    if msg_type == MsgType.PING:
        return encode_frame(MsgType.PONG)
    if msg_type == MsgType.FIRMWARE_INFO_GET:
        if version is None:
            return encode_frame(MsgType.ACK, struct.pack("<BB32s", msg_type, 0, b"unknown command"))
        return encode_frame(MsgType.FIRMWARE_INFO, struct.pack("<B16s", 2, version.encode()))


class FakeArm:
    def __init__(self, version="1.0.0"):
        self.version, self.after = version, "1.1.0"  # after = version once restarted, or "gone"
        self.blocker, self.has_endpoint, self.reply, self.drop_at = None, True, (200, "installed"), None
        self.received = b""
        self.clients = []
        self.listen()

    def listen(self, port=0):
        self.server = socket.socket()
        self.server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.server.bind(("127.0.0.1", port))
        self.port = self.server.getsockname()[1]
        self.server.listen()
        threading.Thread(target=self.accept, args=(self.server,), daemon=True).start()

    def accept(self, server):
        while True:
            try:
                c, _ = server.accept()
            except OSError:
                return
            self.clients.append(c)
            threading.Thread(target=self.serve, args=(c,), daemon=True).start()

    def stop(self):
        for s in [self.server] + self.clients:
            try:
                s.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
            s.close()
        self.clients = []

    def restart(self):
        time.sleep(0.2)
        self.stop()
        time.sleep(0.3)
        if self.after != "gone":
            self.version = self.after
            self.listen(self.port)

    def serve(self, c):
        try:
            f = c.makefile("rb")
            method, path, _ = f.readline().decode().split()
            headers = {}
            while (line := f.readline().strip()):
                k, v = line.decode().split(":", 1)
                headers[k.lower()] = v.strip()
            if path == "/ws":
                return self.websocket(c, f, headers)
            status, text = (200, "ready") if self.blocker is None else (409, self.blocker)
            if not self.has_endpoint:
                status, text = 404, "Not found"
            elif method == "POST":
                self.received = f.read(self.drop_at or int(headers["content-length"]))
                if self.drop_at:
                    c.shutdown(socket.SHUT_RDWR)
                    return c.close()
                status, text = self.reply
                if status == 200:
                    threading.Thread(target=self.restart, daemon=True).start()
            c.sendall(f"HTTP/1.1 {status} x\r\nContent-Length: {len(text)}\r\nConnection: close\r\n\r\n{text}".encode())
            f.close()
            c.close()
        except (OSError, ValueError):
            pass

    def websocket(self, c, f, headers):
        key = headers["sec-websocket-key"] + "258EAFA5-E914-47DA-95CA-C5AB0DC85B11"
        accept = base64.b64encode(hashlib.sha1(key.encode()).digest()).decode()
        c.sendall(("HTTP/1.1 101 x\r\nUpgrade: websocket\r\nConnection: Upgrade\r\n"
                   f"Sec-WebSocket-Accept: {accept}\r\n\r\n").encode())
        while (head := f.read(2)) and len(head) == 2:
            mask, data = f.read(4), f.read(head[1] & 0x7F)
            data = bytes(b ^ mask[i % 4] for i, b in enumerate(data))
            if head[0] & 0xF == 8:
                return c.close()
            reply = answer(decode_frame(data)[0], self.version) if head[0] & 0xF == 2 else None
            if reply:
                c.sendall(bytes([0x82, len(reply)]) + reply)


class UpdateCase(unittest.TestCase):
    def setUp(self):
        self.dir = tempfile.TemporaryDirectory()
        self.package = make_package(self.dir.name)
        for name, value in (("RESTART_WAIT_S", 1.0), ("RECONNECT_TIMEOUT_S", 3.0)):
            p = mock.patch.object(Loon5Arm, name, value)
            p.start()
            self.addCleanup(p.stop)
        self.addCleanup(self.dir.cleanup)


class WifiTest(UpdateCase):
    def setUp(self):
        super().setUp()
        self.fake = FakeArm()
        self.addCleanup(self.fake.stop)
        self.arm = Loon5Arm.from_websocket(f"ws://127.0.0.1:{self.fake.port}/ws", on_message=lambda _m: None)
        self.arm.start(5)
        self.addCleanup(self.arm.close)

    def test_installs_and_reconnects(self):
        progress = []
        self.assertEqual(self.arm.get_firmware_version(), "1.0.0")
        self.assertEqual(self.arm.update_firmware(self.package, lambda *a: progress.append(a)), "1.1.0")
        self.assertEqual(self.fake.received, FIRMWARE)
        fractions = [f for s, f in progress if s == "installing"]
        self.assertEqual(fractions, sorted(fractions))
        self.assertEqual(fractions[-1], 1.0)
        self.assertEqual(progress[-1], ("restarting", 1.0))
        self.assertTrue(self.arm.is_connected())

    def test_rolled_back(self):
        self.fake.after = "1.0.0"
        with self.assertRaisesRegex(FirmwareUpdateError, "runs 1.0.0: 1.1.0 did not start"):
            self.arm.update_firmware(self.package)

    def test_refused(self):
        self.fake.blocker = "the arm is moving"
        with self.assertRaisesRegex(FirmwareUpdateError, "the arm is moving"):
            self.arm.update_firmware(self.package)
        self.assertEqual(self.fake.received, b"")
        self.fake.blocker, self.fake.reply = None, (400, "Signature Verification Failed")
        with self.assertRaisesRegex(FirmwareUpdateError, "Signature"):
            self.arm.update_firmware(self.package)
        self.assertEqual(self.arm.get_firmware_version(), "1.0.0")  # still connected

    def test_old_arm_needs_usb(self):
        self.fake.version = None
        self.assertIsNone(self.arm.get_firmware_version())
        self.fake.has_endpoint = False
        with self.assertRaises(UsbUpdateNeeded):
            self.arm.update_firmware(self.package)
        self.fake.has_endpoint, self.fake.blocker = True, update.NEEDS_USB
        with self.assertRaises(UsbUpdateNeeded):
            self.arm.update_firmware(self.package)

    def test_connection_lost_during_upload(self):
        self.fake.drop_at = 50_000
        with self.assertRaisesRegex(FirmwareUpdateError, "lost the connection"):
            self.arm.update_firmware(self.package)

    def test_arm_doesnt_come_back(self):
        self.fake.after = "gone"
        with self.assertRaises(ReconnectError):
            self.arm.update_firmware(self.package)

    def test_not_a_package(self):
        bad = os.path.join(self.dir.name, "firmware.bin")
        with open(bad, "wb") as f:
            f.write(FIRMWARE)
        with self.assertRaises(ValueError):
            self.arm.update_firmware(bad)


class FakeSerial(SerialTransport):
    version, is_open = None, False

    def start(self, timeout=10):
        self.is_open = True

    def close(self):
        self.is_open = False

    def send_bytes(self, data):
        reply = answer(decode_frame(data)[0], FakeSerial.version)
        if reply:
            self.on_frame_received(reply)


class UsbTest(UpdateCase):
    """The real esptool functions, with only the chip replaced."""

    def setUp(self):
        super().setUp()
        import esptool
        case, self.flashed, self.reset = self, {}, False
        FakeSerial.version = None
        self.transport = FakeSerial("/dev/fake")
        self.arm = Loon5Arm(self.transport, on_message=lambda _m: None)
        self.transport.on_frame_received = self.arm._handle_frame

        class Chip:
            CHIP_NAME = "ESP32"
            def __enter__(self): return self
            def __exit__(self, *a): pass
            def change_baud(self, baud): pass
            def flash_defl_block(self, data, seq, timeout=3): pass

        def write_flash(esp, addr_data, **kwargs):
            import zlib
            for address, content in addr_data:
                packed = zlib.compress(content, 9)
                for i in range(0, len(packed), 0x4000):
                    esp.flash_defl_block(packed[i:i + 0x4000], i, timeout=3)
                case.flashed[address] = content
            FakeSerial.version = "1.1.0"

        def detect_chip(port):
            case.assertFalse(case.transport.is_open, "port still in use")
            return Chip()

        self.chip = Chip
        fakes = dict(detect_chip=detect_chip, run_stub=lambda esp: esp, attach_flash=lambda esp: None,
                     write_flash=write_flash, reset_chip=lambda esp, mode: setattr(case, "reset", True))
        for name, fake in fakes.items():
            p = mock.patch.object(esptool, name, mock.create_autospec(getattr(esptool, name), side_effect=fake))
            p.start()
            self.addCleanup(p.stop)

    def test_flashes_everything_and_reconnects(self):
        self.arm.start(2)
        progress = []
        self.assertEqual(self.arm.update_firmware(self.package, lambda *a: progress.append(a)), "1.1.0")
        self.assertEqual(self.flashed, {0x1000: b"boot" * 1000, 0x10000: FIRMWARE})
        self.assertTrue(self.reset)
        self.assertAlmostEqual(progress[-2][1], 1.0)

    def test_repairs_without_start(self):
        self.assertEqual(self.arm.update_firmware(self.package), "1.1.0")

    def test_refuses_while_moving(self):
        self.arm.start(2)
        self.arm.telemetry[1] = dict(can_id=1, enabled=True, status=1, position_deg=0, target_position_deg=0,
                                     speed_rpm=-50, kp=0, ki=0, kd=0, kv=0, reversed=False)
        with self.assertRaisesRegex(FirmwareUpdateError, "moving"):
            self.arm.update_firmware(self.package)
        self.assertEqual(self.flashed, {})

    def test_other_chip(self):
        self.chip.CHIP_NAME = "ESP32-S3"
        with self.assertRaisesRegex(FirmwareUpdateError, "not a Loon arm"):
            self.arm.update_firmware(self.package)
        self.assertEqual(self.flashed, {})


class RealEsptoolTest(UpdateCase):
    def test_missing_port(self):
        with self.assertRaisesRegex(FirmwareUpdateError, "over USB failed"):
            Loon5Arm.from_serial("/dev/doesnt-exist").update_firmware(self.package)


if __name__ == "__main__":
    unittest.main()
