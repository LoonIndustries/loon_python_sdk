"""Run: python -m unittest discover tests"""
import struct, unittest

from loon_python_sdk import Loon5Arm, Transport
from loon_python_sdk.comms import decode_frame, encode_frame
from loon_python_sdk.enums import MsgType


class FakeArm(Transport):
    wifi, error = b"", None

    def start(self, timeout=10): pass
    def close(self): pass

    def send_bytes(self, data):
        msg_type, payload = decode_frame(data)
        if self.error or msg_type == MsgType.WIFI_SET:
            if not self.error:
                self.wifi = payload
            reply = struct.pack("<BB32s", msg_type, self.error is None, self.error or b"saved")
            self.on_frame_received(encode_frame(MsgType.ACK, reply))
        elif msg_type == MsgType.WIFI_GET:
            self.on_frame_received(encode_frame(MsgType.WIFI_DATA, self.wifi[:33]))


class WifiConfigTest(unittest.TestCase):
    def setUp(self):
        self.fake = FakeArm(None)
        self.messages = []
        self.arm = Loon5Arm(self.fake, on_message=self.messages.append)
        self.fake.on_frame_received = self.arm._handle_frame

    def test_set_and_get(self):
        self.arm.set_wifi("Café", "secret123")
        self.assertEqual(self.fake.wifi, "Café".encode().ljust(33, b"\0") + b"secret123".ljust(65, b"\0"))
        self.assertEqual(self.arm.get_wifi(), "Café")
        self.assertNotIn("secret123", "".join(self.messages))

    def test_impossible_values_are_not_sent(self):
        for ssid, password in (("x" * 33, ""), ("é" * 17, ""), ("x", "short"), ("x", "p" * 65)):
            with self.assertRaises(ValueError):
                self.arm.set_wifi(ssid, password)
        self.assertEqual(self.fake.wifi, b"")

    def test_failures_are_raised(self):
        self.fake.error = b"unknown command"
        with self.assertRaisesRegex(RuntimeError, "unknown command"):
            self.arm.get_wifi()
        with self.assertRaisesRegex(RuntimeError, "unknown command"):
            self.arm.set_wifi("x")
