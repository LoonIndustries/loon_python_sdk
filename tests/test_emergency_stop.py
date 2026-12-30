"""Run: python -m unittest discover tests"""
import struct, unittest

from loon_python_sdk import Loon5Arm, Transport
from loon_python_sdk.comms import decode_frame, encode_frame
from loon_python_sdk.enums import MsgType


class FakeArm(Transport):
    ok, text = True, b"stopped"

    def start(self, timeout=10): pass
    def close(self): pass

    def send_bytes(self, data):
        msg_type, _ = decode_frame(data)
        self.sent.append(msg_type)
        if self.text is not None:
            # The ACK of something else first
            for acked, ok in ((MsgType.MOTOR_JOG, False), (msg_type, self.ok)):
                self.on_frame_received(encode_frame(MsgType.ACK, struct.pack("<BB32s", acked, ok, self.text)))


class EmergencyStopTest(unittest.TestCase):
    def setUp(self):
        self.fake = FakeArm(None)
        self.fake.sent = []
        self.arm = Loon5Arm(self.fake, on_message=lambda _: None)
        self.fake.on_frame_received = self.arm._handle_frame

    def test_stop_and_clear(self):
        self.arm.emergency_stop()
        self.arm.clear_emergency_stop()
        self.assertEqual(self.fake.sent, [MsgType.STOP_ARM, MsgType.RELEASE_STOP])

    def test_failures_are_raised(self):
        self.fake.ok, self.fake.text = False, b"motor 1 may not have stopped"
        with self.assertRaisesRegex(RuntimeError, "motor 1 may not have stopped"):
            self.arm.emergency_stop()
        self.fake.text = None
        with self.assertRaises(TimeoutError):
            self.arm.emergency_stop(timeout=0.05)
