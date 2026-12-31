"""Run: python -m unittest discover tests"""
import math, struct, unittest

from loon_python_sdk import Loon5Arm, Transport
from loon_python_sdk.comms import decode_frame
from loon_python_sdk.enums import MsgType


class FakeArm(Transport):
    def start(self, timeout=10): pass
    def close(self): pass
    def send_bytes(self, data): self.sent = decode_frame(data)


class PoseTest(unittest.TestCase):
    def test_update_pose_sends_only_the_changes(self):
        fake = FakeArm(None)
        arm = Loon5Arm(fake, on_message=lambda _: None)
        arm.update_pose(z=150, pitch=-10)
        self.assertEqual(fake.sent[0], MsgType.POSE_CMD)
        x, y, z, roll, pitch, yaw, grip = struct.unpack("<7f", fake.sent[1][:28])
        self.assertEqual((z, pitch), (150, -10))
        self.assertTrue(all(map(math.isnan, (x, y, roll, yaw, grip))))
        self.assertEqual(fake.sent[1][28:], b"\0")
        arm.update_pose(z=150, straight_only=True)
        self.assertEqual(fake.sent[1][28:], b"\1")
        with self.assertRaises(TypeError):
            arm.update_pose(height=1)
