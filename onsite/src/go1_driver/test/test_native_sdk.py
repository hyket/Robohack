from importlib.util import find_spec
from struct import pack_into, unpack_from
from time import monotonic
import unittest

class CollisionProbe:
    """Test double for checking SDK call order."""

    available = True

    def __init__(self):
        self.allow = False
        self.target = None

    def check_path(self, start, target):
        self.target = target
        return self.allow


@unittest.skipUnless(
    find_spec("ucl") and find_spec("crcmod") and find_spec("robot_interface"),
    "requires the Linux FreeDog Safety Beta 3 native module",
)
class TestNativeSdk(unittest.TestCase):
    def test_position_limit_runs_before_collision_and_rejection_returns_no_wire(self):
        from ucl.common import genCrc
        from ucl.complex import motorCmd
        from ucl.unitree_safety import Go1Safety, Rejected

        peer = ("127.0.0.1", 8007)
        checker = CollisionProbe()
        guard = Go1Safety(peer=peer, state_timeout=1.0, command_timeout=1.0, collision=checker)
        positions = [100.0] + [0.8, -1.6] + [0.0, 0.8, -1.6] * 3
        commands = [motorCmd(mode=10, q=position, Kp=3.0, Kd=0.25) for position in positions]

        def encode(tick):
            telemetry = bytearray(807)
            telemetry[:3] = b"\xfe\xef\xff"
            pack_into("<f", telemetry, 22, 1.0)
            pack_into("<I", telemetry, 755, tick)
            telemetry[-4:] = genCrc(telemetry[:800])
            now = monotonic()
            return guard.build(bytes(telemetry), sender=peer, received_at=now,
                               commands=commands, command_at=now)

        with self.assertRaisesRegex(Rejected, "self-collision"):
            encode(1)
        self.assertAlmostEqual(checker.target[0], 1.047, places=6)

        checker.allow = True
        packet = encode(2)
        self.assertEqual(len(packet), 614)
        self.assertAlmostEqual(unpack_from("<f", packet, 23)[0], checker.target[0], places=6)
        with self.assertRaisesRegex(Rejected, "duplicate"):
            encode(2)
