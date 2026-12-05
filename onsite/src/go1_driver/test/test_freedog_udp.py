from importlib.util import find_spec
import socket
from struct import pack_into
import unittest
from unittest.mock import patch

from go1_driver.freedog_udp import FreeDogUdp


_LOCAL = "127.0.0.1"
_PEER = "127.0.0.2"


def _low_state(tick, position_offset=0, *, with_mcu_trailer=False):
    from ucl.common import genCrc

    packet = bytearray(807)
    packet[:3] = b"\xfe\xef\xff"
    pack_into("<10f", packet, 22, 0.5, 0.5, -0.5, 0.5, 1, -2, 3, 0, 0, 10)
    for index in range(20):
        pack_into("<ff", packet, 76 + 32 * index, index + position_offset, -(index + 1))
    pack_into("<I", packet, 755, tick)
    packet[-4:] = genCrc(packet[:800])
    if with_mcu_trailer:
        packet.extend(b"\xfe\xef" + bytes(11))
    return bytes(packet)


@unittest.skipUnless(find_spec("ucl") and find_spec("crcmod"), "requires FreeDog Safety Beta 3")
class TestFreeDogUdp(unittest.TestCase):
    def setUp(self):
        patcher = patch("go1_driver.freedog_udp.socket.socket", autospec=True)
        construct = patcher.start()
        self.addCleanup(patcher.stop)
        self.socket = construct.return_value
        self.receiver = FreeDogUdp(_LOCAL, 18090, _PEER)
        self.addCleanup(self.receiver.close)
        construct.assert_called_once_with(socket.AF_INET, socket.SOCK_DGRAM)
        self.socket.bind.assert_called_once_with((_LOCAL, 18090))
        self.socket.setblocking.assert_called_once_with(False)
        self.addCleanup(self.socket.send.assert_not_called)
        self.addCleanup(self.socket.sendto.assert_not_called)

    def _read(self, *datagrams):
        self.socket.recvfrom.side_effect = [*datagrams, BlockingIOError()]
        return self.receiver.read_frame()

    def test_decodes_latest_valid_datagram_in_sdk_order_without_sending(self):
        packet = _low_state(20, position_offset=100, with_mcu_trailer=True)
        frame = self._read(
            (packet, (_LOCAL, 18091)),
            (packet[:-1], (_PEER, 18091)),
            (packet + b"\x00", (_PEER, 18091)),
            (b"\xfe\xef\xee" + packet[3:], (_PEER, 18091)),
            (_low_state(10), (_PEER, 18091)),
            (packet, (_PEER, 18091)),
            (_low_state(15), (_PEER, 18091)),
        )
        self.assertEqual(frame.sequence, 1)
        self.assertEqual(frame.position_rad, tuple(range(100, 112)))
        self.assertEqual(frame.velocity_rad_s, tuple(range(-1, -13, -1)))
        self.assertEqual(frame.orientation_wxyz, (0.5, 0.5, -0.5, 0.5))
        self.assertEqual(frame.gyro_rad_s, (1.0, -2.0, 3.0))
        self.assertEqual(frame.accel_m_s2, (0.0, 0.0, 10.0))
        self.assertIsNone(self._read())

    def test_bad_crc_and_unsupported_trailer_do_not_advance_tick(self):
        peer = (_PEER, 18091)
        first = self._read((_low_state(10), peer))
        damaged = bytearray(_low_state(500))
        damaged[22] ^= 0x01
        wrong_trailer = _low_state(600) + bytes(13)
        self.assertIsNone(self._read((bytes(damaged), peer), (wrong_trailer, peer)))
        next_frame = self._read((_low_state(20), peer))
        self.assertEqual(next_frame.sequence, first.sequence + 1)

    def test_repeated_ticks_and_32_bit_wrap_preserve_frame_order(self):
        peer = (_PEER, 18091)
        first = self._read((_low_state(0xFFFFFFFE), peer))
        repeat = self._read((_low_state(0xFFFFFFFE), peer))
        wrapped = self._read((_low_state(3), peer))
        self.assertEqual(first.sequence, repeat.sequence)
        self.assertEqual(wrapped.sequence, first.sequence + 1)
        self.assertIsNone(self._read((_low_state(0xFFFFFFFF), peer)))
