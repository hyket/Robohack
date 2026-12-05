from ipaddress import IPv4Address
import socket

from .telemetry import JOINT_NAMES, SdkFrame


_TICK_MASK = (1 << 32) - 1
_MAX_DATAGRAMS_PER_POLL = 64


class FreeDogUdp:
    """Receive LowState datagrams using the FreeDog decoder without a command socket."""

    def __init__(self, bind_ip: str, port: int, peer_ip: str):
        interface = IPv4Address(bind_ip)
        peer = IPv4Address(peer_ip)
        if interface.is_unspecified or interface.is_multicast or peer.is_unspecified or peer.is_multicast:
            raise ValueError("FreeDog UDP requires explicit unicast IPv4 addresses.")
        if not 1 <= port <= 65535:
            raise ValueError("FreeDog UDP port must be in 1..65535.")

        from ucl.unitree_safety import Rejected, decode_low_state

        self._decode_low_state = decode_low_state
        self._rejected_packet = Rejected
        self._peer_ip = str(peer)
        self._last_tick = None
        self._sequence = 0
        self._socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            self._socket.bind((str(interface), port))
            self._socket.setblocking(False)
        except OSError:
            self._socket.close()
            raise

    def read_frame(self):
        latest = None
        for _ in range(_MAX_DATAGRAMS_PER_POLL):
            try:
                data, (host, _) = self._socket.recvfrom(65535)
            except BlockingIOError:
                break
            if host != self._peer_ip:
                continue
            try:
                state = self._decode_low_state(data)
            except self._rejected_packet:
                continue

            if self._last_tick is not None:
                delta = (state.tick - self._last_tick) & _TICK_MASK
                if delta >= 1 << 31:
                    continue
                if delta:
                    self._sequence += 1
            self._last_tick = state.tick
            latest = state

        if latest is None:
            return None

        motors = latest.motorState[:len(JOINT_NAMES)]
        imu = latest.imu
        return SdkFrame(
            sequence=self._sequence,
            position_rad=tuple(motor.q for motor in motors),
            velocity_rad_s=tuple(motor.dq for motor in motors),
            orientation_wxyz=tuple(imu.quaternion),
            gyro_rad_s=tuple(imu.gyroscope),
            accel_m_s2=tuple(imu.accelerometer),
        )

    def close(self):
        self._socket.close()
