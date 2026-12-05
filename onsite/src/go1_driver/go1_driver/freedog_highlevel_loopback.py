import socket


class FreeDogHighlevelLoopback:
    """Encode HighCmd using FreeDog and send only to an IPv4 loopback listener."""

    def __init__(self, port: int):
        if not 1 <= port <= 65535:
            raise ValueError("bench_port must be in 1..65535.")

        from ucl.enums import GaitType, MotorModeHigh
        from ucl.highCmd import highCmd

        self._command = highCmd()
        self._command.mode = MotorModeHigh.VEL_WALK
        self._command.gaitType = GaitType.TROT
        self._peer = ("127.0.0.1", port)
        self._socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

    def send_velocity(self, x, y, yaw):
        self._command.velocity = [x, y]
        self._command.yawSpeed = yaw
        self._socket.sendto(self._command.buildCmd(), self._peer)

    def stop(self, reason):
        self.send_velocity(0.0, 0.0, 0.0)

    def close(self):
        self._socket.close()
