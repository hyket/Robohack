"""ROS 2 Twist to the stock Go1 high-level gait for manual mapping."""

from ipaddress import IPv4Address
from math import hypot, isfinite
import socket
from time import monotonic, sleep

import rclpy
from geometry_msgs.msg import Twist
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy

from ucl.enums import GaitType, MotorModeHigh as Mode
from ucl.highCmd import highCmd
from ucl.highState import highState


PERIOD = 0.002
ZERO = (0.0, 0.0, 0.0)


def packet(mode, velocity=ZERO):
    cmd = highCmd()
    cmd.mode = mode
    cmd.gaitType = GaitType.TROT if mode == Mode.VEL_WALK else GaitType.IDLE
    cmd.velocity = list(velocity[:2])
    cmd.yawSpeed = velocity[2]
    return bytes(cmd.buildCmd())


class ManualMapping(Node):
    def __init__(self):
        super().__init__('go1_manual_mapping')
        if not self.declare_parameter('enable_motion', False).value:
            raise ValueError('Explicit enable_motion:=true is required')
        local = IPv4Address(self.declare_parameter('local_ip', '').value)
        peer = IPv4Address(self.declare_parameter('peer_ip', '').value)
        if any(ip.is_unspecified or ip.is_multicast or int(ip) == 0xffffffff for ip in (local, peer)):
            raise ValueError('Specify unicast interface and controller IPv4 addresses')
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            self.sock.bind((str(local), self.declare_parameter('local_port', 8090).value))
            self.sock.connect((str(peer), 8082))
            self.sock.setblocking(False)
            self.phase = 'waiting'
            self.command_at = self.state_at = self.phase_at = self.last_tick = 0.0
            self.state_mode = None
            self.velocity = ZERO
            self.walk_wire = self.zero_wire = packet(Mode.VEL_WALK)
            self.idle_wire = packet(Mode.IDLE)
            self.stand_wire = packet(Mode.FORCE_STAND)
            self.walking = False
            self.probe_sent = False
            self.create_subscription(Twist, '/cmd_vel', self.command,
                                     QoSProfile(depth=1, durability=DurabilityPolicy.VOLATILE))
            self.create_timer(PERIOD, self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME))
        except BaseException:
            self.sock.close()
            raise

    def trip(self, reason):
        self.phase = 'fault'
        self.get_logger().error(reason)

    def command(self, msg):
        now = monotonic()
        if self.phase == 'fault':
            return
        if self.phase != 'waiting' and now - self.command_at >= 0.250:
            self.trip('Operator command timed out')
            return
        v, w = msg.linear, msg.angular
        velocity = (v.x, v.y, w.z)
        if (not all(map(isfinite, velocity)) or any((v.z, w.x, w.y))
                or hypot(v.x, v.y) > 0.2 or abs(w.z) > 0.3):
            self.trip('Unsupported Twist or mapping speed limit exceeded')
            return
        if self.phase != 'ready' and velocity != ZERO:
            if self.phase != 'waiting':
                self.trip('Keep operator command at zero until ready')
            return
        if self.phase == 'waiting':
            self.phase = 'probe'
            self.phase_at = now
        if velocity != self.velocity:
            self.walk_wire = packet(Mode.VEL_WALK, velocity)
        self.velocity = velocity
        self.command_at = now

    def receive(self, now):
        for _ in range(32):
            try:
                data = self.sock.recv(2048)
            except BlockingIOError:
                return
            if len(data) != 1087 or data[:2] != b'\xfe\xef':
                continue
            state = highState()
            state.parseData(data)
            if state.mode not in (Mode.FORCE_STAND.value, Mode.VEL_WALK.value):
                # Yield to the operator if the controller changes mode.
                self.walking = False
                self.trip(f'Unexpected HighState mode {state.mode}')
                return
            self.state_at = now
            self.state_mode = state.mode

    def tick(self):
        if self.phase in ('waiting', 'fault'):
            return
        now = monotonic()
        if (now - self.command_at >= 0.250
                or (self.last_tick and now - self.last_tick >= 0.100)
                or (self.state_at and now - self.state_at >= 0.100)):
            self.trip('Command, timer or HighState timeout')
            return
        self.last_tick = now
        try:
            self.receive(now)
            if self.phase == 'fault':
                return
            if self.phase == 'probe':
                if self.state_mode == Mode.FORCE_STAND.value:
                    self.phase, self.phase_at = 'stand', now
                elif now - self.phase_at >= 1.0:
                    self.trip('No standing HighState within one second')
                    return
                else:
                    if not self.probe_sent:
                        self.sock.send(self.idle_wire)
                        self.probe_sent = True
                    return
            if self.phase == 'stand':
                if self.state_mode != Mode.FORCE_STAND.value:
                    self.trip('Robot left standing mode during preparation')
                    return
                self.sock.send(self.stand_wire)
                if now - self.phase_at >= 3.0:
                    self.phase = 'ready'
                    self.get_logger().info('Ready for manual mapping')
                return
            if self.velocity != ZERO:
                self.sock.send(self.walk_wire)
                self.walking = True
                self.last_motion = now
            elif self.walking and now - self.last_motion < 2.0:
                self.sock.send(self.zero_wire)
            else:
                self.sock.send(self.stand_wire)
                self.walking = False
        except OSError as error:
            self.trip(f'UDP error: {error}')

    def close(self):
        try:
            if self.walking:
                # Best effort only. A network failure requires the physical stop.
                self.sock.send(self.zero_wire)
                for wire, seconds in ((self.zero_wire, 2.0), (self.stand_wire, 2.0)):
                    end = monotonic() + seconds
                    while monotonic() < end:
                        now = monotonic()
                        if now - self.state_at >= 0.100:
                            return
                        self.receive(now)
                        if not self.walking:
                            return
                        self.sock.send(wire)
                        sleep(PERIOD)
        except OSError as error:
            self.get_logger().error(f'UDP stop failed: {error}')
        finally:
            self.sock.close()
            self.destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = ManualMapping()
        while rclpy.ok() and node.phase != 'fault':
            rclpy.spin_once(node)
        return int(node.phase == 'fault')
    except (KeyboardInterrupt, ExternalShutdownException):
        return 0
    finally:
        if node is not None:
            node.close()
        rclpy.try_shutdown()
