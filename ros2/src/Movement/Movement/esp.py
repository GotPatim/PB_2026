import math
import struct

import rclpy
import serial
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import JointState

from Movement.robot_constants import (WHEEL_RADIUS_LEFT, WHEEL_RADIUS_RIGHT,
                                      WHEEL_SEPARATION, TICKS_VOLTA)
from Movement.uart_protocol import (FrameParser, pack_frame,
                                    CMD_FMT, ENC_FMT, CMD_SIZE)


# Só para testes do HWInterface: imita a ESP usando o /joint_states do Gazebo
class FakeESP(Node):
    def __init__(self):
        super().__init__('fake_esp')
        self.declare_parameter('port', '/tmp/ttyESP')
        self.declare_parameter('left_joint', 'left_wheel_joint')
        self.declare_parameter('right_joint', 'right_wheel_joint')

        self.lj = self.get_parameter('left_joint').value
        self.rj = self.get_parameter('right_joint').value

        self.ser = serial.Serial(self.get_parameter('port').value, 115200, timeout=0)
        self.parser = FrameParser(CMD_SIZE)

        self.k = TICKS_VOLTA / (2.0 * math.pi)      # ticks por rad
        self.pos = {}                                # rad
        self.vel = {}                                # rad/s (do Gazebo, se vier)
        self.prev_ticks = None
        self.prev_time = None
        self.warned_joints = False
        self.last_cmd = self.get_clock().now()

        self.gz_cmd_pub = self.create_publisher(Twist, '/gz_cmd_vel', 10)
        self.create_subscription(JointState, '/joint_states', self.joint_cb, 10)
        self.create_timer(0.005, self.read_serial)
        self.create_timer(0.02, self.send_encoders)    # 50 Hz, como a ESP real
        self.create_timer(0.05, self.watchdog)

    def joint_cb(self, msg):
        have_vel = len(msg.velocity) == len(msg.name)
        for i, (name, p) in enumerate(zip(msg.name, msg.position)):
            self.pos[name] = p
            if have_vel:
                self.vel[name] = msg.velocity[i]

    def read_serial(self):
        data = self.ser.read(self.ser.in_waiting)
        for payload in self.parser.feed(data):
            wl, wr = struct.unpack(CMD_FMT, payload)      # rad/s
            # inverso exato do sendSpeed do HWInterface
            vl = WHEEL_RADIUS_LEFT * wl
            vr = WHEEL_RADIUS_RIGHT * wr
            cmd = Twist()
            cmd.linear.x = (vl + vr) / 2.0
            cmd.angular.z = (vr - vl) / WHEEL_SEPARATION
            self.gz_cmd_pub.publish(cmd)
            self.last_cmd = self.get_clock().now()

    def watchdog(self):    # a ESP real para os motores sem comando
        if (self.get_clock().now() - self.last_cmd).nanoseconds > 5e8:
            self.gz_cmd_pub.publish(Twist())

    def send_encoders(self):
        if self.lj not in self.pos or self.rj not in self.pos:
            if not self.warned_joints and self.pos:
                self.get_logger().warn(
                    f"Juntas '{self.lj}'/'{self.rj}' não estão no /joint_states: "
                    f"{list(self.pos.keys())}")
                self.warned_joints = True
            return  # ainda sem dados: não envia ticks falsos

        tl = round(self.pos[self.lj] * self.k)     # ticks inteiros, como um encoder
        tr = round(self.pos[self.rj] * self.k)
        now = self.get_clock().now()

        if self.lj in self.vel and self.rj in self.vel:
            wl, wr = self.vel[self.lj], self.vel[self.rj]
        else:
            wl = wr = 0.0
            if self.prev_ticks is not None:
                dt = (now - self.prev_time).nanoseconds / 1e9
                if dt > 0:
                    wl = (tl - self.prev_ticks[0]) / self.k / dt
                    wr = (tr - self.prev_ticks[1]) / self.k / dt
        self.prev_ticks, self.prev_time = (tl, tr), now

        self.ser.write(pack_frame(struct.pack(ENC_FMT, tl, tr, wl, wr)))


def main(args=None):
    rclpy.init(args=args)
    rclpy.spin(FakeESP())
    rclpy.shutdown()


if __name__ == '__main__':
    main()