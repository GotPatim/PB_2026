import math
import struct

import rclpy
import serial
from rclpy.node import Node
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist, Quaternion

from Movement.robot_constants import *
from Movement.uart_protocol import (FrameParser, pack_frame,
                                    CMD_FMT, ENC_FMT, ENC_SIZE)

# Encoder: 360 ticks/volta


class HWInterface(Node):
    # Recebe da ESP: ticks (L/R) + velocidades (rad/s L/R)
    # Converte para odometria (linear/angular)
    # Envia para a ESP as velocidades das rodas (rad/s) calculadas a partir do /cmd_vel

    def __init__(self):
        super().__init__('HWInterface')
        self.declare_parameter('port', '/dev/ttyACM0')
        self.declare_parameter('baud', 115200)

        self.connection = None
        self.connected = False
        self.setupVariables()

        port = self.get_parameter('port').value
        baud = self.get_parameter('baud').value
        try:
            self.connection = serial.Serial(port, baud, timeout=0)
            self.connected = True
            self.get_logger().info(f"Interface de Hardware conectada em {port} @ {baud}.")
        except serial.SerialException as e:
            self.get_logger().error(f"Não foi possível conectar ao hardware: {e}")
            return

        self.cmd_sub = self.create_subscription(Twist, "/cmd_vel", self.sendSpeed, 10)
        self.odom_pub = self.create_publisher(Odometry, "/odom", 50)
        self.create_timer(0.02, self.calcOdom)  # 50 Hz

    def setupVariables(self):
        self.parser = FrameParser(ENC_SIZE)

        self.current_x = 0.0
        self.current_y = 0.0
        self.current_yaw = 0.0

        # delta de ticks acumulado desde o último calcOdom
        self.ticks_left = 0
        self.ticks_right = 0
        self.ticks_left_last = 0
        self.ticks_right_last = 0
        self.first_sample = True

        self.current_linear_speed_x = 0.0
        self.current_angular_speed_z = 0.0
        self.vel_left = 0.0   # rad/s
        self.vel_right = 0.0  # rad/s

    def normalize_angle(self, angle):  # limita entre -pi e pi
        while angle > math.pi:
            angle -= 2.0 * math.pi
        while angle < -math.pi:
            angle += 2.0 * math.pi
        return angle

    def receiveData(self):
        # delta zerado a cada ciclo: sem dado novo => sem movimento integrado
        self.ticks_left = 0
        self.ticks_right = 0

        if not (self.connection and self.connected):
            return
        try:
            data = self.connection.read(self.connection.in_waiting)
        except (serial.SerialException, OSError):
            self.connected = False
            self.get_logger().error("Conexão serial perdida.")
            return

        for payload in self.parser.feed(data):
            tl, tr, self.vel_left, self.vel_right = struct.unpack(ENC_FMT, payload)
            self.get_logger().info(f"RX ticks L={tl} R={tr} | w     L={self.vel_left:.2f} R={self.vel_right:.2f}", throttle_duration_sec=0.5)
            if self.first_sample:  # evita salto no primeiro pacote
                self.first_sample = False
            else:
                self.ticks_left += tl - self.ticks_left_last
                self.ticks_right += tr - self.ticks_right_last
            self.ticks_left_last, self.ticks_right_last = tl, tr

    def calcOdom(self):
        self.receiveData()

        self.current_angular_speed_z = (WHEEL_RADIUS_RIGHT * self.vel_right
                                        - WHEEL_RADIUS_LEFT * self.vel_left) / WHEEL_SEPARATION # rad/s
        self.current_linear_speed_x = (WHEEL_RADIUS_RIGHT * self.vel_right
                                       + WHEEL_RADIUS_LEFT * self.vel_left) / 2

        circ_left = 2 * math.pi * WHEEL_RADIUS_LEFT
        circ_right = 2 * math.pi * WHEEL_RADIUS_RIGHT

        pos_left = (self.ticks_left / TICKS_VOLTA) * circ_left # metro
        pos_right = (self.ticks_right / TICKS_VOLTA) * circ_right
        pos = (pos_left + pos_right) / 2
        dyaw = (pos_right - pos_left) / WHEEL_SEPARATION

        self.current_x += pos * math.cos(self.current_yaw + dyaw / 2)
        self.current_y += pos * math.sin(self.current_yaw + dyaw / 2)
        self.current_yaw = self.normalize_angle(self.current_yaw + dyaw)

        q = Quaternion()
        q.x = 0.0
        q.y = 0.0
        q.z = math.sin(self.current_yaw / 2.0)
        q.w = math.cos(self.current_yaw / 2.0)

        msg = Odometry()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "odom"
        msg.child_frame_id = "base_link"

        msg.pose.pose.position.x = self.current_x
        msg.pose.pose.position.y = self.current_y
        msg.pose.pose.position.z = 0.0
        msg.pose.pose.orientation = q

        msg.twist.twist.linear.x = self.current_linear_speed_x
        msg.twist.twist.linear.y = 0.0
        msg.twist.twist.angular.z = self.current_angular_speed_z

        self.odom_pub.publish(msg)

    def sendSpeed(self, msg):
        if not self.connected or not self.connection:
            self.get_logger().warn("Hardware não conectado, ignorando comando.")
            return

        vel_left = msg.linear.x - msg.angular.z * WHEEL_SEPARATION / 2
        vel_right = msg.linear.x + msg.angular.z * WHEEL_SEPARATION / 2

        wl = vel_left / WHEEL_RADIUS_LEFT
        wr = vel_right / WHEEL_RADIUS_RIGHT

        # self.get_logger().info(f"Velocidade esquerda:{wl:.2f} Velocidade direita:{wr:.2f}", throttle_duration_sec=0.1)

        try:
            self.connection.write(pack_frame(struct.pack(CMD_FMT, wl, wr)))
        except (serial.SerialException, OSError):
            self.connected = False

    def close(self):
        self.connected = False
        if self.connection:
            self.connection.close()
        self.get_logger().info("Interface de Hardware desconectada.")


def main(args=None):
    rclpy.init(args=args)
    node = HWInterface()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.close()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()