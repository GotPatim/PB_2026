import math
from time import monotonic

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from Movement.robot_constants import MAX_TURN_SPEED, ROBOT_CENTER_SPEED, WHEEL_SEPARATION


class Walk(Node):
    ODOM_TIMEOUT = 0.5
    PROGRESS_TIMEOUT = 4.0
    DISTANCE_TOLERANCE = 0.01
    YAW_TOLERANCE = math.radians(2.0)
    CONTROL_PERIOD = 0.02
    LINEAR_ACCELERATION = 0.55
    LINEAR_BRAKING = 0.35
    ANGULAR_ACCELERATION = 2.4
    MIN_LINEAR_APPROACH = 0.07
    MIN_TURN_APPROACH = 0.22

    def __init__(self):
        super().__init__('Walk')

        self.side_length = self.declare_parameter('side_length', 2.0).value
        self.linear_speed = self.declare_parameter('linear_speed', ROBOT_CENTER_SPEED).value
        self.turn_speed = self.declare_parameter('turn_speed', MAX_TURN_SPEED).value
        for name, value in (
            ('side_length', self.side_length),
            ('linear_speed', self.linear_speed),
            ('turn_speed', self.turn_speed),
        ):
            if not math.isfinite(value) or value <= 0:
                raise ValueError(f'O parâmetro {name} precisa ser positivo e finito.')
        if self.side_length <= self.DISTANCE_TOLERANCE:
            raise ValueError('side_length precisa ser maior que 0,01 m.')

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.odom_sub = self.create_subscription(Odometry, '/odom', self.on_odom, 10)
        self.timer = self.create_timer(self.CONTROL_PERIOD, self.control_loop)

        self.pose = None
        self.last_odom = None
        self.side = 1
        self.turning = False
        self.stopped = False
        self.last_tick = None
        self.linear_command = 0.0
        self.turn_command = 0.0

        self.reference_x = 0.0
        self.reference_y = 0.0
        self.target_yaw = 0.0

        self.last_control_time = None
        self.last_heading_error = 0.0
        self.integral_error = 0.0

        self.best_remaining = math.inf
        self.last_progress = 0.0

    def on_odom(self, msg):
        position = msg.pose.pose.position
        q = msg.pose.pose.orientation
        if not all(math.isfinite(v) for v in (position.x, position.y, q.x, q.y, q.z, q.w)):
            return
        if math.hypot(q.x, q.y, q.z, q.w) == 0.0:
            return

        yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            q.w**2 + q.x**2 - q.y**2 - q.z**2,
        )
        if self.pose is None:
            self.reference_x = position.x
            self.reference_y = position.y
            self.target_yaw = yaw
            self.get_logger().info(
                f'Quadrado fluido ativo. Lado 1/4, {self.side_length:.2f} m por lado.'
            )

        self.pose = (position.x, position.y, yaw)
        self.last_odom = monotonic()

    def control_loop(self):
        if self.stopped or self.pose is None:
            self.cmd_pub.publish(Twist())
            return

        now = monotonic()
        dt = self.CONTROL_PERIOD if self.last_tick is None else now - self.last_tick
        dt = max(0.0, min(dt, 0.1))
        self.last_tick = now
        if now - self.last_odom > self.ODOM_TIMEOUT:
            self.stop_with_error('Odometria ausente. Reinicie o walk após recuperar /odom.')
        elif self.turning:
            self.turn_in_place(now, dt)
        else:
            self.drive_straight(now, dt)

    def drive_straight(self, now, dt):
        x, y, yaw = self.pose
        dx = x - self.reference_x
        dy = y - self.reference_y
        cos_yaw = math.cos(self.target_yaw)
        sin_yaw = math.sin(self.target_yaw)

        progress = dx * cos_yaw + dy * sin_yaw
        remaining = self.side_length - progress
        if remaining <= self.DISTANCE_TOLERANCE:
            # Avança a referência até o vértice ideal, preservando a geometria do quadrado.
            self.reference_x += self.side_length * cos_yaw
            self.reference_y += self.side_length * sin_yaw
            self.target_yaw = self.normalize_angle(self.target_yaw + math.pi / 2)
            self.turning = True
            self.turn_command = 0.0
            self.best_remaining = math.inf
            self.get_logger().info(f'Vértice {self.side}/4. Giro no eixo: linear.x = 0.')
            self.turn_in_place(now, dt)
            return

        if not self.check_progress(remaining, self.DISTANCE_TOLERANCE, now, 'reta'):
            return

        distance_to_stop = remaining - self.DISTANCE_TOLERANCE
        braking_speed = math.sqrt(2.0 * self.LINEAR_BRAKING * distance_to_stop)
        target_speed = min(self.linear_speed, max(self.MIN_LINEAR_APPROACH, braking_speed))
        self.linear_command = min(target_speed, self.linear_command + self.LINEAR_ACCELERATION * dt)

        cmd = Twist()
        cmd.linear.x = self.linear_command

        lateral_error = -dx * sin_yaw + dy * cos_yaw
        correction = max(-0.4, min(0.4, math.atan(0.8 * lateral_error)))
        heading_error = self.normalize_angle(self.target_yaw - correction - yaw)
        # Limita a correção de rumo para as rodas continuarem avançando durante a reta.
        angular_limit = min(MAX_TURN_SPEED, 1.8 * cmd.linear.x / WHEEL_SEPARATION)
        cmd.angular.z = self.steer(heading_error, angular_limit, now)
        self.cmd_pub.publish(cmd)

    def steer(self, error, limit, now):
        derivative = 0.0
        new_integral = self.integral_error
        if self.last_control_time is not None and now > self.last_control_time:
            dt = now - self.last_control_time
            derivative = self.normalize_angle(error - self.last_heading_error) / dt
            new_integral = max(-0.5, min(0.5, self.integral_error + error * dt))

        self.last_control_time = now
        self.last_heading_error = error
        output = 2.0 * error + 0.15 * new_integral + 0.1 * derivative
        if abs(output) <= limit or output * error < 0:
            self.integral_error = new_integral
        return max(-limit, min(limit, output))

    def turn_in_place(self, now, dt):
        error = self.normalize_angle(self.target_yaw - self.pose[2])
        remaining = abs(error)
        if remaining <= self.YAW_TOLERANCE:
            self.finish_turn(now, dt)
            return

        if not self.check_progress(remaining, math.radians(1.0), now, 'giro'):
            return

        speed = min(self.turn_speed, max(self.MIN_TURN_APPROACH, 1.5 * remaining))
        target_speed = math.copysign(speed, error)
        max_change = self.ANGULAR_ACCELERATION * dt
        change = max(-max_change, min(max_change, target_speed - self.turn_command))
        self.turn_command += change

        cmd = Twist()
        cmd.linear.x = 0.0
        cmd.angular.z = self.turn_command
        self.cmd_pub.publish(cmd)

    def finish_turn(self, now, dt):
        if self.side == 4:
            self.stopped = True
            self.cmd_pub.publish(Twist())
            self.get_logger().info('Quadrado concluído.')
            return

        self.side += 1
        self.turning = False
        self.linear_command = 0.0
        self.last_control_time = None
        self.integral_error = 0.0
        self.best_remaining = math.inf
        self.get_logger().info(f'Lado {self.side}/4.')
        self.drive_straight(now, dt)

    def check_progress(self, remaining, step, now, phase):
        if remaining <= self.best_remaining - step:
            self.best_remaining = remaining
            self.last_progress = now
        elif now - self.last_progress > self.PROGRESS_TIMEOUT:
            self.stop_with_error(f'Sem progresso na odometria durante: {phase}.')
            return False
        return True

    def stop_with_error(self, message):
        self.stopped = True
        self.cmd_pub.publish(Twist())
        self.get_logger().error(message)

    @staticmethod
    def normalize_angle(angle):
        return math.atan2(math.sin(angle), math.cos(angle))


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = Walk()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            if rclpy.ok():
                node.cmd_pub.publish(Twist())
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
