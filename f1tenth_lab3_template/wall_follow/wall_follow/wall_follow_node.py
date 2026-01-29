import rclpy
from rclpy.node import Node
import numpy as np

from sensor_msgs.msg import LaserScan
from ackermann_msgs.msg import AckermannDriveStamped


class WallFollow(Node):
    def __init__(self):
        super().__init__('wall_follow_node')

        self.scan_sub = self.create_subscription(
            LaserScan,
            '/scan',
            self.scan_callback,
            10
        )

        self.drive_pub = self.create_publisher(
            AckermannDriveStamped,
            '/drive',
            10
        )

        # PID gains (start conservative)
        self.kp = 2.5
        self.kd = 0.5
        self.ki = 0.0

        self.integral = 0.0
        self.prev_error = 0.0
        self.prev_time = self.get_clock().now()

        self.desired_distance = 1.2
        self.lookahead = 1.5
        self.theta = np.deg2rad(60.0)

        self.get_logger().info("Wall Follow Node Initialized")
        
        self.scan_count = 0
        self.pid_enabled = False

    def get_range(self, scan, angle):
        idx = int((angle - scan.angle_min) / scan.angle_increment)
        idx = np.clip(idx, 0, len(scan.ranges) - 1)

        r = scan.ranges[idx]
        if np.isinf(r) or np.isnan(r):
            return 10.0
        return r

    
    def get_error(self, scan):
        # Right wall following
        b_angle = np.deg2rad(-90.0)        # right side
        a_angle = b_angle + self.theta     # forward-right beam

        a = self.get_range(scan, a_angle)
        b = self.get_range(scan, b_angle)

        # Wall angle
        alpha = np.arctan2(
            a * np.cos(self.theta) - b,
            a * np.sin(self.theta)
        )

        # Current distance to wall
        Dt = b * np.cos(alpha)

        # Lookahead distance
        Dt1 = Dt + self.lookahead * np.sin(alpha)

        # 🔴 error sign is reversed for right wall
        error = Dt1 - self.desired_distance
        if abs(error) > 2.0:
            error = np.sign(error) * 2.0
        
        return error

    def pid_control(self, error, speed):
        now = self.get_clock().now()
        dt = (now - self.prev_time).nanoseconds * 1e-9
        self.prev_time = now

        if dt < 1e-3:
            return 0.0

        self.integral += error * dt
        derivative = (error - self.prev_error) / dt
        self.prev_error = error

        angle = -(
            self.kp * error +
            self.ki * self.integral +
            self.kd * derivative
        )

        angle = np.clip(angle, -0.45, 0.45)

        msg = AckermannDriveStamped()
        msg.drive.steering_angle = angle
        msg.drive.speed = speed

        self.drive_pub.publish(msg)

    def scan_callback(self, scan):
    
        self.scan_count += 1

    # 처음 10 프레임은 PID 비활성
        if self.scan_count < 15:
    # 벽을 향해 살짝 조향 (오른쪽 벽 기준)
            msg = AckermannDriveStamped()
            msg.drive.speed = 0.5
            msg.drive.steering_angle = -0.3  # 오른쪽으로 약간 꺾기
            self.drive_pub.publish(msg)
            return
    

        error = self.get_error(scan)

        abs_err = abs(error)
        if abs_err < 0.2:
            speed = 4.5
        elif abs_err < 0.35:
            speed = 3.2
        else:
            speed = 2.2

        self.pid_control(error, speed)


def main(args=None):
    rclpy.init(args=args)
    node = WallFollow()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()
