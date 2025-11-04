import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist
import math
import time

class DrTurtle(Node):
    def __init__(self):
        super().__init__('DrTurtle')

        self.subscription = self.create_subscription(
            LaserScan, '/base_scan', self.sensor_callback, 10)
        self.publisher = self.create_publisher(Twist, '/cmd_vel', 10)

        # PID constants
        self.kp = 0.6
        self.ki = 0.0
        self.kd = 0.12

        self.prev_error = 0.0
        self.integral = 0.0
        self.forward_speed = 0.2
        self.safe_distance = 0.5
        self.clearance_threshold = 0.35

        # Dead-end
        self.wall_ahead_counter = 0
        self.dead_end_threshold = 20
        self.dead_end_mode = False
        self.dead_end_timer = 0
        self.dead_end_turn_time = 30

        self.robot_width = 0.4

        # Emergency state
        self.turning = False
        self.turn_timer = 0
        self.max_turn_time = 10

        self.get_logger().info('The Dr is IN')

    def sensor_callback(self, msg):

        # Filter LIDAR readings
        ranges = [r for r in msg.ranges if not math.isinf(r)]
        if len(ranges) == 0:
            return

        num_ranges = len(msg.ranges)
        center_index = num_ranges // 2

        # Split LIDAR into 3 sections
        front = msg.ranges[center_index - 10:center_index + 10]
        left = msg.ranges[int(num_ranges * 0.6):int(num_ranges * 0.8)]
        right = msg.ranges[int(num_ranges * 0.2):int(num_ranges * 0.4)]

        avg_front = sum(front) / len(front)
        avg_left = sum(left) / len(left)
        avg_right = sum(right) / len(right)

        # Check minimum width of gap in front
        front_left = msg.ranges[center_index - 10:center_index]
        front_right = msg.ranges[center_index:center_index + 10]
        min_front_width = min(front_left + front_right)

        twist = Twist()

        if self.dead_end_mode:
            twist.linear.x = -0.05 if self.dead_end_timer > self.dead_end_turn_time / 2 else 0.0
            twist.angular.z = 0.8
            self.dead_end_timer -= 1
            if self.dead_end_timer <= 0:
                self.dead_end_mode = False
                self.wall_ahead_counter = 0
                self.get_logger().info('Dead-end cleared')
            self.publisher.publish(twist)
            return

        #too close to wall
        if avg_front < 0.3 or min_front_width < self.robot_width:
            twist.linear.x = 0.0
            twist.angular.z = 0.5 if avg_left > avg_right else -0.5
            self.turning = True
            self.turn_timer = self.max_turn_time
            self.get_logger().info('Emergency turn')

        # turn
        elif self.turning:
            twist.linear.x = 0.0
            twist.angular.z = 0.5
            self.turn_timer -= 1
            if self.turn_timer <= 0:
                self.turning = False

        # wall ahead
        elif avg_front < self.safe_distance:
            twist.linear.x = 0.0
            twist.angular.z = 0.5 if avg_left > avg_right else -0.5
            self.wall_ahead_counter += 1
            self.get_logger().info('Wall ahead, turning')

            if self.wall_ahead_counter >= self.dead_end_threshold:
                self.dead_end_mode = True
                self.dead_end_timer = self.dead_end_turn_time
                self.get_logger().warn('Dead End. Do a 180')

        # default
        else:
            self.wall_ahead_counter = 0
            error = avg_right - avg_left
            self.integral += error
            derivative = error - self.prev_error
            angular_z = self.kp * error + self.ki * self.integral + self.kd * derivative
            self.prev_error = error

            twist.linear.x = self.forward_speed
            twist.angular.z = -angular_z


        self.publisher.publish(twist)

def main(args=None):
    rclpy.init(args=args)
    node = DrTurtle()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
