#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
import math
import time

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry

def degrees_to_radians(deg):
    return math.radians(deg)

def euler_from_quaternion(quaternion):
    x, y, z, w = quaternion
    siny_cosp = 2 * (w * z + x * y)
    cosy_cosp = 1 - 2 * (y * y + z * z)
    yaw = math.atan2(siny_cosp, cosy_cosp)
    return yaw

def normalize_angle(angle):
    while angle > math.pi:
        angle -= 2 * math.pi
    while angle <= -math.pi:
        angle += 2 * math.pi
    return angle

class RobotMovement(Node):

    def __init__(self):
        super().__init__('robot_movement')
        self.pub_vel = self.create_publisher(Twist, 'cmd_vel', 10)
        self.sub_odom = self.create_subscription(Odometry, 'odom', self.odom_callback, 10)
        self.timer = self.create_timer(0.1, self.timer_callback)

        self.mode = "move_1"
        self.initialized = False

        self.x_now = 0.0
        self.y_now = 0.0
        self.yaw_now = 0.0

        # --- Movement and Turn Parameters ---
        self.move_speeds = 0.1   # FIXED: This is negative already (so no need to negate)
        self.turn_speeds = 0.5

        # Movement distances
        self.move_distances = {
            "move_1": 0.15,  # 15 cm forward
            "reverse_1": 0.10,  # 10 cm backward
            "reverse_2": 0.38,  # 38 cm backward
            "reverse_3": 0.42,  # 42 cm backward
            "move_2": 0.50,  # 50 cm backward

        }

        # Turn angles (in degrees)
        self.turn_angles = {
            "turn_1": 80,  # Left
            "turn_2": 80,  # Left
            "turn_3": 30,  # Left
            "turn_4": -60,  # Right
            "turn_5": 15,  # Left
        }

        self.pause_times = {
            "pause_1": 2,  # 2 seconds
            "pause_2": 2,  # 2 seconds
        }

        self.init_x = None
        self.init_y = None
        self.init_yaw = None

    def odom_callback(self, msg):
        self.x_now = msg.pose.pose.position.x
        self.y_now = msg.pose.pose.position.y
        orientation_q = msg.pose.pose.orientation
        self.yaw_now = euler_from_quaternion([orientation_q.x, orientation_q.y, orientation_q.z, orientation_q.w])

        if not self.initialized:
            self.init_x = self.x_now
            self.init_y = self.y_now
            self.initialized = True
            self.get_logger().info(f"Starting movement: {self.mode}")

    def timer_callback(self):
        msg = Twist()

        if "move" in self.mode or "reverse" in self.mode:
            if self.init_x is None:
                self.init_x = self.x_now
                self.init_y = self.y_now

            dx = self.x_now - self.init_x
            dy = self.y_now - self.init_y
            distance_traveled = math.sqrt(dx**2 + dy**2)

            self.get_logger().info(f"Distance ({self.mode}): {distance_traveled:.2f} m")

            if distance_traveled < self.move_distances[self.mode]:
                if "reverse" in self.mode:
                    msg.linear.x = self.move_speeds  # FIXED: No negative sign
                else:
                    msg.linear.x = -self.move_speeds  # Move forward
                self.get_logger().info(f"{self.mode}: Moving with speed {msg.linear.x:.2f}")
            else:
                msg.linear.x = 0.0
                self.init_x = None
                self.switch_mode()
                return

        elif "turn" in self.mode:
            if self.init_yaw is None:
                self.init_yaw = self.yaw_now

            relative_rotation = normalize_angle(self.yaw_now - self.init_yaw)
            target_angle = degrees_to_radians(self.turn_angles[self.mode])

            self.get_logger().info(f"Rotation ({self.mode}): {math.degrees(relative_rotation):.2f}°")

            if abs(relative_rotation) < abs(target_angle):
                msg.angular.z = self.turn_speeds if target_angle > 0 else -self.turn_speeds
            else:
                msg.angular.z = 0.0
                self.init_yaw = None
                self.switch_mode()
                return

        elif "pause" in self.mode:
            if not hasattr(self, 'pause_counter'):
                self.pause_counter = 0  # Initialize counter

            msg.linear.x = 0.0
            msg.angular.z = 0.0
            self.pub_vel.publish(msg)

            if self.pause_counter < (self.pause_times[self.mode] * 10):  # Assuming timer_callback runs every 0.1s
                self.pause_counter += 1
            else:
                self.pause_counter = 0  # Reset counter
                self.switch_mode()
            return

        self.pub_vel.publish(msg)

    def switch_mode(self):
        mode_sequence = [
            "move_1", "pause_1","reverse_1", "turn_1", "reverse_2", "turn_2",
            "reverse_3", "pause_2", "turn_3", "turn_4", "turn_5", "move_2"
        ]

        current_index = mode_sequence.index(self.mode)
        if current_index < len(mode_sequence) - 1:
            next_mode = mode_sequence[current_index + 1]
            self.get_logger().info(f"Transitioning from {self.mode} to {next_mode}")
            self.mode = next_mode
        else:
            self.get_logger().info("Final movement complete. Stopping robot.")

            # Stop movement
            stop_msg = Twist()
            stop_msg.linear.x = 0.0
            stop_msg.angular.z = 0.0
            self.pub_vel.publish(stop_msg)

            # Give time for the stop command to take effect
            time.sleep(1)

            # Shutdown the node
            rclpy.shutdown()

def main(args=None):
    rclpy.init(args=args)
    node = RobotMovement()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        stop_msg = Twist()
        node.pub_vel.publish(stop_msg)
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
