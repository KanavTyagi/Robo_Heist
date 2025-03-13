#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32
from geometry_msgs.msg import Twist

class RobotStraightMovement(Node):

    def __init__(self):
        super().__init__('robot_straight_movement')

        # ROS 2 Publishers and Subscribers
        self.pub_vel = self.create_publisher(Twist, 'cmd_vel', 10)
        self.sub_ultrasonic = self.create_subscription(Float32, 'ultrasonic_distance', self.ultrasonic_callback, 10)

        # Timer for publishing movement commands at 10Hz
        self.timer = self.create_timer(0.1, self.timer_callback)

        self.obstacle_detected = False  # Flag for stopping due to an obstacle

    def ultrasonic_callback(self, msg):
        """Callback function for ultrasonic sensor readings"""
        distance = msg.data
        self.get_logger().info(f"Ultrasonic Distance: {distance:.2f} cm")

        # Stop the robot if an object is within 10 cm
        if distance > 0 and distance <= 10:
            self.obstacle_detected = True
        else:
            self.obstacle_detected = False  # Keep moving if no obstacle

    def timer_callback(self):
        """Main control loop (checks obstacle and moves forward)"""
        msg = Twist()

        if self.obstacle_detected:
            self.get_logger().warn("Object detected! Stopping robot.")
            msg.linear.x = 0.0  # Stop the robot
        else:
            self.get_logger().info("No obstacle. Moving forward.")
            msg.linear.x = -0.05  # Move forward at constant speed

        self.pub_vel.publish(msg)  # Send velocity command

def main(args=None):
    rclpy.init(args=args)
    node = RobotStraightMovement()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        stop_msg = Twist()
        node.pub_vel.publish(stop_msg)  # Ensure robot stops before shutdown
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()


# import rclpy
# from rclpy.node import Node
# import math
# import time

# from geometry_msgs.msg import Twist
# from nav_msgs.msg import Odometry

# def degrees_to_radians(deg):
#     return math.radians(deg)

# def euler_from_quaternion(quaternion):
#     x, y, z, w = quaternion
#     siny_cosp = 2 * (w * z + x * y)
#     cosy_cosp = 1 - 2 * (y * y + z * z)
#     yaw = math.atan2(siny_cosp, cosy_cosp)
#     return yaw

# def normalize_angle(angle):
#     while angle > math.pi:
#         angle -= 2 * math.pi
#     while angle <= -math.pi:
#         angle += 2 * math.pi
#     return angle

# class RobotMovement(Node):

#     def __init__(self):
#         super().__init__('robot_movement')
#         self.pub_vel = self.create_publisher(Twist, 'cmd_vel', 10)
#         self.sub_odom = self.create_subscription(Odometry, 'odom', self.odom_callback, 10)
#         self.timer = self.create_timer(0.1, self.timer_callback)

#         self.mode = "move_1"
#         self.initialized = False

#         self.x_now = 0.0
#         self.y_now = 0.0
#         self.yaw_now = 0.0

#         # --- Movement and Turn Parameters ---
#         self.move_speeds = -0.2  
#         self.turn_speeds = 0.5

#         # Movement distances
#         self.move_distances = {
#             "move_1": 1.50,   # 150 cm forward
#             "move_2": 0.30,   # 30 cm forward
#             "move_3": 1.00,   # 100 cm forward
#             "move_4": 0.50,   # 50 cm forward
#             "reverse_1": 0.20,  # 20 cm reverse
#             "move_4": 0.25,   # 25 cm forward
#             "move_5": 0.25,   # 25 cm forward
#             "reverse_2": 0.20,  # 20 cm reverse
#             "move_6": 0.50,   # 50 cm forward
#             "move_7": 0.25,   # 25 cm forward
#             "reverse_3": 1.00,  # 100 cm reverse
#             "move_8": 1.50    # 150 cm forward
#         }

#         # Turn angles (in degrees)
#         self.turn_angles = {
#             "turn_1": 80,  # Left
#             "turn_2": 80,  # Left
#             "turn_3": -80, # Right
#             "turn_4": -80, # Right
#             "turn_5": 80,  # Left
#             "turn_6": -80,  # Right
#             "turn_7": 80,  # Left
#             "turn_8": 80,  # Left
#         }

#         self.pause_times = {
#             "pause_1": 5,  # 5 seconds
#             "pause_2": 5,  # 5 seconds
#             "pause_3": 5   # 5 seconds
#         }

#         self.init_x = 0.0
#         self.init_y = 0.0
#         self.init_yaw = None

#     def odom_callback(self, msg):
#         self.x_now = msg.pose.pose.position.x
#         self.y_now = msg.pose.pose.position.y
#         orientation_q = msg.pose.pose.orientation
#         self.yaw_now = euler_from_quaternion([orientation_q.x, orientation_q.y, orientation_q.z, orientation_q.w])

#         if not self.initialized:
#             self.init_x = self.x_now
#             self.init_y = self.y_now
#             self.initialized = True
#             self.get_logger().info(f"Starting movement: {self.mode}")

#     def timer_callback(self):
#         msg = Twist()

#         if "move" in self.mode or "reverse" in self.mode:
#             if self.init_x is None:
#                 self.init_x = self.x_now
#                 self.init_y = self.y_now

#             dx = self.x_now - self.init_x
#             dy = self.y_now - self.init_y
#             distance_traveled = math.sqrt(dx**2 + dy**2)

#             self.get_logger().info(f"Distance ({self.mode}): {distance_traveled:.2f} m")

#             if distance_traveled < self.move_distances[self.mode]:
#                 msg.linear.x = self.move_speeds if "reverse" not in self.mode else -self.move_speeds
#             else:
#                 msg.linear.x = 0.0
#                 self.init_x = None
#                 self.switch_mode()
#                 return

#         elif "turn" in self.mode:
#             if self.init_yaw is None:
#                 self.init_yaw = self.yaw_now

#             relative_rotation = normalize_angle(self.yaw_now - self.init_yaw)
#             target_angle = degrees_to_radians(self.turn_angles[self.mode])

#             self.get_logger().info(f"Rotation ({self.mode}): {math.degrees(relative_rotation):.2f}°")

#             if abs(relative_rotation) < abs(target_angle):
#                 msg.angular.z = self.turn_speeds if target_angle > 0 else -self.turn_speeds
#             else:
#                 msg.angular.z = 0.0
#                 self.init_yaw = None
#                 self.switch_mode()
#                 return

#         elif "pause" in self.mode:
#             if not hasattr(self, 'pause_counter'):
#                 self.pause_counter = 0  # Initialize counter

#             msg.linear.x = 0.0
#             msg.angular.z = 0.0
#             self.pub_vel.publish(msg)

#             if self.pause_counter < (self.pause_times[self.mode] * 10):  # Assuming timer_callback runs every 0.1s
#                 self.pause_counter += 1
#             else:
#                 self.pause_counter = 0  # Reset counter
#                 self.switch_mode()
#             return

#         self.pub_vel.publish(msg)

#     def switch_mode(self):
#         mode_sequence = [
#             "move_1", "turn_1", "move_2", "turn_2", "move_3","turn_3", "move_4", "pause_1", "reverse_1", 
#             "turn_4", "move_5","turn_5", "move_6", "pause_2", "reverse_2", "turn_6", "move_7", "turn_7","pause_3", "reverse_3",
#             "turn_8", "move_8"
#         ]

#         current_index = mode_sequence.index(self.mode)
#         if current_index < len(mode_sequence) - 1:
#             next_mode = mode_sequence[current_index + 1]
#             self.get_logger().info(f"Transitioning from {self.mode} to {next_mode}")
#             self.mode = next_mode
#         else:
#             self.get_logger().info("Final movement complete. Stopping robot.")

#             # Stop movement
#             stop_msg = Twist()
#             stop_msg.linear.x = 0.0
#             stop_msg.angular.z = 0.0
#             self.pub_vel.publish(stop_msg)

#             # Give time for the stop command to take effect
#             time.sleep(1)

#             # Shutdown the node
#             rclpy.shutdown()

# def main(args=None):
#     rclpy.init(args=args)
#     node = RobotMovement()
#     try:
#         rclpy.spin(node)
#     except KeyboardInterrupt:
#         pass
#     finally:
#         stop_msg = Twist()
#         node.pub_vel.publish(stop_msg)
#         node.destroy_node()
#         rclpy.shutdown()

# if __name__ == '__main__':
#     main()