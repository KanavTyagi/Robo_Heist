#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
import math
import time
import serial


from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

obstacle_flag = 1
check_twice = 2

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

    def _init_(self):
        super()._init_('robot_movement')

        # ------------------- Publishers/Subscribers -------------------
        self.pub_vel = self.create_publisher(Twist, 'cmd_vel', 10)
        self.sub_odom = self.create_subscription(Odometry, 'odom', self.odom_callback, 10)

        # Create a BEST_EFFORT QoS for LiDAR to match typical laser publishers
        qos_profile = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )
        self.sub_lidar = self.create_subscription(
            LaserScan, 
            'scan', 
            self.lidar_callback, 
            qos_profile
        )

        # Timer: runs every 0.1 s
        self.timer = self.create_timer(0.1, self.timer_callback)

        # ------------------- Mode Management -------------------
        self.mode = "move_0"
        self.initialized = False

        # ------------------- LiDAR Logic -------------------
        # We'll prevent movement until the LiDAR says no obstacle is within 15 cm.
        self.obstacle_detected = True       # Start "True" => blocked
        self.lidar_check_done = False       # Once we start moving, ignore LiDAR

        # ------------------- Odometry Data -------------------
        self.x_now = 0.0
        self.y_now = 0.0
        self.yaw_now = 0.0

        # --- Movement and Turn Parameters ---
        self.move_speeds = -0.2  
        self.turn_speeds = 0.5


        # Movement distances
        self.move_distances = {
            "move_0": 0.00,
            "move_1": 1.00,   # 100 cm forward
            "reverse_1": 0.10,  # 10 cm reverse
            "move_2": 0.05,   # 5 cm forward
            "move_3": 0.35,   # 35 cm forward
            "move_4": 0.67,   # 67 cm forward
            "reverse_2": 0.52,   # 52 cm forward
            "move_6": 1.42,   # 142 cm forward
            "move_7": 0.42,   # 42 cm forward
            "move_8": 0.05,   # 5 cm forward
            "move_9": 0.50,   # 50 cm forward
            "move_10": 1.07,  # 107 cm forward
            "move_11": 0.65,   # 65 cm forward
            "move_12": 1.50,  # 150 cm forward

        }

        # Turn angles (in degrees)
        self.turn_angles = {
            "turn_1": -80,   # Right
            "turn_2": 80,  # Left
            "turn_3": 83,  # Left
            "turn_4": 80,   # Left
            "turn_5": -175,  # Around
            "turn_6": -80,    # Right
            "turn_7": 80,    # Left
            "turn_8": -80,    # Right
            "turn_9": 80,    # Left
            "turn_10": -80,    # Right
            "turn_11": -80,   # Right
        }

        # Pause times (seconds)
        self.pause_times = {
            "pause_1": 2,
            "pause_2": 5,
            "pause_3": 2,
        }

        # Initial positions/orientations for each mode
        self.init_x = 0.0
        self.init_y = 0.0
        self.init_yaw = None


        # Open serial connection (Ensure port matches Arduino)
        try:
            self.ser = serial.Serial('/dev/ttyUSB0', 9600, timeout=1)  # Change if needed
            self.get_logger().info("Connected to Arduino on /dev/ttyUSB0")
        except serial.SerialException:
            self.get_logger().error("Failed to connect to Arduino! Check the port.")
            self.ser = None

        # Timer to read data every 0.1 seconds
        self.timer = self.create_timer(0.1, self.read_sensor_data)

    def read_sensor_data(self):
        """Read ultrasonic sensor data from Arduino and print it"""
        if self.ser is None:
            return

        try:
            line = self.ser.readline().decode('utf-8').strip()  # Read from serial
            if line:
                distance = float(line)  # Convert to float
                self.get_logger().info(f"Ultrasonic Distance: {distance} cm")  # Print value
        except ValueError:
            self.get_logger().warn("Received invalid data from Arduino.")
        except serial.SerialException:
            self.get_logger().error("Serial connection error!")


    # ---------------------- LiDAR Callback ----------------------
    def lidar_callback(self, msg: LaserScan):
        """
        Only checks LiDAR BEFORE movement begins.
        If an obstacle is within 15 cm => "obstacle_detected" = True => robot won't move.
        Once movement starts, "lidar_check_done = True" => stop checking.
        """
        if self.lidar_check_done:
            return  # We've started moving, ignore LiDAR now

        valid_ranges = [r for r in msg.ranges if r > 0.01 and r < float('inf')]
        if not valid_ranges:
            self.get_logger().warn("No valid LiDAR data => assuming obstacle. Waiting.")
            self.obstacle_detected = True
            return

        min_dist = min(valid_ranges)
        # if min_dist < 0.20:
        #     self.obstacle_detected = True
        #     self.get_logger().info(f"Obstacle at {min_dist:.2f} m => WAITING")
        # else:
        #     self.obstacle_detected = False
        #     self.get_logger().info("LiDAR clear => Ready to move.")


    # ---------------------- Odometry Callback ----------------------
    def odom_callback(self, msg):
        self.x_now = msg.pose.pose.position.x
        self.y_now = msg.pose.pose.position.y
        orientation_q = msg.pose.pose.orientation
        self.yaw_now = euler_from_quaternion([
            orientation_q.x, 
            orientation_q.y,
            orientation_q.z, 
            orientation_q.w
        ])

        if not self.initialized:
            self.init_x = self.x_now
            self.init_y = self.y_now
            self.initialized = True
            self.get_logger().info(f"Starting movement => {self.mode}")

    # ---------------------- Main Control Loop ----------------------
    def timer_callback(self):
        """
        If LiDAR sees an obstacle (and we haven't started yet),
        we hold still. Otherwise, proceed with the original logic.
        """
        msg = Twist()
        global obstacle_flag
        global check_twice

        # # 1) LiDAR check BEFORE movement
        # if not self.lidar_check_done:
        #     if self.obstacle_detected:
        #         # Still blocked => STOP
        #         msg.linear.x = 0.0
        #         msg.angular.z = 0.0
        #         self.pub_vel.publish(msg)
        #         return
        #     else:
        #         # Clear => No more LiDAR checks for the entire routine
        #         self.lidar_check_done = True
        #         self.get_logger().info("Obstacle check done => proceeding movement.")
        # Read the latest ultrasonic data
        
        if obstacle_flag == 1:
            # Read latest ultrasonic data
            ultrasonic_data = self.get_ultrasonic_distance()
            
            # Ensure ultrasonic_data is a valid float
            if not isinstance(ultrasonic_data, (int, float)):
                self.get_logger().warn("Invalid ultrasonic data received, defaulting to large value.")
                ultrasonic_data = float('inf')

            # Convert to meters if needed
            distance = ultrasonic_data / 100  # Assuming ultrasonic sensor gives cm values
            
            # Print ultrasonic reading for debugging
            self.get_logger().info(f"Ultrasonic Data: {distance} m")

            # Check if the robot should stop
            if  (distance == float('inf') or distance <= 0.20) and obstacle_flag == 1:  # Obstacle detected within 20 cm
                self.get_logger().info("Obstacle detected! Stopping movement.")
                msg.linear.x = 0.0
                msg.angular.z = 0.0
                self.pub_vel.publish(msg)
                obstacle_flag = 1  # Ensure flag remains set
                check_twice = check_twice - 1
                return  # Stop further movement

            # If no obstacle is detected, clear the flag
            if distance > 0.20 and obstacle_flag == 1 and check_twice <= 0:
                self.get_logger().info("No obstacle detected, resuming movement.")
                obstacle_flag = 0
                

        # 2) Original code logic once movement begins
        if "move" in self.mode or "reverse" in self.mode:
            # If needed, set init_x / init_y for distance measurement
            if self.init_x is None:
                self.init_x = self.x_now
                self.init_y = self.y_now

            dx = self.x_now - self.init_x
            dy = self.y_now - self.init_y
            distance_traveled = math.sqrt(dx*2 + dy*2)
            self.get_logger().info(f"Distance ({self.mode}): {distance_traveled:.2f} m")

            if distance_traveled < self.move_distances[self.mode]:
                # Decide forward or backward
                if "reverse" in self.mode:
                    msg.linear.x = -self.move_speeds  # reversing
                else:
                    msg.linear.x = self.move_speeds
            else:
                # Done => stop => next mode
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
            # Same logic as original
            if not hasattr(self, 'pause_counter'):
                self.pause_counter = 0

            msg.linear.x = 0.0
            msg.angular.z = 0.0
            self.pub_vel.publish(msg)

            # Wait "pause_times[self.mode]" seconds => with 0.1 s timer => multiply by 10
            if self.pause_counter < (self.pause_times[self.mode] * 10):
                self.pause_counter += 1
            else:
                self.pause_counter = 0
                self.switch_mode()
            return

        self.pub_vel.publish(msg)

    # ---------------------- Switch Mode Logic ----------------------
    def switch_mode(self):
        mode_sequence = [
            "move_0","move_1", "turn_1", "reverse_1", "pause_1", "move_2", "turn_2", "move_3", "turn_3", "move_4", "turn_4",
            "reverse_2", "pause_3", "move_6", "turn_6", "move_7", "pause_2", "turn_7", "move_8", "turn_8", "turn_5",
            "move_9", "turn_9", "move_10", "turn_10", "move_11", "turn_11", "move_12"
        ]

        current_index = mode_sequence.index(self.mode)
        if current_index < len(mode_sequence) - 1:
            next_mode = mode_sequence[current_index + 1]

            
            self.mode = next_mode
        else:
            self.get_logger().info("Final movement complete => stopping robot.")
            stop_msg = Twist()
            stop_msg.linear.x = 0.0
            stop_msg.angular.z = 0.0
            self.pub_vel.publish(stop_msg)
            time.sleep(1)
            rclpy.shutdown()

    def get_ultrasonic_distance(self):
        """Reads the latest distance from the ultrasonic sensor, ensuring a valid float output."""
        if self.ser is None:
            return float('inf')  # Default to a large value if no serial connection

        try:
            line = self.ser.readline().decode('utf-8').strip()
            if line:
                return float(line)  # Convert to float safely
        except (ValueError, serial.SerialException):
            self.get_logger().warn("Failed to read valid ultrasonic data.")
        
        return float('inf')  # Return a large value if reading fails

    
    # def switch_mode(self):
    #     mode_sequence = [
    #         "move_1", "turn_1", "reverse_1", "pause_1", "move_2", "turn_2", "move_3", "turn_3", "move_4", "turn_4",
    #          "reverse_2","pause_3" ,"move_6", "turn_6", "move_7", "pause_2", "turn_7", "move_8", "turn_8","turn_5" , 
    #          "move_9", "turn_9", "move_10", "turn_10", "move_11", "turn_11", "move_12"
    #     ]

    #     current_index = mode_sequence.index(self.mode)
    #     if current_index < len(mode_sequence) - 1:
    #         next_mode = mode_sequence[current_index + 1]
    #         self.get_logger().info(f"Transition => {self.mode} => {next_mode}")
    #         self.mode = next_mode
    #     else:
    #         self.get_logger().info("Final movement complete => stopping robot.")
    #         stop_msg = Twist()
    #         stop_msg.linear.x = 0.0
    #         stop_msg.angular.z = 0.0
    #         self.pub_vel.publish(stop_msg)
    #         time.sleep(1)
    #         rclpy.shutdown()

def main(args=None):
    rclpy.init(args=args)
    node = RobotMovement()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        # Stop on shutdown
        stop_msg = Twist()
        node.pub_vel.publish(stop_msg)
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()