#!/usr/bin/env python3
# Copyright 2016 Open Source Robotics Foundation, Inc.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

import rclpy
from rclpy.node import Node
import math

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan

def euler_from_quaternion(quaternion):
    x, y, z, w = quaternion
    sinr_cosp = 2 * (w * x + y * z)
    cosr_cosp = 1 - 2 * (x * x + y * y)
    roll = math.atan2(sinr_cosp, cosr_cosp)
    sinp = 2 * (w * y - z * x)
    pitch = math.asin(sinp) if abs(sinp) < 1 else math.copysign(math.pi / 2, sinp)
    siny_cosp = 2 * (w * z + x * y)
    cosy_cosp = 1 - 2 * (y * y + z * z)
    yaw = math.atan2(siny_cosp, cosy_cosp)
    return roll, pitch, yaw

def normalize_angle(angle):
    """Normalize angle to be within [-pi, pi]."""
    while angle > math.pi:
        angle -= 2 * math.pi
    while angle <= -math.pi:
        angle += 2 * math.pi
    return angle

class LidarProcessor:
    """
    Stores the most recent LaserScan; allows fetching an approximate
    “left side” distance. (Similar to LaserDataInterface from your sample.)
    """
    def __init__(self, logger=None):
        self.logger = logger
        self.laser_msg = None  # store the latest LaserScan
        self.left_dist = None  # store the last known distance on the left side

    def get_logger(self):
        return self.logger

    def update_laser(self, msg: LaserScan):
        """
        Store the new LaserScan message. Then parse out an approximate
        left distance from it. We assume 0 rad is forward, +1.57 rad is left.
        """
        self.laser_msg = msg
        self.left_dist = self.extract_left_distance(msg)

    def extract_left_distance(self, msg: LaserScan, target_angle=-math.pi/2, tolerance=math.radians(5)):
        """
        Find the minimum distance in a +/- 5° window around 90° to the left.
        Return None if no valid data in that window. 
        """
        # Quick bounds checks
        if msg.angle_min is None or msg.angle_increment is None:
            return None
        
        angle_min = msg.angle_min
        angle_inc = msg.angle_increment
        num_points = len(msg.ranges)

        # index for center (90°) 
        # for example if 0 rad = front, then 90° is index = (pi/2 - angle_min)/angle_inc
        center_i = int(round((target_angle - angle_min) / angle_inc))

        if center_i < 0 or center_i >= num_points:
            # Possibly the LIDAR doesn't cover that angle
            return None

        # window size in indices
        window_size = int(round(tolerance / angle_inc))
        start_i = max(0, center_i - window_size)
        end_i   = min(num_points - 1, center_i + window_size)

        sub_ranges = msg.ranges[start_i : end_i+1]
        # filter out invalid or infinite
        valid_sub = [r for r in sub_ranges if not math.isinf(r) and r > 0.0]

        if not valid_sub:
            return None

        return min(valid_sub)

    def left_blocked(self, threshold=0.30):
        """
        Return True if the left side is at or within <threshold> meters, else False.
        If we have no data, treat as not blocked or do as you prefer.
        """
        if self.left_dist is None:
            return False  # or True if you want to be conservative
        return (self.left_dist <= threshold)

class GoStraight(Node):
    """
    This node performs the following sequence:
      1. Drives straight for 105 cm.
      2. Turns 90° to the right.
      3. Reverses for 51 cm.
      4. Pauses for a set duration.
      5. Moves forward for 5 cm.
      6. Turns 90° to the left.
      7. Drives straight for 40 cm.
      8. Turns 90° to the left.
      9. Drives straight for 60 cm.
     10. Turns 90° to the right.
     11. Drives straight for 55 cm.
     12. Performs a 180° turn (broken into two 90° turns).
     13. Drives straight for 150 cm.
     14. Turns 90° to the right.
     15. Drives straight for 55 cm.
     16. **New Turn1:** Turns 90° to the right.
     17. **New Move1:** Drives straight for 50 cm.
     18. **New Turn2:** Turns 90° to the right.
     19. **New Move2:** Drives straight for 10 cm.
     20. **New Turn3:** Turns 90° to the left.
     21. **New Move3:** Drives straight for 50 cm.
     22. **New Turn4:** Turns 90° to the right.
     23. **New Move4:** Drives straight for 70 cm.
     24. **New Turn5:** Turns 90° to the right.
     25. **New Move5:** Drives straight for 120 cm and stops.
    """
    def __init__(self):
        super().__init__('go_straight_and_turn_sequence')
        self.pub_vel = self.create_publisher(Twist, 'cmd_vel', 10)
        self.sub_odom = self.create_subscription(Odometry, 'odom', self.odom_callback, 10)
        self.timer = self.create_timer(0.1, self.timer_callback)
        from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
        qos_profile = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )

        self.lidar_proc = LidarProcessor(logger=self.get_logger())
        self.lidar_check_done = False  # Initially, we need to check LiDAR before movement starts

        self.sub_lidar = self.create_subscription(
            LaserScan,
            'scan', 
            self.lidar_callback, 
            qos_profile
        )
        # Overall state machine:
        # Existing states:
        # "go_straight" -> "turn" -> "reverse" -> "pause" ->
        # "small_forward" -> "small_turn" -> "final_move" -> "final_turn" ->
        # "extra_first_move" -> "extra_turn" -> "extra_second_move" ->
        # "final_extra_turn1" -> "final_extra_turn2" ->
        # "post_final_move" -> "post_final_turn" -> "post_final_move2"
        # New additional states:
        # "new_turn1" -> "new_move1" -> "new_turn2" -> "new_move2" ->
        # "new_turn3" -> "new_move3" -> "new_turn4" -> "new_move4" ->
        # "new_turn5" -> "new_move5"
        self.mode = "go_straight"
        self.initialized = False

        # Odometry variables.
        self.x_now = 0.0
        self.y_now = 0.0
        self.yaw_now = 0.0

        # ----- Existing sequence parameters -----
        self.distance_goal = 1.05     # 105 cm forward
        self.forward_speed = -0.2
        self.x_init = 0.0
        self.y_init = 0.0

        self.turn_speed = -0.5        # 90° right turn
        self.turn_angle = math.pi/2
        self.yaw_init_turn = None

        self.reverse_distance = 0.51   # 51 cm reverse
        self.reverse_speed = 0.2
        self.reverse_initialized = False
        self.x_init_reverse = 0.0
        self.y_init_reverse = 0.0

        self.pause_duration = 20
        self.pause_counter = 0

        self.small_distance_goal = 0.05   # 5 cm forward
        self.small_forward_speed = -0.2
        self.small_move_initialized = False
        self.x_init_small_move = 0.0
        self.y_init_small_move = 0.0

        self.small_turn_speed = 0.5         # 90° left turn
        self.small_turn_angle = math.pi/2
        self.yaw_init_small_turn = None
        self.small_turn_initialized = False

        self.final_distance_goal = 0.40     # 40 cm forward
        self.final_forward_speed = -0.2
        self.final_move_initialized = False
        self.x_init_final_move = 0.0
        self.y_init_final_move = 0.0

        self.final_turn_speed = 0.5         # 90° left turn
        self.final_turn_angle = math.pi/2
        self.yaw_init_final_turn = None
        self.final_turn_initialized = False

        self.extra_distance_goal = 0.63      # 63 cm forward
        self.extra_forward_speed = -0.2
        self.x_init_extra = 0.0
        self.y_init_extra = 0.0
        self.extra_move_initialized = False

        self.extra_turn_speed = -0.5         # 90° right turn
        self.extra_turn_angle = math.pi/2
        self.yaw_init_extra_turn = None
        self.extra_turn_initialized = False

        self.extra_distance_goal2 = 0.52     # 52 cm forward
        self.extra_forward_speed2 = -0.2
        self.x_init_extra2 = 0.0
        self.y_init_extra2 = 0.0
        self.extra_move2_initialized = False

        self.final_extra_turn1_speed = 0.5    # First 90° left turn
        self.final_extra_turn1_angle = math.pi/2
        self.yaw_init_final_extra_turn1 = None
        self.final_extra_turn1_initialized = False

        self.final_extra_turn2_speed = 0.5    # Second 90° left turn
        self.final_extra_turn2_angle = math.pi/2
        self.yaw_init_final_extra_turn2 = None
        self.final_extra_turn2_initialized = False

        self.post_final_move_distance_goal = 1.50  # 150 cm forward
        self.post_final_move_speed = -0.2
        self.x_init_post_final_move = 0.0
        self.y_init_post_final_move = 0.0
        self.post_final_move_initialized = False

        self.post_final_turn_angle = math.pi/2     # 90° right turn
        self.post_final_turn_speed = -0.5
        self.yaw_init_post_final_turn = None
        self.post_final_turn_initialized = False

        self.post_final_move2_distance_goal = 0.55   # 55 cm forward
        self.post_final_move2_speed = -0.2
        self.x_init_post_final_move2 = 0.0
        self.y_init_post_final_move2 = 0.0
        self.post_final_move2_initialized = False

        # return_turn1: 90° right turn.
        self.new_turn1_speed = -0.5
        self.new_turn1_angle = math.pi/2
        self.yaw_init_new_turn1 = None
        self.new_turn1_initialized = False

        # new_move1: 50 cm forward.
        self.new_move1_distance_goal = 0.50
        self.new_move1_speed = -0.2
        self.x_init_new_move1 = 0.0
        self.y_init_new_move1 = 0.0
        self.new_move1_initialized = False

        # new_turn2: 90° right turn.
        self.new_turn2_speed = -0.5
        self.new_turn2_angle = math.pi/2
        self.yaw_init_new_turn2 = None
        self.new_turn2_initialized = False

        # new_move2: 10 cm forward.
        self.new_move2_distance_goal = 0.10
        self.new_move2_speed = -0.2
        self.x_init_new_move2 = 0.0
        self.y_init_new_move2 = 0.0
        self.new_move2_initialized = False

        # new_turn3: 90° left turn.
        self.new_turn3_speed = 0.5
        self.new_turn3_angle = math.pi/2
        self.yaw_init_new_turn3 = None
        self.new_turn3_initialized = False

        # new_move3: 50 cm forward.
        self.new_move3_distance_goal = 0.50
        self.new_move3_speed = -0.2
        self.x_init_new_move3 = 0.0
        self.y_init_new_move3 = 0.0
        self.new_move3_initialized = False

        # new_turn4: 90° right turn.
        self.new_turn4_speed = -0.5
        self.new_turn4_angle = math.pi/2
        self.yaw_init_new_turn4 = None
        self.new_turn4_initialized = False

        # new_move4: 80 cm forward.
        self.new_move4_distance_goal = 0.80
        self.new_move4_speed = -0.2
        self.x_init_new_move4 = 0.0
        self.y_init_new_move4 = 0.0
        self.new_move4_initialized = False

        # new_turn5: 90° right turn.
        self.new_turn5_speed = -0.5
        self.new_turn5_angle = math.pi/2
        self.yaw_init_new_turn5 = None
        self.new_turn5_initialized = False

        # new_move5: 150 cm forward.
        self.new_move5_distance_goal = 1.50
        self.new_move5_speed = -0.2
        self.x_init_new_move5 = 0.0
        self.y_init_new_move5 = 0.0
        self.new_move5_initialized = False

    def lidar_callback(self, msg: LaserScan):
        """Process LiDAR data only if initial check is not done."""
        if not self.lidar_check_done:
            self.lidar_proc.update_laser(msg)


    def odom_callback(self, msg):
        self.x_now = msg.pose.pose.position.x
        self.y_now = msg.pose.pose.position.y
        orientation_q = msg.pose.pose.orientation
        _, _, yaw = euler_from_quaternion([orientation_q.x, orientation_q.y, orientation_q.z, orientation_q.w])
        self.yaw_now = yaw

        if not self.initialized and self.mode == "go_straight":
            self.x_init = self.x_now
            self.y_init = self.y_now
            self.initialized = True
            self.get_logger().info("Initial position set for go_straight.")

        if self.mode == "turn" and self.yaw_init_turn is None:
            self.yaw_init_turn = self.yaw_now
            self.get_logger().info("Initial yaw set for turn.")

        if self.mode == "small_forward" and not self.small_move_initialized:
            self.x_init_small_move = self.x_now
            self.y_init_small_move = self.y_now
            self.small_move_initialized = True
            self.get_logger().info("Initial position set for small_forward.")

        if self.mode == "final_move" and not self.final_move_initialized:
            self.x_init_final_move = self.x_now
            self.y_init_final_move = self.y_now
            self.final_move_initialized = True
            self.get_logger().info("Initial position set for final_move.")

        if self.mode == "final_turn" and self.yaw_init_final_turn is None:
            self.yaw_init_final_turn = self.yaw_now
            self.get_logger().info("Initial yaw set for final_turn.")

        if self.mode == "extra_first_move" and not self.extra_move_initialized:
            self.x_init_extra = self.x_now
            self.y_init_extra = self.y_now
            self.extra_move_initialized = True
            self.get_logger().info("Initial position set for extra_first_move.")

        if self.mode == "extra_turn" and self.yaw_init_extra_turn is None:
            self.yaw_init_extra_turn = self.yaw_now
            self.get_logger().info("Initial yaw set for extra_turn.")

        if self.mode == "extra_second_move" and not self.extra_move2_initialized:
            self.x_init_extra2 = self.x_now
            self.y_init_extra2 = self.y_now
            self.extra_move2_initialized = True
            self.get_logger().info("Initial position set for extra_second_move.")

        if self.mode == "final_extra_turn1" and self.yaw_init_final_extra_turn1 is None:
            self.yaw_init_final_extra_turn1 = self.yaw_now
            self.get_logger().info("Initial yaw set for final_extra_turn1.")

        if self.mode == "final_extra_turn2" and self.yaw_init_final_extra_turn2 is None:
            self.yaw_init_final_extra_turn2 = self.yaw_now
            self.get_logger().info("Initial yaw set for final_extra_turn2.")

        if self.mode == "post_final_move" and not self.post_final_move_initialized:
            self.x_init_post_final_move = self.x_now
            self.y_init_post_final_move = self.y_now
            self.post_final_move_initialized = True
            self.get_logger().info("Initial position set for post_final_move.")

        if self.mode == "post_final_turn" and self.yaw_init_post_final_turn is None:
            self.yaw_init_post_final_turn = self.yaw_now
            self.get_logger().info("Initial yaw set for post_final_turn.")

        if self.mode == "post_final_move2" and not self.post_final_move2_initialized:
            self.x_init_post_final_move2 = self.x_now
            self.y_init_post_final_move2 = self.y_now
            self.post_final_move2_initialized = True
            self.get_logger().info("Initial position set for post_final_move2.")

        if self.mode == "new_turn1" and self.yaw_init_new_turn1 is None:
            self.yaw_init_new_turn1 = self.yaw_now
            self.get_logger().info("Initial yaw set for new_turn1.")

        if self.mode == "new_move1" and not self.new_move1_initialized:
            self.x_init_new_move1 = self.x_now
            self.y_init_new_move1 = self.y_now
            self.new_move1_initialized = True
            self.get_logger().info("Initial position set for new_move1.")

        if self.mode == "new_turn2" and self.yaw_init_new_turn2 is None:
            self.yaw_init_new_turn2 = self.yaw_now
            self.get_logger().info("Initial yaw set for new_turn2.")

        if self.mode == "new_move2" and not self.new_move2_initialized:
            self.x_init_new_move2 = self.x_now
            self.y_init_new_move2 = self.y_now
            self.new_move2_initialized = True
            self.get_logger().info("Initial position set for new_move2.")

        if self.mode == "new_turn3" and self.yaw_init_new_turn3 is None:
            self.yaw_init_new_turn3 = self.yaw_now
            self.get_logger().info("Initial yaw set for new_turn3.")

        if self.mode == "new_move3" and not self.new_move3_initialized:
            self.x_init_new_move3 = self.x_now
            self.y_init_new_move3 = self.y_now
            self.new_move3_initialized = True
            self.get_logger().info("Initial position set for new_move3.")

        if self.mode == "new_turn4" and self.yaw_init_new_turn4 is None:
            self.yaw_init_new_turn4 = self.yaw_now
            self.get_logger().info("Initial yaw set for new_turn4.")

        if self.mode == "new_move4" and not self.new_move4_initialized:
            self.x_init_new_move4 = self.x_now
            self.y_init_new_move4 = self.y_now
            self.new_move4_initialized = True
            self.get_logger().info("Initial position set for new_move4.")

        if self.mode == "new_turn5" and self.yaw_init_new_turn5 is None:
            self.yaw_init_new_turn5 = self.yaw_now
            self.get_logger().info("Initial yaw set for new_turn5.")

        if self.mode == "new_move5" and not self.new_move5_initialized:
            self.x_init_new_move5 = self.x_now
            self.y_init_new_move5 = self.y_now
            self.new_move5_initialized = True
            self.get_logger().info("Initial position set for new_move5.")

        self.get_logger().debug(f"Current yaw: {math.degrees(yaw):.2f}°")

    def timer_callback(self):
        # If we haven't checked the LiDAR yet, wait for the left side to be clear
        if not self.lidar_check_done:
            if self.lidar_proc.left_blocked(threshold=0.30):
                stop_msg = Twist()
                self.pub_vel.publish(stop_msg)
                self.get_logger().info("Waiting... Obstacle ≤30 cm on left side.")
                return
            else:
                self.lidar_check_done = True  # Mark LiDAR check as done
                self.get_logger().info("Left side is clear. Proceeding with odometry-based movement.")

        # Now we ignore the LiDAR and proceed with odometry movements
        if not self.initialized:
            return

        msg = Twist()

        # ----- Existing sequence -----
        if self.mode == "go_straight":
            dx = self.x_now - self.x_init
            dy = self.y_now - self.y_init
            distance = math.sqrt(dx*dx + dy*dy)
            self.get_logger().info(f"Distance (go_straight): {distance:.2f} m")
            if distance < self.distance_goal:
                msg.linear.x = self.forward_speed
                msg.angular.z = 0.0
            else:
                msg.linear.x = 0.0; msg.angular.z = 0.0
                self.pub_vel.publish(msg)
                self.get_logger().info("Completed 105 cm forward. Transitioning to turn.")
                self.yaw_init_turn = self.yaw_now
                self.mode = "turn"
                return

        elif self.mode == "turn":
            relative_rotation = normalize_angle(self.yaw_now - self.yaw_init_turn)
            self.get_logger().info(f"Turn rotation: {math.degrees(relative_rotation):.2f}°")
            if relative_rotation <= -self.turn_angle:
                msg.linear.x = 0.0; msg.angular.z = 0.0
                self.pub_vel.publish(msg)
                self.get_logger().info("Completed 90° right turn. Transitioning to reverse.")
                self.mode = "reverse"
                self.reverse_initialized = False
                return
            else:
                msg.linear.x = 0.0; msg.angular.z = self.turn_speed

        elif self.mode == "reverse":
            if not self.reverse_initialized:
                self.x_init_reverse = self.x_now; self.y_init_reverse = self.y_now
                self.reverse_initialized = True
                self.get_logger().info("Reverse starting position set.")
            dx = self.x_now - self.x_init_reverse; dy = self.y_now - self.y_init_reverse
            reverse_traveled = math.sqrt(dx*dx + dy*dy)
            self.get_logger().info(f"Distance (reverse): {reverse_traveled:.2f} m")
            if reverse_traveled < self.reverse_distance:
                msg.linear.x = self.reverse_speed; msg.angular.z = 0.0
            else:
                msg.linear.x = 0.0; msg.angular.z = 0.0
                self.pub_vel.publish(msg)
                self.get_logger().info("Completed 55 cm reverse. Transitioning to pause.")
                self.mode = "pause"; self.pause_counter = 0
                return

        elif self.mode == "pause":
            msg.linear.x = 0.0; msg.angular.z = 0.0
            self.pause_counter += 1
            self.get_logger().info(f"Pausing... ({self.pause_counter}/{self.pause_duration})")
            if self.pause_counter >= self.pause_duration:
                self.mode = "small_forward"; self.small_move_initialized = False
                return

        elif self.mode == "small_forward":
            if not self.small_move_initialized:
                self.x_init_small_move = self.x_now; self.y_init_small_move = self.y_now
                self.small_move_initialized = True; self.get_logger().info("Small forward move starting position set.")
            dx = self.x_now - self.x_init_small_move; dy = self.y_now - self.y_init_small_move
            small_distance = math.sqrt(dx*dx + dy*dy)
            self.get_logger().info(f"Distance (small_forward): {small_distance:.2f} m")
            if small_distance < self.small_distance_goal:
                msg.linear.x = self.small_forward_speed; msg.angular.z = 0.0
            else:
                msg.linear.x = 0.0; msg.angular.z = 0.0
                self.pub_vel.publish(msg)
                self.get_logger().info("Completed 5 cm forward move. Transitioning to small_turn.")
                self.mode = "small_turn"; self.small_turn_initialized = False
                return

        elif self.mode == "small_turn":
            if not self.small_turn_initialized:
                self.yaw_init_small_turn = self.yaw_now; self.small_turn_initialized = True
                self.get_logger().info("Small turn starting: initial yaw recorded.")
            relative_small_turn = normalize_angle(self.yaw_now - self.yaw_init_small_turn)
            self.get_logger().info(f"Rotation (small_turn): {math.degrees(relative_small_turn):.2f}°")
            if relative_small_turn >= self.small_turn_angle:
                msg.linear.x = 0.0; msg.angular.z = 0.0
                self.pub_vel.publish(msg)
                self.get_logger().info("Completed 90° left turn. Transitioning to final_move.")
                self.mode = "final_move"; self.final_move_initialized = False
                return
            else:
                msg.linear.x = 0.0; msg.angular.z = self.small_turn_speed

        elif self.mode == "final_move":
            if not self.final_move_initialized:
                self.x_init_final_move = self.x_now; self.y_init_final_move = self.y_now
                self.final_move_initialized = True; self.get_logger().info("Final move starting position set.")
            dx = self.x_now - self.x_init_final_move; dy = self.y_now - self.y_init_final_move
            final_distance = math.sqrt(dx*dx + dy*dy)
            self.get_logger().info(f"Distance (final_move): {final_distance:.2f} m")
            if final_distance < self.final_distance_goal:
                msg.linear.x = self.final_forward_speed; msg.angular.z = 0.0
            else:
                msg.linear.x = 0.0; msg.angular.z = 0.0
                self.pub_vel.publish(msg)
                self.get_logger().info("Completed 40 cm forward move. Transitioning to final_turn.")
                self.mode = "final_turn"; self.final_turn_initialized = False
                return

        elif self.mode == "final_turn":
            if not self.final_turn_initialized:
                self.yaw_init_final_turn = self.yaw_now; self.final_turn_initialized = True
                self.get_logger().info("Final turn starting: initial yaw recorded.")
            relative_final_turn = normalize_angle(self.yaw_now - self.yaw_init_final_turn)
            self.get_logger().info(f"Rotation (final_turn): {math.degrees(relative_final_turn):.2f}°")
            if relative_final_turn >= self.final_turn_angle:
                msg.linear.x = 0.0; msg.angular.z = 0.0
                self.pub_vel.publish(msg)
                self.get_logger().info("Completed 90° left turn. Transitioning to extra_first_move.")
                self.mode = "extra_first_move"; self.extra_move_initialized = False
                return
            else:
                msg.linear.x = 0.0; msg.angular.z = self.final_turn_speed

        elif self.mode == "extra_first_move":
            if not self.extra_move_initialized:
                self.x_init_extra = self.x_now; self.y_init_extra = self.y_now
                self.extra_move_initialized = True; self.get_logger().info("Extra first move starting position set.")
            dx = self.x_now - self.x_init_extra; dy = self.y_now - self.y_init_extra
            extra_distance = math.sqrt(dx*dx + dy*dy)
            self.get_logger().info(f"Distance (extra_first_move): {extra_distance:.2f} m")
            if extra_distance < self.extra_distance_goal:
                msg.linear.x = self.extra_forward_speed; msg.angular.z = 0.0
            else:
                msg.linear.x = 0.0; msg.angular.z = 0.0
                self.pub_vel.publish(msg)
                self.get_logger().info("Completed extra first move (60 cm). Transitioning to extra_turn.")
                self.mode = "extra_turn"; self.extra_turn_initialized = False
                return

        elif self.mode == "extra_turn":
            if not self.extra_turn_initialized:
                self.yaw_init_extra_turn = self.yaw_now; self.extra_turn_initialized = True
                self.get_logger().info("Extra turn starting: initial yaw recorded.")
            relative_extra_turn = normalize_angle(self.yaw_now - self.yaw_init_extra_turn)
            self.get_logger().info(f"Rotation (extra_turn): {math.degrees(relative_extra_turn):.2f}°")
            if relative_extra_turn <= -self.extra_turn_angle:
                msg.linear.x = 0.0; msg.angular.z = 0.0
                self.pub_vel.publish(msg)
                self.get_logger().info("Completed extra 90° right turn. Transitioning to extra_second_move.")
                self.mode = "extra_second_move"; self.extra_move2_initialized = False
                return
            else:
                msg.linear.x = 0.0; msg.angular.z = self.extra_turn_speed

        elif self.mode == "extra_second_move":
            if not self.extra_move2_initialized:
                self.x_init_extra2 = self.x_now; self.y_init_extra2 = self.y_now
                self.extra_move2_initialized = True; self.get_logger().info("Extra second move starting position set.")
            dx = self.x_now - self.x_init_extra2; dy = self.y_now - self.y_init_extra2
            extra_distance2 = math.sqrt(dx*dx + dy*dy)
            self.get_logger().info(f"Distance (extra_second_move): {extra_distance2:.2f} m")
            if extra_distance2 < self.extra_distance_goal2:
                msg.linear.x = self.extra_forward_speed2; msg.angular.z = 0.0
            else:
                msg.linear.x = 0.0; msg.angular.z = 0.0
                self.pub_vel.publish(msg)
                self.get_logger().info("Completed extra second move (60 cm). Transitioning to final_extra_turn1.")
                self.mode = "final_extra_turn1"; self.final_extra_turn1_initialized = False
                return

        elif self.mode == "final_extra_turn1":
            if not self.final_extra_turn1_initialized:
                self.yaw_init_final_extra_turn1 = self.yaw_now; self.final_extra_turn1_initialized = True
                self.get_logger().info("Final extra turn 1 starting: initial yaw recorded.")
            relative_turn = normalize_angle(self.yaw_now - self.yaw_init_final_extra_turn1)
            self.get_logger().info(f"Rotation (final_extra_turn1): {math.degrees(relative_turn):.2f}°")
            if relative_turn >= self.final_extra_turn1_angle:
                msg.linear.x = 0.0; msg.angular.z = 0.0
                self.pub_vel.publish(msg)
                self.get_logger().info("Completed final extra turn 1 (90°). Transitioning to final_extra_turn2.")
                self.mode = "final_extra_turn2"; self.final_extra_turn2_initialized = False
                return
            else:
                msg.linear.x = 0.0; msg.angular.z = self.final_extra_turn1_speed

        elif self.mode == "final_extra_turn2":
            if not self.final_extra_turn2_initialized:
                self.yaw_init_final_extra_turn2 = self.yaw_now; self.final_extra_turn2_initialized = True
                self.get_logger().info("Final extra turn 2 starting: initial yaw recorded.")
            relative_turn = normalize_angle(self.yaw_now - self.yaw_init_final_extra_turn2)
            self.get_logger().info(f"Rotation (final_extra_turn2): {math.degrees(relative_turn):.2f}°")
            if relative_turn >= self.final_extra_turn2_angle:
                msg.linear.x = 0.0; msg.angular.z = 0.0
                self.pub_vel.publish(msg)
                self.get_logger().info("Completed final extra turn 2 (90°). Transitioning to post_final_move.")
                self.mode = "post_final_move"; self.post_final_move_initialized = False
                return
            else:
                msg.linear.x = 0.0; msg.angular.z = self.final_extra_turn2_speed

        elif self.mode == "post_final_move":
            if not self.post_final_move_initialized:
                self.x_init_post_final_move = self.x_now; self.y_init_post_final_move = self.y_now
                self.post_final_move_initialized = True; self.get_logger().info("Post-final move starting position set.")
            dx = self.x_now - self.x_init_post_final_move; dy = self.y_now - self.y_init_post_final_move
            distance = math.sqrt(dx*dx + dy*dy)
            self.get_logger().info(f"Distance (post_final_move): {distance:.2f} m")
            if distance < self.post_final_move_distance_goal:
                msg.linear.x = self.post_final_move_speed; msg.angular.z = 0.0
            else:
                msg.linear.x = 0.0; msg.angular.z = 0.0
                self.pub_vel.publish(msg)
                self.get_logger().info("Completed post-final move (150 cm). Transitioning to post_final_turn.")
                self.mode = "post_final_turn"; self.post_final_turn_initialized = False
                return

        elif self.mode == "post_final_turn":
            if not self.post_final_turn_initialized:
                self.yaw_init_post_final_turn = self.yaw_now; self.post_final_turn_initialized = True
                self.get_logger().info("Post-final turn starting: initial yaw recorded.")
            relative_turn = normalize_angle(self.yaw_now - self.yaw_init_post_final_turn)
            self.get_logger().info(f"Rotation (post_final_turn): {math.degrees(relative_turn):.2f}°")
            if relative_turn <= -self.post_final_turn_angle:
                msg.linear.x = 0.0; msg.angular.z = 0.0
                self.pub_vel.publish(msg)
                self.get_logger().info("Completed post-final turn (90° right). Transitioning to post_final_move2.")
                self.mode = "post_final_move2"; self.post_final_move2_initialized = False
                return
            else:
                msg.linear.x = 0.0; msg.angular.z = self.post_final_turn_speed

        elif self.mode == "post_final_move2":
            if not self.post_final_move2_initialized:
                self.x_init_post_final_move2 = self.x_now; self.y_init_post_final_move2 = self.y_now
                self.post_final_move2_initialized = True; self.get_logger().info("Post-final move 2 starting position set.")
            dx = self.x_now - self.x_init_post_final_move2; dy = self.y_now - self.y_init_post_final_move2
            distance = math.sqrt(dx*dx + dy*dy)
            self.get_logger().info(f"Distance (post_final_move2): {distance:.2f} m")
            if distance < self.post_final_move2_distance_goal:
                msg.linear.x = self.post_final_move2_speed; msg.angular.z = 0.0
            else:
                msg.linear.x = 0.0; msg.angular.z = 0.0
                self.pub_vel.publish(msg)
                self.get_logger().info("Completed post-final move 2 (55 cm). Transitioning to new_turn1.")
                self.mode = "new_turn1"; self.new_turn1_initialized = False
                return

        # ----- New additional sequence -----
        elif self.mode == "new_turn1":
            if not self.new_turn1_initialized:
                self.yaw_init_new_turn1 = self.yaw_now
                self.new_turn1_initialized = True
                self.get_logger().info("New turn1 starting: initial yaw recorded.")
            relative_new_turn1 = normalize_angle(self.yaw_now - self.yaw_init_new_turn1)
            self.get_logger().info(f"Rotation (new_turn1): {math.degrees(relative_new_turn1):.2f}°")
            if relative_new_turn1 <= -self.new_turn1_angle:
                msg.linear.x = 0.0; msg.angular.z = 0.0
                self.pub_vel.publish(msg)
                self.get_logger().info("Completed new turn1 (90° right). Transitioning to new_move1.")
                self.mode = "new_move1"; self.new_move1_initialized = False
                return
            else:
                msg.linear.x = 0.0; msg.angular.z = self.new_turn1_speed

        elif self.mode == "new_move1":
            if not self.new_move1_initialized:
                self.x_init_new_move1 = self.x_now
                self.y_init_new_move1 = self.y_now
                self.new_move1_initialized = True
                self.get_logger().info("New move1 starting position set.")
            dx = self.x_now - self.x_init_new_move1
            dy = self.y_now - self.y_init_new_move1
            distance = math.sqrt(dx*dx + dy*dy)
            self.get_logger().info(f"Distance (new_move1): {distance:.2f} m")
            if distance < self.new_move1_distance_goal:
                msg.linear.x = self.new_move1_speed; msg.angular.z = 0.0
            else:
                msg.linear.x = 0.0; msg.angular.z = 0.0
                self.pub_vel.publish(msg)
                self.get_logger().info("Completed new move1 (50 cm). Transitioning to new_turn2.")
                self.mode = "new_turn2"; self.new_turn2_initialized = False
                return

        elif self.mode == "new_turn2":
            if not self.new_turn2_initialized:
                self.yaw_init_new_turn2 = self.yaw_now
                self.new_turn2_initialized = True
                self.get_logger().info("New turn2 starting: initial yaw recorded.")
            relative_new_turn2 = normalize_angle(self.yaw_now - self.yaw_init_new_turn2)
            self.get_logger().info(f"Rotation (new_turn2): {math.degrees(relative_new_turn2):.2f}°")
            if relative_new_turn2 <= -self.new_turn2_angle:
                msg.linear.x = 0.0; msg.angular.z = 0.0
                self.pub_vel.publish(msg)
                self.get_logger().info("Completed new turn2 (90° right). Transitioning to new_move2.")
                self.mode = "new_move2"; self.new_move2_initialized = False
                return
            else:
                msg.linear.x = 0.0; msg.angular.z = self.new_turn2_speed

        elif self.mode == "new_move2":
            if not self.new_move2_initialized:
                self.x_init_new_move2 = self.x_now
                self.y_init_new_move2 = self.y_now
                self.new_move2_initialized = True
                self.get_logger().info("New move2 starting position set.")
            dx = self.x_now - self.x_init_new_move2
            dy = self.y_now - self.y_init_new_move2
            distance = math.sqrt(dx*dx + dy*dy)
            self.get_logger().info(f"Distance (new_move2): {distance:.2f} m")
            if distance < self.new_move2_distance_goal:
                msg.linear.x = self.new_move2_speed; msg.angular.z = 0.0
            else:
                msg.linear.x = 0.0; msg.angular.z = 0.0
                self.pub_vel.publish(msg)
                self.get_logger().info("Completed new move2 (10 cm). Transitioning to new_turn3.")
                self.mode = "new_turn3"; self.new_turn3_initialized = False
                return

        elif self.mode == "new_turn3":
            if not self.new_turn3_initialized:
                self.yaw_init_new_turn3 = self.yaw_now
                self.new_turn3_initialized = True
                self.get_logger().info("New turn3 starting: initial yaw recorded.")
            relative_new_turn3 = normalize_angle(self.yaw_now - self.yaw_init_new_turn3)
            self.get_logger().info(f"Rotation (new_turn3): {math.degrees(relative_new_turn3):.2f}°")
            if relative_new_turn3 >= self.new_turn3_angle:
                msg.linear.x = 0.0; msg.angular.z = 0.0
                self.pub_vel.publish(msg)
                self.get_logger().info("Completed new turn3 (90° left). Transitioning to new_move3.")
                self.mode = "new_move3"; self.new_move3_initialized = False
                return
            else:
                msg.linear.x = 0.0; msg.angular.z = self.new_turn3_speed

        elif self.mode == "new_move3":
            if not self.new_move3_initialized:
                self.x_init_new_move3 = self.x_now
                self.y_init_new_move3 = self.y_now
                self.new_move3_initialized = True
                self.get_logger().info("New move3 starting position set.")
            dx = self.x_now - self.x_init_new_move3
            dy = self.y_now - self.y_init_new_move3
            distance = math.sqrt(dx*dx + dy*dy)
            self.get_logger().info(f"Distance (new_move3): {distance:.2f} m")
            if distance < self.new_move3_distance_goal:
                msg.linear.x = self.new_move3_speed; msg.angular.z = 0.0
            else:
                msg.linear.x = 0.0; msg.angular.z = 0.0
                self.pub_vel.publish(msg)
                self.get_logger().info("Completed new move3 (50 cm). Transitioning to new_turn4.")
                self.mode = "new_turn4"; self.new_turn4_initialized = False
                return

        elif self.mode == "new_turn4":
            if not self.new_turn4_initialized:
                self.yaw_init_new_turn4 = self.yaw_now
                self.new_turn4_initialized = True
                self.get_logger().info("New turn4 starting: initial yaw recorded.")
            relative_new_turn4 = normalize_angle(self.yaw_now - self.yaw_init_new_turn4)
            self.get_logger().info(f"Rotation (new_turn4): {math.degrees(relative_new_turn4):.2f}°")
            if relative_new_turn4 <= -self.new_turn4_angle:
                msg.linear.x = 0.0; msg.angular.z = 0.0
                self.pub_vel.publish(msg)
                self.get_logger().info("Completed new turn4 (90° right). Transitioning to new_move4.")
                self.mode = "new_move4"; self.new_move4_initialized = False
                return
            else:
                msg.linear.x = 0.0; msg.angular.z = self.new_turn4_speed

        elif self.mode == "new_move4":
            if not self.new_move4_initialized:
                self.x_init_new_move4 = self.x_now
                self.y_init_new_move4 = self.y_now
                self.new_move4_initialized = True
                self.get_logger().info("New move4 starting position set.")
            dx = self.x_now - self.x_init_new_move4
            dy = self.y_now - self.y_init_new_move4
            distance = math.sqrt(dx*dx + dy*dy)
            self.get_logger().info(f"Distance (new_move4): {distance:.2f} m")
            if distance < self.new_move4_distance_goal:
                msg.linear.x = self.new_move4_speed; msg.angular.z = 0.0
            else:
                msg.linear.x = 0.0; msg.angular.z = 0.0
                self.pub_vel.publish(msg)
                self.get_logger().info("Completed new move4 (60 cm). Transitioning to new_turn5.")
                self.mode = "new_turn5"; self.new_turn5_initialized = False
                return

        elif self.mode == "new_turn5":
            if not self.new_turn5_initialized:
                self.yaw_init_new_turn5 = self.yaw_now
                self.new_turn5_initialized = True
                self.get_logger().info("New turn5 starting: initial yaw recorded.")
            relative_new_turn5 = normalize_angle(self.yaw_now - self.yaw_init_new_turn5)
            self.get_logger().info(f"Rotation (new_turn5): {math.degrees(relative_new_turn5):.2f}°")
            if relative_new_turn5 <= -self.new_turn5_angle:
                msg.linear.x = 0.0; msg.angular.z = 0.0
                self.pub_vel.publish(msg)
                self.get_logger().info("Completed new turn5 (90° right). Transitioning to new_move5.")
                self.mode = "new_move5"; self.new_move5_initialized = False
                return
            else:
                msg.linear.x = 0.0; msg.angular.z = self.new_turn5_speed

        elif self.mode == "new_move5":
            if not self.new_move5_initialized:
                self.x_init_new_move5 = self.x_now
                self.y_init_new_move5 = self.y_now
                self.new_move5_initialized = True
                self.get_logger().info("New move5 starting position set.")
            dx = self.x_now - self.x_init_new_move5
            dy = self.y_now - self.y_init_new_move5
            distance = math.sqrt(dx*dx + dy*dy)
            self.get_logger().info(f"Distance (new_move5): {distance:.2f} m")
            if distance < self.new_move5_distance_goal:
                msg.linear.x = self.new_move5_speed; msg.angular.z = 0.0
            else:
                msg.linear.x = 0.0; msg.angular.z = 0.0
                self.pub_vel.publish(msg)
                self.get_logger().info("Completed new move5 (100 cm). Stopping robot.")
                rclpy.shutdown()
                return

        self.pub_vel.publish(msg)

def main(args=None):
    rclpy.init(args=args)
    node = GoStraight()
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