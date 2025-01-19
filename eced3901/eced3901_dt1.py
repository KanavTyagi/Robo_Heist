import rclpy
from rclpy.node import Node
import math
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan
from collections import deque

def euler_from_quaternion(quaternion):
    # Convert a quaternion into Euler angles (roll, pitch, yaw)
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

class LaserDataInterface:
    def __init__(self, logger=None):
        self.laser_data = deque()
        self.depth = 4
        self.logger = logger

    def process_laser_msg(self, msg):
        self.anglestep = msg.angle_increment
        self.minrange = msg.range_min
        self.maxrange = msg.range_max
        self.laser_data.append(msg.ranges)

        if len(self.laser_data) > self.depth:
            self.laser_data.popleft()

    def get_range_array(self, center_deg, left_offset_deg=-5, right_offset_deg=+5):
        if len(self.laser_data) == 0:
            return None

        angleset_deg = (self.anglestep * 180.0) / math.pi
        offset_i = round(center_deg / angleset_deg)
        offset_neg = round(left_offset_deg / angleset_deg)
        offset_pos = round(right_offset_deg / angleset_deg)

        start = offset_i + offset_neg
        end = offset_i + offset_pos

        data = self.laser_data[0]
        return data[start:end]

class NavigateSquare(Node):
    def __init__(self):
        super().__init__('navigate_square')

        # Initialize position and yaw
        self.x_now = 0.0
        self.y_now = 0.0
        self.yaw_now = 0.0

        # State variables
        self.state = "initial_forward"  # Possible states: initial_forward, tracking_left, turning
        self.completed_sides = 0
        self.target_yaw = None

        # Movement parameters
        self.linear_speed = 0.2
        self.angular_speed = 0.5

        # LiDAR data
        self.ldi = LaserDataInterface(logger=self.get_logger())
        self.lidar_threshold = 0.5

        # Publishers and subscribers
        self.pub_vel = self.create_publisher(Twist, 'cmd_vel', 10)
        self.create_subscription(Odometry, 'odom', self.odom_callback, 10)
        self.create_subscription(LaserScan, 'scan', self.lidar_callback, 10)

        # Timer for control loop
        self.timer = self.create_timer(0.1, self.timer_callback)

    def odom_callback(self, msg):
        # Update position and yaw from odometry
        self.x_now = msg.pose.pose.position.x
        self.y_now = msg.pose.pose.position.y
        orientation_q = msg.pose.pose.orientation
        _, _, self.yaw_now = euler_from_quaternion([
            orientation_q.x, orientation_q.y, orientation_q.z, orientation_q.w
        ])

    def lidar_callback(self, msg):
        # Process LiDAR data
        self.ldi.process_laser_msg(msg)

    def get_left_distance(self):
        # Get LiDAR data for the left side
        ranges = self.ldi.get_range_array(90.0)
        if ranges is not None:
            valid_ranges = [r for r in ranges if r is not None]
            return min(valid_ranges) if valid_ranges else None
        return None

    def move_forward(self):
        # Command the robot to move forward
        msg = Twist()
        msg.linear.x = self.linear_speed
        msg.angular.z = 0.0
        self.pub_vel.publish(msg)

    def turn_left(self):
        # Command the robot to turn left
        msg = Twist()
        msg.linear.x = 0.0
        msg.angular.z = self.angular_speed
        self.pub_vel.publish(msg)

    def stop(self):
        # Stop the robot
        msg = Twist()
        msg.linear.x = 0.0
        msg.angular.z = 0.0
        self.pub_vel.publish(msg)

    def timer_callback(self):
        # Main logic to follow the square path

        if self.completed_sides >= 4:
            # Stop after completing the square
            self.stop()
            self.get_logger().info("Square path completed.")
            return

        left_distance = self.get_left_distance()

        if self.state == "initial_forward":
            # Move forward until an object is detected to the left
            if left_distance and left_distance < self.lidar_threshold:
                self.state = "tracking_left"
                self.get_logger().info("Detected object to the left. Switching to tracking_left.")
            else:
                self.move_forward()

        elif self.state == "tracking_left":
            # Continue moving forward while the object is on the left
            if left_distance and left_distance >= self.lidar_threshold:
                self.state = "turning"
                self.target_yaw = (self.yaw_now + math.radians(81.7)) % (2 * math.pi)
                self.get_logger().info("Lost object to the left. Switching to turning.")
            else:
                self.move_forward()

        elif self.state == "turning":
            # Turn left to start the next side of the square
            if self.target_yaw is None:
                # Calculate target yaw only once when entering the turning state
                self.target_yaw = (self.yaw_now + math.radians(81.7)) % (2 * math.pi)
                self.get_logger().info(f"Target yaw set to {math.degrees(self.target_yaw):.2f} degrees.")

            # Calculate yaw error
            yaw_error = abs((self.yaw_now - self.target_yaw + math.pi) % (2 * math.pi) - math.pi)
            if yaw_error > math.radians(2):
                self.turn_left()
            else:
                # Stop turning and reset state
                self.stop()
                self.state = "initial_forward"
                self.completed_sides += 1
                self.target_yaw = None
                self.get_logger().info(f"Completed side {self.completed_sides}. Switching to initial_forward.")

    def destroy_node(self):
        # Ensure the robot stops before shutting down
        self.stop()
        super().destroy_node()

def main(args=None):
    rclpy.init(args=args)
    node = NavigateSquare()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
