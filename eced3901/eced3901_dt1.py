import rclpy
from rclpy.node import Node
import math
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan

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

class NavigateRectangle(Node):
    def __init__(self):
        super().__init__('navigate_rectangle')

        # Initialize position and yaw
        self.x_init = 0.0
        self.y_init = 0.0
        self.yaw_init = None
        self.yaw_now = 0.0

        # Parameters for movement
        self.side_lengths = [1.2, 0.75]  # Lengths of the rectangle sides
        self.current_side_index = 0
        self.angular_speed = 0.5  # Speed for turning
        self.linear_speed = 0.2  # Speed for moving forward
        self.is_turning = False  # State to check if the robot is turning
        self.completed_sides = 0  # Counter for completed sides of the rectangle

        self.lidar_min_distance = None  # Minimum distance from LiDAR

        # Publishers and subscribers
        self.pub_vel = self.create_publisher(Twist, 'cmd_vel', 10)
        self.create_subscription(Odometry, 'odom', self.odom_callback, 10)
        self.create_subscription(LaserScan, 'scan', self.lidar_callback, 10)

        # Timer for control loop
        self.timer = self.create_timer(0.1, self.timer_callback)

    def odom_callback(self, msg):
        # Update current position and yaw from odometry data
        self.x_now = msg.pose.pose.position.x
        self.y_now = msg.pose.pose.position.y
        orientation_q = msg.pose.pose.orientation
        _, _, self.yaw_now = euler_from_quaternion([
            orientation_q.x, orientation_q.y, orientation_q.z, orientation_q.w
        ])

        # Initialize yaw reference if not already set
        if self.yaw_init is None:
            self.yaw_init = self.yaw_now

    def lidar_callback(self, msg):
        # Update the minimum distance from LiDAR data, ignoring invalid readings
        self.lidar_min_distance = min(filter(lambda x: x > 0, msg.ranges))

    def move_forward(self):
        # Command to move the robot forward
        msg = Twist()
        msg.linear.x = self.linear_speed
        msg.angular.z = 0.0
        self.pub_vel.publish(msg)

    def stop(self):
        # Command to stop the robot
        msg = Twist()
        msg.linear.x = 0.0
        msg.angular.z = 0.0
        self.pub_vel.publish(msg)

    def turn(self):
        # Command to turn the robot
        msg = Twist()
        msg.linear.x = 0.0
        msg.angular.z = self.angular_speed
        self.pub_vel.publish(msg)

    def distance_from_start(self):
        # Calculate the distance traveled from the initial position
        return math.sqrt((self.x_now - self.x_init) ** 2 + (self.y_now - self.y_init) ** 2)

    def timer_callback(self):
        # Main control loop
        if self.completed_sides >= 4:
            # Stop if the rectangle path is completed
            self.stop()
            self.get_logger().info("Rectangle path completed.")
            return

        if not self.is_turning:
            # Move forward until the required distance is traveled
            if self.distance_from_start() < self.side_lengths[self.current_side_index]:
                self.move_forward()
            else:
                # Stop and prepare to turn
                self.stop()
                self.is_turning = True
                self.yaw_init = self.yaw_now
        else:
            # Turn until the robot has rotated the required angle (90 degrees)
            target_yaw = (self.yaw_init + math.radians(87)) % (2 * math.pi)
            yaw_error = abs((self.yaw_now - target_yaw + math.pi) % (2 * math.pi) - math.pi)
            if yaw_error > math.radians(2):  # Allow small error margin
                self.turn()
            else:
                # Stop turning and reset for the next side
                self.stop()
                self.is_turning = False
                self.completed_sides += 1
                self.current_side_index = (self.current_side_index + 1) % 2
                self.x_init = self.x_now
                self.y_init = self.y_now

    def destroy_node(self):
        # Ensure the robot stops before shutting down the node
        self.stop()
        super().destroy_node()

def main(args=None):
    rclpy.init(args=args)
    node = NavigateRectangle()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
