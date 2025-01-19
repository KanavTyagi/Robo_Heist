import rclpy
from rclpy.node import Node
import math
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist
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

class NavigateSquare(Node):
    def __init__(self):
        super().__init__('navigate_square')

        self.x_init = 0.0
        self.y_init = 0.0
        self.yaw_init = None
        self.yaw_now = 0.0

        self.step_distance = 1.0
        self.angular_speed = 0.5
        self.linear_speed = 0.2
        self.is_turning = False
        self.completed_sides = 0

        self.lidar_min_distance = None

        self.pub_vel = self.create_publisher(Twist, 'cmd_vel', 10)
        self.create_subscription(Odometry, 'odom', self.odom_callback, 10)
        self.create_subscription(LaserScan, 'scan', self.lidar_callback, 10)

        self.timer = self.create_timer(0.1, self.timer_callback)

    def odom_callback(self, msg):
        self.x_now = msg.pose.pose.position.x
        self.y_now = msg.pose.pose.position.y
        orientation_q = msg.pose.pose.orientation
        _, _, self.yaw_now = euler_from_quaternion([
            orientation_q.x, orientation_q.y, orientation_q.z, orientation_q.w
        ])

        if self.yaw_init is None:
            self.yaw_init = self.yaw_now

    def lidar_callback(self, msg):
        self.lidar_min_distance = min(filter(lambda x: x > 0, msg.ranges))

    def move_forward(self):
        msg = Twist()
        msg.linear.x = self.linear_speed
        msg.angular.z = 0.0
        self.pub_vel.publish(msg)

    def stop(self):
        msg = Twist()
        msg.linear.x = 0.0
        msg.angular.z = 0.0
        self.pub_vel.publish(msg)

    def turn(self):
        msg = Twist()
        msg.linear.x = 0.0
        msg.angular.z = self.angular_speed
        self.pub_vel.publish(msg)

    def distance_from_start(self):
        return math.sqrt((self.x_now - self.x_init) ** 2 + (self.y_now - self.y_init) ** 2)

    def timer_callback(self):
        if self.completed_sides >= 4:
            self.stop()
            self.get_logger().info("Square path completed.")
            return

        if not self.is_turning:
            if self.distance_from_start() < self.step_distance:
                self.move_forward()
            else:
                self.stop()
                self.is_turning = True
                self.yaw_init = self.yaw_now
        else:
            target_yaw = (self.yaw_init + math.radians(81.7)) % (2 * math.pi)
            yaw_error = abs((self.yaw_now - target_yaw + math.pi) % (2 * math.pi) - math.pi)
            if yaw_error > math.radians(2):  # Allow small error margin
                self.turn()
            else:
                self.stop()
                self.is_turning = False
                self.completed_sides += 1
                self.x_init = self.x_now
                self.y_init = self.y_now

    def destroy_node(self):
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
