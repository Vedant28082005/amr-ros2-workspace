import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
import math

class OdomMonitor(Node):

    def __init__(self):
        super().__init__('odom_monitor')
        self.create_subscription(
            Odometry,
            '/odom',
            self.callback,
            10
        )

    def callback(self, msg):
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y

        z = msg.pose.pose.orientation.z
        w = msg.pose.pose.orientation.w

        theta = 2 * math.atan2(z, w)
        theta_deg = math.degrees(theta)

        print(f"X: {x:.3f} m | Y: {y:.3f} m | Theta: {theta_deg:.1f}°")

def main():
    rclpy.init()
    node = OdomMonitor()
    rclpy.spin(node)

if __name__ == '__main__':
    main()
