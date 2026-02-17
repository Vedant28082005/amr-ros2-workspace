import rclpy
from rclpy.node import Node

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster

from robot_base.config import MAX_LINEAR, MAX_ANGULAR
from robot_base.odometry import RobotOdometry
from robot_base import motors
from robot_base import encoders

import tf_transformations
import math


class RobotBase(Node):

    def __init__(self):
        super().__init__('robot_base')

        # -----------------------------
        # Subscribers
        # -----------------------------
        self.cmd_sub = self.create_subscription(
            Twist,
            '/cmd_vel',
            self.cmd_callback,
            10
        )

        # -----------------------------
        # Publishers
        # -----------------------------
        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)

        # -----------------------------
        # TF Broadcaster
        # -----------------------------
        self.tf_broadcaster = TransformBroadcaster(self)

        # -----------------------------
        # Odometry
        # -----------------------------
        self.odom = RobotOdometry()

        # -----------------------------
        # Timer (50 Hz)
        # -----------------------------
        self.timer_period = 0.02
        self.timer = self.create_timer(self.timer_period, self.update)

        self.last_time = self.get_clock().now()

        self.linear_cmd = 0.0
        self.angular_cmd = 0.0

        self.get_logger().info("Robot base ROS node started (Fully SLAM Optimized)")

    # --------------------------------------------------
    # CMD CALLBACK
    # --------------------------------------------------
    def cmd_callback(self, msg):

        self.linear_cmd = max(min(msg.linear.x, MAX_LINEAR), -MAX_LINEAR)
        self.angular_cmd = max(min(msg.angular.z, MAX_ANGULAR), -MAX_ANGULAR)

        left = self.linear_cmd - (self.angular_cmd * 0.5)
        right = self.linear_cmd + (self.angular_cmd * 0.5)

        max_val = max(abs(left), abs(right), 1.0)
        left /= max_val
        right /= max_val

        motors.set_wheels(left, right)

    # --------------------------------------------------
    # UPDATE LOOP
    # --------------------------------------------------
    def update(self):

        current_time = self.get_clock().now()
        dt = (current_time - self.last_time).nanoseconds * 1e-9
        self.last_time = current_time

        # Read encoders
        left_ticks = encoders.get_left_ticks()
        right_ticks = encoders.get_right_ticks()

        # Update pose from encoders
        x, y, theta = self.odom.update(left_ticks, right_ticks)

        # Compute velocities from motion
        vx = self.odom.last_linear_velocity
        vth = self.odom.last_angular_velocity

        # -----------------------------
        # Odometry Message
        # -----------------------------
        odom_msg = Odometry()
        odom_msg.header.stamp = current_time.to_msg()
        odom_msg.header.frame_id = "odom"
        odom_msg.child_frame_id = "base_link"

        # Position
        odom_msg.pose.pose.position.x = x
        odom_msg.pose.pose.position.y = y
        odom_msg.pose.pose.position.z = 0.0

        # Orientation
        q = tf_transformations.quaternion_from_euler(0, 0, theta)
        odom_msg.pose.pose.orientation.x = q[0]
        odom_msg.pose.pose.orientation.y = q[1]
        odom_msg.pose.pose.orientation.z = q[2]
        odom_msg.pose.pose.orientation.w = q[3]

        # Velocities
        odom_msg.twist.twist.linear.x = vx
        odom_msg.twist.twist.linear.y = 0.0
        odom_msg.twist.twist.angular.z = vth

        # -----------------------------
        # SLAM-Optimized Covariance
        # -----------------------------
        odom_msg.pose.covariance = [
            0.02, 0, 0, 0, 0, 0,
            0, 0.02, 0, 0, 0, 0,
            0, 0, 99999, 0, 0, 0,
            0, 0, 0, 99999, 0, 0,
            0, 0, 0, 0, 99999, 0,
            0, 0, 0, 0, 0, 0.03
        ]

        odom_msg.twist.covariance = [
            0.03, 0, 0, 0, 0, 0,
            0, 0.03, 0, 0, 0, 0,
            0, 0, 99999, 0, 0, 0,
            0, 0, 0, 99999, 0, 0,
            0, 0, 0, 0, 99999, 0,
            0, 0, 0, 0, 0, 0.05
        ]

        self.odom_pub.publish(odom_msg)

        # -----------------------------
        # TF Transform
        # -----------------------------
        t = TransformStamped()
        t.header.stamp = current_time.to_msg()
        t.header.frame_id = "odom"
        t.child_frame_id = "base_link"

        t.transform.translation.x = x
        t.transform.translation.y = y
        t.transform.translation.z = 0.0

        t.transform.rotation.x = q[0]
        t.transform.rotation.y = q[1]
        t.transform.rotation.z = q[2]
        t.transform.rotation.w = q[3]

        self.tf_broadcaster.sendTransform(t)


def main(args=None):
    rclpy.init(args=args)
    node = RobotBase()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
