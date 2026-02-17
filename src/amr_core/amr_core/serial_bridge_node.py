import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
import serial
import math

class SerialBridge(Node):
    def __init__(self):
        super().__init__('serial_bridge_node')
        
        # Geometry
        self.cpr = 580.0
        self.wheel_diameter = 0.0665
        self.wheel_base = 0.1795
        self.dist_per_tick = (math.pi * self.wheel_diameter) / self.cpr

        # Serial Connection to ESP32 (Adjust /dev/ttyUSB0 if needed)
        try:
            self.ser = serial.Serial('/dev/ttyUSB0', 115200, timeout=0.1)
            self.get_logger().info("Connected to ESP32 over Serial!")
        except Exception as e:
            self.get_logger().error(f"Failed to connect to ESP32: {e}")
            
        self.sub_cmd = self.create_subscription(Twist, 'cmd_vel', self.cmd_cb, 10)
        self.pub_odom = self.create_publisher(Odometry, 'wheel/odometry', 10)
        self.pub_imu = self.create_publisher(Imu, 'imu/data', 10)
        
        self.last_l_ticks = 0
        self.last_r_ticks = 0
        self.last_time = self.get_clock().now()
        
        self.create_timer(0.02, self.read_serial_data) # 50Hz polling

    def cmd_cb(self, msg):
        v = msg.linear.x
        w = msg.angular.z
        l_speed = v - (w * self.wheel_base / 2.0)
        r_speed = v + (w * self.wheel_base / 2.0)
        
        # Scale physical speeds to -1.0 to 1.0 PWM ratio (Assume max speed is 0.5 m/s)
        l_pwm = max(-1.0, min(1.0, l_speed / 0.5))
        r_pwm = max(-1.0, min(1.0, r_speed / 0.5))
        
        # Send to ESP32
        if self.ser.is_open:
            self.ser.write(f"{l_pwm},{r_pwm}\n".encode('utf-8'))

    def read_serial_data(self):
        if not self.ser.is_open or self.ser.in_waiting == 0:
            return
            
        try:
            line = self.ser.readline().decode('utf-8').strip()
            data = line.split(',')
            if len(data) == 7:
                curr_l_ticks, curr_r_ticks = int(data[0]), int(data[1])
                qw, qx, qy, qz = float(data[2]), float(data[3]), float(data[4]), float(data[5])
                gyro_z = float(data[6])

                current_time = self.get_clock().now()
                dt = (current_time.nanoseconds - self.last_time.nanoseconds) / 1e9
                self.last_time = current_time

                if dt > 0:
                    # 1. Odometry (X Velocity only, let EKF handle the rest)
                    d_left = (curr_l_ticks - self.last_l_ticks) * self.dist_per_tick
                    d_right = (curr_r_ticks - self.last_r_ticks) * self.dist_per_tick
                    self.last_l_ticks, self.last_r_ticks = curr_l_ticks, curr_r_ticks
                    
                    v_x = ((d_left + d_right) / 2.0) / dt
                    
                    odom = Odometry()
                    odom.header.stamp = current_time.to_msg()
                    odom.header.frame_id = 'odom'
                    odom.child_frame_id = 'base_link'
                    odom.twist.twist.linear.x = v_x
                    odom.twist.covariance[0] = 0.01
                    self.pub_odom.publish(odom)

                    # 2. IMU
                    imu = Imu()
                    imu.header.stamp = current_time.to_msg()
                    imu.header.frame_id = 'base_link'
                    imu.orientation.w, imu.orientation.x = qw, qx
                    imu.orientation.y, imu.orientation.z = qy, qz
                    imu.angular_velocity.z = gyro_z
                    imu.orientation_covariance[8] = 0.01 
                    imu.angular_velocity_covariance[8] = 0.01
                    self.pub_imu.publish(imu)

        except Exception as e:
            pass # Ignore malformed serial lines

def main(args=None):
    rclpy.init(args=args)
    node = SerialBridge()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__': main()
