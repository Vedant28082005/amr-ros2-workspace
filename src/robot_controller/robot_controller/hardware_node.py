import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from gpiozero import PWMOutputDevice, DigitalOutputDevice, RotaryEncoder
import math

# BNO055 Libraries
import board
import busio
import adafruit_bno055

class RobotHardware(Node):
    def __init__(self):
        super().__init__('robot_hardware_node')
        
        # --- CONFIGURATION ---
        self.cpr = 580.0             
        self.wheel_diameter = 0.0665  
        self.wheel_base = 0.1795      
        self.dist_per_tick = (math.pi * self.wheel_diameter) / self.cpr
        
        # --- BNO055 SETUP (From your code) ---
        try:
            i2c = busio.I2C(board.SCL, board.SDA)
            self.sensor = adafruit_bno055.BNO055_I2C(i2c)
            self.sensor.mode = adafruit_bno055.IMUPLUS_MODE # Ignore magnets
            self.get_logger().info("BNO055 Connected successfully in IMUPLUS Mode!")
        except Exception as e:
            self.get_logger().error(f"Failed to connect BNO055: {e}")
            
        # --- MOTORS & ENCODERS ---
        self.l_pwm = PWMOutputDevice(13); self.l_in1 = DigitalOutputDevice(5); self.l_in2 = DigitalOutputDevice(6)
        self.r_pwm = PWMOutputDevice(18); self.r_in1 = DigitalOutputDevice(23); self.r_in2 = DigitalOutputDevice(24)
        self.l_encoder = RotaryEncoder(17, 27, max_steps=0)
        self.r_encoder = RotaryEncoder(22, 10, max_steps=0)

        # --- STATE ---
        self.last_l_steps = 0
        self.last_r_steps = 0
        self.last_time = self.get_clock().now()

        # --- ROS SETUP ---
        self.sub = self.create_subscription(Twist, 'cmd_vel', self.cmd_vel_cb, 10)
        
        # We publish to new topics so the EKF can consume them
        self.pub_odom = self.create_publisher(Odometry, 'wheel/odometry', 10)
        self.pub_imu = self.create_publisher(Imu, 'imu/data', 10)
        
        self.create_timer(0.02, self.publish_sensor_data) # 50Hz
        self.get_logger().info("!!! HARDWARE ACTIVE: DUMB REPORTER (EKF READY) !!!")

    def cmd_vel_cb(self, msg):
        v = msg.linear.x; w = msg.angular.z
        l_speed = v - (w * self.wheel_base / 2.0)
        r_speed = v + (w * self.wheel_base / 2.0)
        self.set_motor(self.l_pwm, self.l_in1, self.l_in2, l_speed / 0.5)
        self.set_motor(self.r_pwm, self.r_in1, self.r_in2, r_speed / 0.5)

    def set_motor(self, pwm, in1, in2, speed):
        duty = max(0.0, min(abs(speed), 1.0))
        pwm.value = duty
        if speed > 0: in1.on(); in2.off()
        elif speed < 0: in1.off(); in2.on()
        else: in1.off(); in2.off()

    def publish_sensor_data(self):
        current_time = self.get_clock().now()
        dt = (current_time.nanoseconds - self.last_time.nanoseconds) / 1e9
        self.last_time = current_time

        if dt <= 0: return

        # 1. READ ENCODERS (Calculate Velocity ONLY)
        curr_l = -self.l_encoder.steps 
        curr_r = self.r_encoder.steps
        d_left = (curr_l - self.last_l_steps) * self.dist_per_tick
        d_right = (curr_r - self.last_r_steps) * self.dist_per_tick
        self.last_l_steps = curr_l
        self.last_r_steps = curr_r
        
        # Velocity = Distance / Time
        v_x = ((d_left + d_right) / 2.0) / dt

        # Publish Wheel Velocity
        odom = Odometry()
        odom.header.stamp = current_time.to_msg()
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_link'
        odom.twist.twist.linear.x = v_x
        odom.twist.covariance[0] = 0.01 # Tell EKF to trust linear speed
        self.pub_odom.publish(odom)

        # 2. READ BNO055 (Absolute Rotation & Angular Velocity)
        try:
            quat = self.sensor.quaternion
            gyro = self.sensor.gyro
        except Exception:
            return # Skip tick on I2C glitch

        if quat is None or gyro is None or quat[0] is None or gyro[0] is None:
            return

        # Publish IMU Data
        imu = Imu()
        imu.header.stamp = current_time.to_msg()
        imu.header.frame_id = 'base_link'

        # BNO055 Quat: (W, X, Y, Z). ROS Quat: (X, Y, Z, W)
        imu.orientation.x = quat[1]
        imu.orientation.y = quat[2]
        imu.orientation.z = quat[3]
        imu.orientation.w = quat[0]

        # BNO055 Gyro returns rad/s
        imu.angular_velocity.x = gyro[0]
        imu.angular_velocity.y = gyro[1]
        imu.angular_velocity.z = gyro[2]

        # Tell EKF to heavily trust our rotation and angular velocity
        imu.orientation_covariance[8] = 0.01 
        imu.angular_velocity_covariance[8] = 0.01
        self.pub_imu.publish(imu)

def main(args=None):
    rclpy.init(args=args)
    node = RobotHardware()
    try: rclpy.spin(node)
    except KeyboardInterrupt: pass
    finally: node.destroy_node(); rclpy.shutdown()

if __name__ == '__main__': main()