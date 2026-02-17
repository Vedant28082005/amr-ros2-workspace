import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu
from nav_msgs.msg import Path
from geometry_msgs.msg import PoseStamped
from smbus2 import SMBus
import math
import time

# ================= MPU6050 REGISTERS =================
MPU_ADDR = 0x68
PWR_MGMT_1 = 0x6B
ACCEL_XOUT_H = 0x3B
GYRO_XOUT_H = 0x43

bus = SMBus(1)

# ================= LOW LEVEL READ =================
def read_word(reg):
    high = bus.read_byte_data(MPU_ADDR, reg)
    low = bus.read_byte_data(MPU_ADDR, reg + 1)
    value = (high << 8) | low
    if value >= 0x8000:
        value = -((65535 - value) + 1)
    return value

# ================= ORIENTATION UTILS =================
def euler_to_quaternion(roll, pitch, yaw):
    qx = math.sin(roll/2) * math.cos(pitch/2) * math.cos(yaw/2) - \
         math.cos(roll/2) * math.sin(pitch/2) * math.sin(yaw/2)

    qy = math.cos(roll/2) * math.sin(pitch/2) * math.cos(yaw/2) + \
         math.sin(roll/2) * math.cos(pitch/2) * math.sin(yaw/2)

    qz = math.cos(roll/2) * math.cos(pitch/2) * math.sin(yaw/2) - \
         math.sin(roll/2) * math.sin(pitch/2) * math.cos(yaw/2)

    qw = math.cos(roll/2) * math.cos(pitch/2) * math.cos(yaw/2) + \
         math.sin(roll/2) * math.sin(pitch/2) * math.sin(yaw/2)

    return qx, qy, qz, qw

# ================= ROS2 NODE =================
class IMUTrailNode(Node):
    def __init__(self):
        super().__init__('imu_trail_node')

        self.imu_pub = self.create_publisher(Imu, '/imu/data', 10)
        self.path_pub = self.create_publisher(Path, '/imu_path', 10)

        self.timer = self.create_timer(0.05, self.update)  # 20 Hz

        # Wake up MPU6050
        bus.write_byte_data(MPU_ADDR, PWR_MGMT_1, 0)

        # Path message
        self.path = Path()
        self.path.header.frame_id = 'map'

        # Position & velocity (demo only)
        self.x = 0.0
        self.y = 0.0
        self.vx = 0.0
        self.vy = 0.0

        # Orientation (radians)
        self.roll = 0.0
        self.pitch = 0.0
        self.yaw = 0.0

        self.last_time = time.time()

    def update(self):
        now = time.time()
        dt = now - self.last_time
        self.last_time = now

        # ===== ACCEL (m/s^2) =====
        ax = read_word(ACCEL_XOUT_H) / 16384.0 * 9.81
        ay = read_word(ACCEL_XOUT_H + 2) / 16384.0 * 9.81
        az = read_word(ACCEL_XOUT_H + 4) / 16384.0 * 9.81

        # ===== GYRO (rad/s) =====
        gx = read_word(GYRO_XOUT_H) / 131.0 * math.pi / 180.0
        gy = read_word(GYRO_XOUT_H + 2) / 131.0 * math.pi / 180.0
        gz = read_word(GYRO_XOUT_H + 4) / 131.0 * math.pi / 180.0

        # ===== ORIENTATION INTEGRATION =====
        self.roll  += gx * dt
        self.pitch += gy * dt
        self.yaw   += gz * dt

        qx, qy, qz, qw = euler_to_quaternion(
            self.roll, self.pitch, self.yaw
        )

        # ===== IMU MESSAGE =====
        imu = Imu()
        imu.header.stamp = self.get_clock().now().to_msg()
        imu.header.frame_id = 'imu_link'

        imu.linear_acceleration.x = ax
        imu.linear_acceleration.y = ay
        imu.linear_acceleration.z = az

        imu.angular_velocity.x = gx
        imu.angular_velocity.y = gy
        imu.angular_velocity.z = gz

        imu.orientation.x = qx
        imu.orientation.y = qy
        imu.orientation.z = qz
        imu.orientation.w = qw

        self.imu_pub.publish(imu)

        # ===== SIMPLE TRAIL (DEMO) =====
        self.vx += ax * dt
        self.vy += ay * dt
        self.x += self.vx * dt
        self.y += self.vy * dt

        pose = PoseStamped()
        pose.header.stamp = imu.header.stamp
        pose.header.frame_id = 'map'
        pose.pose.position.x = self.x
        pose.pose.position.y = self.y
        pose.pose.orientation.w = 1.0

        self.path.header.stamp = pose.header.stamp
        self.path.poses.append(pose)
        self.path_pub.publish(self.path)

# ================= MAIN =================
def main():
    rclpy.init()
    node = IMUTrailNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
