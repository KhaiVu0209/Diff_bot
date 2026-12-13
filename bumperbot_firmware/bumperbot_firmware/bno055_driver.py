#!/usr/bin/env python3
import time
import smbus
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu

# Địa chỉ I2C mặc định của BNO055 (đổi thành 0x29 nếu chân ADR nối mức cao)
DEVICE_ADDRESS = 0x28

# Thanh ghi cấu hình BNO055
PAGE_ID        = 0x07
OPR_MODE       = 0x3D
PWR_MODE       = 0x3E
SYS_TRIGGER    = 0x3F
UNIT_SEL       = 0x3B

# Chế độ hoạt động
CONFIG_MODE    = 0x00
NDOF_MODE      = 0x0C  # Chế độ kết hợp 9 trục (tính sẵn góc Quaternion)

# Thanh ghi dữ liệu (Little-Endian: LSB trước, MSB sau)
ACCEL_DATA_X_LSB = 0x08
GYRO_DATA_X_LSB  = 0x14
QUAT_DATA_W_LSB  = 0x20


class BNO055_Driver(Node):

    def __init__(self):
        super().__init__("bno055_driver")
        
        self.is_connected_ = False
        self.bus_ = None
        self.init_i2c()

        self.imu_pub_ = self.create_publisher(Imu, "/imu/out", qos_profile=qos_profile_sensor_data)
        self.imu_msg_ = Imu()
        self.imu_msg_.header.frame_id = "base_footprint"
        
        # Thêm covariance nhỏ để robot_localization (EKF) chấp nhận dữ liệu
        self.imu_msg_.orientation_covariance[0] = 0.01
        self.imu_msg_.orientation_covariance[4] = 0.01
        self.imu_msg_.orientation_covariance[8] = 0.01
        self.imu_msg_.angular_velocity_covariance[0] = 0.01
        self.imu_msg_.angular_velocity_covariance[4] = 0.01
        self.imu_msg_.angular_velocity_covariance[8] = 0.01
        self.imu_msg_.linear_acceleration_covariance[0] = 0.01
        self.imu_msg_.linear_acceleration_covariance[4] = 0.01
        self.imu_msg_.linear_acceleration_covariance[8] = 0.01

        self.frequency_ = 0.01  # 100Hz
        self.timer_ = self.create_timer(self.frequency_, self.timerCallback)

    def init_i2c(self):
        try:
            self.bus_ = smbus.SMBus(1)
            # Chuyển về trang thanh ghi 0 và chế độ CONFIG
            self.bus_.write_byte_data(DEVICE_ADDRESS, PAGE_ID, 0x00)
            self.bus_.write_byte_data(DEVICE_ADDRESS, OPR_MODE, CONFIG_MODE)
            time.sleep(0.025)

            # Chế độ nguồn Normal
            self.bus_.write_byte_data(DEVICE_ADDRESS, PWR_MODE, 0x00)
            time.sleep(0.01)

            # Đặt đơn vị chuẩn ROS: m/s^2, rad/s, độ C (bit 1 = 1 -> rad/s)
            self.bus_.write_byte_data(DEVICE_ADDRESS, UNIT_SEL, 0x02)
            time.sleep(0.01)

            # Chuyển sang chế độ NDOF (tính toán góc định hướng 3D)
            self.bus_.write_byte_data(DEVICE_ADDRESS, OPR_MODE, NDOF_MODE)
            time.sleep(0.02)

            self.is_connected_ = True
            self.get_logger().info("Kết nối BNO055 thành công!")
        except OSError:
            self.is_connected_ = False

    def read_signed_16(self, addr):
        # BNO055 dùng Little-Endian: địa chỉ thấp là LSB, địa chỉ cao là MSB
        data = self.bus_.read_i2c_block_data(DEVICE_ADDRESS, addr, 2)
        value = (data[1] << 8) | data[0]
        if value >= 32768:
            value -= 65536
        return value

    def timerCallback(self):
        try:
            if not self.is_connected_:
                self.init_i2c()
                return

            # 1. Đọc Quaternion (W, X, Y, Z) -> hệ số chia 2^14 = 16384.0
            qw = self.read_signed_16(QUAT_DATA_W_LSB) / 16384.0
            qx = self.read_signed_16(QUAT_DATA_W_LSB + 2) / 16384.0
            qy = self.read_signed_16(QUAT_DATA_W_LSB + 4) / 16384.0
            qz = self.read_signed_16(QUAT_DATA_W_LSB + 6) / 16384.0

            # 2. Đọc gia tốc (m/s^2) -> hệ số chia 100.0
            ax = self.read_signed_16(ACCEL_DATA_X_LSB) / 100.0
            ay = self.read_signed_16(ACCEL_DATA_X_LSB + 2) / 100.0
            az = self.read_signed_16(ACCEL_DATA_X_LSB + 4) / 100.0

            # 3. Đọc vận tốc góc (rad/s) -> hệ số chia 900.0
            gx = self.read_signed_16(GYRO_DATA_X_LSB) / 900.0
            gy = self.read_signed_16(GYRO_DATA_X_LSB + 2) / 900.0
            gz = self.read_signed_16(GYRO_DATA_X_LSB + 4) / 900.0

            # Gán vào bản tin ROS 2 Imu
            self.imu_msg_.orientation.w = qw
            self.imu_msg_.orientation.x = qx
            self.imu_msg_.orientation.y = qy
            self.imu_msg_.orientation.z = qz

            self.imu_msg_.linear_acceleration.x = ax
            self.imu_msg_.linear_acceleration.y = ay
            self.imu_msg_.linear_acceleration.z = az

            self.imu_msg_.angular_velocity.x = gx
            self.imu_msg_.angular_velocity.y = gy
            self.imu_msg_.angular_velocity.z = gz

            self.imu_msg_.header.stamp = self.get_clock().now().to_msg()
            self.imu_pub_.publish(self.imu_msg_)

        except OSError:
            self.is_connected_ = False
            self.get_logger().warn("Mất kết nối I2C với BNO055, đang thử kết nối lại...", throttle_duration_sec=2.0)


def main():
    rclpy.init()
    bno055_driver = BNO055_Driver()
    rclpy.spin(bno055_driver)
    bno055_driver.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
