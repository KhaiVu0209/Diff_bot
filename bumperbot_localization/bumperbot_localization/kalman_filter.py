#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu


class KalmanFilter(Node):

    def __init__(self):
        super().__init__("kalman_filter")
        self.odom_sub_ = self.create_subscription(Odometry, "bumperbot_controller/odom_noisy", self.odomCallback, 10) # Sub toi topic odom_noisy
        self.imu_sub_ = self.create_subscription(Imu, "imu/out", self.imuCallback, 10) # Sub toi topic imu/out 
        self.odom_pub_ = self.create_publisher(Odometry, "bumperbot_controller/odom_kalman", 10) # Pub ra topic odom_kalman
        
        # Trạng thái của bộ lọc phân phối Gaussian
        self.mean_ = 0.0 # giá trị ước lượng hiện tại vận tốc góc
        self.variance_ = 1000.0 # phương sai rất lớn, ban đầu robot hoàn toàn không chắc chắn về trạng thái của mình

        # Mô hình độ bất định
        self.motion_variance_ = 4.0 # nhiễu của mô hình odom
        self.measurement_variance_ = 0.5 # nhiễu của mô hình imu 

        # Store the messages - only for the orientation (bien luu tru )
        self.imu_angular_z_ = 0.0 # lưu giá trị đo IMU mới nhất

        self.is_first_odom_ = True # đánh dấu message odom đầu tiên
        self.last_angular_z_ = 0.0 # giá trị angular.z của odom ở lần trước
        self.motion_ = 0.0 # lượng thay đổi (delta) giữa hai lần odom liên tiếp

        # Publish the filtered odometry message
        self.kalman_odom_ = Odometry()

    # Main loop function 
    def odomCallback(self, odom):
        self.kalman_odom_ = odom # Lưu message vào kalman_odom_ để giữ nguyên như position, pose

        # Lần đầu tiên
        if self.is_first_odom_:
            self.last_angular_z_ = odom.twist.twist.angular.z # lưu giá trị angular.z của odom đầu tiên
            self.is_first_odom_ = False 
            self.mean_ = odom.twist.twist.angular.z # lưu giá trị do duoc rồi return chưa lọc
            return

        
        self.motion_ = odom.twist.twist.angular.z - self.last_angular_z_ # Tính motion_ = angular.z hiện tại - angular.z lần trước (dộ biến thiên vận tốc góc đóng vai trò chuyển động) 

        # buoc 1: Dự đoán trạng thái tiếp theo dựa trên mô hình động học state prediction
        self.statePrediction() 
        # buoc 2: Cập nhật trạng thái dựa trên đo lường từ IMU measurement update
        self.measurementUpdate()

        # Cập nhật last_angular_z_ cho vòng sau
        self.last_angular_z_ = odom.twist.twist.angular.z

        # Update and publish the filtered odom message
        self.kalman_odom_.twist.twist.angular.z = self.mean_
        self.odom_pub_.publish(self.kalman_odom_)


    # lưu angular_velocity.z từ IMU vào imu_angular_z được dùng làm phép đo trong bước cập nhật
    def imuCallback(self, imu):
        # Store the measurement update
        self.imu_angular_z_ = imu.angular_velocity.z

    # Buoc 1: Dự đoán trạng thái tiếp theo dựa trên mô hình động học state prediction
    def statePrediction(self):
        self.mean_ = self.mean_ + self.motion_
        self.variance_ = self.variance_ + self.motion_variance_

    # Buoc 2: Cập nhật trạng thái dựa trên đo lường từ IMU measurement update 
    def measurementUpdate(self):
        self.mean_ = (self.measurement_variance_ * self.mean_ + self.variance_ * self.imu_angular_z_) \
                   / (self.variance_ + self.measurement_variance_)
                     
        self.variance_ = (self.variance_ * self.measurement_variance_) \
                       / (self.variance_ + self.measurement_variance_)





def main():
    rclpy.init()

    kalman_filter = KalmanFilter()
    rclpy.spin(kalman_filter)
    
    kalman_filter.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()