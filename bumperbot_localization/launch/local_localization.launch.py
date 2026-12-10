from launch import LaunchDescription
from ament_index_python.packages import get_package_share_directory
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch.conditions import UnlessCondition, IfCondition
import os

# Khởi chạy toàn bộ hệ thống EKF 
def generate_launch_description():

    use_python_arg = DeclareLaunchArgument(
        "use_python",
        default_value="False",
    )

    use_python = LaunchConfiguration("use_python")

    # Publish một phép biến đổi cố định trong cây TF
    static_transform_publisher = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        arguments=["--x", "0", "--y", "0","--z", "0.103",   # z = 0.103 là khoảng cách từ base_footprint_ekf đến imu_link_ekf
                   "--qx", "1", "--qy", "0", "--qz", "0", "--qw", "0", # quaternion (1, 0, 0, 0) là phép xoay 180° quanh trục x IMU được gắn úp ngược so với robot
                   "--frame-id", "base_footprint_ekf", # Cha của khung imu_link_ekf là base_footprint_ekf
                   "--child-frame-id", "imu_link_ekf"], # Con của khung imu_link_ekf là base_footprint_ekf
    )

    # Node ekf_node của gói robot_localization
    robot_localization = Node(
        package="robot_localization",
        executable="ekf_node",
        name="ekf_filter_node",
        output="screen",
        parameters=[os.path.join(get_package_share_directory("bumperbot_localization"), "config", "ekf.yaml")],
    )

    # Node imu_republisher 
    imu_republisher_py = Node(
        package="bumperbot_localization",
        executable="imu_republisher.py", # nhận imu/out, đổi frame_id, publish ra imu_ekf
        condition=IfCondition(use_python),
    )
    
    imu_republisher_cpp = Node(
        package="bumperbot_localization",
        executable="imu_republisher",
        condition=UnlessCondition(use_python),
    )

    return LaunchDescription([
        use_python_arg,
        static_transform_publisher,
        robot_localization,
        imu_republisher_py,
        imu_republisher_cpp,   
    ])