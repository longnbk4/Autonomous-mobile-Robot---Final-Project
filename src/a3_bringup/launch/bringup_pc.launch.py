"""Bringup phần chạy TRÊN PC cho robot A3 thật - mọi thứ không cần phần cứng USB.

Chạy song song với bringup_pi.launch.py trên Pi (driver bánh xe + lidar). Hai máy
cùng mạng LAN, cùng ROS_DOMAIN_ID; PC nhận /scan, /cmd_vel từ mạng.
  - robot_state_publisher (+ joint_state_publisher mặc định) từ URDF a3_description,
    để có đủ cây TF base_footprint -> base_link -> laser_link/...
  - odom.launch.py (a3_bringup): wheel_odom_node.py (/cmd_vel -> /wheel/odom) +
    rf2o_laser_odometry (/scan -> /odom_rf2o) + ekf_node -> /odom + TF
    odom -> base_footprint.

SLAM / Nav2 / web (atlas_slam, a3_web) cũng chạy trên PC, bật riêng như cũ.

    ros2 launch a3_bringup bringup_pc.launch.py                    # trên PC
    ros2 launch a3_bringup bringup_pc.launch.py odom_source:=rf2o_only
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    description_pkg = FindPackageShare('a3_description')
    bringup_pkg = get_package_share_directory('a3_bringup')

    model = LaunchConfiguration('model')
    odom_source = LaunchConfiguration('odom_source')

    robot_description = ParameterValue(Command(['xacro ', model]), value_type=str)

    model_arg = DeclareLaunchArgument(
        'model',
        default_value=PathJoinSubstitution([description_pkg, 'urdf', 'a3.urdf.xacro']),
        description='Đường dẫn file xacro của robot')
    odom_source_arg = DeclareLaunchArgument(
        'odom_source', default_value='both',
        choices=['wheel_only', 'rf2o_only', 'both'],
        description='Nguồn odometry cho EKF (xem odom.launch.py)')

    # Cây TF tĩnh của robot (base_footprint -> base_link -> laser_link/...)
    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_description}],
    )
    # Chưa có encoder publish /joint_states thật, dùng joint_state_publisher
    # mặc định (giá trị 0) để cây TF không thiếu link nào.
    joint_state_publisher_node = Node(
        package='joint_state_publisher',
        executable='joint_state_publisher',
        name='joint_state_publisher',
    )

    # /odom + TF odom -> base_footprint (xem odom.launch.py)
    odom = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(bringup_pkg, 'launch', 'odom.launch.py')
        ),
        launch_arguments={'source': odom_source}.items(),
    )

    return LaunchDescription([
        model_arg,
        odom_source_arg,

        robot_state_publisher_node,
        joint_state_publisher_node,
        odom,
    ])
