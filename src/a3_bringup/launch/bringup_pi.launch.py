"""Bringup phần chạy TRÊN Pi (robot A3 thật): chỉ driver bánh xe + lidar.

Pi yếu nên chỉ giữ những node bắt buộc phải nằm cạnh phần cứng USB:
  - kinematic.py + serial_bridge_node.py (a3_driver): /cmd_vel -> ESP32 qua USB,
    ESP32 -> /wheel_rpm (RPM đo từ encoder).
  - lidar.launch.py (a3_bringup): YDLidar X3 -> /scan đã lọc tia lỗi / quá gần.

Phần còn lại (robot_state_publisher, odom/EKF, rf2o) chạy trên PC bằng
bringup_pc.launch.py. Hai máy cùng mạng LAN, cùng ROS_DOMAIN_ID.

    ros2 launch a3_bringup bringup_pi.launch.py                    # trên Pi
    ros2 launch a3_bringup bringup_pi.launch.py esp32_port:=/dev/ttyACM0 lidar_port:=/dev/ttyUSB0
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
    esp32_port = LaunchConfiguration('esp32_port')
    lidar_port = LaunchConfiguration('lidar_port')
    lidar_frame_id = LaunchConfiguration('lidar_frame_id')

    # Chỉ để kinematic.py đọc kích thước bánh (không chạy robot_state_publisher
    # trên Pi) - phải cùng file xacro với bringup_pc.launch.py.
    robot_description = ParameterValue(Command(['xacro ', model]), value_type=str)

    model_arg = DeclareLaunchArgument(
        'model',
        default_value=PathJoinSubstitution([description_pkg, 'urdf', 'a3.urdf.xacro']),
        description='Đường dẫn file xacro của robot (để lấy kích thước bánh)')
    esp32_port_arg = DeclareLaunchArgument(
        'esp32_port', default_value='/dev/ttyACM0',
        description='Cổng USB nối ESP32')
    lidar_port_arg = DeclareLaunchArgument(
        'lidar_port', default_value='/dev/ttyUSB0',
        description='Cổng USB nối YDLidar X3')
    lidar_frame_id_arg = DeclareLaunchArgument(
        'lidar_frame_id', default_value='laser_link',
        description='Frame TF của lidar, khớp a3_description/urdf/lidar.xacro')

    # cmd_vel -> động học vi sai -> /wheel_rpm_cmd (setpoint 2 bánh, đã bù vùng chết
    # motor). Kích thước bánh đọc từ URDF. Chạy trên Pi để nếu mất WiFi thì
    # cmd_vel timeout (0.5s) vẫn dừng xe ngay tại chỗ.
    kinematic_node = Node(
        package='a3_driver',
        executable='kinematic.py',
        name='kinematic_node',
        output='screen',
        parameters=[{
            'robot_description': robot_description,
            # PWM nhỏ nhất để bánh bắt đầu quay / RPM bánh ở PWM 255 - chỉnh theo thực tế
            'pwm_start': 140,
            'motor_rpm_max': 400.0,
        }],
    )
    # /wheel_rpm_cmd -> lệnh text "V,<l>,<r>" xuống ESP32 (firmware diff_tune_PID),
    # đọc RPM đo về /wheel_rpm, tất cả qua 1 cổng USB
    # (xem a3_driver/scripts/serial_bridge_node.py).
    serial_bridge_node = Node(
        package='a3_driver',
        executable='serial_bridge_node.py',
        name='serial_bridge_node',
        output='screen',
        parameters=[{
            'serial_port': esp32_port,
            # Không dùng PID: ESP32 quy RPM -> PWM tuyến tính (RPM/450*255).
            # Muốn bật PID: 'use_pid': True + thêm 'kp'/'ki'/'kd' đã tune.
            'use_pid': False,
        }],
    )

    # YDLidar X3 -> /scan đã lọc tia lỗi / quá gần (xem lidar.launch.py)
    lidar = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(bringup_pkg, 'launch', 'lidar.launch.py')
        ),
        launch_arguments={
            'serial_port': lidar_port,
            'frame_id': lidar_frame_id,
        }.items(),
    )

    return LaunchDescription([
        model_arg,
        esp32_port_arg,
        lidar_port_arg,
        lidar_frame_id_arg,

        kinematic_node,
        serial_bridge_node,
        lidar,
    ])
