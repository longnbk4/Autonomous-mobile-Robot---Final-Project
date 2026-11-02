import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    serial_port = LaunchConfiguration('serial_port')
    frame_id = LaunchConfiguration('frame_id')

    config_dir = os.path.join(get_package_share_directory('a3_bringup'), 'config')
    lidar_config = os.path.join(config_dir, 'ydlidar_x3.yaml')
    filter_config = os.path.join(config_dir, 'lidar_filter.yaml')

    return LaunchDescription([
        DeclareLaunchArgument(
            'serial_port', default_value='/dev/ttyUSB0',
            description='Cổng serial của YDLidar X3 (hoặc udev symlink /dev/ydlidar, xem '
                        'a3_sdk/ydlidar_ros2_driver/startup/initenv.sh)'),
        DeclareLaunchArgument(
            'frame_id', default_value='laser_link',
            description='Frame TF của lidar, khớp với laser_link trong a3_description/urdf/lidar.xacro'),

        # YDLidar X3 (ydlidar_ros2_driver trong src/a3_sdk): publish dữ liệu thô
        # ra /scan_raw (không publish thẳng /scan) vì còn phải đi qua bộ lọc
        # khoảng cách bên dưới trước khi tới slam_toolbox / nav2.
        Node(
            package='ydlidar_ros2_driver',
            executable='ydlidar_ros2_driver_node',
            name='ydlidar_ros2_driver_node',
            output='screen',
            emulate_tty=True,
            parameters=[lidar_config, {
                'port': serial_port,
                'frame_id': frame_id,
            }],
            remappings=[('scan', 'scan_raw')],
            # driver thoát khi không mở được cổng (chưa cắm lidar) -> respawn
            # để tự chạy lại khi cắm vào thay vì im lặng chết hẳn.
            respawn=True,
            respawn_delay=2.0,
        ),

        # Lọc bỏ tia lỗi / quá gần (xem config/lidar_filter.yaml) rồi republish ra
        # /scan như bình thường, để các node khác (slam_toolbox, nav2...)
        # không cần biết gì về bước lọc này.
        Node(
            package='laser_filters',
            executable='scan_to_scan_filter_chain',
            name='scan_to_scan_filter_chain',
            output='screen',
            parameters=[filter_config],
            remappings=[('scan', 'scan_raw'), ('scan_filtered', 'scan')],
        ),
    ])
