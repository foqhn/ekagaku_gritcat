"""
GritCat 用 YDLIDAR (2D LiDAR) 起動ファイル

公式ドライバ ydlidar_ros2_driver (https://github.com/YDLIDAR/ydlidar_ros2_driver の humble ブランチ) のノードを、
GritCat の設定 (このパッケージの config/ydlidar_x4_pro.yaml) と namespace 付きで起動する。
ドライバ側のファイルは一切書き換えずに使う。

使い方:
  ros2 launch gritcat_utils ydlidar.launch.py namespace:=robot03
  → スキャンは /robot03/scan (sensor_msgs/LaserScan、frame_id = laser_frame)
  シリアルポートの既定は /dev/ydlidar (udev ルール grit_ws/udev/99-gritcat-serial.rules が付ける固定の名前)。
  変えるとき: port:=/dev/ttyUSB1
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    default_params = os.path.join(
        get_package_share_directory('gritcat_utils'), 'config', 'ydlidar_x4_pro.yaml')

    return LaunchDescription([
        DeclareLaunchArgument(
            'namespace', default_value='',
            description='ノードの namespace (GritCat ではロボットID)'),
        DeclareLaunchArgument(
            'params_file', default_value=default_params,
            description='ydlidar_ros2_driver ノードのパラメータファイル'),
        DeclareLaunchArgument(
            'port', default_value='/dev/ydlidar',
            description='LiDAR のシリアルポート'),
        Node(
            package='ydlidar_ros2_driver',
            executable='ydlidar_ros2_driver_node',
            name='ydlidar_ros2_driver_node',
            namespace=LaunchConfiguration('namespace'),
            parameters=[LaunchConfiguration('params_file'), {'port': LaunchConfiguration('port')}],
            output='screen',
        ),
    ])
