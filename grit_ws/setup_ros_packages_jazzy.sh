#!/bin/bash
# grit_ws の外部 ROS パッケージを取得してビルドする (ROS 2 Jazzy 用)。Humble の機体は setup_ros_packages.sh を使う。
#   bash ~/ekagaku_gritcat/grit_ws/setup_ros_packages_jazzy.sh [--with-lidar] [--reset-bno055]
# 中身は setup_ros_packages.sh と同じ (固定するコミット・udev ルール・ビルドするパッケージを 1 か所で管理するため)。
# 読み込む ROS の環境だけを Jazzy にして呼び出す。
# 注意: LiDAR のドライバ ydlidar_ros2_driver は humble ブランチのコミットに固定している。Jazzy でのビルドは未確認
GRITCAT_ROS_DISTRO=jazzy exec bash "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/setup_ros_packages.sh" "$@"
