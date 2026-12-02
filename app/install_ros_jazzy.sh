#!/bin/bash
# ROS 2 Jazzy (Ubuntu 24.04) をインストールする。Humble (Ubuntu 22.04) の機体は install_ros.sh を使う。
#   bash ~/ekagaku_gritcat/app/install_ros_jazzy.sh
# ~/.bashrc に ROS 2 と grit_ws の環境を読み込む 2 行を追加する (すでにあれば追加しない)
set -euo pipefail

if [ "$(. /etc/os-release && echo "${VERSION_CODENAME:-}")" != "noble" ]; then
    echo "ROS 2 Jazzy は Ubuntu 24.04 (noble) 用です。この OS では使えません: $(. /etc/os-release && echo "$PRETTY_NAME")" >&2
    exit 1
fi

sudo apt update
sudo apt install -y software-properties-common curl
sudo add-apt-repository -y universe
ROS_APT_SOURCE_VERSION=$(curl -s https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest | grep -F "tag_name" | awk -F\" '{print $4}')
curl -L -o /tmp/ros2-apt-source.deb "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ROS_APT_SOURCE_VERSION}/ros2-apt-source_${ROS_APT_SOURCE_VERSION}.noble_all.deb"
sudo dpkg -i /tmp/ros2-apt-source.deb
sudo apt update
sudo apt upgrade -y
sudo apt install -y ros-jazzy-ros-base ros-dev-tools

add_line() { grep -qxF "$1" ~/.bashrc || echo "$1" >> ~/.bashrc; }
add_line "source /opt/ros/jazzy/setup.bash"
add_line "source ~/ekagaku_gritcat/grit_ws/install/setup.bash"

echo "ROS 2 Jazzy をインストールしました。次は install_ros_packages_jazzy.sh を実行してください。"
