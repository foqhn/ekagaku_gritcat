#!/bin/bash
# ロボットのプログラムが使うパッケージを入れる (ROS 2 Jazzy / Ubuntu 24.04 用)。Humble の機体は install_ros_packages-.sh を使う。
#   bash ~/ekagaku_gritcat/app/install_ros_packages_jazzy.sh
# - apt: Humble 版と同じもの (libtiff5 は 24.04 で libtiff6 に変わった)。IMU のドライバが使う smbus・serial も入れる
# - pip: Ubuntu 24.04 はそのままでは pip install を断る (externally-managed-environment) ので、
#   --user --break-system-packages でユーザーの領域 (~/.local) に入れる。Humble で入っていた場所と同じ。
#   venv にしないのは、ROS のノード (GPS の gpsd_client_node が gpsd-py3 を使う) がシステムの Python で動くため
set -euo pipefail

if [ "$(id -u)" -eq 0 ]; then
    echo "このスクリプトは sudo を付けずに (ロボットのユーザーで) 実行してください。必要な所だけ内部で sudo を使います。" >&2
    exit 1
fi

sudo apt install -y python3-dev python3-pip libfreetype6-dev libjpeg-dev build-essential libopenjp2-7 libtiff6
sudo apt install -y liblgpio-dev i2c-tools gpsd gpsd-clients wireless-tools python3-smbus python3-serial
sudo apt install -y ros-jazzy-cv-bridge ros-jazzy-camera-ros ros-jazzy-example-interfaces

# requirements.txt は numpy<2 を指定している (ROS の cv_bridge は Ubuntu の numpy 1.26 に合わせて作られているため)
python3 -m pip install --user --break-system-packages -r "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/requirements.txt"

echo "パッケージを入れました。次は grit_ws/setup_ros_packages_jazzy.sh を実行してください。"
