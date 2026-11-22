#!/bin/bash
# grit_ws の外部 ROS パッケージを取得してビルドする (新しいロボットのセットアップ時・更新時に実行)
#   bash ~/ekagaku_gritcat/grit_ws/setup_ros_packages.sh
#
# - bno055 (https://github.com/flynneva/bno055) は Git 管理外 (.gitignore 済み) なので、ここでクローンする。
#   動作確認済みのバージョンに固定し、リポジトリ側のファイルは一切書き換えない。
#   GritCat 用の起動ファイル・パラメータは gritcat_utils パッケージにある:
#     ros2 launch gritcat_utils bno055.launch.py namespace:=<ロボットID>
# - camera_ros (https://github.com/christianrauch/camera_ros) も Git 管理外 (.gitignore 済み) なので、ここでクローンする。
#   apt の ros-jazzy-camera-ros (0.7.0) は libcamera v0.7.2 と組み合わせると撮影開始直後に落ちるため、
#   同じ 0.7.0 に固定して patches/camera_ros_libcamera_0.7.2.patch を当て、自分でビルドしたものを使う
#   (grit_ws/install が /opt/ros/jazzy より優先される。パッケージ名は camera_ros のままなので main.py の変更は不要)。
# - その後 GritCat のパッケージ (bno055, gritcat_utils, gpsd_driver, gritcat_motor, camera_ros) をビルドする。
#
# オプション:
#   --reset-bno055      bno055 に手作業の変更があれば破棄して元に戻す
#                       (以前は bno055 の launch/params を直接書き換えていた。今は使わないので戻してよい)
#   --reset-camera-ros  camera_ros に修正以外の手作業の変更があれば破棄して、修正を当て直す
set -euo pipefail

WS="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
BNO055_REPO="https://github.com/flynneva/bno055.git"
BNO055_COMMIT="45e1ff16936101711260c9fda63fbad99376ce3b"   # v0.5.0 (GritCat で動作確認済み)
CAMERA_ROS_REPO="https://github.com/christianrauch/camera_ros.git"
CAMERA_ROS_COMMIT="f4023dc09cfc5fd36fedbb3656ad3a98733e297a"   # 0.7.0 (apt の ros-jazzy-camera-ros と同じ版)
CAMERA_ROS_PATCH="$WS/patches/camera_ros_libcamera_0.7.2.patch"
RESET_BNO055=0
RESET_CAMERA_ROS=0
for arg in "$@"; do
    case "$arg" in
        --reset-bno055) RESET_BNO055=1 ;;
        --reset-camera-ros) RESET_CAMERA_ROS=1 ;;
        *) echo "不明なオプションです: $arg" >&2; exit 1 ;;
    esac
done

# ROS 2 の環境 (colcon/ros2 コマンド)
set +u
source /opt/ros/jazzy/setup.bash
set -u

# bno055 が使う Python ライブラリ (package.xml の依存)
for pkg in python3-smbus python3-serial; do
    if ! dpkg -s "$pkg" >/dev/null 2>&1; then
        echo "必要なパッケージ $pkg がありません。インストールします (sudo パスワードを求められることがあります)"
        sudo apt-get install -y "$pkg"
    fi
done

cd "$WS/src"
if [ ! -d bno055/.git ]; then
    echo "=== bno055 をクローンします ==="
    git clone "$BNO055_REPO" bno055
fi

if ! git -C bno055 diff --quiet; then
    if [ "$RESET_BNO055" = "1" ]; then
        echo "=== bno055 の手作業の変更を破棄します ==="
        git -C bno055 diff --stat
        git -C bno055 checkout -- .
    else
        echo "注意: bno055 に手作業の変更があります (GritCat では使っていません。戻すには --reset-bno055 を付けて再実行):"
        git -C bno055 diff --stat
    fi
fi

# 固定したバージョンにそろえる (未取得なら取得)
if ! git -C bno055 cat-file -e "${BNO055_COMMIT}^{commit}" 2>/dev/null; then
    git -C bno055 fetch origin
fi
git -C bno055 checkout --quiet "$BNO055_COMMIT"
echo "bno055: $(git -C bno055 describe --tags --always)"

if [ ! -d camera_ros/.git ]; then
    echo "=== camera_ros をクローンします ==="
    git clone "$CAMERA_ROS_REPO" camera_ros
fi

if [ "$(git -C camera_ros rev-parse HEAD)" = "$CAMERA_ROS_COMMIT" ] \
        && git -C camera_ros apply --reverse --check "$CAMERA_ROS_PATCH" 2>/dev/null; then
    echo "camera_ros: 修正済み"
else
    if ! git -C camera_ros diff --quiet; then
        if [ "$RESET_CAMERA_ROS" = "1" ]; then
            echo "=== camera_ros の手作業の変更を破棄します ==="
            git -C camera_ros diff --stat
            git -C camera_ros checkout -- .
        else
            echo "camera_ros に修正以外の手作業の変更があるため、修正を当てられません:" >&2
            git -C camera_ros diff --stat >&2
            echo "変更を破棄してよければ --reset-camera-ros を付けて再実行してください" >&2
            exit 1
        fi
    fi
    # 固定したバージョンにそろえてから修正を当てる (未取得なら取得)
    if ! git -C camera_ros cat-file -e "${CAMERA_ROS_COMMIT}^{commit}" 2>/dev/null; then
        git -C camera_ros fetch origin
    fi
    git -C camera_ros checkout --quiet "$CAMERA_ROS_COMMIT"
    git -C camera_ros apply "$CAMERA_ROS_PATCH"
    echo "camera_ros: 修正を当てました"
fi
echo "camera_ros: $(git -C camera_ros describe --tags --always)"

echo "=== camera_ros のビルドに必要なパッケージを確認します (sudo パスワードを求められることがあります) ==="
cd "$WS"
rosdep install --from-paths src/camera_ros --ignore-src -y

echo "=== ビルドします (camera_ros は初回 2 分ほどかかります) ==="
colcon build --packages-select bno055 gritcat_utils gpsd_driver gritcat_motor camera_ros

echo
echo "完了しました。ロボットのプログラムを再起動してください: sudo systemctl restart gritcat-system"
