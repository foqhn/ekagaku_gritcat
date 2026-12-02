#!/bin/bash
# grit_ws の外部 ROS パッケージを取得してビルドする (新しいロボットのセットアップ時・更新時に実行)
#   bash ~/ekagaku_gritcat/grit_ws/setup_ros_packages.sh
#
# - bno055 (https://github.com/flynneva/bno055) は Git 管理外 (.gitignore 済み) なので、ここでクローンする。
#   動作確認済みのバージョンに固定し、リポジトリ側のファイルは一切書き換えない。
#   GritCat 用の起動ファイル・パラメータは gritcat_utils パッケージにある:
#     ros2 launch gritcat_utils bno055.launch.py namespace:=<ロボットID>
# - Jazzy の機体 (GRITCAT_ROS_DISTRO=jazzy) だけ、camera_ros (https://github.com/christianrauch/camera_ros) も
#   ここでクローンし、修正 (patches/camera_ros_ipa_isolation.patch) を当ててビルドする。
#   apt の ros-jazzy-camera-ros は Raspberry Pi のカメラモジュールで撮影開始直後に落ち、画像が出ないため
#   (理由は修正ファイルの先頭に記載)。grit_ws/install が /opt/ros/jazzy より優先されるので main.py の変更は不要
# - その後 GritCat のパッケージ (bno055, gritcat_utils, gpsd_driver, Jazzy なら camera_ros) をビルドする。
#
# オプション:
#   --reset-bno055   bno055 に手作業の変更があれば破棄して元に戻す
#                    (以前は bno055 の launch/params を直接書き換えていた。今は使わないので戻してよい)
#   --reset-camera-ros  (Jazzy のみ) camera_ros に修正以外の手作業の変更があれば破棄して、修正を当て直す
#   --with-lidar     2D LiDAR (YDLIDAR X4 Pro) を付けたロボット用。YDLidar-SDK をビルドして /usr/local に入れ、
#                    公式ドライバ ydlidar_ros2_driver (humble ブランチ) を grit_ws/src にクローンしてビルドする。
#                    GritCat 用の起動ファイル: ros2 launch gritcat_utils ydlidar.launch.py namespace:=<ロボットID>
#
# どの機体でも、USB シリアル機器に固定の名前を付ける udev ルール (grit_ws/udev/99-gritcat-serial.rules) を入れる:
#   LiDAR (CP2102) → /dev/ydlidar、GPS (GU-502MGG-USB, Prolific) → /dev/gps
# gpsd が USB シリアル機器を自動で開く設定 (USBAUTO="true") なら、直し方を表示する (自動では変えない)
set -euo pipefail

WS="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
BNO055_REPO="https://github.com/flynneva/bno055.git"
BNO055_COMMIT="45e1ff16936101711260c9fda63fbad99376ce3b"   # v0.5.0 (GritCat で動作確認済み)
# YDLIDAR: どちらも公開リポジトリ。動作を変えないよう、確認したコミットに固定する
YDSDK_REPO="https://github.com/YDLIDAR/YDLidar-SDK.git"
YDSDK_COMMIT="e008f32ed7477c6351b49e2215f8fc5a797b8959"     # master 2026-10-26
YDDRV_REPO="https://github.com/YDLIDAR/ydlidar_ros2_driver.git"
YDDRV_COMMIT="4ef70d3f32a85704ade0be54b214f3763b1ab3e8"     # humble 2025-06-20
# camera_ros (Jazzy のみ): apt の ros-jazzy-camera-ros と同じ版に固定して修正を当てる
CAMERA_ROS_REPO="https://github.com/christianrauch/camera_ros.git"
CAMERA_ROS_COMMIT="9e94b5b6d6cacbe77dc893d54735f06b4a2fd16f"   # 0.8.1
CAMERA_ROS_PATCH="$WS/patches/camera_ros_ipa_isolation.patch"
ROS_DISTRO_NAME="${GRITCAT_ROS_DISTRO:-humble}"
RESET_BNO055=0
RESET_CAMERA_ROS=0
WITH_LIDAR=0
for arg in "$@"; do
    case "$arg" in
        --reset-bno055) RESET_BNO055=1 ;;
        --reset-camera-ros) RESET_CAMERA_ROS=1 ;;
        --with-lidar) WITH_LIDAR=1 ;;
        *) echo "不明なオプション: $arg" >&2; exit 1 ;;
    esac
done

# sudo で実行すると build/install が root 所有になり、以後 gritcat ユーザーでビルドできなくなる
if [ "$(id -u)" -eq 0 ]; then
    echo "このスクリプトは sudo を付けずに (ロボットのユーザーで) 実行してください。必要な所だけ内部で sudo を使います。" >&2
    exit 1
fi
# 過去に sudo でビルドした名残があると colcon が古いファイルを消せず失敗するので、先に案内して止める
ROOT_OWNED="$(find "$WS/build" "$WS/install" "$WS/log" -not -user "$(id -un)" -print -quit 2>/dev/null || true)"
if [ -n "$ROOT_OWNED" ]; then
    echo "ビルド先に別ユーザー (root など) が所有するファイルがあります: $ROOT_OWNED" >&2
    echo "過去に sudo でビルドした可能性があります。次のコマンドで所有者を戻してから再実行してください:" >&2
    echo "  sudo chown -R $(id -un):$(id -gn) \"$WS/build\" \"$WS/install\" \"$WS/log\"" >&2
    exit 1
fi

# ROS 2 の環境 (colcon/ros2 コマンド)。Jazzy の機体は setup_ros_packages_jazzy.sh が GRITCAT_ROS_DISTRO=jazzy を渡す
set +u
source "/opt/ros/${ROS_DISTRO_NAME}/setup.bash"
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

PACKAGES="bno055 gritcat_utils gpsd_driver"
COLCON_EXTRA_ARGS=()
if [ "$ROS_DISTRO_NAME" = "jazzy" ]; then
    echo "=== camera_ros (Jazzy 用の修正版) の準備 ==="
    if [ ! -f "$CAMERA_ROS_PATCH" ]; then
        echo "camera_ros の修正ファイルがありません: $CAMERA_ROS_PATCH" >&2
        echo "grit_ws/patches フォルダごと、リポジトリの最新の内容をロボットに入れてから再実行してください" >&2
        exit 1
    fi
    # ビルドに使うヘッダ類は apt の ros-jazzy-camera-ros の依存で入る。pkg-config は libcamera を探すのに使う
    for pkg in pkg-config ros-jazzy-camera-ros; do
        if ! dpkg -s "$pkg" >/dev/null 2>&1; then
            echo "必要なパッケージ $pkg がありません。インストールします (sudo パスワードを求められることがあります)"
            sudo apt-get install -y "$pkg"
        fi
    done
    cd "$WS/src"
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
    PACKAGES="$PACKAGES camera_ros"
    # camera_ros のテスト (lint) 用パッケージは入れていないので、テストはビルドしない
    COLCON_EXTRA_ARGS=(--cmake-args -DBUILD_TESTING=OFF)
fi

if [ "$WITH_LIDAR" = "1" ]; then
    echo "=== YDLIDAR (2D LiDAR) の準備 ==="
    for pkg in cmake g++ git; do
        if ! dpkg -s "$pkg" >/dev/null 2>&1; then
            echo "必要なパッケージ $pkg がありません。インストールします (sudo パスワードを求められることがあります)"
            sudo apt-get install -y "$pkg"
        fi
    done
    # YDLidar-SDK はリポジトリの外 (~/YDLidar-SDK) でビルドし、/usr/local にインストールする (ドライバのビルドに必要)
    SDK_DIR="$HOME/YDLidar-SDK"
    [ -d "$SDK_DIR/.git" ] || git clone "$YDSDK_REPO" "$SDK_DIR"
    git -C "$SDK_DIR" cat-file -e "${YDSDK_COMMIT}^{commit}" 2>/dev/null || git -C "$SDK_DIR" fetch origin
    git -C "$SDK_DIR" checkout --quiet "$YDSDK_COMMIT"
    cmake -S "$SDK_DIR" -B "$SDK_DIR/build"
    cmake --build "$SDK_DIR/build" -j"$(nproc)"
    echo "YDLidar-SDK を /usr/local にインストールします (sudo パスワードを求められることがあります)"
    sudo cmake --install "$SDK_DIR/build"
    sudo ldconfig

    cd "$WS/src"
    [ -d ydlidar_ros2_driver/.git ] || git clone -b humble "$YDDRV_REPO" ydlidar_ros2_driver
    git -C ydlidar_ros2_driver cat-file -e "${YDDRV_COMMIT}^{commit}" 2>/dev/null || git -C ydlidar_ros2_driver fetch origin
    git -C ydlidar_ros2_driver checkout --quiet "$YDDRV_COMMIT"
    echo "ydlidar_ros2_driver: $(git -C ydlidar_ros2_driver rev-parse --short HEAD)"
    PACKAGES="$PACKAGES ydlidar_ros2_driver"
    # シリアルポートを gritcat ユーザーで開けるように (dialout グループ。反映には再ログインが必要)
    if ! id -nG "$(id -un)" | grep -qw dialout; then
        echo "LiDAR のシリアルポートを使うため、$(id -un) を dialout グループに追加します"
        sudo usermod -aG dialout "$(id -un)"
    fi
fi

# USB シリアル機器に固定の名前を付ける (LiDAR → /dev/ydlidar、GPS → /dev/gps)。
# ドライバ付属の startup/initenv.sh は Prolific (GPS と同じチップ) にも /dev/ydlidar を付けるので使わない
RULES_SRC="$WS/udev/99-gritcat-serial.rules"
RULES_DST="/etc/udev/rules.d/99-gritcat-serial.rules"
if ! cmp -s "$RULES_SRC" "$RULES_DST" 2>/dev/null; then
    echo "udev ルールを入れます: $RULES_DST"
    sudo install -m 0644 "$RULES_SRC" "$RULES_DST"
    sudo udevadm control --reload
    sudo udevadm trigger --subsystem-match=tty
fi

# gpsd が USB シリアル機器を自動で開く設定だと、LiDAR を GPS と間違えて開き、LiDAR が使えなくなる
if [ -f /etc/default/gpsd ] && grep -q '^USBAUTO="true"' /etc/default/gpsd; then
    echo
    echo "注意: gpsd が USB シリアル機器を自動で開く設定 (USBAUTO=\"true\") です。LiDAR を GPS と間違えて開くことがあります。"
    echo "  /etc/default/gpsd を次のようにしてから gpsd を再起動してください:"
    echo '    DEVICES="/dev/gps"'
    echo '    USBAUTO="false"'
    echo "  sudo systemctl restart gpsd.socket gpsd"
    echo
fi

echo "=== ビルドします (Jazzy の camera_ros は初回数分かかります) ==="
cd "$WS"
colcon build --packages-select $PACKAGES "${COLCON_EXTRA_ARGS[@]}"

echo
echo "完了しました。ロボットのプログラムを再起動してください: sudo systemctl restart gritcat-system"
