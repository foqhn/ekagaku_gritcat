"""
GritCat のモーターを ROS のトピックで動かすノード。次の 2 つを受け付け、最後に届いた方で動かす。
- cmd_vel (geometry_msgs/Twist): 前進と旋回。同じ側の 2 つのモーターは同じ速度になる
- motor/wheels (std_msgs/Float32MultiArray): 4 つのモーターの速度 (-100〜100) を別々に指定する。
  順番は [左ドライバ A, 左ドライバ B, 右ドライバ A, 右ドライバ B]。範囲外の値は -100〜100 に収める

main.py が「ROS モーター操作」を ON にしたときに子プロセスとして起動する (センサーノードと同じ扱い)。
- モーターの GPIO は main.py から受け渡される。STBY (GPIO22) は main.py が持ったままにし、
  このノードが止まったり落ちたりしたときは main.py が STBY を LOW にしてモーターを止める
- エンコーダが無いので、Twist の値は実際の速度ではなく「最大を 1 とした割合」として扱う
    left  = (linear.x / max_linear - angular.z / max_angular) * 100
    right = (linear.x / max_linear + angular.z / max_angular) * 100
  100 を超えるときは、左右の比を保ったまま大きい方が 100 になるよう縮める
- cmd_vel・motor/wheels のどちらも timeout 秒 (初期値 0.5 秒) 届かなければ止める

モーターのピン割り当ては main.py と同じ GritMotor (app/src/motor_controller.py) を使うため、
app/ を PYTHONPATH に入れて起動する。main.py から起動するときは main.py が設定する。手動で試すとき:
    PYTHONPATH=~/ekagaku_gritcat/app ros2 run gritcat_motor motor_node --ros-args -r __ns:=/robot04
"""
import math
import time

import lgpio
import rclpy
from geometry_msgs.msg import Twist
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_msgs.msg import Float32MultiArray

try:
    from src.motor_controller import GritMotor
except ImportError as e:
    raise ImportError(
        'GritMotor (app/src/motor_controller.py) を読み込めません。'
        'PYTHONPATH に ~/ekagaku_gritcat/app を入れて起動してください') from e


def twist_to_speeds(linear, angular, max_linear, max_angular):
    """Twist の前進・旋回の値を、GritMotor.move に渡す左右の速度 (-100〜100) に変換する"""
    left = (linear / max_linear - angular / max_angular) * 100
    right = (linear / max_linear + angular / max_angular) * 100
    largest = max(abs(left), abs(right))
    if largest > 100:
        left, right = left * 100 / largest, right * 100 / largest
    return int(round(left)), int(round(right))


def wheels_to_speeds(values):
    """motor/wheels の 4 つの値を、GritMotor.move4 に渡す速度 (-100〜100 の整数) にする。使えない値なら None"""
    if len(values) != 4 or not all(math.isfinite(v) for v in values):
        return None
    return tuple(int(round(max(-100.0, min(100.0, v)))) for v in values)


class MotorNode(Node):

    def __init__(self):
        super().__init__('motor_node')

        self.declare_parameter('max_linear', 1.0)
        self.declare_parameter('max_angular', 1.0)
        self.declare_parameter('timeout', 0.5)
        self.max_linear = self.get_parameter('max_linear').value
        self.max_angular = self.get_parameter('max_angular').value
        self.timeout = self.get_parameter('timeout').value
        if self.max_linear <= 0 or self.max_angular <= 0:
            raise ValueError('max_linear と max_angular は 0 より大きくしてください')

        self.h = lgpio.gpiochip_open(0)
        self.motor = GritMotor(self.h)
        # 左ドライバ A・B、右ドライバ A・B の速度
        self.speeds = (0, 0, 0, 0)
        self.last_cmd_time = None

        # best_effort の購読は、送信側が reliable でも best_effort でもつながる。古い指示は溜めない
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(Twist, 'cmd_vel', self.cmd_vel_callback, qos)
        self.create_subscription(Float32MultiArray, 'motor/wheels', self.wheels_callback, qos)
        self.create_timer(0.05, self.check_timeout)
        self.get_logger().info(
            f'Motor node started (max_linear={self.max_linear}, max_angular={self.max_angular}, '
            f'timeout={self.timeout}s)')

    def cmd_vel_callback(self, msg):
        linear, angular = msg.linear.x, msg.angular.z
        if not (math.isfinite(linear) and math.isfinite(angular)):
            self.get_logger().warn(f'Ignored cmd_vel with invalid value: linear.x={linear}, angular.z={angular}')
            return
        self.last_cmd_time = time.monotonic()
        left, right = twist_to_speeds(linear, angular, self.max_linear, self.max_angular)
        self.set_speeds((left, left, right, right))

    def wheels_callback(self, msg):
        speeds = wheels_to_speeds(msg.data)
        if speeds is None:
            self.get_logger().warn(f'Ignored motor/wheels: need 4 finite values, got {list(msg.data)}')
            return
        self.last_cmd_time = time.monotonic()
        self.set_speeds(speeds)

    def check_timeout(self):
        """cmd_vel・motor/wheels が timeout 秒届かなければ止める"""
        if self.last_cmd_time is None or time.monotonic() - self.last_cmd_time < self.timeout:
            return
        self.last_cmd_time = None
        if self.speeds != (0, 0, 0, 0):
            self.get_logger().warn(f'No motor command for {self.timeout}s. Stopping motors.')
            self.set_speeds((0, 0, 0, 0))

    def set_speeds(self, speeds):
        if speeds != self.speeds:
            self.motor.move4(*speeds)
            self.speeds = speeds

    def close(self):
        """モーターを止めて GPIO を解放する (main.py が取り戻せるように)"""
        try:
            self.motor.move(0, 0)
        finally:
            lgpio.gpiochip_close(self.h)


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = MotorNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node:
            node.close()
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
