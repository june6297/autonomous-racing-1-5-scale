"""주행 노드가 공유하는 차량 조향 보정과 ROS 실행 처리."""

import math
import signal
from pathlib import Path

import rclpy
from ackermann_msgs.msg import AckermannDrive
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.signals import SignalHandlerOptions

PACKAGE_DIR = Path(__file__).resolve().parent
LOG_DIR = PACKAGE_DIR / 'logs'
COMMAND_TOPIC = '/ackermann_cmd'
DRIVE_PERIOD = 0.02

WHEELBASE = 0.75
MAX_STEER_RAD = math.radians(24.0)
_STEER_HW_MAX = 0.0023
_STEER_HW_UNIT = 0.0001
_STEER_SCALE = (_STEER_HW_MAX / MAX_STEER_RAD) * 2.5


def rad_to_hw(steer_rad: float) -> float:
    hw = -steer_rad * _STEER_SCALE
    hw = round(hw / _STEER_HW_UNIT) * _STEER_HW_UNIT
    return max(-_STEER_HW_MAX, min(_STEER_HW_MAX, hw))


def publish_stop(publisher, context):
    if context.ok():
        publisher.publish(AckermannDrive())
        publisher.wait_for_all_acked(Duration(seconds=0.2))


def _interrupt_on_sigterm(_signum, _frame):
    raise KeyboardInterrupt


def run_controller(node_type, args=None):
    previous_sigterm = signal.signal(signal.SIGTERM, _interrupt_on_sigterm)
    try:
        # 정지 명령을 먼저 발행할 수 있도록 ROS 컨텍스트 종료를 직접 처리한다.
        rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
        node = None
        try:
            node = node_type()
            rclpy.spin(node)
        except (KeyboardInterrupt, ExternalShutdownException):
            pass
        finally:
            try:
                if node is not None:
                    try:
                        node.shutdown()
                    finally:
                        node.destroy_node()
            finally:
                rclpy.try_shutdown()
    finally:
        signal.signal(signal.SIGTERM, previous_sigterm)
