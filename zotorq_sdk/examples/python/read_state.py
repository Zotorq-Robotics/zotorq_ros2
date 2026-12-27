#!/usr/bin/env python3
"""读取一帧运控状态并打印。"""

import sys
import time

import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy
from zotorq_msgs.msg import SportModeState


def read_state(node, timeout_s):
    frames = []
    qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
    sub = node.create_subscription(SportModeState, '/lf/sportmodestate', frames.append, qos)
    deadline = time.monotonic() + timeout_s
    while not frames:
        remaining = deadline - time.monotonic()
        if remaining <= 0:
            raise TimeoutError('等待运控状态超时')
        rclpy.spin_once(node, timeout_sec=remaining)
    node.destroy_subscription(sub)
    return frames[0]


def main():
    rclpy.init()
    node = rclpy.create_node('m7w_state_reader')
    try:
        state = read_state(node, timeout_s=5.0)
        print('运动模式', state.mode, '动作进度', state.progress, '运控错误', state.error_code)
    except TimeoutError as error:
        print(error, file=sys.stderr)
        return 1
    finally:
        node.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
