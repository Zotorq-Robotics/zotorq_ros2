#!/usr/bin/env python3
"""监视 M7W 已开放的 5 个状态话题：是否收到、接收频率、数据是否过期。

数据新旧按本机收到数据的时刻（单调时钟）判断，不比较消息时间戳与本机时间：两台机器的时钟不一定同步。
消息时间戳是机器人上的采样时刻，用于对齐同一台机器人的多路数据。
"""

import argparse
from dataclasses import dataclass
import sys
import time
import unicodedata

from nav_msgs.msg import Odometry
import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Imu
from tf2_msgs.msg import TFMessage
from zotorq_msgs.msg import LowState, SportModeState

NEVER = '未收到'
FRESH = '正常'
STALE = '已过期'

# 运动模式；表外的取值显示为「未知」并保留原值
MODE_NAMES = {
    SportModeState.MODE_STANDBY: 'STANDBY',
    SportModeState.MODE_STAND_UP: 'STAND_UP',
    SportModeState.MODE_DEFAULT: 'DEFAULT_MODE',
    SportModeState.MODE_STAND_DOWN: 'STAND_DOWN',
    SportModeState.MODE_PASSIVE: 'PASSIVE',
    SportModeState.MODE_CARRY: 'CARRY',
}

_BEST_EFFORT = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)

# 话题、类型与订阅设置
TOPICS = (
    ('/lf/sportmodestate', SportModeState, _BEST_EFFORT),
    ('/lf/lowstate', LowState, _BEST_EFFORT),
    ('/imu/data', Imu, _BEST_EFFORT),
    ('/odom', Odometry, QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)),
    ('/tf', TFMessage, QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE)),
)


def freshness(last_rx, now, stale_timeout):
    """last_rx 为最近一次收到数据的单调时刻，从未收到时为 None。"""
    if last_rx is None:
        return NEVER
    return FRESH if now - last_rx <= stale_timeout else STALE


def pad(text, width):
    """按终端显示宽度补齐（中文字符占两列）。"""
    shown = sum(2 if unicodedata.east_asian_width(c) in 'WF' else 1 for c in text)
    return text + ' ' * max(0, width - shown)


def has_odom_to_base(tf_msg):
    return any(t.header.frame_id == 'odom' and t.child_frame_id == 'base_link'
               for t in tf_msg.transforms)


def mode_text(mode):
    return f'{mode}({MODE_NAMES.get(mode, "未知")})'


def describe(msg):
    """单行概要：运控状态给出模式、进度与错误，底层状态给出电量。"""
    if isinstance(msg, SportModeState):
        return (f'mode={mode_text(msg.mode)} progress={msg.progress:.2f} '
                f'error_code={msg.error_code}')
    if isinstance(msg, LowState):
        bms = msg.bms_state
        if bms.header.stamp.sec == 0 and bms.header.stamp.nanosec == 0:
            return '电池：尚无样本'
        if bms.soh == 0:
            return '电池：电量不可用（soh=0）'
        return f'电池：{bms.soc}%'
    return ''


@dataclass
class TopicWatch:
    name: str
    count: int = 0
    window_count: int = 0
    last_rx: float = None
    last_msg: object = None

    def on_message(self, msg, now):
        self.count += 1
        self.window_count += 1
        self.last_rx = now
        self.last_msg = msg


class StateMonitor:
    """订阅全部话题并记录到达情况；不自行 spin，由调用方驱动。"""

    def __init__(self, node, stale_timeout, clock=time.monotonic):
        self.stale_timeout = stale_timeout
        self._clock = clock
        self.watches = {}
        for name, msg_type, qos in TOPICS:
            watch = TopicWatch(name)
            self.watches[name] = watch
            node.create_subscription(msg_type, name, self._callback(watch), qos)

    def _callback(self, watch):
        def on_message(msg):
            # /tf 只算含 odom → base_link 的帧
            if watch.name == '/tf' and not has_odom_to_base(msg):
                return
            watch.on_message(msg, self._clock())
        return on_message

    def state(self, name):
        return freshness(self.watches[name].last_rx, self._clock(), self.stale_timeout)

    def report(self, period):
        """返回各话题一行的报告，并开始下一个计频窗口。"""
        now = self._clock()
        lines = []
        for watch in self.watches.values():
            state = freshness(watch.last_rx, now, self.stale_timeout)
            rate = watch.window_count / period if period > 0 else 0.0
            watch.window_count = 0
            age = '' if watch.last_rx is None else f'{now - watch.last_rx:6.2f} s 前'
            detail = describe(watch.last_msg) if state == FRESH else ''
            line = f'{watch.name:<20} {pad(state, 6)} {rate:6.1f} Hz  {pad(age, 11)} {detail}'
            lines.append(line.rstrip())
        return lines


def parse_args(argv):
    parser = argparse.ArgumentParser(description='监视 M7W 已开放的状态话题')
    parser.add_argument('--stale-timeout', type=float, default=0.5,
                        help='超过该时长（s）未收到即判为过期，缺省 0.5')
    parser.add_argument('--period', type=float, default=1.0, help='报告周期（s），缺省 1.0')
    parser.add_argument('--duration', type=float, default=0.0,
                        help='运行时长（s），0 为一直运行，缺省 0')
    parser.add_argument('--require', nargs='*', default=[],
                        help='结束时须为「正常」的话题；有任一不正常时退出码为 1')
    return parser.parse_args(argv)


def main(argv=None):
    args = parse_args(argv)
    unknown = [name for name in args.require if name not in dict((t[0], t) for t in TOPICS)]
    if unknown:
        print('未知话题：' + ' '.join(unknown), file=sys.stderr)
        return 2
    rclpy.init()
    node = rclpy.create_node('m7w_state_monitor')
    monitor = StateMonitor(node, args.stale_timeout)
    start = time.monotonic()
    next_report = start + args.period
    try:
        while rclpy.ok():
            now = time.monotonic()
            if args.duration > 0 and now - start >= args.duration:
                break
            if now >= next_report:
                print(f'--- {now - start:7.1f} s')
                for line in monitor.report(args.period):
                    print(line)
                sys.stdout.flush()
                next_report += args.period
            rclpy.spin_once(node, timeout_sec=max(0.0, min(next_report - now, 0.1)))
    except KeyboardInterrupt:
        pass
    finally:
        failed = [name for name in args.require if monitor.state(name) != FRESH]
        node.destroy_node()
        rclpy.try_shutdown()
    if failed:
        print('不正常：' + ' '.join(failed), file=sys.stderr)
        return 1
    return 0


if __name__ == '__main__':
    sys.exit(main())
