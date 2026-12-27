#!/usr/bin/env python3
"""监视 M7W 机载感知示例话题：前后雷达点云、前后相机彩色压缩流与相机点云。

话题与类型：
  /<side>_lidar/points                       sensor_msgs/PointCloud2
  /<side>_camera/color/image_raw/compressed  sensor_msgs/CompressedImage
  /<side>_camera/depth/points                sensor_msgs/PointCloud2

数据新旧按本机收到数据的时刻（单调时钟）判断，不比较消息时间戳与本机时间：两台机器的
时钟不一定同步。消息时间戳是机器人上的采样时刻，用于对齐同一台机器人的多路数据。
图像与点云的 QoS 沿用驱动，示例以 best_effort、深度 1 订阅，避免积压旧帧。
"""

import argparse
from dataclasses import dataclass
import sys
import time
import unicodedata

import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage, PointCloud2

NEVER = '未收到'
FRESH = '正常'
STALE = '已过期'

_BEST_EFFORT = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)

TOPICS = (
    ('/front_lidar/points', PointCloud2, _BEST_EFFORT),
    ('/rear_lidar/points', PointCloud2, _BEST_EFFORT),
    ('/front_camera/color/image_raw/compressed', CompressedImage, _BEST_EFFORT),
    ('/rear_camera/color/image_raw/compressed', CompressedImage, _BEST_EFFORT),
    ('/front_camera/depth/points', PointCloud2, _BEST_EFFORT),
    ('/rear_camera/depth/points', PointCloud2, _BEST_EFFORT),
)


def select_topics(side):
    """按 --side 选取话题：front、rear 或 both。"""
    if side == 'both':
        return TOPICS
    return tuple(item for item in TOPICS if item[0].startswith(f'/{side}_'))


def freshness(last_rx, now, stale_timeout):
    """last_rx 为最近一次收到数据的单调时刻，从未收到时为 None。"""
    if last_rx is None:
        return NEVER
    return FRESH if now - last_rx <= stale_timeout else STALE


def pad(text, width):
    """按终端显示宽度补齐（中文字符占两列）。"""
    shown = sum(2 if unicodedata.east_asian_width(c) in 'WF' else 1 for c in text)
    return text + ' ' * max(0, width - shown)


def describe(msg):
    """单行概要：点云给出点数与字段，压缩图像给出格式与大小，同时给出 frame_id。"""
    if isinstance(msg, PointCloud2):
        fields = ','.join(field.name for field in msg.fields)
        return (f'点云 {msg.width}×{msg.height}（{msg.width * msg.height} 点）'
                f' 字段 [{fields}] frame={msg.header.frame_id}')
    if isinstance(msg, CompressedImage):
        return (f'压缩图像 {msg.format} {len(msg.data) / 1024:.1f} KB'
                f' frame={msg.header.frame_id}')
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


class PerceptionMonitor:
    """订阅所选感知话题并记录到达情况；不自行 spin，由调用方驱动。"""

    def __init__(self, node, stale_timeout, side='both', clock=time.monotonic):
        self.stale_timeout = stale_timeout
        self._clock = clock
        self.watches = {}
        for name, msg_type, qos in select_topics(side):
            watch = TopicWatch(name)
            self.watches[name] = watch
            node.create_subscription(msg_type, name, self._callback(watch), qos)

    def _callback(self, watch):
        def on_message(msg):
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
            line = f'{watch.name:<32} {pad(state, 6)} {rate:6.1f} Hz  {pad(age, 11)} {detail}'
            lines.append(line.rstrip())
        return lines


def parse_args(argv):
    parser = argparse.ArgumentParser(description='监视 M7W 机载感知示例话题')
    parser.add_argument('--side', choices=('front', 'rear', 'both'), default='both',
                        help='监视前侧、后侧或全部感知设备，缺省 both')
    parser.add_argument('--stale-timeout', type=float, default=1.0,
                        help='超过该时长（s）未收到即判为过期，缺省 1.0')
    parser.add_argument('--period', type=float, default=1.0, help='报告周期（s），缺省 1.0')
    parser.add_argument('--duration', type=float, default=0.0,
                        help='运行时长（s），0 为一直运行，缺省 0')
    parser.add_argument('--require', nargs='*', default=[],
                        help='结束时须为「正常」的话题；有任一不正常时退出码为 1')
    return parser.parse_args(argv)


def main(argv=None):
    args = parse_args(argv)
    known = {name for name, _, _ in select_topics(args.side)}
    unknown = [name for name in args.require if name not in known]
    if unknown:
        print('未知话题：' + ' '.join(unknown), file=sys.stderr)
        return 2
    rclpy.init()
    node = rclpy.create_node('m7w_perception_monitor')
    monitor = PerceptionMonitor(node, args.stale_timeout, args.side)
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
