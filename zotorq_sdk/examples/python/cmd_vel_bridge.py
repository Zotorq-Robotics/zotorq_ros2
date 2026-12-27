#!/usr/bin/env python3
"""导航速度桥接示例：订阅导航输出的 Twist，以 Move 调用驱动机器人。

启动时机器人须在待机：本节点起立、进入运动，然后按 --period 转发最近一条速度；超过 --timeout 没有新速度时发零速。
按 Ctrl-C 停车并趴下。被遥控器接管或急停、或机器人离开运动状态时直接退出，不再发送任何请求。

导航一侧须把速度发到本节点订阅的话题（缺省 nav/cmd_vel），不得发到 /cmd_vel：机器人的运控直接订阅
/cmd_vel，发到那里会绕过 Move 的接管与急停处置。

    ros2 run zotorq_sdk cmd_vel_bridge --max-vx 0.3
"""

import argparse
import math
import signal
import sys
import time

from geometry_msgs.msg import Twist
import rclpy
from rclpy.signals import SignalHandlerOptions
from zotorq_sdk.sport_client import (
    API, CALLER_LOCKED, CallTimeout, DEFAULT_MODE, OK, PASSIVE, SportClient, STAND_UP, STANDBY,
    STATE_NOT_ALLOWED)

ZERO = (0.0, 0.0, 0.0)


class StepFailed(Exception):
    pass


class ControlLost(StepFailed):
    """被遥控器接管、急停，或机器人已离开运动状态：控制权已不在本程序，不得再请求停车或趴下。"""


class Interrupted(Exception):
    """起立过程中按下 Ctrl-C。"""


# 第一次 Ctrl-C 只置位，由主流程在两次回调处理之间检查，再停车并趴下（同 sport_walk 示例）
interrupted = [False]


def on_sigint(signum, frame):
    interrupted[0] = True
    signal.signal(signal.SIGINT, signal.default_int_handler)  # 再次按下即以 KeyboardInterrupt 退出


class VelocitySource:
    """保存最近一条 Twist，给出应发送的 (vx, vy, vyaw)：限幅；过期或含非有限数时为零。"""

    def __init__(self, limits, timeout, clock=time.monotonic):
        self._limits = limits
        self._timeout = timeout
        self._clock = clock
        self._velocity = ZERO
        self._received = None

    def on_twist(self, message):
        values = (message.linear.x, message.linear.y, message.angular.z)
        if not all(math.isfinite(v) for v in values):
            values = ZERO
        self._velocity = tuple(max(-m, min(m, v)) for v, m in zip(values, self._limits))
        self._received = self._clock()

    def velocity(self):
        if self._received is None or self._clock() - self._received > self._timeout:
            return ZERO
        return self._velocity


def require_ok(client, name, api_id):
    code, _ = client.call(api_id)
    if code == CALLER_LOCKED:
        raise ControlLost(f'{name} 返回 4208：遥控器已急停，须由遥控器解除')
    if code != OK:
        raise StepFailed(f'{name} 被拒绝，header.code={code}')


def wait_or_fail(client, name, mode, timeout, progress_done=False):
    """分段等待，以便及时响应 Ctrl-C；未达到时抛出 StepFailed。"""
    deadline = time.monotonic() + timeout
    while True:
        if interrupted[0]:
            raise Interrupted
        if client.wait_mode(mode, 0.1, progress_done):
            return
        s = client.state
        if (s is not None and s.mode == PASSIVE) or time.monotonic() >= deadline:
            detail = '未收到运动状态' if s is None else f'mode={s.mode} error_code={s.error_code}'
            raise StepFailed(f'等待{name}失败：{detail}')


def stand_and_enter(client, transition_timeout, started):
    """从待机起立并进入运动。StandUp 受理后把 started[0] 置为真。"""
    if not client.spin_until(lambda: client.state is not None, 5.0):
        raise StepFailed('5 s 内未收到 /lf/sportmodestate')
    if client.state.mode != STANDBY or client.state.error_code != 0:
        raise StepFailed(f'起始状态须为待机且无错误：mode={client.state.mode} '
                         f'error_code={client.state.error_code}')
    require_ok(client, 'StopMove', API.STOP_MOVE)  # 确认此前已结束的遥控接管
    require_ok(client, 'StandUp', API.STAND_UP)
    started[0] = True
    wait_or_fail(client, '站稳', STAND_UP, transition_timeout, progress_done=True)
    require_ok(client, 'EnterLocomotion', API.ENTER_LOCOMOTION)
    wait_or_fail(client, '进入运动', DEFAULT_MODE, transition_timeout)


def forward(client, source, period, stop):
    """每 period 秒调用一次 Move，直到 stop() 为真。没有输入时发零速，使接管能被发现。"""
    next_call = time.monotonic()
    while not stop():
        if client.state.mode != DEFAULT_MODE:
            raise ControlLost(f'机器人已离开运动状态：mode={client.state.mode} '
                              f'error_code={client.state.error_code}')
        code = client.move(*source.velocity())
        if code == STATE_NOT_ALLOWED:
            raise ControlLost('Move 返回 4206：已被遥控接管或已离开运动状态')
        if code == CALLER_LOCKED:
            raise ControlLost('Move 返回 4208：遥控器已急停，须由遥控器解除')
        if code != OK:
            raise StepFailed(f'Move 被拒绝，header.code={code}')
        next_call += period
        client.spin_until(lambda: time.monotonic() >= next_call, period)


def hand_back(client, transition_timeout):
    """停车并趴下。尽力而为：每一步失败只报告，不再重试。"""
    try:
        code, _ = client.call(API.STOP_MOVE)
        print('StopMove', code)
        s = client.state
        if s is not None and s.mode == STAND_UP:
            client.wait_mode(STAND_UP, transition_timeout, progress_done=True)  # 起立中不受理趴下
            s = client.state
        if s is not None and s.mode in (STAND_UP, DEFAULT_MODE):
            code, _ = client.call(API.STAND_DOWN)
            print('StandDown', code)
            if code == OK and not client.wait_mode(STANDBY, transition_timeout):
                print('未在时限内回到待机', file=sys.stderr)
    except CallTimeout as error:
        print(f'交还时调用超时：{error}', file=sys.stderr)


def parse_args(argv):
    parser = argparse.ArgumentParser(description='M7W 导航速度桥接示例')
    parser.add_argument('--topic', default='nav/cmd_vel', help='导航输出的 Twist 话题，不得为 /cmd_vel')
    parser.add_argument('--max-vx', type=float, default=0.5, help='前后速度上限 m/s')
    parser.add_argument('--max-vy', type=float, default=0.3, help='横移速度上限 m/s')
    parser.add_argument('--max-vyaw', type=float, default=1.0, help='偏航角速度上限 rad/s')
    parser.add_argument('--timeout', type=float, default=0.5, help='速度超过该时长 s 未更新即发零速')
    parser.add_argument('--period', type=float, default=0.1, help='Move 的调用间隔 s，须小于 0.5')
    parser.add_argument('--transition-timeout', type=float, default=15.0,
                        help='等待起立、进入运动、趴下完成的时限 s')
    args = parser.parse_args(argv)
    if not 0.0 < args.period < 0.5:
        parser.error('--period 须大于 0、小于 0.5')
    if not all(v >= 0.0 for v in (args.max_vx, args.max_vy, args.max_vyaw)):
        parser.error('速度上限不得为负')
    return args


def main(argv=None):
    args = parse_args(argv)
    # rclpy 缺省的信号处理在 Ctrl-C 时关闭上下文，此后无法再调用服务交还机器人
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGINT, on_sigint)
    node = rclpy.create_node('m7w_cmd_vel_bridge')
    result = 0
    started = [False]  # 只交还本程序起立的机器人，不动别人正在使用的机器人
    client = None
    try:
        if node.resolve_topic_name(args.topic) == '/cmd_vel':
            print('不能订阅 /cmd_vel：机器人运控直接订阅它。请把导航的速度话题改名', file=sys.stderr)
            return 2
        client = SportClient(node)
        source = VelocitySource((args.max_vx, args.max_vy, args.max_vyaw), args.timeout)
        node.create_subscription(Twist, args.topic, source.on_twist, 1)
        if not client.wait_for_service(5.0):
            print('5 s 内未发现 /api/sport', file=sys.stderr)
            return 2
        stand_and_enter(client, args.transition_timeout, started)
        print(f'开始转发 {node.resolve_topic_name(args.topic)}，按 Ctrl-C 停车并趴下', flush=True)
        forward(client, source, args.period, lambda: interrupted[0])
        result = 130
    except ControlLost as error:
        print(f'{error}。已停止发送，机器人由操作者处置', file=sys.stderr)
        started[0] = False
        result = 1
    except (StepFailed, CallTimeout) as error:
        print(error, file=sys.stderr)
        result = 1
    except (Interrupted, KeyboardInterrupt):
        print('已中断，停车并趴下；再次按 Ctrl-C 立即退出', file=sys.stderr)
        result = 130
    finally:
        try:
            if started[0] and client.state is not None and client.state.mode != PASSIVE:
                hand_back(client, args.transition_timeout)
        except KeyboardInterrupt:
            print('交还被中断，请人工确认机器人状态', file=sys.stderr)
            result = 130
        node.destroy_node()
        rclpy.try_shutdown()
    return result


if __name__ == '__main__':
    sys.exit(main())
