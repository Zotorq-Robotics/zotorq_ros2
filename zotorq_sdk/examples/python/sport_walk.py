#!/usr/bin/env python3
"""高层运动示例：起立、进入运动、按给定速度行走一段时间、停车、趴下。

每一步都等到 /lf/sportmodestate 确认完成后才进行下一步；被拒绝、超时、进入阻尼或按下 Ctrl-C 时停止，
并在退出前调用 StopMove，机器人站立或运动中时再调用 StandDown 交还。被遥控器接管或急停之后不再发送
任何请求，机器人由操作者处置。

    ros2 run zotorq_sdk sport_walk --vx 0.2 --duration 3
"""

import argparse
import signal
import sys
import time

import rclpy
from rclpy.signals import SignalHandlerOptions
from zotorq_sdk.sport_client import (
    API, CALLER_LOCKED, CallTimeout, DEFAULT_MODE, OK, PASSIVE, SportClient, STAND_UP, STANDBY,
    STATE_NOT_ALLOWED)


class StepFailed(Exception):
    pass


class ControlLost(StepFailed):
    """被遥控器接管或急停：控制权已不在本程序，不得再请求停车或趴下。"""


class Interrupted(Exception):
    """按下 Ctrl-C。"""


# 第一次 Ctrl-C 只置位，由主流程在两次回调处理之间检查，再停车并趴下。不以 KeyboardInterrupt 中断：它可能在
# rclpy 处理回调的中途抛出，使该回调的执行状态不再复位，此后收不到服务应答，无法交还机器人
interrupted = [False]


def on_sigint(signum, frame):
    interrupted[0] = True
    signal.signal(signal.SIGINT, signal.default_int_handler)  # 再次按下即以 KeyboardInterrupt 退出


def raise_if_interrupted():
    if interrupted[0]:
        raise Interrupted


def require_ok(client, name, api_id):
    code, _ = client.call(api_id)
    if code == CALLER_LOCKED:
        raise ControlLost(f'{name} 返回 4208：遥控器已急停，须由遥控器解除')
    if code != OK:
        raise StepFailed(f'{name} 被拒绝，header.code={code}')


def wait_mode(client, mode, timeout, progress_done=False):
    """与 SportClient.wait_mode 相同，但分段等待，以便及时响应 Ctrl-C。"""
    deadline = time.monotonic() + timeout
    while True:
        raise_if_interrupted()
        if client.wait_mode(mode, 0.1, progress_done):
            return True
        if client.state is not None and client.state.mode == PASSIVE:
            return False
        if time.monotonic() >= deadline:
            return False


def wait_or_fail(client, name, mode, timeout, progress_done=False):
    if not wait_mode(client, mode, timeout, progress_done):
        s = client.state
        detail = '未收到运动状态' if s is None else f'mode={s.mode} error_code={s.error_code}'
        raise StepFailed(f'等待{name}失败：{detail}')


def walk(client, vx, vy, vyaw, duration, period, transition_timeout, started):
    """执行一次完整流程；返回本次行走中 Move 的调用次数。StandUp 受理后把 started[0] 置为真。"""
    if not client.spin_until(lambda: client.state is not None, 5.0):
        raise StepFailed('5 s 内未收到 /lf/sportmodestate')
    if client.state.mode != STANDBY or client.state.error_code != 0:
        raise StepFailed(f'起始状态须为待机且无错误：mode={client.state.mode} '
                         f'error_code={client.state.error_code}')

    raise_if_interrupted()
    # 此前若被遥控器接管过，须在接管结束后以 StopMove 确认，Move 才恢复受理。只在起立之前确认一次：
    # 此后再被接管时 Move 返回 4206，本程序随即停止
    require_ok(client, 'StopMove', API.STOP_MOVE)
    require_ok(client, 'StandUp', API.STAND_UP)
    started[0] = True
    wait_or_fail(client, '站稳', STAND_UP, transition_timeout, progress_done=True)
    require_ok(client, 'EnterLocomotion', API.ENTER_LOCOMOTION)
    wait_or_fail(client, '进入运动', DEFAULT_MODE, transition_timeout)

    # 速度只保持 0.5 s，须以小于 0.5 s 的间隔持续调用
    moves = 0
    end = time.monotonic() + duration
    next_call = time.monotonic()
    while time.monotonic() < end:
        raise_if_interrupted()
        code = client.move(vx, vy, vyaw)
        if code == STATE_NOT_ALLOWED:
            raise ControlLost('Move 返回 4206：已被遥控接管或已离开运动状态')
        if code == CALLER_LOCKED:
            raise ControlLost('Move 返回 4208：遥控器已急停，须由遥控器解除')
        if code != OK:
            raise StepFailed(f'Move 被拒绝，header.code={code}')
        moves += 1
        next_call += period
        client.spin_until(lambda: time.monotonic() >= next_call, period)
    return moves


def hand_back(client, transition_timeout):
    """停车并趴下。尽力而为：每一步失败只报告，不再重试。"""
    try:
        code, _ = client.call(API.STOP_MOVE)
        print('StopMove', code)
        s = client.state
        if s is not None and s.mode == STAND_UP:
            # 起立中不受理 StandDown，须等站稳
            client.wait_mode(STAND_UP, transition_timeout, progress_done=True)
            s = client.state
        if s is not None and s.mode in (STAND_UP, DEFAULT_MODE):
            code, _ = client.call(API.STAND_DOWN)
            print('StandDown', code)
            if code == OK and not client.wait_mode(STANDBY, transition_timeout):
                print('未在时限内回到待机', file=sys.stderr)
    except CallTimeout as error:
        print(f'交还时调用超时：{error}', file=sys.stderr)


def parse_args(argv):
    parser = argparse.ArgumentParser(description='M7W 高层运动示例')
    parser.add_argument('--vx', type=float, default=0.0, help='前进速度 m/s')
    parser.add_argument('--vy', type=float, default=0.0, help='横移速度 m/s，向左为正')
    parser.add_argument('--vyaw', type=float, default=0.0, help='偏航角速度 rad/s，逆时针为正')
    parser.add_argument('--duration', type=float, default=3.0, help='行走时长 s')
    parser.add_argument('--period', type=float, default=0.1, help='Move 的调用间隔 s，须小于 0.5')
    parser.add_argument('--transition-timeout', type=float, default=15.0,
                        help='等待起立、进入运动、趴下完成的时限 s')
    args = parser.parse_args(argv)
    if not 0.0 < args.period < 0.5:
        parser.error('--period 须大于 0、小于 0.5')
    return args


def main(argv=None):
    args = parse_args(argv)
    # rclpy 缺省的信号处理在 Ctrl-C 时关闭上下文，此后无法再调用服务交还机器人
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGINT, on_sigint)
    node = rclpy.create_node('m7w_sport_walk')
    client = SportClient(node)
    result = 0
    started = [False]  # 只交还本程序起立的机器人，不动别人正在使用的机器人
    try:
        if not client.wait_for_service(5.0):
            print('5 s 内未发现 /api/sport', file=sys.stderr)
            return 2
        moves = walk(client, args.vx, args.vy, args.vyaw, args.duration, args.period,
                     args.transition_timeout, started)
        print(f'行走完成，Move 调用 {moves} 次')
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
