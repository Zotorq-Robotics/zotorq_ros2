#!/usr/bin/env python3
"""行走中换策略示例：以一个策略走一段，停下，切换到另一个策略，再走，用于应对不同地形。

起立、进入运动后以当前槽位行走 --duration 秒，然后对 --slots 依次：停车、SwitchPolicy、读回确认、
行走。走完后停车、趴下。策略切换后运控有一段过渡（约 1 s），期间不跟随速度指令，故切换前后各停车
--settle 秒。被拒绝、超时、进入阻尼或按下 Ctrl-C 时停止，并在退出前调用 StopMove，机器人站立或运动中
时再调用 StandDown 交还，槽位恢复为起始值。被遥控器接管或急停之后不再发送任何请求，机器人由操作者
处置。可用槽位随机型与配置而定；起始槽位为当前所选槽位。

    ros2 run zotorq_sdk walk_switch_policy --vx 0.2 --slots 2 0
"""

import argparse
import signal
import sys
import time

import rclpy
from rclpy.signals import SignalHandlerOptions
from zotorq_sdk.sport_client import (
    API, CALLER_LOCKED, CallTimeout, DEFAULT_MODE, MAX_POLICY_SLOT, OK, PASSIVE, SportClient,
    STAND_UP, STANDBY, STATE_NOT_ALLOWED)


class StepFailed(Exception):
    pass


class ControlLost(StepFailed):
    """被遥控器接管或急停：控制权已不在本程序，不得再请求停车、切换或趴下。"""


class Interrupted(Exception):
    """按下 Ctrl-C。"""


# 第一次 Ctrl-C 只置位，由主流程在两次回调处理之间检查，再停车并趴下（同 sport_walk 示例）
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


def wait_or_fail(client, name, mode, timeout, progress_done=False):
    """与 SportClient.wait_mode 相同，但分段等待，以便及时响应 Ctrl-C；未达到时抛出 StepFailed。"""
    deadline = time.monotonic() + timeout
    while True:
        raise_if_interrupted()
        if client.wait_mode(mode, 0.1, progress_done):
            return
        s = client.state
        if (s is not None and s.mode == PASSIVE) or time.monotonic() >= deadline:
            detail = '未收到运动状态' if s is None else f'mode={s.mode} error_code={s.error_code}'
            raise StepFailed(f'等待{name}失败：{detail}')


def drive(client, velocity, duration, period):
    """以 period 为间隔调用 Move 持续 duration 秒；零速即停车。"""
    end = time.monotonic() + duration
    next_call = time.monotonic()
    while time.monotonic() < end:
        raise_if_interrupted()
        code = client.move(*velocity)
        if code == STATE_NOT_ALLOWED:
            raise ControlLost('Move 返回 4206：已被遥控接管或已离开运动状态')
        if code == CALLER_LOCKED:
            raise ControlLost('Move 返回 4208：遥控器已急停，须由遥控器解除')
        if code != OK:
            raise StepFailed(f'Move 被拒绝，header.code={code}')
        next_call += period
        client.spin_until(lambda: time.monotonic() >= next_call, period)


def switch(client, slot, confirm_timeout):
    """切换到槽位 slot，等 SportModeState 读回。"""
    raise_if_interrupted()
    code = client.switch_policy(slot)
    if code != OK:
        raise StepFailed(f'SwitchPolicy({slot}) 被拒绝，header.code={code}')
    if not client.spin_until(lambda: client.state.policy_slot == slot, confirm_timeout):
        raise StepFailed(f'{confirm_timeout} s 内 SportModeState.policy_slot 未变为 {slot}：'
                         f'当前为 {client.state.policy_slot}')


def walk_and_switch(client, args, started):
    """执行一次完整流程。started[0] 在 StandUp 受理后置为起始槽位。"""
    if not client.spin_until(lambda: client.state is not None, 5.0):
        raise StepFailed('5 s 内未收到 /lf/sportmodestate')
    s = client.state
    if s.mode != STANDBY or s.error_code != 0:
        raise StepFailed(f'起始状态须为待机且无错误：mode={s.mode} error_code={s.error_code}')
    initial = s.policy_slot

    raise_if_interrupted()
    require_ok(client, 'StopMove', API.STOP_MOVE)  # 确认此前已结束的遥控接管
    require_ok(client, 'StandUp', API.STAND_UP)
    started[0] = initial
    wait_or_fail(client, '站稳', STAND_UP, args.transition_timeout, progress_done=True)
    require_ok(client, 'EnterLocomotion', API.ENTER_LOCOMOTION)
    wait_or_fail(client, '进入运动', DEFAULT_MODE, args.transition_timeout)

    velocity, halt = (args.vx, args.vy, args.vyaw), (0.0, 0.0, 0.0)
    slot = initial
    drive(client, halt, args.settle, args.period)
    print(f'槽位 {slot}：行走 {args.duration} s')
    drive(client, velocity, args.duration, args.period)
    for target in args.slots:
        drive(client, halt, args.settle, args.period)
        print(f'停车，切换策略槽位 {slot} → {target}')
        switch(client, target, args.confirm_timeout)
        slot = target
        drive(client, halt, args.settle, args.period)
        print(f'槽位 {slot}：行走 {args.duration} s')
        drive(client, velocity, args.duration, args.period)
    drive(client, halt, args.settle, args.period)


def hand_back(client, initial, transition_timeout):
    """停车、趴下、恢复起始槽位。尽力而为：每一步失败只报告。返回是否已回到待机。"""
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
        if not client.wait_mode(STANDBY, transition_timeout):
            print('未回到待机，请确认机器人状态', file=sys.stderr)
            return False
        if client.state.policy_slot != initial:
            print(f'槽位恢复为 {initial}：SwitchPolicy', client.switch_policy(initial))
        return True
    except CallTimeout as error:
        print(f'交还时调用超时：{error}', file=sys.stderr)
        return False


def parse_args(argv):
    parser = argparse.ArgumentParser(description='M7W 行走中换策略示例')
    parser.add_argument('--slots', type=int, nargs='+', required=True,
                        help='依次切换到的策略槽位号，例如 2 0')
    parser.add_argument('--vx', type=float, default=0.0, help='前进速度 m/s')
    parser.add_argument('--vy', type=float, default=0.0, help='横移速度 m/s，向左为正')
    parser.add_argument('--vyaw', type=float, default=0.0, help='偏航角速度 rad/s，逆时针为正')
    parser.add_argument('--duration', type=float, default=3.0, help='每段行走时长 s')
    parser.add_argument('--settle', type=float, default=1.5,
                        help='切换前后各停车的时长 s，不小于 0.5')
    parser.add_argument('--period', type=float, default=0.1, help='Move 的调用间隔 s，须小于 0.5')
    parser.add_argument('--confirm-timeout', type=float, default=2.0,
                        help='切换受理后等待读回的时限 s')
    parser.add_argument('--transition-timeout', type=float, default=15.0,
                        help='等待起立、进入运动、趴下完成的时限 s')
    args = parser.parse_args(argv)
    if not all(0 <= slot <= MAX_POLICY_SLOT for slot in args.slots):
        parser.error(f'--slots 须在 0–{MAX_POLICY_SLOT} 之间')
    if not args.settle >= 0.5:
        parser.error('--settle 不得小于 0.5')
    if not 0.0 < args.period < 0.5:
        parser.error('--period 须大于 0、小于 0.5')
    return args


def main(argv=None):
    args = parse_args(argv)
    # rclpy 缺省的信号处理在 Ctrl-C 时关闭上下文，此后无法再调用服务交还机器人
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGINT, on_sigint)
    node = rclpy.create_node('m7w_walk_switch_policy')
    client = SportClient(node)
    result = 0
    started = [None]  # 起始槽位；只交还本程序起立的机器人
    try:
        if not client.wait_for_service(5.0):
            print('5 s 内未发现 /api/sport', file=sys.stderr)
            return 2
        walk_and_switch(client, args, started)
    except ControlLost as error:
        print(f'{error}。已停止发送，机器人由操作者处置', file=sys.stderr)
        started[0] = None
        result = 1
    except (StepFailed, CallTimeout) as error:
        print(error, file=sys.stderr)
        result = 1
    except (Interrupted, KeyboardInterrupt):
        print('已中断，停车并趴下；再次按 Ctrl-C 立即退出', file=sys.stderr)
        result = 130
    finally:
        try:
            if (started[0] is not None and client.state is not None
                    and client.state.mode != PASSIVE):
                if not hand_back(client, started[0], args.transition_timeout):
                    result = result or 1
        except KeyboardInterrupt:
            print('交还被中断，请人工确认机器人状态', file=sys.stderr)
            result = 130
        node.destroy_node()
        rclpy.try_shutdown()
    if result == 0:
        print('完成')
    return result


if __name__ == '__main__':
    sys.exit(main())
