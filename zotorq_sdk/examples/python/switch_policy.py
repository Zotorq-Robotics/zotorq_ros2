#!/usr/bin/env python3
"""策略切换示例：在待机状态下以 SwitchPolicy 选择运控策略槽位，并读回确认。

只在待机且无错误时发送 SwitchPolicy；受理后等待 /lf/sportmodestate 的 policy_slot 变为所选
槽位，再以 GetState 核对。所选槽位在下次进入运动时生效。本示例不起立、不运动。

    ros2 run zotorq_sdk switch_policy --slot 1
"""

import argparse
import sys

import rclpy
from zotorq_sdk.sport_client import (
    CALLER_LOCKED, CallTimeout, GUARD_LIMITED, INVALID_PARAM, MAX_POLICY_SLOT, NOT_INITIALIZED, OK,
    SportClient, STANDBY, STATE_NOT_ALLOWED)

REJECTIONS = {
    INVALID_PARAM: '参数非法',
    NOT_INITIALIZED: '所选槽位未配置或未加载，或运控尚未就绪',
    STATE_NOT_ALLOWED: '当前状态不允许切换',
    GUARD_LIMITED: '整机限制（电量过低等）禁止所选槽位',
    CALLER_LOCKED: '遥控器已急停，须由遥控器解除',
}


class StepFailed(Exception):
    pass


def switch(client, slot, confirm_timeout):
    """切换到槽位 slot 并读回确认；返回切换前的槽位。"""
    if not client.spin_until(lambda: client.state is not None, 5.0):
        raise StepFailed('5 s 内未收到 /lf/sportmodestate')
    s = client.state
    if s.mode != STANDBY or s.error_code != 0:
        raise StepFailed(f'起始状态须为待机且无错误：mode={s.mode} error_code={s.error_code}')
    before = s.policy_slot

    code = client.switch_policy(slot)
    if code != OK:
        reason = REJECTIONS.get(code, '被拒绝')
        raise StepFailed(f'SwitchPolicy 返回 {code}：{reason}')

    if not client.spin_until(lambda: client.state.policy_slot == slot, confirm_timeout):
        raise StepFailed(f'{confirm_timeout} s 内 SportModeState.policy_slot 未变为 {slot}：'
                         f'当前为 {client.state.policy_slot}')
    code, state = client.get_state()
    if code != OK or state is None:
        raise StepFailed(f'GetState 失败，header.code={code}')
    if state.get('policy_slot') != slot:
        raise StepFailed(f'GetState 的 policy_slot 为 {state.get("policy_slot")}，与所选 {slot} 不符')
    return before


def parse_args(argv):
    parser = argparse.ArgumentParser(description='M7W 策略切换示例')
    parser.add_argument('--slot', type=int, required=True,
                        help=f'目标策略槽位号，0–{MAX_POLICY_SLOT}，可用槽位随机型与配置而定')
    parser.add_argument('--confirm-timeout', type=float, default=2.0,
                        help='受理后等待 SportModeState 读回所选槽位的时限 s')
    args = parser.parse_args(argv)
    if not 0 <= args.slot <= MAX_POLICY_SLOT:
        parser.error(f'--slot 须在 0–{MAX_POLICY_SLOT} 之间')
    if not args.confirm_timeout > 0.0:
        parser.error('--confirm-timeout 须大于 0')
    return args


def main(argv=None):
    args = parse_args(argv)
    rclpy.init()
    node = rclpy.create_node('m7w_switch_policy')
    client = SportClient(node)
    try:
        if not client.wait_for_service(5.0):
            print('5 s 内未发现 /api/sport', file=sys.stderr)
            return 2
        before = switch(client, args.slot, args.confirm_timeout)
        print(f'策略槽位 {before} → {args.slot}，下次进入运动时生效')
        return 0
    except (StepFailed, CallTimeout) as error:
        print(error, file=sys.stderr)
        return 1
    except KeyboardInterrupt:
        return 130
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    sys.exit(main())
