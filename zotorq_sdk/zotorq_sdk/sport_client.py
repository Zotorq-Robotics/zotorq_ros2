"""/api/sport 客户端封装：调用封装与运动状态读取。

在 `CallClient` 之上增加 `/api/sport` 的 api_id/错误码常量、`get_state`/`move`/`switch_policy`
与 `wait_mode` 等等待动作完成的辅助方法；同时订阅 `/lf/sportmodestate` 保存最新一帧状态。
"""

import json
import time

import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy
from zotorq_api import common, sport
from zotorq_sdk.call_client import CallClient, CallTimeout
from zotorq_msgs.msg import SportModeState

API = sport.api_id
OK = int(common.code.OK)
INVALID_PARAM = int(common.code.INVALID_PARAM)
NOT_INITIALIZED = int(sport.code.NOT_INITIALIZED)
STATE_NOT_ALLOWED = int(sport.code.STATE_NOT_ALLOWED)
GUARD_LIMITED = int(sport.code.GUARD_LIMITED)
CALLER_LOCKED = int(sport.code.CALLER_LOCKED)

MAX_POLICY_SLOT = 255  # policy_slot 为 uint8

STANDBY = SportModeState.MODE_STANDBY
STAND_UP = SportModeState.MODE_STAND_UP
DEFAULT_MODE = SportModeState.MODE_DEFAULT
PASSIVE = SportModeState.MODE_PASSIVE


class SportClient(CallClient):
    """`/api/sport` 的最小调用封装：限时调用、按 header.id 核对应答、读取运动状态。"""

    def __init__(self, node, service='/api/sport'):
        super().__init__(node, service)
        self.state = None  # 最近一帧 SportModeState
        node.create_subscription(
            SportModeState, '/lf/sportmodestate', self._on_state,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))

    def _on_state(self, msg):
        self.state = msg

    def get_state(self, timeout=2.0):
        code, data = self.call(API.GET_STATE, timeout=timeout)
        return code, (json.loads(data) if code == OK and data else None)

    def move(self, vx, vy, vyaw, timeout=1.0):
        code, _ = self.call(API.MOVE, {'vx': vx, 'vy': vy, 'vyaw': vyaw}, timeout=timeout)
        return code

    def switch_policy(self, slot, timeout=2.0):
        """切换运控策略槽位（SwitchPolicy），返回 header.code。

        受理只表示槽位已选定，以 `SportModeState.policy_slot` 或 GetState 读回确认。
        slot 须为 0–255 的整数，否则在本端抛出异常，不发送请求。
        """
        if isinstance(slot, bool) or not isinstance(slot, int):
            raise TypeError(f'policy_slot 须为整数：{slot!r}')
        if not 0 <= slot <= MAX_POLICY_SLOT:
            raise ValueError(f'policy_slot 须在 0–{MAX_POLICY_SLOT} 之间：{slot}')
        code, _ = self.call(API.SWITCH_POLICY, {'policy_slot': slot}, timeout=timeout)
        return code

    def spin_until(self, condition, timeout):
        """处理回调直到 condition() 为真；超时返回 False。"""
        deadline = time.monotonic() + timeout
        while not condition():
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                return False
            rclpy.spin_once(self._node, timeout_sec=min(remaining, 0.05))
        return True

    def wait_mode(self, mode, timeout, progress_done=False):
        """等待 mode（及 progress 为 1）；进入阻尼时提前返回 False。"""
        def reached():
            s = self.state
            return s is not None and (
                s.mode == PASSIVE and mode != PASSIVE
                or s.mode == mode and (not progress_done or s.progress >= 1.0))
        if not self.spin_until(reached, timeout):
            return False
        return self.state.mode == mode


__all__ = [
    'API', 'OK', 'INVALID_PARAM', 'NOT_INITIALIZED', 'STATE_NOT_ALLOWED', 'GUARD_LIMITED',
    'CALLER_LOCKED', 'MAX_POLICY_SLOT', 'STANDBY', 'STAND_UP', 'DEFAULT_MODE', 'PASSIVE',
    'CallClient', 'CallTimeout', 'SportClient',
]
