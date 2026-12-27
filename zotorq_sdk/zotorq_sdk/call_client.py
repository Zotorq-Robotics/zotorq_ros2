"""`zotorq_api/srv/Call` 的通用 Python 客户端封装。

封装 `header.id` 生成、`header.api_id` 设置、`parameter` 的 JSON 序列化、限时等待、
超时清理与应答 `header.id/api_id` 核对。具体服务的客户端（如 `SportClient`）在此之上增加
类型化的参数构建与方法封装。
"""

import itertools
import json
import time

import rclpy
from zotorq_api.srv import Call


class CallTimeout(Exception):
    """在时限内没有收到应答。状态未知，须先查状态再决定是否重发。"""


class CallClient:
    """通用 Call.srv 客户端：按 api_id 调用方法，参数与返回数据均为 JSON 字符串。"""

    def __init__(self, node, service='/api/sport'):
        self._node = node
        self._client = node.create_client(Call, service)
        # 以时间戳为前缀生成请求 id，避免不同进程的请求 id 相同
        self._ids = itertools.count(int(time.time() * 1000) << 16)

    def wait_for_service(self, timeout):
        return self._client.wait_for_service(timeout_sec=timeout)

    def call(self, api_id, params=None, timeout=2.0):
        """调用一个方法，返回 (header.code, data)。超时抛出 CallTimeout。"""
        request = Call.Request()
        request.header.id = next(self._ids)
        request.header.api_id = int(api_id)
        request.parameter = '' if params is None else json.dumps(params)
        future = self._client.call_async(request)
        rclpy.spin_until_future_complete(self._node, future, timeout_sec=timeout)
        if not future.done():
            self._client.remove_pending_request(future)
            raise CallTimeout(f'api_id {int(api_id)} 在 {timeout} s 内无应答')
        header = future.result().header
        if header.id != request.header.id or header.api_id != request.header.api_id:
            raise RuntimeError('应答与请求不对应')
        return header.code, future.result().data
