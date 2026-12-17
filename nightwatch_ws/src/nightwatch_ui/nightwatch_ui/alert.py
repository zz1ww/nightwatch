# 报警推送（负责人：P0）
# 支持飞书 / 企业微信 群机器人 webhook；未配置时静默禁用。
#
# 环境变量：
#   NIGHTWATCH_WEBHOOK  飞书或企业微信群机器人地址
#
# 设计：ROS 回调里只入队（push），由后台守护线程发 HTTP，绝不阻塞 spin。

import logging
import os
import queue
import threading
import time

try:
    import requests
except ImportError:      # Windows 上跑单测时可能没有 requests
    requests = None

log = logging.getLogger('nightwatch_ui.alert')


def build_payload(webhook, text):
    """按 webhook 域名生成飞书或企业微信的文本消息体。"""
    url = str(webhook or '')
    if 'qyapi.weixin.qq.com' in url:
        return {'msgtype': 'text', 'text': {'content': text}}
    return {'msg_type': 'text', 'content': {'text': text}}


class AlertDispatcher:

    def __init__(self, webhook=None, auto_start=True):
        self.webhook = (webhook if webhook is not None
                        else os.environ.get('NIGHTWATCH_WEBHOOK', '')).strip()
        self._queue = queue.Queue(maxsize=100)
        self._thread = None
        if self.webhook and auto_start:
            self._thread = threading.Thread(
                target=self._run, name='alert-push', daemon=True)
            self._thread.start()

    def enabled(self):
        return bool(self.webhook)

    def push(self, text):
        """非阻塞入队；队列满或未配置时返回 False。"""
        if not self.webhook or not text:
            return False
        try:
            self._queue.put_nowait(text)
            return True
        except queue.Full:
            return False

    def _run(self):
        while True:
            text = self._queue.get()
            self._send(text)

    def _send(self, text):
        if requests is None:
            log.warning('未安装 requests，无法推送')
            return False
        payload = build_payload(self.webhook, text)
        for attempt in range(2):
            try:
                resp = requests.post(self.webhook, json=payload, timeout=3)
                if 200 <= resp.status_code < 300:
                    return True
                log.warning('webhook 返回 %s', resp.status_code)
            except Exception as exc:
                log.warning('webhook 发送失败: %s', exc)
            if attempt == 0:
                time.sleep(1.0)
        return False
