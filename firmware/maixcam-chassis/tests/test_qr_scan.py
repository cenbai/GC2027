#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""二维码扫码纯逻辑：MaixPy 相机替身，验证非法码跳过、合法码返回。"""
import os
import sys
import types

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))

from app import qr_scan
from app.task_code import TaskCode


class _QR(object):
    def __init__(self, payload):
        self._payload = payload

    def payload(self):
        return self._payload


class _Image(object):
    def __init__(self, payloads):
        self._payloads = payloads

    def find_qrcodes(self):
        return [_QR(x) for x in self._payloads]


class _Camera(object):
    def __init__(self):
        self.frames = [
            _Image(["bad"]),
            _Image(["156+123+516+231"]),
        ]
        self.closed = False

    def read(self):
        if self.frames:
            return self.frames.pop(0)
        return _Image(["156+123+516+231"])

    def close(self):
        self.closed = True


def main():
    fake_camera = _Camera()
    fake_maix = types.ModuleType("maix")
    fake_maix.camera = types.SimpleNamespace(Camera=lambda w, h: fake_camera)
    sys.modules["maix"] = fake_maix
    statuses = []
    task = qr_scan.scan_task_code(on_status=statuses.append)
    if not isinstance(task, TaskCode) or task.text != "156+123+516+231":
        print("FAIL test_qr_scan: 未返回合法任务码", task)
        return 1
    if not fake_camera.closed:
        print("FAIL test_qr_scan: 相机未关闭")
        return 1
    if not any("非法" in s for s in statuses):
        print("FAIL test_qr_scan: 没有记录非法码状态")
        return 1
    print("PASS test_qr_scan")
    return 0


if __name__ == "__main__":
    sys.exit(main())
