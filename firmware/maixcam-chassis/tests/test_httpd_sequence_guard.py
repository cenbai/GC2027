#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""桥级「序列忙保护」回归（Lead 2026-10-25 事故后裁决）。

断言：
1) 序列/长动作执行中（sequence.SEQ_LOCK 被占）时，所有会向固件发帧的 POST
   （/move /turn /servo /align_station /turn_meas /station_heading /imu_calib
   /calibrate /arm_cam /fallback_station /goto 调试执行 /run 赛时一键）一律
   409 + rejected_by=concurrency，且 bridge.send() 调用次数 == 0（未发任何帧、未排队）；
   忙的判据覆盖两条通路：SEQ_LOCK（/goto 同步执行）与本机序列执行器 routine（/run 等）；
2) /stop（急停）在忙时仍放行（恰发 1 帧）；
3) 序列结束后同一批端点恢复 200 且正常发帧。

运行：cd firmware/maixcam-chassis && python tests/test_httpd_sequence_guard.py
"""
import json
import os
import sys
import threading
import urllib.error
import urllib.request

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))

from app import httpd, params, sequence  # noqa: E402


class MockBridge(object):
    def __init__(self):
        self.sends = []

    def send(self, name, payload):
        self.sends.append((name, bytes(payload)))
        return (True, True, 1)          # written, acked, status=1(已受理)

    def count_http(self):
        pass

    def snapshot(self):
        return {}


def _post(port, path, body):
    req = urllib.request.Request("http://127.0.0.1:%d%s" % (port, path),
                                 data=json.dumps(body).encode(),
                                 headers={"Content-Type": "application/json"},
                                 method="POST")
    try:
        with urllib.request.urlopen(req, timeout=5) as resp:
            return resp.status, json.loads(resp.read())
    except urllib.error.HTTPError as exc:
        return exc.code, json.loads(exc.read())


BUSY_CASES = [
    ("/move", {"tx": 100, "ty": 0}),
    ("/turn", {"heading_deg": 90}),
    ("/servo", {"id": 0, "angle_deg": 90}),
    ("/align_station", {"op": 0}),
    ("/turn_meas", {"op": 1}),
    ("/station_heading", {"heading_deg": 0}),
    ("/imu_calib", {}),
    ("/calibrate", {"x": 2250, "y": 150, "heading_deg": 180}),
    ("/arm_cam", {"mode": 0}),
    ("/fallback_station", {"station_id": 1}),
    ("/goto", {"zone": 1, "steps": [{"turn": 90}]}),
    ("/run", {"zone": 1}),
]
IDLE_CASES = BUSY_CASES[:5]


def main():
    fails = []
    old_bind, old_port = params.HTTP_BIND, params.HTTP_PORT
    params.HTTP_BIND, params.HTTP_PORT = "127.0.0.1", 0
    bridge = MockBridge()
    srv = httpd.make_server(bridge, object())
    thread = threading.Thread(target=srv.serve_forever, daemon=True)
    thread.start()
    port = srv.server_address[1]
    try:
        # ── 1) 忙：全部 409 + 0 帧 ──
        sequence.SEQ_LOCK.acquire()
        try:
            for path, body in BUSY_CASES:
                st, js = _post(port, path, body)
                if st != 409 or js.get("rejected_by") != "concurrency":
                    fails.append("busy %s -> %s %r" % (path, st, js))
            if bridge.sends:
                fails.append("忙时仍有 serial 写：%r" % (bridge.sends,))
            # ── 2) 急停放行：恰 1 帧 ──
            st, js = _post(port, "/stop", {})
            if st != 200 or js.get("ok") is not True:
                fails.append("/stop 忙时应放行：%s %r" % (st, js))
            if len(bridge.sends) != 1:
                fails.append("/stop 忙时应恰写 1 帧，实际 %d" % len(bridge.sends))
        finally:
            sequence.SEQ_LOCK.release()
        # ── 3) 空闲恢复 200 + 正常发帧 ──
        before = len(bridge.sends)
        for path, body in IDLE_CASES:
            st, js = _post(port, path, body)
            if st != 200 or js.get("ok") is not True:
                fails.append("idle %s -> %s %r" % (path, st, js))
        wrote = len(bridge.sends) - before
        if wrote != len(IDLE_CASES):
            fails.append("空闲后应写 %d 帧，实际 %d" % (len(IDLE_CASES), wrote))
    finally:
        srv.shutdown()
        srv.server_close()
        thread.join(timeout=2.0)
        params.HTTP_BIND, params.HTTP_PORT = old_bind, old_port
    if fails:
        print("FAIL test_httpd_sequence_guard")
        for f in fails:
            print(" -", f)
        return 1
    print("PASS test_httpd_sequence_guard")
    return 0


if __name__ == "__main__":
    sys.exit(main())
