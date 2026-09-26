# -*- coding: utf-8 -*-
"""桥维护态（让出串口给烧录）的回归测试 —— 不需要硬件。

背景：v2.1.0 首次实测时，POST /esp/flash 会让桥永久卡在 phase=holding。
根因是锁顺序倒置：hold_port() 持 _ser_lock 再调 _drop_serial()（要 _lock），
而 reader 线程处理数据时要 _lock —— 两线程成环互等。本测试用"假 serial 模块"
在本机复现该场景，锁序一旦回退就会失败（而不是等实机卡死才发现）。

跑法（无第三方依赖）：
    cd firmware/maixcam-chassis && python tests/test_bridge_maintenance.py
退出码 0 = 通过。
"""

import os
import queue
import sys
import threading
import time
import types

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))


class FakeSerial:
    """最小 pyserial 替身：read() 立即返回预置数据（reader 随后要拿 _lock）。"""

    def __init__(self, port, *a, **kw):
        self.port = port
        self._open = True
        self._chunks = [b"[Z] A1 STATUS=0x03\r\n", b"[C!] TX fail id=0x100\r\n"]
        self._i = 0

    def read(self, n=1):
        if self._chunks:
            chunk = self._chunks.pop(0)
            self._i += 1
            return chunk
        time.sleep(0.01)
        return b""

    def write(self, data):
        return len(data)

    def close(self):
        self._open = False

    @property
    def closed(self):
        return not self._open


# 注册假 serial：bridge.py 是在 import 时 try/except 抓 serial 的，必须先注入
fake_mod = types.ModuleType("serial")
fake_mod.Serial = FakeSerial
sys.modules["serial"] = fake_mod

import app.bridge as bridge_mod          # noqa: E402
from app.bridge import Bridge            # noqa: E402

FAILURES = []


def check(cond, msg):
    print(("  [OK]   " if cond else "  [FAIL] ") + msg)
    if not cond:
        FAILURES.append(msg)


def call_with_timeout(fn, timeout, label):
    """在子线程里调用 fn，超时即视为卡死（返回 None）。"""
    out = queue.Queue()

    def run():
        try:
            out.put(("ret", fn()))
        except Exception as exc:        # noqa: BLE001
            out.put(("exc", repr(exc)))

    th = threading.Thread(target=run, daemon=True)
    th.start()
    th.join(timeout)
    if th.is_alive():
        print("  [FAIL] %s 在 %.1fs 内没有返回（死锁）" % (label, timeout))
        FAILURES.append(label + " 死锁")
        return None
    kind, value = out.get()
    if kind == "exc":
        print("  [FAIL] %s 抛异常：%s" % (label, value))
        FAILURES.append(label)
        return None
    return value


def main():
    print("== 1) 维护态让出串口：hold_port 不得与 reader 死锁 ==")
    b = Bridge()
    # Windows/桌面没有 /dev/ttyACM*：直接指定假端口，其余逻辑全用真代码
    b.find_port = lambda: "/dev/fake-ttyACM0"
    b.start()
    time.sleep(0.6)                      # 等 reader 打开假串口并处理数据
    check(b._ser is not None, "reader 已打开串口")
    check(b.link["open"] is True, "对外状态 open=True")

    got = call_with_timeout(b.hold_port, 3.0, "hold_port()")
    check(got is True, "hold_port() 返回 True（成功让出）")
    check(b._maintenance is True, "维护标志已置位")
    check(b._ser is None, "串口句柄已关闭（_ser is None）")
    check(b.link["open"] is False, "对外状态 open=False")
    check(b.link["port"] is None, "对外 port 已清空")
    check(b.wait_port_closed(1.0), "port_closed 事件已置位（烧录方可安全接管）")

    # 维护期内：命令必须被明确拒绝，不能假装写成功
    written, acked, status = b.send("MOVE_TO(1,1)", b"\xaa\x02\xfe\x07")
    check((written, acked, status) == (False, False, "maintenance"),
          "维护期命令被拒绝且带 maintenance 标记")

    print("== 2) reader 在维护期不得抢回串口 ==")
    time.sleep(1.6)                      # 跨过 SERIAL_RETRY_S，看 reader 会不会重开
    check(b._ser is None, "维护期 reader 没有重开串口")

    print("== 3) release_port 后 reader 自动重连 ==")
    check(b.release_port() is True, "release_port() 返回 True")
    deadline = time.time() + 4
    while time.time() < deadline and b._ser is None:
        time.sleep(0.1)
    check(b._ser is not None, "维护解除后 reader 自动重连")
    check(b.wait_port_closed(0.2) is False, "重连后 port_closed 已复位")

    b.stop()
    time.sleep(0.2)

    print("== 结果 ==")
    if FAILURES:
        print("FAIL: %d 项未通过 -> %s" % (len(FAILURES), FAILURES))
        return 1
    print("PASS: 维护态让出/收回串口行为符合预期（无死锁）")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
