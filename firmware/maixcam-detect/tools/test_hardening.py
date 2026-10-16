# -*- coding: utf-8 -*-
"""安全检查补丁的主机回归：故障可见 + 恢复路径存在（不需要硬件）。

红线对照：这里每一项都是在验证"故障之后仍然继续推进"，而不是"多久算失败"。
"""
import io, os, sys, types, contextlib

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))  # = app 所在目录

# 注入假 maix，使 _reopen_camera 的 import 在桌面可执行（验证重建确实发生）
fake_maix = types.ModuleType("maix"); fake_cam = types.ModuleType("maix.camera"); fake_img = types.ModuleType("maix.image")
class FakeCamera:
    built = 0; fail = False
    def __init__(self, *a, **k):
        FakeCamera.built += 1
        if FakeCamera.fail: raise RuntimeError("vi init failed (injected)")
        self.closed = False; self.reads = 0
    def read(self): self.reads += 1; return object()
    def close(self): self.closed = True
class _Fmt: FMT_RGB888 = 1
fake_cam.Camera = FakeCamera; fake_img.Format = _Fmt
fake_maix.camera = fake_cam; fake_maix.image = fake_img
sys.modules.update({"maix": fake_maix, "maix.camera": fake_cam, "maix.image": fake_img})

from app import detect_stream as mod
from app import arm_uart, params

R = []
def check(n, c, d=""):
    R.append((n, bool(c))); print("[%s] %s %s" % ("PASS" if c else "FAIL", n, d))

class Cam:
    def __init__(self, mode="ok"): self.mode = mode; self.reads = 0; self.closed = False
    def read(self):
        self.reads += 1
        if self.mode == "raise": raise RuntimeError("vi get frame timeout")
        if self.mode == "none": return None
        return object()
    def close(self): self.closed = True
class Det:
    def __init__(self): self.calls = 0; self.labels = []
    def load(self): return self
    def detect(self, img): self.calls += 1; return [], [], 1.0
class U:
    def __init__(self, poll="raise"): self.poll_mode = poll; self.sent = []; self.closed = False
    def open(self): return True
    def send(self, k, b=b""): self.sent.append((k, bytes(b))); return True
    def poll(self):
        if self.poll_mode == "raise": raise RuntimeError("uart hard failure")
    def close(self): self.closed = True

def mk(cam="ok", uart=None):
    d = mod.DetectOnly(show_display=False)
    d._detector_ready = True; d._detector = Det(); d._cam = Cam(cam); d._uart = uart
    return d

print("=== 1) 链路 poll 异常：不再冒泡，流水线继续，且给出重开恢复路径 ===")
u = U("raise"); d = mk(uart=u); params.UART_ENABLE = True
buf = io.StringIO()
with contextlib.redirect_stdout(buf): d.step(None)
check("1a poll 异常未冒出 step()", True)
check("1b _link_err 已计数", d._link_err == 1, "_link_err=%d" % d._link_err)
check("1c 链路已丢弃 -> 下一步会 _open_link（恢复路径）", d._uart is None)
check("1d 相机本拍仍被读到（流水线没被带走）", d._cam.reads == 1, "cam.reads=%d" % d._cam.reads)
check("1e 日志留下故障现场", "poll 异常" in buf.getvalue())

print()
print("=== 2) 取帧异常：计数 + 连续 5 次触发重建相机（恢复路径，不放弃） ===")
FakeCamera.built = 0
d = mk(cam="raise")
buf = io.StringIO()
with contextlib.redirect_stdout(buf):
    for _ in range(5): d.step(None)
check("2a 异常被计数", d._cam_err == 5, "cam_err=%d" % d._cam_err)
check("2b 已重建相机", d._cam_reopen == 1 and FakeCamera.built == 1,
      "reopen=%d built=%d" % (d._cam_reopen, FakeCamera.built))
check("2c 重建后继续推进，无异常冒出", "重建相机" in buf.getvalue() and "取帧异常" in buf.getvalue())

print()
print("=== 3) 取帧 None：可见（旧代码完全静默） ===")
d = mk(cam="none"); FakeCamera.built = 0; d._cam = Cam("none")
buf = io.StringIO()
with contextlib.redirect_stdout(buf):
    for _ in range(3): d.step(None)
check("3a 计数 cam_none", d._cam_none == 3, "cam_none=%d" % d._cam_none)
check("3b 无异常冒出且仍继续推进", True)
d2 = mk(cam="none"); d2._cam = Cam("none"); d2._health_ms = 0.0
buf = io.StringIO()
with contextlib.redirect_stdout(buf): d2._health_log(1e9)
check("3c 健康行含 rss 与各路计数", "[health]" in buf.getvalue() and "rss=" in buf.getvalue(),
      buf.getvalue().strip().splitlines()[0][:88] if buf.getvalue().strip() else "")

print()
print("=== 4) 非法 CAPTURE_MODE：忽略并 ACK 实际生效模式 ===")
d = mk(cam="ok", uart=U("quiet"))
buf = io.StringIO()
with contextlib.redirect_stdout(buf): d._on_msg(arm_uart.MSG_CMD_CAPTURE_MODE, bytes([200]), 0)
check("4a 非法值未被采纳", d._cap_mode == 0, "cap_mode=%d" % d._cap_mode)
ack = [b for k, b in d._uart.sent if k == arm_uart.MSG_ACK]
check("4b ACK 回实际生效模式 0", ack and ack[-1] == bytes([arm_uart.MSG_CMD_CAPTURE_MODE, 0]), "ack=%r" % (ack,))
d._on_msg(arm_uart.MSG_CMD_CAPTURE_MODE, bytes([1]), 0)
check("4c 合法值 1 仍正常生效", d._cap_mode == 1, "cap_mode=%d" % d._cap_mode)

print()
print("=== 5) teardown 显式 close 相机/显示 ===")
d = mk(cam="ok", uart=U("quiet")); cam = d._cam
buf = io.StringIO()
with contextlib.redirect_stdout(buf): d.teardown(None)
check("5a camera.close() 被调用", cam.closed is True)
check("5b _uart 已置 None", d._uart is None)

print()
print("=== 6) 相机长期不可用：每拍都有重建尝试（不是等待、没有恢复路径） ===")
d = mk(cam="ok"); d._cam = None
FakeCamera.built = 0
with contextlib.redirect_stdout(io.StringIO()):
    d._next_cam_retry = 0.0; d.step(None)
check("6a 首次即重建成功", d._cam_reopen == 1 and d._cam is not None,
      "reopen=%d cam=%s" % (d._cam_reopen, type(d._cam).__name__))
FakeCamera.built = 0; FakeCamera.fail = True
d._cam = None; d._cam_reopen = 0
with contextlib.redirect_stdout(io.StringIO()):
    for _ in range(4):
        d._next_cam_retry = 0.0
        d.step(None)
check("6b 重建持续失败时每拍仍再试（不放弃、无上限）",
      d._cam_reopen == 4 and FakeCamera.built == 4,
      "reopen=%d built=%d" % (d._cam_reopen, FakeCamera.built))
check("6c 重建失败后状态仍可继续推进（cam=None 不是终态）", d._cam is None)
FakeCamera.fail = False

n = sum(1 for _, ok in R if not ok)
print()
print("总计 %d 项，失败 %d 项" % (len(R), n))
sys.exit(1 if n else 0)
