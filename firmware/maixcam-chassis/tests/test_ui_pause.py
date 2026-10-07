# -*- coding: utf-8 -*-
"""UI 任务期间暂停刷新的回归测试（离线，不需要 maix 硬件）。

验证：/run 序列执行期间 panel.step() 不重绘；结束后恢复。
这是 2026-10-07 "跑图跑一半就停"事故的**结构性对策**：
MaixCAM 单核 + 面板一帧 _compose ≈570ms ⇒ 与串口 reader 抢核 ⇒ ACK 超时。
用户定案：任务执行期间不更新 UI（实时监视走网页 :8080）。
"""
import os
import sys
import threading
import time

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from app import sequence  # noqa: E402

FAILS = []


def check(cond, msg):
    print(("  [OK]   " if cond else "  [FAIL] ") + msg)
    if not cond:
        FAILS.append(msg)


def main():
    print("== 1) sequence.is_active() 反映 SEQ_LOCK 真值 ==")
    check(sequence.is_active() is False, "空闲时为 False")
    held = threading.Event()
    release = threading.Event()

    def holder():
        with sequence.SEQ_LOCK:
            held.set()
            release.wait(5)

    t = threading.Thread(target=holder, daemon=True)
    t.start()
    held.wait(3)
    check(sequence.is_active() is True, "持有 SEQ_LOCK 时为 True（= 任务在执行）")
    release.set()
    t.join(3)
    check(sequence.is_active() is False, "释放后回到 False")

    print("== 2) 面板在任务期间跳过重绘（逻辑级）==")
    # 桌面没有 maix，先注入最小假 image（ui.Panel 只在 _compose 里用到它）。
    try:
        from app import ui
    except Exception as exc:
        print("  [SKIP] 无法 import app.ui：%s" % exc)
        print("")
        print("== 结果 ==")
        print("PASS: UI 暂停逻辑（第 2 节跳过）" if not FAILS else "FAIL: %s" % FAILS)
        return 0 if not FAILS else 1

    class _FakeImageModule:
        """最小假 image：只提供 Panel._compose 用到的 API。"""
        # 颜色常量（ui 里直接取属性）
        COLOR_RED = 1
        COLOR_YELLOW = 2
        COLOR_WHITE = 3
        COLOR_GREEN = 4
        COLOR_BLUE = 5
        COLOR_BLACK = 6
        class _Img:
            def __init__(self, w, h, fmt): self.w, self.h = w, h
            def draw_rect(self, *a, **k): pass
            def draw_line(self, *a, **k): pass
            def draw_string(self, *a, **k): pass
        class Format:
            FMT_RGB888 = 0
        @staticmethod
        def Image(w, h, fmt): return _FakeImageModule._Img(w, h, fmt)
        @staticmethod
        def Color(*a): return 0
        @staticmethod
        def string_size(*a, **k):
            class S:
                @staticmethod
                def width(): return 10
            return S()
        @staticmethod
        def load_font(*a, **k): pass
        @staticmethod
        def set_default_font(*a, **k): pass

    if ui.image is None:
        ui.image = _FakeImageModule()

    class FakeDisp:
        def __init__(self):
            self.shows = 0
        def width(self): return 640
        def height(self): return 480
        def show(self, img): self.shows += 1

    def _full_snapshot():
        """给面板一个字段完整的快照（_rows 会读很多 key，缺一个就 KeyError）。

        这里刻意用"字段齐全的空壳"而不是真实数据：本测试只验证
        "任务期间是否跳过重绘"，不验证渲染内容。
        """
        return {
            "x": 0, "y": 0, "heading_deg": 0.0,
            "moving": False, "calibrated": True, "radar_pose_ok": True,
            "connected": True, "uptime_s": 0,
            "serial": {"driver": True, "open": True, "port": "/dev/ttyACM0",
                       "baud": 115200, "reopens": 1, "frames": 0,
                       "frame_age_s": 0.0, "hint": None, "maintenance": False,
                       "last_error": None},
            "cmds": {"sent": 0, "acked": 0, "timeouts": 0, "rejected": 0, "last": None},
            "http": {"port": 8080, "requests": 0},
            "boot": None, "last_arrived": None,
            "radar": None,
            "raw": {"lines": [], "bytes": 0},
            "events": [],
            "flash": {"phase": "idle", "ok": None, "error": None,
                      "firmware_path": "x.bin", "elapsed_s": None, "progress": None},
        }

    class FakeBridge:
        def snapshot(self):
            return _full_snapshot()
        def count_http(self): pass

    p = ui.Panel(FakeBridge(), None)
    p.enabled = True
    p._disp = FakeDisp()
    p._W, p._H = 640, 480
    p._compute_layout()

    # 空闲：允许重绘（内容首帧 -> 画一次）
    p.step()
    n_idle = p._disp.shows
    check(n_idle >= 1, "空闲时正常重绘（shows=%d）" % n_idle)

    # 任务中：不应再重绘
    release2 = threading.Event()
    held2 = threading.Event()

    def holder2():
        with sequence.SEQ_LOCK:
            held2.set()
            release2.wait(5)

    t2 = threading.Thread(target=holder2, daemon=True)
    t2.start()
    held2.wait(3)
    before = p._disp.shows
    for _ in range(5):
        p._next_draw_at = 0.0          # 排除占空比限流的影响，单独验证"任务暂停"
        p._last_key = None             # 内容视为已变
        p._shot_req = False
        p.step()
    check(p._disp.shows == before,
          "任务执行期间不重绘（shows 保持 %d）" % before)
    check(p._paused_for_task is True, "已置暂停状态位")

    release2.set()
    t2.join(3)
    p._next_draw_at = 0.0
    p.step()
    check(p._disp.shows > before, "任务结束后恢复重绘（shows=%d）" % p._disp.shows)
    check(p._paused_for_task is False, "暂停状态位已清除")

    print("")
    print("== 结果 ==")
    if FAILS:
        print("FAIL: %d 项 -> %s" % (len(FAILS), FAILS))
        return 1
    print("PASS: 任务期间暂停 UI 刷新行为符合预期")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())