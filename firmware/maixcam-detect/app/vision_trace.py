"""有界诊断：请求文件触发短窗口逐帧内存记录，结束一次写盘，不打印帧日志。"""
import os
import time
import json

REQ = "/maixapp/tmp/vision_trace.req"
MARK = "/maixapp/tmp/vision_trace.mark"
OUT = "/maixapp/tmp/vision_trace.json"

class VisionTrace:
    def __init__(self):
        self._end = 0.0
        self._rows = []
        self._last_mark = ""

    def sample(self, raw_rings, rings, frame_index, detect_ms, centers=None):
        now = time.monotonic()
        if self._end == 0.0:
            if not os.path.exists(REQ):
                return
            with open(REQ) as f:
                seconds = float(f.read())
            os.remove(REQ)
            self._end = now + min(45.0, max(2.0, seconds))
            self._rows = []
            self._last_mark = ""
        if os.path.exists(MARK):
            with open(MARK) as f:
                self._last_mark = f.read().strip()
            os.remove(MARK)
        self._rows.append({"t": now, "i": frame_index, "ms": detect_ms,
                           "raw": raw_rings, "rings": rings, "centers": centers, "mark": self._last_mark})
        if now >= self._end or len(self._rows) >= 1800:
            with open(OUT + ".tmp", "w") as f:
                json.dump({"frames": self._rows, "ended": now}, f)
            os.replace(OUT + ".tmp", OUT)  # 完整写入后发布，旁路不能读到半个JSON
            print("[trace] captured %d frames" % len(self._rows), flush=True)
            self._rows = []
            self._end = 0.0
