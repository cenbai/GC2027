"""有界诊断：请求文件触发短窗口逐帧内存记录，结束一次写盘，不打印帧日志。

实时流（可选）：/maixapp/tmp/vision_stream.on 存在时，逐帧追加一行 JSON 到
/maixapp/tmp/vision_stream.jsonl（每帧写入），供主机侧 --live 实时读取；
不影响原有 req/窗口/一次写盘的行为。
"""
import os
import time
import json

REQ = "/maixapp/tmp/vision_trace.req"
MARK = "/maixapp/tmp/vision_trace.mark"
OUT = "/maixapp/tmp/vision_trace.json"
STREAM_ON = "/maixapp/tmp/vision_stream.on"
STREAM_OUT = "/maixapp/tmp/vision_stream.jsonl"


class VisionTrace:
    def __init__(self):
        self._end = 0.0
        self._rows = []
        self._last_mark = ""

    @staticmethod
    def _stream_on():
        try:
            return os.path.exists(STREAM_ON)
        except Exception:
            return False

    def sample(self, raw_rings, rings, frame_index, detect_ms, centers=None):
        now = time.monotonic()
        stream = self._stream_on()
        if (stream or self._end != 0.0) and os.path.exists(MARK):
            with open(MARK) as f:
                self._last_mark = f.read().strip()
            os.remove(MARK)
        row = {"t": now, "i": frame_index, "ms": detect_ms,
               "raw": raw_rings, "rings": rings, "centers": centers, "mark": self._last_mark}
        # ── 实时流：逐帧追加（写失败不影响主流程）──
        if stream:
            try:
                with open(STREAM_OUT, "a") as f:
                    f.write(json.dumps(row) + "\n")
            except Exception:
                pass
        # ── 原有：有界窗口，结束一次写盘 ──
        if self._end == 0.0:
            if not os.path.exists(REQ):
                return
            with open(REQ) as f:
                seconds = float(f.read())
            os.remove(REQ)
            self._end = now + min(45.0, max(2.0, seconds))
            self._rows = []
        self._rows.append(row)
        if now >= self._end or len(self._rows) >= 1800:
            with open(OUT + ".tmp", "w") as f:
                json.dump({"frames": self._rows, "ended": now}, f)
            os.replace(OUT + ".tmp", OUT)
            print("[trace] captured %d frames" % len(self._rows), flush=True)
            self._rows = []
            self._end = 0.0
