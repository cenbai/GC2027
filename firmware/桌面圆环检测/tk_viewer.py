"""tkinter 实时显示（OpenCV 5.0 在 Windows 无 imshow）。

架构：主线程跑 tkinter mainloop + after() 轮询帧队列；
拉流线程只往队列塞 (img, rings, latency, fps)。
push() 非阻塞，不会卡住拉流。
"""
import cv2
from PIL import Image, ImageTk


class TkViewer:
    def __init__(self):
        self._enabled = False
        self._queue = None
        self._root = None
        self._closed = False

    def start(self):
        import queue
        import tkinter as tk
        self._queue = queue.Queue(maxsize=2)  # latest-wins，最多积 2 帧
        self._root = tk.Tk()
        self._root.title("MXT1 黑环检测")
        self._root.geometry("660x700")
        self._label = tk.Label(self._root)
        self._label.pack()
        self._info = tk.Label(self._root, text="等待画面...", font=("Consolas", 11))
        self._info.pack()
        self._root.bind("<q>", lambda e: self._close())
        self._root.protocol("WM_DELETE_WINDOW", self._close)
        self._root.after(30, self._poll)
        self._enabled = True

    def _close(self):
        self._closed = True
        if self._root is not None:
            self._root.destroy()

    def push(self, img, rings, latency, fps, status=""):
        """拉流线程调用；塞不进就丢旧帧（latest-wins）。

        rings 元素为 (cx, cy, r_outer, r_inner, score)，画绿色外圆+内圆。
        """
        if not self._enabled:
            return True
        try:
            # 画框在拉流线程做，主线程只负责显示
            vis = img.copy()
            for cx, cy, ro, ri, s in rings:
                cv2.circle(vis, (cx, cy), ro, (0, 255, 0), 2)
                cv2.circle(vis, (cx, cy), ri, (0, 255, 0), 1)
                cv2.circle(vis, (cx, cy), 2, (0, 0, 255), -1)
            cv2.putText(vis, f"e2e {latency:.0f}ms fps {fps} {status}",
                        (8, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
            rgb = cv2.cvtColor(vis, cv2.COLOR_BGR2RGB)
            pil = Image.fromarray(rgb)
            pil = pil.resize((pil.width * 2, pil.height * 2), Image.NEAREST)
            photo = ImageTk.PhotoImage(pil)
            try:
                self._queue.put_nowait((photo, latency, fps, len(rings)))
            except Exception:
                # 队列满：丢最旧一帧再放
                try:
                    self._queue.get_nowait()
                except Exception:
                    pass
                try:
                    self._queue.put_nowait((photo, latency, fps, len(rings)))
                except Exception:
                    pass
        except Exception as exc:
            print(f"[viewer] 绘制错误: {exc!r}", flush=True)
        return not self._closed

    def _poll(self):
        """tkinter 主线程：每 30ms 取一帧显示。"""
        if self._closed or self._root is None:
            return
        try:
            photo, latency, fps, n = self._queue.get_nowait()
            self._photo = photo  # 保持引用防 GC
            self._label.config(image=photo)
            self._info.config(
                text=f"延迟 {latency:.0f}ms | {fps} fps | 检出 {n} 个环 | 按 q 退出")
        except Exception:
            pass
        if not self._closed:
            self._root.after(30, self._poll)

    def run_forever(self):
        """阻塞：直到用户关窗或 stop() 被调用。"""
        if self._root is not None:
            self._root.mainloop()

    def stop(self):
        self._closed = True
        if self._root is not None:
            try:
                self._root.after(0, self._root.destroy)
            except Exception:
                pass
