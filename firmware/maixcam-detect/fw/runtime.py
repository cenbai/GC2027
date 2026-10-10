"""
runtime.py — 每组件一线程的定频运行时。

每个 Component 跑在独立线程里，按注册的 rate_hz 睡眠节流，
互不阻塞。组件之间通过共享的 Bus 交换任意数据。
"""

import threading
import time

from .channel import Bus
from .component import Component


class Runtime:
    """管理一组组件，每个按各自频率独立运行。

    生命周期为 ``idle -> starting -> running -> stopping -> idle``。启动中的
    setup 或线程启动失败会同步回滚已 setup 的组件；停止时若线程未退出，保留
    其线程和已获取的组件资源，调用方可检查 ``surviving_threads`` 后重试 stop。
    """

    _IDLE = "idle"
    _STARTING = "starting"
    _RUNNING = "running"
    _STOPPING = "stopping"

    def __init__(self):
        self._bus = Bus()
        self._specs = []
        self._threads = []
        self._setup_components = []
        self._stop = threading.Event()
        self._state = self._IDLE
        self._lock = threading.RLock()
        self._stop_lock = threading.Lock()

    @property
    def bus(self) -> Bus:
        return self._bus

    @property
    def state(self):
        """当前生命周期状态，供调用方诊断。"""
        with self._lock:
            return self._state

    @property
    def surviving_threads(self):
        """上次 stop 后仍存活的线程快照。"""
        with self._lock:
            return tuple(t for t in self._threads if t.is_alive())

    def add(self, component: Component, rate_hz: float) -> "Runtime":
        """注册一个组件，按 rate_hz 反复调用其 step()。

        rate_hz=0 ⇒ **不节流**（period=0，循环里不睡），跑到工作耗时允许的最快。
        2026-10-10 用户定案：检测帧率不允许在任何地方被人为限制。
        """
        if rate_hz < 0:
            raise ValueError("rate_hz must be >= 0（0 = 不节流）")
        with self._lock:
            if self._state != self._IDLE:
                raise RuntimeError("cannot add components after Runtime setup has begun")
            self._specs.append((component, 0.0 if rate_hz == 0 else 1.0 / float(rate_hz)))
        return self

    def start(self) -> None:
        """setup 组件并为每个组件启动定频循环线程，失败时事务性回滚。"""
        with self._lock:
            if self._state != self._IDLE:
                raise RuntimeError("Runtime already started or stopping")
            self._state = self._STARTING
            self._stop.clear()

        setup_components = []
        started_threads = []
        try:
            for component, _ in self._specs:
                component.setup(self._bus)
                setup_components.append(component)

            for component, period in self._specs:
                thread = threading.Thread(
                    target=self._loop, args=(component, period),
                    name=getattr(component, "name", type(component).__name__),
                    daemon=True,
                )
                thread.start()
                started_threads.append(thread)
        except Exception:
            self._stop.set()
            for thread in started_threads:
                thread.join(timeout=2.0)
            survivors = [thread for thread in started_threads if thread.is_alive()]
            # A surviving step may still access its component's resource. Leave
            # that resource intact and let a later stop() finish the teardown.
            if not survivors:
                self._teardown_reverse(setup_components)
            with self._lock:
                self._threads = survivors
                self._setup_components = list(setup_components) if survivors else []
                self._state = self._STOPPING if survivors else self._IDLE
            raise

        with self._lock:
            self._threads = started_threads
            self._setup_components = setup_components
            self._state = self._RUNNING

    def _loop(self, component: Component, period: float) -> None:
        """循环：调用 step；period>0 时按剩余时间睡眠补足周期，period=0 不睡。"""
        next_t = time.monotonic()
        while not self._stop.is_set():
            try:
                component.step(self._bus)
            except Exception as exc:
                print("[%s] step error: %r" % (
                    type(component).__name__, exc), flush=True)
            if period <= 0.0:
                continue          # 不节流：跑到工作耗时允许的最快
            next_t += period
            delay = next_t - time.monotonic()
            if delay > 0:
                self._stop.wait(delay)
            else:
                next_t = time.monotonic()

    def _teardown_reverse(self, components):
        for component in reversed(components):
            try:
                component.teardown(self._bus)
            except Exception as exc:
                print("[%s] teardown error: %r" % (
                    type(component).__name__, exc), flush=True)

    def stop(self):
        """请求停止并 join 线程。

        返回仍存活的线程元组。只在线程全部退出后才 teardown 已 setup 的
        组件并回到 idle，避免在线程仍可能访问资源时提前释放它们。串行化
        stop 的 teardown 所有权，避免并发调用重复关闭同一资源。
        """
        with self._stop_lock:
            with self._lock:
                if self._state == self._IDLE:
                    return ()
                self._state = self._STOPPING
                threads = tuple(self._threads)
                self._stop.set()

            for thread in threads:
                thread.join(timeout=2.0)
            survivors = tuple(thread for thread in threads if thread.is_alive())
            if survivors:
                print("[Runtime] stop timed out; surviving threads: %s" %
                      ", ".join(thread.name for thread in survivors), flush=True)
                with self._lock:
                    self._threads = list(survivors)
                return survivors

            with self._lock:
                components = self._setup_components
                self._threads = []
                self._setup_components = []
            self._teardown_reverse(components)
            with self._lock:
                self._state = self._IDLE
            return ()

    def run(self) -> None:
        """start 后阻塞，直到收到 KeyboardInterrupt 或外部调用 stop()。"""
        self.start()
        try:
            while self.state != self._IDLE:
                time.sleep(0.1)
        except KeyboardInterrupt:
            pass
        finally:
            self.stop()
