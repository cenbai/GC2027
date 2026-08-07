"""
channel.py — 线程安全的 latest-wins 通道。

通道搬运任意 payload，不检查、不解释类型。发布覆盖最新值，
读取非阻塞返回当前值或 None。实时控制读最新值是正确语义；
需要 FIFO 不丢命令时，以后加一个 QueueChannel 子类即可。

C++ 迁移：Channel → std::mutex + std::optional<T> 模板。
"""

import threading


class Channel:
    """命名通道，latest-wins 单槽缓冲。payload 类型由收发双方自行约定。"""

    __slots__ = ("_value", "_lock", "_seq")

    def __init__(self):
        self._value = None
        self._lock = threading.Lock()
        self._seq = 0          # 发布序号，单调递增，供订阅者判别新旧

    def publish(self, msg) -> None:
        """覆盖最新值。"""
        with self._lock:
            self._value = msg
            self._seq += 1

    def read(self):
        """非阻塞读取；从未发布过返回 None。"""
        return self.read_with_seq()[0]

    def read_with_seq(self):
        """原子读取 ``(value, publish_seq)`` 快照。"""
        with self._lock:
            return self._value, self._seq

    def latest(self):
        """read 的别名。"""
        return self.read()

    def seq(self) -> int:
        """当前值的发布序号；可用于检测是否有更新。"""
        with self._lock:
            return self._seq


class Bus:
    """通道集合，按名字取用。通道按需创建。"""

    __slots__ = ("_channels", "_lock")

    def __init__(self):
        self._channels = {}
        self._lock = threading.Lock()

    def channel(self, name: str) -> Channel:
        """取或建命名通道。"""
        with self._lock:
            ch = self._channels.get(name)
            if ch is None:
                ch = Channel()
                self._channels[name] = ch
            return ch

    def publish(self, name: str, msg) -> None:
        """快捷发布。"""
        self.channel(name).publish(msg)

    def read(self, name: str):
        """快捷读取；通道不存在（从未发布）返回 None。"""
        with self._lock:
            ch = self._channels.get(name)
        return ch.read() if ch is not None else None
