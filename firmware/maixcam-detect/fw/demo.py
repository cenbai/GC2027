"""
demo.py — 证明骨架能跑，且零领域假设。

Ticker 以 2Hz 向 "tick" 通道发递增计数；Printer 以 20Hz 读 "tick" 并打印。
预期：Printer 在 Ticker 两次发布之间被调用约 10 次，读到的值保持不变——
直接证明不同频率组件独立并发，互不阻塞。本文件不含任何 vision/gimbal/MCU
字样：它只是两个往通道上放/取整数的组件。

运行：python -m fw.demo
"""

from .component import Component
from .runtime import Runtime


class Ticker(Component):
    """每 step 向 "tick" 通道发一个递增计数。"""

    def setup(self, bus):
        self._n = 0
        bus.publish("tick", self._n)

    def step(self, bus):
        self._n += 1
        bus.publish("tick", self._n)


class Printer(Component):
    """每 step 读 "tick" 并打印；记录两次发布的间隔内自身被调次数。"""

    def setup(self, bus):
        self._seen = None
        self._hits = 0

    def step(self, bus):
        val = bus.read("tick")
        if val != self._seen:
            print("[printer] tick=%s  reads_between=%d" % (val, self._hits),
                  flush=True)
            self._seen = val
            self._hits = 0
        else:
            self._hits += 1


def main():
    rt = Runtime()
    rt.add(Ticker(), rate_hz=2).add(Printer(), rate_hz=20)
    print("[demo] Ticker@2Hz -> Printer@20Hz, Ctrl-C to stop", flush=True)
    rt.run()


if __name__ == "__main__":
    main()
