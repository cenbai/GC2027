"""频率解耦测试：慢组件不阻塞快组件，二者并发独立。

这是"边看边控"的核心保证：视觉(慢)在跑的同时，控制(快)持续被调用。
用阻塞 step 的慢组件模拟一次耗时的视觉处理，断言快组件在此期间
仍按自身频率被反复调用。
"""

import os
import sys
import time
import unittest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(
    os.path.abspath(__file__)))))

from fw import Component, Runtime


class TestFrequencyDecouple(unittest.TestCase):
    def test_slow_component_does_not_block_fast(self):
        """慢组件每次 step 阻塞 100ms，快组件 ~50Hz，2 秒内断言快组件
        被调用次数远多于慢组件。"""
        slow = {"steps": 0}
        fast = {"steps": 0}

        class Slow(Component):
            def step(self, bus):
                slow["steps"] += 1
                time.sleep(0.1)         # 模拟耗时的视觉处理

        class Fast(Component):
            def step(self, bus):
                fast["steps"] += 1

        rt = Runtime()
        rt.add(Slow(), rate_hz=10).add(Fast(), rate_hz=100)
        rt.start()
        try:
            time.sleep(1.0)
        finally:
            rt.stop()

        # 慢组件受自身阻塞限制：~1s 内最多约 10 次
        self.assertLessEqual(slow["steps"], 15)
        # 快组件不受慢组件阻塞：~1s 内应被调用数十次
        self.assertGreater(fast["steps"], 30)
        # 快组件调用次数显著多于慢组件 —— 频率解耦成立
        self.assertGreater(fast["steps"], slow["steps"] * 3)

    def test_data_flows_through_channel(self):
        """慢生产者把数据放通道，快消费者读最新值；证明数据流未被频率耦合。"""
        produced = {"n": 0}
        consumed = {"last": None}

        class Producer(Component):
            def step(self, bus):
                produced["n"] += 1
                bus.publish("ch", produced["n"])
                time.sleep(0.05)        # 慢

        class Consumer(Component):
            def step(self, bus):
                consumed["last"] = bus.read("ch")

        rt = Runtime()
        rt.add(Producer(), rate_hz=20).add(Consumer(), rate_hz=100)
        rt.start()
        try:
            time.sleep(0.5)
        finally:
            rt.stop()
        # 消费者最终读到生产者的某个值，二者解耦但数据流通畅
        self.assertIsNotNone(consumed["last"])
        self.assertGreaterEqual(produced["n"], 1)
        self.assertLessEqual(consumed["last"], produced["n"])


if __name__ == "__main__":
    unittest.main()
