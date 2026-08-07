"""Runtime 生命周期测试：setup/step/teardown 顺序、start/stop、双启动防护。

新框架硬件在构造函数注入、import 时无副作用，因此无需任何 maix/motor
stub —— 与旧 CAM 测试需注入一堆 fake 模块形成对比。
"""

import os
import sys
import threading
import time
import unittest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(
    os.path.abspath(__file__)))))

from fw import Bus, Component, Runtime


class _Recording(Component):
    """记录 setup/step/teardown 调用次数和总线实例。"""

    def __init__(self):
        self.setup_calls = 0
        self.step_calls = 0
        self.teardown_calls = 0
        self.bus_seen_setup = None

    def setup(self, bus):
        self.setup_calls += 1
        self.bus_seen_setup = bus

    def step(self, bus):
        self.step_calls += 1

    def teardown(self, bus):
        self.teardown_calls += 1


class _Exploder(Component):
    """step 抛异常，用于验证单组件异常不拖垮运行时。"""

    def __init__(self):
        self.teardown_calls = 0

    def step(self, bus):
        raise RuntimeError("boom")

    def teardown(self, bus):
        self.teardown_calls += 1


class TestLifecycle(unittest.TestCase):
    def test_setup_runs_once_before_step(self):
        comp = _Recording()
        rt = Runtime()
        rt.add(comp, rate_hz=100)
        rt.start()
        try:
            time.sleep(0.1)
        finally:
            rt.stop()
        self.assertEqual(comp.setup_calls, 1)
        self.assertGreaterEqual(comp.step_calls, 1)
        self.assertEqual(comp.teardown_calls, 1)
        self.assertIsInstance(comp.bus_seen_setup, Bus)

    def test_step_keeps_running_at_rate(self):
        comp = _Recording()
        rt = Runtime()
        rt.add(comp, rate_hz=100)        # 10ms/step
        rt.start()
        try:
            time.sleep(0.2)              # ~20 steps 预期
        finally:
            rt.stop()
        # 留宽松上下界，避免调度抖动导致 flaky
        self.assertGreater(comp.step_calls, 5)
        self.assertLess(comp.step_calls, 60)

    def test_double_start_rejected(self):
        rt = Runtime()
        rt.add(_Recording(), rate_hz=100)
        rt.start()
        try:
            with self.assertRaises(RuntimeError):
                rt.start()
        finally:
            rt.stop()

    def test_stop_without_start_is_noop(self):
        rt = Runtime()
        rt.stop()       # 不应抛异常

    def test_stop_is_idempotent(self):
        rt = Runtime()
        rt.add(_Recording(), rate_hz=100)
        rt.start()
        time.sleep(0.05)
        rt.stop()
        rt.stop()       # 第二次不应抛异常

    def test_add_rejects_nonpositive_rate(self):
        rt = Runtime()
        with self.assertRaises(ValueError):
            rt.add(_Recording(), rate_hz=0)
        with self.assertRaises(ValueError):
            rt.add(_Recording(), rate_hz=-1)

    def test_component_exception_does_not_kill_runtime(self):
        """单组件 step 抛异常，运行时和其他组件继续存活。"""
        bad = _Exploder()
        good = _Recording()
        rt = Runtime()
        rt.add(bad, rate_hz=100).add(good, rate_hz=100)
        rt.start()
        try:
            time.sleep(0.1)
        finally:
            rt.stop()
        # good 仍在 step，bad 的 teardown 也被调用
        self.assertGreater(good.step_calls, 1)
        self.assertEqual(bad.teardown_calls, 1)

    def test_add_returns_self_for_chaining(self):
        rt = Runtime()
        self.assertIs(rt.add(_Recording(), rate_hz=10), rt)

    def test_setup_failure_tears_down_prior_components_in_reverse_order(self):
        events = []

        class First(Component):
            def setup(self, bus):
                events.append("setup:first")

            def teardown(self, bus):
                events.append("teardown:first")

        class Failing(Component):
            def setup(self, bus):
                events.append("setup:failing")
                raise RuntimeError("setup failed")

        rt = Runtime()
        rt.add(First(), rate_hz=10).add(Failing(), rate_hz=10)
        with self.assertRaisesRegex(RuntimeError, "setup failed"):
            rt.start()

        self.assertEqual(events, ["setup:first", "setup:failing", "teardown:first"])
        self.assertEqual(rt.state, "idle")
        self.assertEqual(rt.surviving_threads, ())

    def test_add_rejected_once_setup_has_begun(self):
        rt = Runtime()
        rt.add(_Recording(), rate_hz=100)
        rt.start()
        try:
            with self.assertRaises(RuntimeError):
                rt.add(_Recording(), rate_hz=100)
        finally:
            rt.stop()

    def test_stop_tears_down_components_in_reverse_order(self):
        events = []

        class Named(Component):
            def __init__(self, name):
                self.name = name

            def teardown(self, bus):
                events.append(self.name)

        rt = Runtime()
        rt.add(Named("first"), rate_hz=100).add(Named("second"), rate_hz=100)
        rt.start()
        rt.stop()
        self.assertEqual(events, ["second", "first"])

    def test_stop_defers_teardown_until_blocked_worker_exits(self):
        entered = threading.Event()
        release = threading.Event()

        class Blocking(Component):
            def __init__(self):
                self.teardown_calls = 0

            def step(self, bus):
                entered.set()
                release.wait()

            def teardown(self, bus):
                self.teardown_calls += 1

        component = Blocking()
        rt = Runtime()
        rt.add(component, rate_hz=100)
        rt.start()
        self.assertTrue(entered.wait(1.0))
        survivors = rt.stop()
        self.assertEqual(len(survivors), 1)
        self.assertEqual(rt.state, "stopping")
        self.assertEqual(component.teardown_calls, 0)
        release.set()
        self.assertEqual(rt.stop(), ())
        self.assertEqual(rt.state, "idle")
        self.assertEqual(component.teardown_calls, 1)


class TestBusSharing(unittest.TestCase):
    def test_components_share_one_bus(self):
        seen = {}

        class Producer(Component):
            def setup(self, bus):
                bus.publish("p", 99)

            def step(self, bus):
                bus.publish("p", 99)

        class Consumer(Component):
            def setup(self, bus):
                pass

            def step(self, bus):
                seen["v"] = bus.read("p")

        rt = Runtime()
        rt.add(Producer(), rate_hz=50).add(Consumer(), rate_hz=50)
        rt.start()
        try:
            time.sleep(0.1)
        finally:
            rt.stop()
        self.assertEqual(seen.get("v"), 99)


if __name__ == "__main__":
    unittest.main()
