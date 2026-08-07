"""Channel / Bus 的单线程与线程安全测试。"""

import os
import sys
import threading
import unittest

# 把 CAM 根加入搜索路径，使 from fw.xxx 可解析。
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(
    os.path.abspath(__file__)))))

from fw.channel import Channel, Bus


class TestChannel(unittest.TestCase):
    def test_initial_read_is_none(self):
        ch = Channel()
        self.assertIsNone(ch.read())

    def test_publish_then_read(self):
        ch = Channel()
        ch.publish({"x": 1})
        self.assertEqual(ch.read(), {"x": 1})

    def test_latest_overwrites(self):
        ch = Channel()
        ch.publish("a")
        ch.publish("b")
        self.assertEqual(ch.read(), "b")

    def test_latest_alias(self):
        ch = Channel()
        ch.publish(7)
        self.assertEqual(ch.latest(), 7)

    def test_seq_increments_on_publish(self):
        ch = Channel()
        self.assertEqual(ch.seq(), 0)
        ch.publish(1)
        self.assertEqual(ch.seq(), 1)
        ch.publish(2)
        self.assertEqual(ch.seq(), 2)

    def test_read_with_seq_returns_atomic_snapshot(self):
        ch = Channel()
        value = {"target": (1, 2)}
        ch.publish(value)
        self.assertEqual(ch.read_with_seq(), (value, 1))

    def test_payload_any_type(self):
        # 框架不限制 payload 类型：int / tuple / bytes / 自定义对象均可
        class _Foo:
            pass
        obj = _Foo()
        ch = Channel()
        for payload in (0, 1.5, "s", (1, 2), b"\x00", obj, None):
            ch.publish(payload)
            self.assertIs(ch.read(), payload)


class TestBus(unittest.TestCase):
    def test_channel_lazy_created(self):
        bus = Bus()
        ch1 = bus.channel("a")
        ch2 = bus.channel("a")
        self.assertIs(ch1, ch2)          # 同名返回同一通道

    def test_publish_and_read_shortcut(self):
        bus = Bus()
        bus.publish("n", 42)
        self.assertEqual(bus.read("n"), 42)

    def test_read_unknown_is_none(self):
        bus = Bus()
        self.assertIsNone(bus.read("never"))

    def test_channels_are_isolated(self):
        bus = Bus()
        bus.publish("a", 1)
        bus.publish("b", 2)
        self.assertEqual(bus.read("a"), 1)
        self.assertEqual(bus.read("b"), 2)


class TestThreadSafety(unittest.TestCase):
    def test_concurrent_writers_readers_no_crash(self):
        """多写多读并发，只断言不崩溃且读到的是某次发布的完整值。"""
        bus = Bus()
        errors = []

        def writer(n):
            try:
                for i in range(500):
                    bus.publish("k", (n, i))
            except Exception as e:
                errors.append(e)

        def reader():
            try:
                for _ in range(500):
                    v = bus.read("k")
                    if v is not None:
                        self.assertIsInstance(v, tuple)
            except Exception as e:
                errors.append(e)

        threads = [threading.Thread(target=writer, args=(i,)) for i in range(4)]
        threads += [threading.Thread(target=reader) for _ in range(4)]
        for t in threads:
            t.start()
        for t in threads:
            t.join()
        self.assertEqual(errors, [])


if __name__ == "__main__":
    unittest.main()
