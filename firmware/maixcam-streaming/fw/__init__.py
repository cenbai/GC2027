"""
fw — 通用组件框架：通道 + 组件 + 定频并发运行时。

框架对视觉/云台/MCU 一无所知。用户把任何东西写成 Component 子类，
往命名的通道上 publish / read 任意数据，由 Runtime 按各自频率并发驱动。

用法骨架：
    rt = Runtime()
    rt.add(MyVisionSource(), rate_hz=1)
    rt.add(MyController(),    rate_hz=50)
    rt.run()
"""

from .channel import Bus, Channel
from .component import Component
from .runtime import Runtime

__all__ = ["Bus", "Channel", "Component", "Runtime"]
