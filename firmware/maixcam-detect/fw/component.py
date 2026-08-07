"""
component.py — 唯一扩展点。

Component 是所有插件的基类：视觉源、控制器、设备驱动、通讯链路，
一律重写 setup/step/teardown。step() 由 Runtime 按注册频率反复调用，
里面干什么框架不管；通过共享的 Bus 与其它组件交换任意数据。

C++ 迁移：struct Component { virtual void setup(Bus&)=0;
        virtual void step(Bus&)=0; virtual void teardown(Bus&)=0; virtual ~Component()=default; };
"""

from .channel import Bus


class Component:
    """所有插件的基类。默认实现为空操作；按需重写。"""

    def setup(self, bus: Bus) -> None:
        """运行开始前调用一次，用于订阅通道、初始化硬件。"""
        pass

    def step(self, bus: Bus) -> None:
        """按注册频率反复调用。主逻辑写在这里。"""
        pass

    def teardown(self, bus: Bus) -> None:
        """运行结束后调用一次，用于释放资源、关闭硬件。"""
        pass
