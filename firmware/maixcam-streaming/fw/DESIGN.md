# Streaming `fw/` 组件框架

## 部署边界

Streaming 运行在一台独立的 MaixCAM 上（按设备名定位，默认 `maixcam-stream.local`，
可用 `MAIXCAM_STREAM_HOST` / `--host` 指定），负责相机、YOLO、JPEG、
WebSocket 和浏览器 overlay。它不向 ESP 提供滚球反馈，也不控制电机。

`fw` 仍是零领域知识的通道、组件和定频运行时。当前应用组装在
`MaixCAM/Streaming/app/run.py`，具体 JPEG/WS 协议在应用层实现。

## Channel / Bus

`Channel` 是线程安全 latest-wins 单槽，适合相机帧和检测结果：

```python
bus.channel("frame").publish(image)
image, sequence = bus.channel("frame").read_with_seq()
```

旧帧不积压，慢消费者只读取最新值。框架不序列化 payload，也不认识 JPEG 或
检测框。

## Component

```python
class Component:
    def setup(self, bus): ...
    def step(self, bus): ...
    def teardown(self, bus): ...
```

- 构造阶段不能打开相机或 venc；
- 硬件 import 和资源申请放 `setup()`；
- `step()` 每轮工作必须有界；
- `teardown()` 必须幂等关闭客户端、server、camera 和编码资源。

## Runtime

每组件一线程、各自定频：

```python
rt = Runtime()
rt.add(component, rate_hz=hz)
rt.start()
rt.stop()
```

运行时提供：

- 频率解耦；
- setup 失败反向回滚；
- step 异常隔离；
- stop/join；
- 存活线程超时报告；
- 所有线程退出后再 teardown。

## Streaming 特有规则

这些规则属于应用层，不属于 `fw`：

- 无 WebSocket 客户端时跳过 `to_jpeg`；
- 二进制消息为 `[MXT1][jpg_len][jpeg][json]`；
- JPEG 不画框，浏览器 canvas 使用同消息 JSON 画框；
- `to_jpeg(quality).to_bytes()`；
- 检测每帧运行，图传按需运行；
- 不使用 `rtsp.bind_camera` 与 YOLO 共存；
- 不依赖 MaixVision localhost 隧道。

## 生命周期

VI/venc 是进程级资源。应用必须捕获 SIGTERM，走正常主循环退出并调用
`rt.stop()`。禁止手工后台启动或强杀 Python 进程。

组件必须有限退出条件；一次性 probe 不能写无界 `while True`。进程崩溃或
SIGKILL 可能留下软件无法清理的硬件资源。

## 增加组件

1. 继承 `Component`；
2. 构造函数只保存参数；
3. `setup()` 惰性初始化硬件；
4. 用 Channel 传递最新帧/状态；
5. 把 pack/unpack、坐标变换等逻辑提成纯函数；
6. 在 `app/run.py` 静态注册；
7. 添加桌面测试和实机 teardown 验证。

## 测试

框架与 Steel_ball 同源。修改框架时至少运行：

```bash
cd MaixCAM/Steel_ball
python -m unittest discover -s fw/tests -t .
```

Streaming 的 JPEG、二进制帧和 WebSocket 行为由其应用测试验证；真实 venc/VI 释放
必须在 `.29` 实机上验证。
