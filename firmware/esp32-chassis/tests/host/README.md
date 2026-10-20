# 底盘固件主机回归（tests/host）

无硬件、无 PlatformIO 依赖：用 g++ 编**真实固件源文件** + Arduino/FreeRTOS 依赖桩，在 PC 上跑纯逻辑/协议回归。

## 一条命令

```
cd firmware/esp32-chassis && python tests/host/run.py
```

预期输出结尾：`==== host regression: 4/4 passed ====`（编译产物在 `tests/host/.build/`，可删）。

依赖：`g++`（默认取环境变量 `CXX`，可用 `--cxx clang++` 覆盖）、`python3`。**不依赖 PlatformIO**。

## 覆盖内容

| 目标 | 真实源文件 | 覆盖点 |
|---|---|---|
| `test_pid_wrap` | `src/chassis/Chassis_PID.cpp` + `Chassis.h` | 位置式 PID（死区清微分、Kd 作用在每拍误差差、对称限幅、Reset）、Wrap180 值域 (-180,180] |
| `test_chassis` | `src/chassis/Chassis.cpp`（同 TU `#include`，白盒采样控制量） | MoveOnce 长距梯形剖面（速度积分=dist）、短距三角剖面（峰值 V、无巡航、积分=dist）、STOP 立即中止、TurnTo 收敛判据与无 IMU 数据超时、2ms 控制拍世界→车体旋转与航向环 ω 符号、MoveTo/MoveBody 方向、AlignRing J 反解 = -J⁻¹e 与两个出口 |
| `test_kf` | `src/est/Chassis_KF.cpp` | KF 预测/站点更新（mask/heading wrap/Joseph/Cholesky 退化）、bias 可观测性、NEES Monte-Carlo、PlanBound（零 Q/3σ 随 Q 单调/U 形/名义路程） |
| `test_mecanum` | `src/chassis/Mecanum.cpp` | 逆解方向/符号表、逆解↔里程计往返（含 MOVE_GAIN_F/L）、纯自转无平移、超轮速上限等比限幅 |
| `frame_dump` + `test_proto_cross.py` | `src/app/chassis_events.cpp` + `src/link/link.cpp` → 真实 `firmware/maixcam-chassis/app/protocol.py` | 0x05/0x09/0x0A/0x0B/0x3B 真实 15B 帧逐字段回读、日志/帧混流切帧、ACK 提取、命令 pack_* 布局与 main.cpp len 口径 |

## 桩的约定（`stubs/`）

- `stubs/harness.h`：伪时钟（`vTaskDelay` 推进 `host_us`）、FreeRTOS 最小替身、逃生口 `host_vtask_limit`（无限循环任务跑到指定拍数抛 `HostStopTask`，测试 catch 后检查该段内的效果）、串口替身（`Serial.tx` 捕获发送字节）。
- `stubs/Arduino.h` / `stubs/freertos/`* / `stubs/esp_system.h`：仅声明真实源码用到的符号。
- 白盒做法（`#include` 真实 `.cpp`）**不复制实现**：断言直接读被测源文件的文件级 static 控制量；改实现时回归跟着变，不存在"两份实现互相验证"。

## 说明 / 边界

- 这是**纯逻辑回归**：证明公式、符号约定、协议字节布局内部一致；**不证明**电机极性、IMU 安装符号、相机 u/v、J 矩阵等物理量（需实机上机验证）。
- `test_proto_cross.py` 会 WARN "桥侧无 pack_move/pack_turn"：固件有 0x01/0x04 分发但桥未实现相对运动 packer（兼容性缺口，非失败项）。
- 新增上报帧类型时，`protocol.py` 的 `split_reports_ex` 硬编码帧头白名单必须同批登记，否则短帧/新帧会被当文字日志丢弃；本回归的 frame_dump 用例是这类改动的守门人。
