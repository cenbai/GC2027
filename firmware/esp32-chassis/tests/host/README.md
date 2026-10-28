# 底盘固件主机回归（tests/host）

无硬件、无 PlatformIO 依赖：用 g++ 编**真实固件源文件** + Arduino/FreeRTOS 依赖桩，在 PC 上跑纯逻辑/协议回归。

## 一条命令

```
cd firmware/esp32-chassis && python tests/host/run.py
```

预期输出结尾：`==== host regression: 15/15 passed ====`（编译产物在 `tests/host/.build/`，可删）。

依赖：`g++`（默认取环境变量 `CXX`，可用 `--cxx clang++` 覆盖）、`python3`。**不依赖 PlatformIO**。

## 覆盖内容

| 目标 | 真实源文件 | 覆盖点 |
|---|---|---|
| `test_pid_wrap` | `src/chassis/Chassis_PID.cpp` + `Chassis.h` | 位置式 PID（死区清微分、Kd 作用在每拍误差差、对称限幅、Reset）、Wrap180 值域 (-180,180] |
| `test_chassis` | `src/chassis/Chassis.cpp`（同 TU `#include`，白盒采样控制量） | MoveOnce 长距梯形剖面（速度积分=dist）、短距三角剖面（峰值 V、无巡航、积分=dist）、STOP 立即中止、TurnTo 收敛判据与无 IMU 数据超时、2ms 控制拍世界→车体旋转与航向环 ω 符号、MoveTo/MoveBody 方向、AlignRing J 反解 = -J⁻¹e 与两个出口 |
| `test_kf` | `src/est/Chassis_KF.cpp` | 仅航向 KF：预测/航向量测（heading wrap/Joseph/Cholesky 退化）、零偏可观测性、航向 NEES Monte-Carlo（1 自由度期望 1）、旧 4 状态实现的逐位参考序列、生命周期（Reset/ResetBias） |
| `test_mecanum` | `src/chassis/Mecanum.cpp` | 逆解方向/符号表、逆解↔里程计往返（含 MOVE_GAIN_F/L）、纯自转无平移、超轮速上限等比限幅 |
| `frame_dump` + `test_proto_cross.py` | `src/app/chassis_events.cpp` + `src/link/link.cpp` → 真实 `firmware/maixcam-chassis/app/protocol.py` | 0x05/0x09/0x0A/0x0B/0x3B 真实 16B 帧（含 CRC8）逐字段回读、日志/帧混流切帧、ACK（5B）提取、命令 pack_* 布局与 main.cpp payload 口径；**帧完整性**：固件解析器自检（干净帧往返 / 翻字节·删字节·坏 len 一律拒收 / 错帧后重同步）、桥侧同组拒绝用例、**混合流端到端**（真实 Bridge 实例喂「文本+0x05+文本+0x09+文本+ACK+坏帧+文本」：文本逐行入 rawlog、0x05/0x09 入快照、ACK 计入 cmds.acked、坏帧丢弃且不影响邻居；另含「中文 0xAA + 合法 len 字节」假帧头用例——旧整段吞规则会吃掉 ARRIVED，现行规则只丢 1 字节）、两侧「无绕 CRC 成帧」静态守卫 |
| `test_arm_geometry` | `src/manip/arm/ctrl/safe_geometry.cpp`（经 `ctrl_geometry_ok`）+ `getring/ring_geom.h` | 实测扫掠包络表 14 点逐点/线性插值/未测角段、72/170 两档深度、扫掠区间取最紧点、半径↔伸缩读数严格互逆、环间距锚定自洽 |
| `test_arm_units` | 真实 arm 域源码 + 假 ZDT/舵机（`stubs/arm_fakes.cpp`） | 0x26 mm→编码器计数（两轴不同比例）、0x28 mm×100/counts 同源、0x3C→0xFD 命令脉冲（/20.48）、mm/s→rpm（/1092）、角度量化（LEDC 1 步≈0.165°）、0x21 软件上限拒绝 |
| `test_arm_servo` | 真实 ctrl/device + 假 ZDT | 未校准拒绝且不下发、0x25 校准+0x30 双轴归零、速度闭环残差界（DEAD+STOP_MARGIN）/零速保持拍数/无异常位、软限位拒绝、ψ-guard 拒绝、0x3C 位置模式绝对 mm 到位 |
| `test_arm_chain` | 真实 `task/chain.cpp`（白盒 include 读 13 步表）+ 假电机/假相机 | 13 步步序/依赖掩码/落稳档位/参数来源；0x3A 映射合法性；0x20 action=7 端到端（3 环定位→取→放）result=0、命令流水结构（15 次位置模式 LIFT/3 次物料盘/9 次夹爪时序）、最终抬离位姿 |
| `test_arm_stop` | 真实 arm 门面 + 假 ZDT | 0x26 长动作中途置 `arm_request_stop()` ⇒ ≤2ms 量级返回、轴立即停、位置冻结；0x20 冻结不报 0x29；0x25 校准被 STOP 打断以 ABORTED(reason=6) 收尾（不跑满超时） |
| `arm_frame_dump` + `test_arm_proto_cross.py` | `src/manip/arm/arm_cmd.cpp`（真实组帧）+ `link/link.cpp` → 真实桥 `protocol.py` | 0x28/0x29/0x30/0x31/0x39 真实 16B 帧（含 CRC8）逐字段回读（含 0x28 flags bit2 动作结果位）、帧流混日志切帧、翻一个字节必须被桥拒绝、arm 命令字节布局（15 条，桥 pack_* == 固件实际受理字节，ACK=1） |

## 桩的约定（`stubs/`）

- `stubs/harness.h`：伪时钟（`vTaskDelay` 推进 `host_us`）、FreeRTOS 最小替身、逃生口 `host_vtask_limit`（无限循环任务跑到指定拍数抛 `HostStopTask`，测试 catch 后检查该段内的效果）、串口替身（`Serial.tx` 捕获发送字节）。
- `stubs/Arduino.h` / `stubs/freertos/`* / `stubs/esp_system.h`：仅声明真实源码用到的符号。
- 白盒做法（`#include` 真实 `.cpp`）**不复制实现**：断言直接读被测源文件的文件级 static 控制量；改实现时回归跟着变，不存在"两份实现互相验证"。
- `stubs/arm_fakes.h` / `.cpp`（arm 用例专用）：假 ZDT 两轴按 `host_us` 虚拟时钟积分编码器计数/速度、顶住时相电流升高，事件统一经 `ctrl_handle_zdt_event` 走真实 device 路由；**0x36 位置应答按命令后 1ms 异步派发**（真实 CAN 往返），`host_on_tick` 开头用 `fake_devices_poll()` 模拟 CAN RX 任务——这样才能覆盖"从空闲进入闭环未重置回读新鲜度基准 ⇒ 首拍假报失联"这类实机回归（`test_arm_servo` 的 begin/begin_pos/velocity 三入口契约）；假四路舵机按路脉宽/角度区间 + 14 位 LEDC 量化 + `SERVO_SPEED_DPS` 到位估算；假臂端相机按**当前真实位姿**反算像素（u=k_psi·Δψ、v=kd·Δd、框宽随下降深度），异步 17ms/帧，可注入断流。**不编** `src/zdt_motor.cpp`、`src/can.cpp`、`src/devices/servo/servo.cpp`、`src/link/arm_cam.cpp`。
- arm 动作在重构后是**阻塞函数**：用例直接 `arm_cmd_handle(payload,len)`（动作命令阻塞到收尾），控制拍由 `host_on_tick = ctrl_control_step()` 在 `vTaskDelay(1)` 前驱动；假器件不需要额外推进钩子。阻塞动作的用例必须自带上界：`test_arm_chain` 用虚拟时钟预算（超预算置 STOP），`arm_frame_dump` 每个阻塞动作给预算，`run.py` 另有子进程超时兜底。

## 说明 / 边界

- 这是**纯逻辑回归**：证明公式、符号约定、协议字节布局内部一致；**不证明**电机极性、IMU 安装符号、相机 u/v、J 矩阵等物理量（需实机上机验证）。
- `test_proto_cross.py` 断言桥 packer 覆盖 0x01 MOVE / 0x03 ENABLE / 0x04 TURN 的字节布局（固件分发与桥组帧同口径），另查"已撤除端点/命令"在桥源码里无活引用。
- 新增上报帧类型时，`protocol.py` 的 `REPORT_CMDS` 登记表必须同批登记，且 payload 必须仍是 13 字节定长（`split_reports_ex` 按帧内 len + CRC 切帧、按 `len==14` 认上报帧），否则帧会被当非上报帧丢弃；本回归的 frame_dump 用例是这类改动的守门人。