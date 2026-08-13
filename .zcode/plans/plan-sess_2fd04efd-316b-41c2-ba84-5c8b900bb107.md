## 修复目标

依次修复以下五项，全部限定在 `firmware/esp32-chassis/` 范围。每一步独立成批，不混合多个修复，便于核对。

---

## 修复 1：TWAI 位时序（独立，最小风险）

### 文件
`firmware/esp32-chassis/src/can.c`

### 改动

重写 `timing_for_baud()`（当前第 15–44 行），使用子 agent 已查证的 ESP32-S3 官方参数（来源：`twai_types.h` 第 65–72 行）：

```c
static twai_timing_config_t timing_for_baud(int baud_kbps) {
    twai_timing_config_t t = {0};  // brp=0 作为"未匹配"标记
    switch (baud_kbps) {
    case 1000: t.brp = 4;   t.tseg_1 = 15; t.tseg_2 = 4; t.sjw = 3; break;
    case 500:  t.brp = 8;   t.tseg_1 = 15; t.tseg_2 = 4; t.sjw = 3; break;
    case 250:  t.brp = 16;  t.tseg_1 = 15; t.tseg_2 = 4; t.sjw = 3; break;
    case 125:  t.brp = 32;  t.tseg_1 = 15; t.tseg_2 = 4; t.sjw = 3; break;
    case 100:  t.brp = 40;  t.tseg_1 = 15; t.tseg_2 = 4; t.sjw = 3; break;
    case 50:   t.brp = 80;  t.tseg_1 = 15; t.tseg_2 = 4; t.sjw = 3; break;
    case 25:   t.brp = 128; t.tseg_1 = 16; t.tseg_2 = 8; t.sjw = 3; break;
    default:   break;  // 不支持的波特率保持 brp=0
    }
    t.triple_sampling = false;
    return t;
}
```

并在 `can_init()` 第 50 行后增加：`if (tcfg.brp == 0) return false;` —— 不支持的波特率直接失败，不再静默回退到 500K。

### 影响
- 500K 等已使用档位现在符合硬件要求；
- 不支持的波特率直接失败而非静默误配；
- 不修改 `can_init()` 其余逻辑、不修改 RX 任务、不动 h 文件。

---

## 修复 2：删除 disable（ mec、main 联动）

按你的决定，移除 disable 能力，电机正常工作时由 stop 控制。

### 改动 1：`firmware/esp32-chassis/src/mecanum.h`
- 删除第 26 行 `void mecanum_disable(void);`

### 改动 2：`firmware/esp32-chassis/src/mecanum.c`
- 删除第 42–43 行 `mecanum_disable()` 函数实现（连同 `/* false? need stop first */` 注释）

### 改动 3：`firmware/esp32-chassis/src/zdt_motor.h` + `zdt_motor.c`
- 同步删除 `zdt_disable()` 声明和实现（避免留下无人调用的孤儿 API；`zdt_enable(addr, false)` 已等价于 disable，需要时仍可走）

### 改动 4：`firmware/esp32-chassis/src/main.cpp`
UART 0x03（ENABLE）保留，但 d[2]=0 不再有效，语义改为：

```cpp
case 0x03: // ENABLE [1]   d[2]=1 使能；d[2]=0 视为非法
    if (len >= 3 && d[2] == 1) { mecanum_enable(); uart_ack(1); }
    else uart_ack(0);
    break;
```

注释里写明：底盘不需要 disable，停机使用 STOP（0x02）。

---

## 修复 3：CAN 发送错误沿链向上传播

### 设计原则
- 控制类 API 返回 `bool`，read 类保持 `void`（异步应答经 CAN 回调，本身就不是同步结果）。
- `bool` 的语义：**所有需要的 CAN 帧都已成功提交到 TWAI TX 队列**。不等电机应答。
- 批处理函数任一帧失败即返回 false（继续发送剩余帧以便状态一致，但最终结果为 false）。

### 改动 1：`firmware/esp32-chassis/src/zdt_motor.h`
全部控制类签名改为返回 bool：
- `bool zdt_enable(uint8_t addr, bool en);`
- `bool zdt_stop(uint8_t addr, bool sync);`
- `bool zdt_clear_fault(uint8_t addr);`
- `bool zdt_set_speed(uint8_t addr, uint8_t dir, uint16_t rpm, uint8_t acc, bool sync);`
- `bool zdt_set_position(uint8_t addr, int32_t pulses, uint16_t speed_rpm, uint8_t acc, uint8_t mode, bool sync);`
- `bool zdt_sync_trigger(void);`
- `bool zdt_enable_all(const uint8_t *addrs, int count);`
- `bool zdt_stop_all(const uint8_t *addrs, int count);`
- `bool zdt_clear_fault_all(const uint8_t *addrs, int count);`
- `bool zdt_set_speed_multi(const uint8_t *addrs, int count, const uint8_t *dirs, uint16_t rpm, uint8_t acc, bool sync);`
- read 类（`zdt_read_voltage/status/speed/position`）保持 `void`。

### 改动 2：`firmware/esp32-chassis/src/zdt_motor.c`
- 内部 `send()`、`send_pkt()` 返回 bool，透传 `can_send()` 返回值。
- 所有控制函数返回 `send/send_pkt` 结果；多包命令（如 `zdt_set_position`）须两包都成功才返回 true。
- 批处理用 `bool ok = true;` 累积，循环结束返回。

### 改动 3：`firmware/esp32-chassis/src/mecanum.h`
控制类签名改为返回 bool：
- `bool mecanum_enable(void);`
- `bool mecanum_stop(void);`
- `bool mecanum_forward(uint16_t rpm);` / backward / turn_left / turn_right / strafe_left / strafe_right
- `bool mecanum_move(int x_mm, int y_mm, int speed_rpm);`
- `bool mecanum_turn(int omega_deg, int speed_rpm);`
- read 类保持 `void`。

### 改动 4：`firmware/esp32-chassis/src/mecanum.c`
- `drive_speed()` 返回 bool。
- `mecanum_move()` 累积每轮 `zdt_set_position()` 结果，任一失败则 false（仍继续发送剩余轮，便于状态一致）。
- `mecanum_turn()` 同样透传。
- 注意：`mecanum_move` 和 `mecanum_turn` 的内部逻辑缺陷不在本轮修复范围（属于位置控制接入前的第二批工作），只改返回值通道，不动运动学。

### 改动 5：`firmware/esp32-chassis/src/main.cpp`
UART 分发根据 mecanum 返回值 ACK：
```cpp
case 0x01:
    if (len >= 4) {
        bool ok = mecanum_forward(((uint16_t)d[2]<<8)|d[3]);
        uart_ack(ok ? 1 : 0);
    } else uart_ack(0);
    break;
```
其余 0x02/0x04–0x08 同理。

---

## 修复 4：UART 解析加固（删透明桥 + 加帧间超时）

### 改动 1：删除透明桥
`firmware/esp32-chassis/src/main.cpp` 第 39–44 行改为：

```cpp
static void handle_uart_cmd(const uint8_t *d, uint8_t len) {
    if (len < 2 || d[0] != 0xFE) {
        uart_ack(0);   // 协议不符：拒绝，绝不向 CAN 转发原始字节
        return;
    }
    // ...
}
```

`RAW_TO_ADDR`（0x10）命令保留，作为唯一的原始 CAN 调试入口，需要时显式调用。

### 改动 2：加帧间超时
在 `loop()` 中引入字节时间戳：
- 新增静态变量 `static uint32_t last_byte_ms = 0;`
- 每读到一个字节更新 `last_byte_ms = millis();`
- `loop()` 开头检查：若 `st != ST_HDR` 且 `millis() - last_byte_ms > 10`，则重置状态机 `st = ST_HDR; fidx = 0;`
- `setup()` 中 `last_byte_ms = millis();` 初始化

10 ms 阈值适用于 115200 波特（约 87 µs/字节），单帧最多 10 字节约 0.9 ms，10 ms 远大于正常间隔又远小于命令周期。

---

## 修复 5：RPM 与方向参数范围校验

### 改动 1：`firmware/esp32-chassis/src/zdt_motor.c` 的 `zdt_set_speed()` 入口
```c
bool zdt_set_speed(uint8_t addr, uint8_t dir, uint16_t rpm, uint8_t acc, bool sync) {
    if (dir > 1) return false;
    if (rpm == 0 || rpm > 3000) return false;   // Emm 上限 3000，rpm=0 用 STOP 表达
    // ...
}
```
- `dir` 只能 0/1（手册第 1708–1714 行）。
- `rpm > 3000` 拒绝（手册第 1435–1451 行）。
- `rpm == 0` 拒绝：0 RPM 没有意义，应通过 `zdt_stop` 表达。

### 改动 2：`zdt_set_position()` 入口
```c
if (dir > 1) return false;       // dir 在函数内部由 pulses 符号决定，此行其实不会触发，但加防护
if (speed_rpm == 0 || speed_rpm > 3000) return false;
if (mode > 2) return false;
```

### 改动 3：`firmware/esp32-chassis/src/main.cpp`
无需额外检查——`mecanum_forward(rpm)` 会因 zdt 层拒绝而返回 false，UART 自动 ACK=0。

---

## 不在本轮范围

以下问题确实存在，但按上一轮收敛后的判断**不属于当前速度控制链的阻断项**，留到位置功能接入前再集中处理：

- `mecanum_move()` 未应用四轮安装极性
- `mecanum_turn()` 计算结果未使用、用速度模式代替位置旋转
- 位置模式同步触发、零位移轮状态、任意方向轮速比例
- 失联停车看门狗（落地前必须加，但本轮不涉及）
- TWAI bus-off 恢复、UART V2 协议、任务队列化、配置私有化等长期加固项

---

## 执行顺序

1. **修复 1**：`can.c` 位时序（独立，最小风险，先改先验证编译）
2. **修复 3 + 5**：zdt 层错误传播 + 参数校验（同一文件，一并改完）
3. **修复 3**：mecanum 层 + main 层错误传播
4. **修复 2**：删除 disable（在 3 完成后做，避免与签名变更冲突）
5. **修复 4**：UART 加固（独立收尾）

每步完成后用 PlatformIO 编译验证，但**不烧录、不上机**——按既定授权边界，硬件测试需要你单独授权。

---

## 风险与验证

- 全部改动只影响 ESP32 固件，不涉及 MaixCAM 视觉侧。
- 修复 1 是最直接的"能不能跑"问题；其余四项主要是把"看起来成功"改成"真实成功"。
- 改完后固件二进制大小预期无明显变化（仅返回值类型和少量边界检查）。
- 编译命令：`platformio run -d firmware/esp32-chassis`（当前已知能编译通过，本轮每步增量验证）。