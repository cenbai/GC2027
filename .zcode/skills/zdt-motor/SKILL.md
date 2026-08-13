---
name: zdt-motor
description: >-
  ZDT X42S 第二代闭环步进电机的控制协议和用法。当用户提到"ZDT电机"、"X42S"、"闭环步进"、"张大头电机"、或需要给2017搬运赛智能底盘发电机指令时激活。
  涵盖：电机CAN/串口协议(CAN ID=地址<<8, 115200/500Kbps, 6B校验)、运动控制(使能/速度/位置/回零/力矩)、参数读取(电压/位置/转速/状态)、
  硬件参数(10-29V供电, 300x300x400车体限制)。配合 can-nalyst-ii 技能（CAN调试工具）或 maixcam-ssh 技能（MaixCAM控制）使用。
  协议细节见 temp/ZDT_XS系列第二代闭环步进电机资料/3. 说明书/ZDT_X42S第二代闭环步进电机用户手册V1.0.5_260527.pdf。
---

# ZDT X42S 闭环步进电机控制协议

## 概述

本技能封装了 **ZDT X42S 第二代闭环步进电机**（张大头闭环伺服）的全部控制协议，支持通过 CAN 或 UART 接口通信。

### 通信参数

| 参数 | 值 |
|------|-----|
| 默认波特率 (串口) | 115200 8N1 |
| 默认 CAN 波特率 | 500 Kbps |
| 默认电机地址 | 1 (范围 1-255, 0=广播) |
| 默认校验方式 | 自由协议，固定字节 `0x6B` |
| 可选校验 | XOR / CRC-8 / Modbus-RTU |
| 通讯端口复用 (P_Serial) | UART_FUN(默认) / CAN1_MAP |

### CAN 帧格式

```
CAN ID = (电机地址 << 8) | 包序号
例: 地址1 → CAN ID = 0x0100

CAN 数据 = [功能码] [参数...] [校验码]
```

**注意**: CAN 数据中不含地址字节（地址在 CAN ID 中），串口数据含地址字节。

### 串口帧格式

```
[地址] [功能码] [参数...] [校验码]
例: 01 24 6B  (地址1, 读电压)
```

### 响应格式

| 响应码 | 含义 |
|--------|------|
| `02` | 命令接收正确 |
| `E2` | 参数错误 / 条件不满足 |
| `EE` | 命令格式错误 |
| `9F` | 动作执行完成（主动返回） |

---

## 硬件参数

| 参数 | 值 |
|------|-----|
| 供电电压 | 常规版 10-29V，高压版 10-48V |
| 推荐电源 | 12V/24V 3A 以上 |
| 工作电流 | 0-5000mA (X42S) |
| 最高转速 | Emm固件 6000RPM+，X固件 3000RPM |
| 控制精度 | < 0.08° |
| 细分 | 1-256 任意细分 (默认 16) |
| 通讯方式 | 串口 TTL / RS485 / CAN |
| 控制模式 | 力矩(X) / 速度 / 位置 / 力位混合(X) |

> 竞赛车体限制：机器人最大尺寸 300×300×400mm，场地 2400×2400mm，详见项目文档。

---

## 运动控制命令

### 电机使能/失能

```
CAN:  F3 AB <state> 00 6B
UART: 01 F3 AB <state> 00 6B

state: 01=使能(锁轴), 00=失能(松轴)
响应: F3 02 6B  (或 01 F3 02 6B)
```

### 速度模式控制 (Emm固件)

```
CAN:  F6 <dir> <velH> <velL> <acc> <snF> 6B
UART: 01 F6 <dir> <velH> <velL> <acc> <snF> 6B

dir:  0=CW(顺时针), 非0=CCW(逆时针)
vel:  16bit, 单位 RPM (0x003C=60, 0x00C8=200, 0x0BB8=3000)
acc:  加速度 (0=直接启动, 50=缓加速, 255=最缓)
snF:  0=立即执行, 1=缓存等同步

例(正转200RPM): CAN: F6 00 00 C8 32 00 6B
例(反转60RPM):  CAN: F6 01 00 3C 32 00 6B
```

### 立即停止

```
CAN:  FE 98 00 6B
UART: 01 FE 98 00 6B

响应: FE 02 6B
```

### 位置模式控制

```
CAN:  FD <dir> <velH> <velL> <acc> <pul[4]> <rel> <snF> 6B
UART: 01 FD <dir> <velH> <velL> <acc> <pul[4]> <rel> <snF> 6B

dir:  0=CW, 非0=CCW
vel:  16bit, RPM
acc:  加速度
pul:  32bit, 脉冲数 (16细分下 3200脉冲=1圈)
rel:  0=绝对位置, 1=相对运动
snF:  0=立即, 1=同步

例(相对转1圈@200RPM, 16细分):
3200 = 0x00000C80
CAN: FD 00 00 C8 32 00 00 0C 80 01 00 6B
```

### 触发多机同步运动

```
CAN:  FF 66 6B
UART: 01 FF 66 6B
```

将之前所有 `snF=1` 缓存的命令同步执行。

---

## 读取命令

### 读取总线电压

```
CAN:  24 6B          → 24 <VbusH> <VbusL> 6B
UART: 01 24 6B       → 01 24 <VbusH> <VbusL> 6B

Vbus: 16bit, 单位 mV (0x5C67=23655mV=23.6V)
```

### 读取固件版本

```
CAN:  1F 6B          → 1F <VerHW> <VerSW> 6B
```

### 读取状态标志

```
CAN:  3A 6B          → 3A <flags> 6B

flags:
  bit0=使能状态  bit1=到位标志  bit2=堵转标志
  bit3=堵转保护  bit4/5=限位    bit7=过流/过温
```

### 读取实时位置

```
CAN:  36 6B          → 36 <sign> <pos[4]> 6B

Emm固件: pos[0-65535] = 0~360°, 角度 = pos * 360 / 65536
X固件:   pos = 角度值/10 (例: 16 = 1.6°)
```

### 读取实时转速

```
CAN:  35 6B          → 35 <sign> <speedH> <speedL> 6B

Emm固件: speed = RPM
X固件:   speed = RPM×10 (返回值/10)
```

### 读取电机状态标志

```
CAN:  3A 6B          → 3A <flags> 6B

bit0: Ens_TF  - 使能标志
bit1: Prf_TF  - 位置到达标志
bit2: Cgi_TF  - 堵转标志
bit3: Cgp_TF  - 堵转保护标志
bit4: Esi_LF  - 左限位
bit5: Esi_RF  - 右限位
bit7: Oac_TF  - 过流/过温
```

---

## 原点回零

回零是竞赛车启动后的第一步，让电机找到机械零点。

### 设置单圈零点位置

```
CAN:  93 88 <svF> 6B        → 93 02 6B
UART: 01 93 88 <svF> 6B     → 01 93 02 6B

svF: 0=不存储, 1=存储到掉电记忆
操作: 先把电机轴拧到想要的零点位置，再发此命令
```

### 触发回零

```
CAN:  9A <mode> <snF> 6B        → 9A 02 6B
UART: 01 9A <mode> <snF> 6B     → 01 9A 02 6B

mode: 0=单圈就近回零, 1=单圈方向回零, 2=无限位碰撞回零, 3=限位回零, 4=回坐标零点
snF:  0=立即, 1=同步
```

回零完成后主动返回：`9A 9F 6B`

### 强制中断回零

```
CAN:  9C 48 6B
UART: 01 9C 48 6B
```

### 读取回零状态

```
CAN:  3B 6B          → 3B <flags> 6B
UART: 01 3B 6B       → 01 3B <flags> 6B

flags:
  bit0: Enc_Rdy - 编码器就绪
  bit1: Cal_Rdy - 校准完成
  bit2: Org_SF  - 回零成功
  bit3: Org_CF  - 回零失败
  bit4: Otp_TF  - 过温
  bit5: Ocp_TF  - 过流
```

### 修改回零参数

```
UART: 01 4C AE <svF> <mode> <dir> <velH> <velL> <tm[4]> <sl_vel> <sl_ma> <sl_ms> <potF> 6B

svF:  是否存储
mode: 回零模式
dir:  回零方向
vel:  回零速度 (RPM)
tm:   超时时间 (ms)
sl_vel: 碰撞检测转速 (RPM)
sl_ma:  碰撞检测电流 (mA)
sl_ms:  碰撞检测时间 (ms)
potF:   上电自动回零
```


## 系统状态与诊断

### 读取系统状态参数 (批量)

一次性读取电压、电流、位置、转速、温度、错误标志等所有状态。

```
UART: 01 43 7A 6B     → 01 43 <len> <count> <data...> 6B
CAN:  43 7A 6B         → 43 <len> <count> <data...> 6B
```

返回数据包含 (Emm固件 31字节, X固件 37字节):
- 总线电压 / 相电流
- 线性化编码器值
- 电机目标位置 / 实时位置
- 电机实时转速
- 位置误差
- 回零状态标志 / 电机状态标志
- 驱动温度 (X固件)

### 读取位置误差

判断电机是否丢步的关键指标。

```
CAN:  37 6B          → 37 <sign> <err[4]> 6B
UART: 01 37 6B       → 01 37 <sign> <err[4]> 6B

Emm固件: 误差 = err * 360 / 65536 (度)
X固件:   误差 = err / 100 (度)
```

正常运行时误差应 < 0.1°。

### 读取驱动温度

```
CAN:  39 6B          → 39 <sign> <temp> 6B
UART: 01 39 6B       → 01 39 <sign> <temp> 6B

temp: 单位 ℃，超过70℃注意散热
```

### 读取编码器值

```
CAN:  31 6B          → 31 <encH> <encL> 6B
UART: 01 31 6B       → 01 31 <encH> <encL> 6B

enc: 0-65535 = 0~360°
```


## 触发动作命令

| 功能 | CAN数据 | 串口数据 | 说明 |
|------|---------|---------|------|
| 触发编码器校准 | `06 45 6B` | `01 06 45 6B` | 首次安装/更换电机后必须执行 |
| 重启电机 | `06 46 6B` | `01 06 46 6B` | X42S/Y42 |
| 当前位置清零 | `0A 6D 6B` | `01 0A 6D 6B` | 设当前位置为0 |
| 解除堵转保护 | `0E 52 6B` | `01 0E 52 6B` | 恢复电机 |
| 恢复出厂设置 | `06 45 6B` | `01 06 45 6B` | 按住Next+Enter上电5秒也可 |

## 参数读写命令

| 功能 | CAN数据 | 串口数据 | 说明 |
|------|---------|---------|------|
| 修改电机地址 | `4B 73 <svF> <addr> 6B` | `01 4B 73 <svF> <addr> 6B` | svF=1存盘 |
| 修改CAN波特率 | `4B 73 01 0C <idx> 6B` | `01 4B 73 01 0C <idx> 6B` | idx:0-9 |
| 修改串口波特率 | `48 D1 ... <idx> 6B` | `01 48 D1 ... <idx> 6B` | 需配合完整配置帧 |
| 读取驱动配置 | `42 6C 6B` | `01 42 6C 6B` | 返回当前全部配置参数 |
| 修改驱动配置 | `48 D1 <svF> <params...> 6B` | `01 48 D1 <svF> <params...> 6B` | 33字节(Emm)/37字节(X) |
| 读取选项参数 | `1A 6B` | `01 1A 6B` | 电机类型/固件类型/控制模式 |
| 修改细分值 | `4B 73 01 0B <subdiv> 6B` | `01 4B 73 01 0B <subdiv> 6B` | 1-256, 0=256 |
| 读取PID参数 | `21 6B` | `01 21 6B` | 读取当前PID值 |
| 修改PID参数 | `49 <data...> 6B` | `01 49 <data...> 6B` | 需参考手册格式 |
| 读取总线电流 | `26 6B` | `01 26 6B` | X42S/Y42 |
| 读取相电流 | `27 6B` | `01 27 6B` | 实时相电流 |

### 串口波特率索引

| 索引 | 波特率 |
|------|--------|
| 0 | 9600 |
| 1 | 19200 |
| 2 | 25000 |
| 3 | 38400 |
| 4 | 57600 |
| 5 | **115200** (默认) |
| 6 | 256000 |
| 7 | 512000 |
| 8 | 921600 |

### CAN 波特率索引

| 索引 | 波特率 |
|------|--------|
| 0 | 10K |
| 1 | 20K |
| 2 | 50K |
| 3 | 83.333K |
| 4 | 100K |
| 5 | 125K |
| 6 | 250K |
| 7 | **500K** (默认) |
| 8 | 800K |
| 9 | 1M |

---

## 菜单设置（按键操作）

| 菜单项 | 功能 | 默认值 |
|--------|------|--------|
| `P_Serial` | 通讯端口复用 | `UART_FUN` |
| `P_Pul` | 脉冲端口复用 | `PUL_ENA` |
| `S_Port` | 串口波特率 | 5 (115200) |
| `CAN_Baud` | CAN 波特率 | 7 (500K) |
| `ID_Addr` | 电机地址 | 1 |
| `Response` | 应答方式 | `Receive` |
| `FWType` | 固件类型 | `FW_Emm` (X42_V1.3) / `FW_X` (X42S_V1.0) |
| `CtrlMode` | 控制模式 | `CR_VFOC` (闭环FOC) |
| `EmmTurbo` | Emm狂暴模式 | `Disable` |

---

## 协议差异：Emm 固件 vs X 固件

| 特性 | Emm 5.0 | X 固件 |
|------|---------|--------|
| 出厂默认 | X42_V1.3 | X42S_V1.0 |
| 高速力矩 | 普通 | 增强（狂暴模式） |
| 力矩模式 | ❌ | ✅ |
| 力位混合 | ❌ | ✅ |
| 梯形加速位置 | ❌ | ✅ |
| 转速单位 (读) | RPM | RPM×10 |
| 位置单位 (读) | 0-65535=360° | 角度/10 |
| 最高转速 | 6000RPM+ | 3000RPM |

> 两种固件的使能/停止/读取命令完全相同，速度/位置模式命令不同。

---

## 接线参考

### TTL 串口接线

```
PC/MaixCAM TX ──→ 电机 R/A/H (TTL_RX)
PC/MaixCAM RX ←── 电机 T/B/L (TTL_TX)
GND           ──→ 电机 GND
```

### CAN 总线接线

```
CAN 控制器 TX ──→ CAN收发器 TXD ──┬── CAN_H ──→ 电机 R/A/H (CAN_H)
                                  ├── 120Ω
CAN 控制器 RX ←── CAN收发器 RXD ──┴── CAN_L ──→ 电机 T/B/L (CAN_L)
GND ──→ 电机 GND
```

---

## 快速测试 (Python + CAN Nalyst-II)

配合 `can-nalyst-ii` 技能使用，用 32-bit Python：

```python
# 使能 → 正转200RPM → 读转速 → 停止 → 失能
import ctypes, time
dll = ctypes.CDLL('D:/USB_CAN TOOL/ControlCAN.dll')
class OBJ(ctypes.Structure):
    _fields_ = [('ID',ctypes.c_uint),('TS',ctypes.c_uint),('TF',ctypes.c_ubyte),
                ('ST',ctypes.c_ubyte),('RF',ctypes.c_ubyte),('EF',ctypes.c_ubyte),
                ('DL',ctypes.c_ubyte),('D',ctypes.c_ubyte*8),('Re',ctypes.c_ubyte*3)]

def txrx(d):
    o=OBJ(); o.ID=0x100; o.EF=1; o.DL=len(d)
    for i in range(len(d)): o.D[i]=d[i]
    dll.VCI_Transmit(4,0,0,ctypes.byref(o),1)
    time.sleep(0.2)
    r=OBJ()
    if dll.VCI_Receive(4,0,0,ctypes.byref(r),1,300):
        return ' '.join(f'{b:02X}' for b in r.D[:r.DL])
    return '无响应'

dll.VCI_OpenDevice(4,0,0)
# 500Kbps: T0=0x00, T1=0x1C
dll.VCI_InitCAN(4,0,0,ctypes.byref(ctypes.c_uint*7)(0,0xFFFFFFFF,0,0,0x00,0x1C,0))
dll.VCI_StartCAN(4,0,0); time.sleep(0.3)
dll.VCI_ClearBuffer(4,0,0)

print('使能:', txrx(b'\xF3\xAB\x01\x00\x6B'))
print('正转:', txrx(b'\xF6\x00\x00\xC8\x32\x00\x6B'))
time.sleep(2)
print('转速:', txrx(b'\x35\x6B'))
print('停止:', txrx(b'\xFE\x98\x00\x6B'))
print('失能:', txrx(b'\xF3\xAB\x00\x00\x6B'))
dll.VCI_CloseDevice(4,0,0)
```

---

## 项目文件引用

- **手册原文**: `temp/ZDT_XS系列第二代闭环步进电机资料/3. 说明书/ZDT_X42S第二代闭环步进电机用户手册V1.0.5_260527.pdf`
- **MODBUS协议**: `temp/ZDT_XS系列第二代闭环步进电机资料/3. 说明书/ZDT闭环步进电机MODBUS协议使用说明V1.0.1_260401.pdf`
- **树莓派例程**: `temp/ZDT_XS系列第二代闭环步进电机资料/12.例程_树莓派Python/树莓派Python_串口通讯控制.py`
- **Arduino例程**: `temp/ZDT_XS系列第二代闭环步进电机资料/11.例程_Arduino/串口_RS232_RS485通讯控制/`
- **项目底盘代码**: `firmware/esp32-chassis/`（正式底盘固件，CAN 控制电机）；`firmware/maixcam-chassis/web/`（MaixCAM 调试桥，HTTP↔ESP32 串口）
- **CAN工具**: `can-nalyst-ii` 技能 — ControlCAN.dll 通用封装
- **MaixCAM控制**: `maixcam-ssh` 技能 — 远程推送代码到MaixCAM
