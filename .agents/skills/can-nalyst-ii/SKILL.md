---
name: can-nalyst-ii
description: >-
  CAN Nalyst-II (USBCAN-II / USBCAN-2E-U) CAN 总线分析调试工具的使用方法。
  当用户提到"CAN Nalyst"、"USBCAN"、"ControlCAN"、"USB-CAN"、"CAN卡"、"用电脑控制CAN"、"PC上发CAN帧"、或需要操作CAN总线设备时激活。
  涵盖：ControlCAN.dll 32位Python API封装、设备初始化/收发/滤波/波特率配置、扩展帧和标准帧、常见CAN协议适配。
---

# CAN Nalyst-II 使用指南

## 概述

本技能封装了通过 **CAN Nalyst-II 系列设备**（USBCAN-II / CANalyst-II / USBCAN-2E-U）在 PC 上进行 CAN 总线通信的全部方法。

### 硬件连接

```
PC (USB) ──→ CAN Nalyst-II ──CAN_H/CAN_L──→ CAN 总线设备
```

### DLL 信息

| 项目 | 值 |
|------|-----|
| DLL | `ControlCAN.dll`（32-bit） |
| 路径 | 通常随驱动安装，如 `D:/USB_CAN TOOL/ControlCAN.dll` |
| Python | 需用 **32-bit Python** 加载（DLL 是32位的） |

---

## 环境准备

```bash
# 下载 32-bit Python（若没有）
cd /tmp
curl -sL -o python32.zip "https://www.python.org/ftp/python/3.11.9/python-3.11.9-embed-win32.zip"
unzip -q python32.zip -d python32

# 使用 32-bit Python 运行脚本
temp/python32/python.exe your_script.py
```
技能文件夹自带32-bit Python，无需额外下载： .\tool\python32

---

## API 参考

### 设备类型常量

| 设备型号 | DevType |
|----------|---------|
| USBCAN-I | 1 |
| **USBCAN-II / CANalyst-II** | **4** |
| USBCAN-2E-U | 21 |

### 结构体定义 (Python)

```python
import ctypes, time

class VCI_INIT_CONFIG(ctypes.Structure):
    _fields_ = [
        ("AccCode",  ctypes.c_uint),    # 验收码
        ("AccMask",  ctypes.c_uint),    # 屏蔽码 (0xFFFFFFFF = 不过滤)
        ("Reserved", ctypes.c_uint),    # 保留
        ("Filter",   ctypes.c_ubyte),   # 滤波方式 (0=单滤波)
        ("Timing0",  ctypes.c_ubyte),   # 波特率参数0
        ("Timing1",  ctypes.c_ubyte),   # 波特率参数1
        ("Mode",     ctypes.c_ubyte),   # 0=正常, 1=只听
    ]

class VCI_CAN_OBJ(ctypes.Structure):
    _fields_ = [
        ("ID",         ctypes.c_uint),   # CAN ID (11/29位)
        ("TimeStamp",  ctypes.c_uint),   # 时间戳
        ("TimeFlag",   ctypes.c_ubyte),  # 时间戳有效
        ("SendType",   ctypes.c_ubyte),  # 0=正常, 1=单次
        ("RemoteFlag", ctypes.c_ubyte),  # 0=数据帧, 1=远程帧
        ("ExternFlag", ctypes.c_ubyte),  # 0=标准帧(11bit), 1=扩展帧(29bit)
        ("DataLen",    ctypes.c_ubyte),  # 数据长度 (0-8)
        ("Data",       ctypes.c_ubyte*8),# 数据字节
        ("Reserved",   ctypes.c_ubyte*3),
    ]
```

### 函数说明

```python
dll = ctypes.CDLL('path/to/ControlCAN.dll')

# ── 设备控制 ──
dll.VCI_OpenDevice(DevType, DevIndex, Reserved)      # → 1=成功, 0=失败
dll.VCI_CloseDevice(DevType, DevIndex)                # → 1=成功
dll.VCI_InitCAN(DevType, DevIndex, CANIndex, pConfig) # → 1=成功
dll.VCI_StartCAN(DevType, DevIndex, CANIndex)         # → 1=成功
dll.VCI_ResetCAN(DevType, DevIndex, CANIndex)         # 复位CAN通道
dll.VCI_ClearBuffer(DevType, DevIndex, CANIndex)       # 清空收发缓冲区

# ── 收发 ──
dll.VCI_Transmit(DevType, DevIndex, CANIndex, pObj, Count)  # → 成功帧数
dll.VCI_Receive(DevType, DevIndex, CANIndex, pObj, Count, WaitMs)  # → 收帧数

# ── 信息 ──
dll.VCI_ReadBoardInfo(DevType, DevIndex, pInfo)      # 读取设备信息
dll.VCI_ReadErrInfo(DevType, DevIndex, CANIndex, pErr)  # 读错误信息
dll.VCI_GetReceiveNum(DevType, DevIndex, CANIndex)   # 获取接收缓冲区帧数
```

### 初始化流程

```python
dll.VCI_OpenDevice(4, 0, 0)

cfg = VCI_INIT_CONFIG(0, 0xFFFFFFFF, 0, 0, 0x00, 0x1C, 0)  # 500Kbps
dll.VCI_InitCAN(4, 0, 0, ctypes.byref(cfg))

dll.VCI_StartCAN(4, 0, 0)
time.sleep(0.3)
dll.VCI_ClearBuffer(4, 0, 0)
```

### 收发封装

```python
def send_frame(can_id, data, extended=True):
    """发送CAN帧"""
    o = VCI_CAN_OBJ()
    o.ID = can_id
    o.EF = 1 if extended else 0
    o.DL = len(data)
    for i in range(len(data)):
        o.D[i] = data[i]
    dll.VCI_Transmit(4, 0, 0, ctypes.byref(o), 1)

def recv_frame(timeout_ms=300):
    """接收CAN帧，返回 (ID, data, extended) 或 None"""
    r = VCI_CAN_OBJ()
    n = dll.VCI_Receive(4, 0, 0, ctypes.byref(r), 1, timeout_ms)
    if n > 0:
        return (r.ID, bytes(r.D[:r.DL]), bool(r.EF))
    return None
```

---

## 波特率配置

基于 SJA1000 CAN 控制器，16MHz 时钟：

```
波特率 = 16000000 / (2 × (BRP+1) × (1 + TSEG1 + TSEG2))
```

### 常用参数表

| 波特率 | Timing0 | Timing1 | BRP | 采样点 |
|--------|---------|---------|-----|--------|
| 1M | 0x00 | 0x14 | 0 | ~75% |
| **500K** | **0x00** | **0x1C** | **0** | **~75%** |
| 250K | 0x01 | 0x1C | 1 | ~75% |
| 125K | 0x03 | 0x1C | 3 | ~75% |
| 100K | 0x04 | 0x1C | 4 | ~75% |
| 50K | 0x09 | 0x1C | 9 | ~75% |
| 25K | 0x12 | 0x1C | 18 | ~75% |
| 10K | 0x30 | 0x1C | 48 | ~75% |

```python
def calc_500k():   return 0x00, 0x1C
def calc_250k():   return 0x01, 0x1C
def calc_125k():   return 0x03, 0x1C
def calc_custom(kbps):
    """通用计算：尽量维持 75% 采样点（TSEG1=13, TSEG2=2）"""
    brp = int(16000000 / (2 * 16 * kbps)) - 1
    return (0 << 6) | brp, (1 << 4) | 12  # SJW=1, TSEG2=2, TSEG1=13
```

---

## 完整工作流

```python
import ctypes, time

dll = ctypes.CDLL('D:/USB_CAN TOOL/ControlCAN.dll')

# 定义结构体 (见上文)
class VCI_INIT_CONFIG(ctypes.Structure): ...
class VCI_CAN_OBJ(ctypes.Structure): ...

# 1. 打开
dll.VCI_OpenDevice(4, 0, 0)

# 2. 初始化 (500Kbps, 正常模式)
cfg = VCI_INIT_CONFIG(0, 0xFFFFFFFF, 0, 0, 0x00, 0x1C, 0)
dll.VCI_InitCAN(4, 0, 0, ctypes.byref(cfg))
dll.VCI_StartCAN(4, 0, 0)
time.sleep(0.3)
dll.VCI_ClearBuffer(4, 0, 0)

# 3. 发送 (扩展帧, ID=0x100, 数据=01 02 03)
send_frame(0x100, b'\x01\x02\x03')

# 4. 接收
r = recv_frame(500)
if r:
    can_id, data, is_ext = r
    print(f"RX: ID=0x{can_id:X} [{len(data)}] {' '.join(f'{b:02X}' for b in data)}")

# 5. 关闭
dll.VCI_CloseDevice(4, 0, 0)
```

---

## 常见问题排查

| 现象 | 原因 | 解决 |
|------|------|------|
| `VCI_OpenDevice` 返回0 | 驱动未装/设备未识别 | 重装驱动，重新插拔 |
| `VCI_InitCAN` 返回0 | 波特率参数错 | 检查Timing0/Timing1计算 |
| 收不到任何帧 | 波特率不匹配 / CAN_H/L接反 / 缺终端电阻 | 逐项排查，可以用listener模式 |
| RX帧ID全是0xFF或乱码 | 波特率不对 | 用波特率侦测工具 |
| Python报错"不是有效Win32" | Python是64bit的，DLL是32bit的 | 换32bit Python |
| 发送返回0 | 总线忙 / 硬件故障 | 检查CAN总线状态 |

---

## 辅助工具

| 工具 | 路径 | 用途 |
|------|------|------|
| USB_CAN_Tool.exe | `D:/USB_CAN TOOL/USB_CAN_Tool.exe` | 官方上位机，可视化收发 |
| USBCAN Test.exe | `D:/USB_CAN TOOL/USBCAN Test.exe` | 硬件测试 |
| 波特率计算工具 | `D:/USB_CAN TOOL/波特率计算工具.exe` | 计算任意波特率参数 |
| 波特率侦测 | `D:/USB_CAN TOOL/BR Detect.exe` | 自动侦测总线波特率 |

---

## 应用场景示例

> 本技能提供通用的 CAN Nalyst-II 控制能力，具体设备协议需额外指定。
> 例如本项目中的 ZDT 电机：见 `CAM_Chassis/` 目录和电机手册。

### 过滤器配置

```python
# 只接收ID=0x100-0x1FF的帧
cfg = VCI_INIT_CONFIG(
    AccCode = 0x00000100,  # 基础ID
    AccMask = 0xFFFFFE00,  # 屏蔽位 (1=不关心, 0=必须匹配)
    Filter = 0, Timing0 = 0x00, Timing1 = 0x1C, Mode = 0
)
```

### 只听模式（不影响总线）

```python
cfg = VCI_INIT_CONFIG(0, 0xFFFFFFFF, 0, 0, 0x00, 0x1C, Mode=1)  # Mode=1
```

### 标准帧 vs 扩展帧

```python
# 标准帧 (11-bit ID)
o.EF = 0; o.ID = 0x7FF  # max 11-bit = 0x7FF

# 扩展帧 (29-bit ID)
o.EF = 1; o.ID = 0x1FFFFFFF  # max 29-bit
```
