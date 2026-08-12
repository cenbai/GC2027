"""
ZDT 电机通信扫描 v3 — 多波特率嗅探
==================================
在 UART0 和 UART1 上用多种波特率被动嗅探，
检测是否有任何数据从 CAN 收发模块/电机方向过来。
同时尝试发送 ZDT 协议命令。
"""

from maix import uart, pinmap, err, time, sys

MOTOR_ADDR = 1

# 所有要尝试的波特率（电机支持的）
BAUDS = [115200, 921600, 512000, 256000, 57600, 38400, 19200, 9600, 25000, 500000, 1000000]

# IO 配置
UART_PINS = [
    ("/dev/ttyS1", "A19", "UART1_TX", "A18", "UART1_RX"),
    ("/dev/ttyS0", "A16", "UART0_TX", "A17", "UART0_RX"),
]


def sniff_baud(dev, tx_pin, tx_func, rx_pin, rx_func, baud):
    """用一个特定波特率嗅探 1 秒"""
    try:
        err.check_raise(pinmap.set_pin_function(tx_pin, tx_func), "")
        err.check_raise(pinmap.set_pin_function(rx_pin, rx_func), "")
        ser = uart.UART(dev, baud)

        # 发送几条 ZDT 协议命令
        cmds = [
            bytes([MOTOR_ADDR, 0x3A, 0x6B]),
            bytes([MOTOR_ADDR, 0x1F, 0x6B]),
            bytes([0x00, 0x3A, 0x6B]),        # 广播
        ]
        for cmd in cmds:
            ser.write(cmd)
            time.sleep_ms(20)

        # 嗅探响应
        t0 = time.ticks_ms()
        got = b''
        while time.ticks_ms() - t0 < 300:
            b = ser.read(1)
            if b:
                time.sleep_ms(3)
                rest = ser.read()
                got += b + (rest if rest else b'')
                if b[0] == 0x6B or (rest and rest[-1] == 0x6B):
                    break
            time.sleep_ms(5)

        if got:
            return baud, got
    except Exception as e:
        pass
    return baud, None


def main():
    print("=" * 50)
    print("  ZDT 电机扫描 v3 — 多波特率嗅探")
    print("=" * 50)

    found = []

    for dev, tx_pin, tx_func, rx_pin, rx_func in UART_PINS:
        name = tx_pin
        print(f"\n[{dev} ({tx_pin}/{rx_pin})] 扫描 {len(BAUDS)} 种波特率...")

        for baud in BAUDS:
            b, data = sniff_baud(dev, tx_pin, tx_func, rx_pin, rx_func, baud)
            if data:
                print(f"  ★ {baud:>8} baud → {data.hex(' ')} ({len(data)} bytes)")
                found.append((dev, baud, data))

        if not any(f[0] == dev for f in found):
            print(f"  [{dev}] 所有波特率均无响应")

    print("\n" + "=" * 50)
    if found:
        print(f"  发现 {len(found)} 个有响应的组合：")
        for dev, baud, data in found:
            print(f"    {dev} @ {baud}: {data.hex(' ')}")
    else:
        print("  结论：所有 UART × 所有波特率 = 零响应")
        print()
        print("  你的 CAN 收发模块具体是什么型号？")
        print("  常见情况：")
        print("  A) 纯 CAN 收发器 (TJA1050/SN65HVD230)")
        print("     → 只做电平转换，不转协议")
        print("     → 需要电机切到 UART_FUN 模式，直连 UART")
        print("     → 或者用 MCP2515 SPI-CAN 模块")
        print("  B) UART 转 CAN 桥接模块")
        print("     → 需要知道模块的串口协议")
        print("     → 常见: 透传模式 / AT指令 / CANable协议")
        print("  C) 电机 P_Serial = CAN1_MAP")
        print("     → 需要进电机菜单改成 UART_FUN")
        print("     → 或者确认 CAN 收发模块支持 UART 侧")


if __name__ == "__main__":
    main()
