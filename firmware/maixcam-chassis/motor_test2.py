"""
ZDT 电机通信测试 v2 — 双串口扫描 + 原始字节嗅探
==============================================
同时尝试 UART0 和 UART1，并在两个口上发送命令。
也试试如果电机在 CAN 模式下，CAN 收发模块是否会
透传些什么数据过来。
"""

from maix import uart, pinmap, err, app, time, sys

MOTOR_ADDR = 1
BAUDRATE = 115200


def try_open(dev, tx_pin, tx_func, rx_pin, rx_func):
    """尝试打开一个 UART"""
    try:
        err.check_raise(pinmap.set_pin_function(tx_pin, tx_func), f"set {tx_pin} fail")
        err.check_raise(pinmap.set_pin_function(rx_pin, rx_func), f"set {rx_pin} fail")
        ser = uart.UART(dev, BAUDRATE)
        return ser
    except Exception as e:
        print(f"  [FAIL] {dev}: {e}")
        return None


def test_uart(name, ser, addr):
    """对一个 UART 跑全部测试命令"""
    cmds = [
        (bytes([addr, 0x1F, 0x6B]), "读版本 0x1F"),
        (bytes([addr, 0x3A, 0x6B]), "读状态 0x3A"),
        (bytes([addr, 0x36, 0x6B]), "读位置 0x36"),
        (bytes([addr, 0x35, 0x6B]), "读转速 0x35"),
        (bytes([addr, 0xF3, 0xAB, 0x01, 0x00, 0x6B]), "使能电机"),
    ]
    any_resp = False
    for cmd, label in cmds:
        ser.write(cmd)
        print(f"  [{name}] TX {label}: {cmd.hex(' ')}")
        time.sleep_ms(50)
        resp = ser.read()
        if resp:
            print(f"  [{name}] RX: {resp.hex(' ')}")
            any_resp = True
        else:
            print(f"  [{name}] RX: (无)")
    return any_resp


def sniff(ser, name, duration_ms=2000):
    """被动嗅探串口数据"""
    print(f"\n[{name}] 嗅探 {duration_ms}ms...")
    t0 = time.ticks_ms()
    got = False
    while time.ticks_ms() - t0 < duration_ms:
        b = ser.read(1)
        if b:
            time.sleep_ms(5)
            rest = ser.read()
            data = b + (rest if rest else b'')
            print(f"  [{name}] 嗅到: {data.hex(' ')}")
            got = True
        time.sleep_ms(10)
    if not got:
        print(f"  [{name}] 嗅探: 无任何数据")


def main():
    print("=" * 50)
    print("  ZDT 电机通信测试 v2 — 双 UART 扫描")
    print("=" * 50)

    uarts = {}

    # 尝试 UART0
    print("\n[初始化] UART0 (A16 TX, A17 RX)...")
    u0 = try_open("/dev/ttyS0", "A16", "UART0_TX", "A17", "UART0_RX")
    if u0:
        uarts["UART0"] = u0

    # 尝试 UART1
    print("[初始化] UART1 (A19 TX, A18 RX)...")
    u1 = try_open("/dev/ttyS1", "A19", "UART1_TX", "A18", "UART1_RX")
    if u1:
        uarts["UART1"] = u1

    if not uarts:
        print("[FATAL] 没有可用的 UART")
        return

    # 先嗅探，看有没有数据自发过来
    for name, ser in uarts.items():
        sniff(ser, name)

    # 逐个 UART 发命令
    for name, ser in uarts.items():
        print(f"\n--- [{name}] 发送测试命令 ---")
        test_uart(name, ser, MOTOR_ADDR)

    # 试试广播地址
    print("\n--- 广播地址 (0x00) 测试 ---")
    for name, ser in uarts.items():
        ser.write(bytes([0x00, 0x3A, 0x6B]))
        print(f"  [{name}] TX 广播读状态: 00 3a 6b")
        time.sleep_ms(50)
        resp = ser.read()
        if resp:
            print(f"  [{name}] RX: {resp.hex(' ')}")

    # 再嗅探一轮
    for name, ser in uarts.items():
        sniff(ser, name, 3000)

    print("\n" + "=" * 50)
    print("  诊断结论")
    print("=" * 50)
    print("如果两个 UART 都零响应：")
    print("  1. 电机 P_Serial 可能 = CAN1_MAP（CAN 模式）")
    print("     → 需要进电机菜单改成 UART_FUN")
    print("  2. 如果确实是 CAN 收发模块")
    print("     → 需要知道模块型号和协议（AT 指令？透传？）")
    print("  3. 检查物理接线：TX/RX 是否交叉，GND 是否共地")
    print("  4. 确认电机已上电")


if __name__ == "__main__":
    main()
