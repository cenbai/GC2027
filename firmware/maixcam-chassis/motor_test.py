"""
ZDT 电机通信测试
===============
放在 MaixCAM Pro 上运行，测试与电机的串口通信是否正常。

用法：
  1. SSH 到 MaixCAM，将此脚本推送到 /tmp/maixpy_run/main.py
  2. 运行: python /tmp/maixpy_run/main.py
  3. 观察输出：是否能收到电机的响应数据
"""

from maix import uart, pinmap, err, app, time, sys


# ========== UART 配置 ==========
# 优先 UART1（无 boot log），其次 UART0
UART_CONFIGS = [
    {
        "device": "/dev/ttyS1",
        "tx_pin": "A19", "tx_func": "UART1_TX",
        "rx_pin": "A18", "rx_func": "UART1_RX",
    },
    {
        "device": "/dev/ttyS0",
        "tx_pin": "A16", "tx_func": "UART0_TX",
        "rx_pin": "A17", "rx_func": "UART0_RX",
    },
]

MOTOR_ADDR = 1       # 电机 ID，默认 1
BAUDRATE = 115200    # 默认 115200


def init_uart():
    """尝试依次打开可用的 UART"""
    available = uart.list_devices()
    print(f"[INFO] 可用串口设备: {available}")

    for cfg in UART_CONFIGS:
        dev = cfg["device"]
        if dev not in available:
            print(f"[SKIP] {dev} 不在可用设备列表中")
            continue

        try:
            err.check_raise(
                pinmap.set_pin_function(cfg["tx_pin"], cfg["tx_func"]),
                f"配置 {cfg['tx_pin']} 失败")
            err.check_raise(
                pinmap.set_pin_function(cfg["rx_pin"], cfg["rx_func"]),
                f"配置 {cfg['rx_pin']} 失败")
            ser = uart.UART(dev, BAUDRATE)
            print(f"[OK] 打开 {dev} ({cfg['tx_pin']} TX, {cfg['rx_pin']} RX) @ {BAUDRATE}")
            return ser, dev
        except Exception as e:
            print(f"[FAIL] {dev}: {e}")

    raise RuntimeError("无法打开任何 UART 设备")


def send_cmd(ser, cmd: bytes, label: str = "") -> None:
    """发送命令并打印"""
    print(f"\n[TX] {label} → {cmd.hex(' ')}")
    ser.write(cmd)


def read_response(ser, timeout_ms: int = 300) -> bytes:
    """读取响应，以 0x6B 为帧尾或超时返回"""
    t0 = time.ticks_ms()
    buf = bytearray()
    while time.ticks_ms() - t0 < timeout_ms:
        b = ser.read(1)
        if b:
            buf.extend(b)
            if b[0] == 0x6B:          # 帧尾
                return bytes(buf)
        time.sleep_ms(1)
    return bytes(buf) if buf else b''


def test_read_register(ser, addr: int, func_code: int, aux: int = 0, label: str = ""):
    """发送读寄存器命令，打印响应"""
    if aux:
        cmd = bytes([addr, func_code, aux, 0x6B])
    else:
        cmd = bytes([addr, func_code, 0x6B])
    send_cmd(ser, cmd, label)
    time.sleep_ms(30)
    resp = read_response(ser)
    if resp:
        print(f"[RX] {label} ← {resp.hex(' ')} ({len(resp)} bytes)")
    else:
        print(f"[RX] {label} ← 无响应 (超时)")
    return resp


def main():
    print("=" * 50)
    print("  ZDT 电机通信测试")
    print(f"  目标电机地址: {MOTOR_ADDR}")
    print("=" * 50)

    ser, dev = init_uart()

    print("\n--- 测试 1: 读取固件版本 (0x1F) ---")
    test_read_register(ser, MOTOR_ADDR, 0x1F, label="读版本")

    print("\n--- 测试 2: 读取状态标志 (0x3A) ---")
    test_read_register(ser, MOTOR_ADDR, 0x3A, label="读状态")

    print("\n--- 测试 3: 读取实时位置 (0x36) ---")
    test_read_register(ser, MOTOR_ADDR, 0x36, label="读位置")

    print("\n--- 测试 4: 读取实时转速 (0x35) ---")
    test_read_register(ser, MOTOR_ADDR, 0x35, label="读转速")

    print("\n--- 测试 5: 读取编码器值 (0x31) ---")
    test_read_register(ser, MOTOR_ADDR, 0x31, label="读编码器")

    # 连续监听一段时间（看电机会不会主动上报）
    print("\n--- 监听 3 秒 (等待电机主动上报) ---")
    t0 = time.ticks_ms()
    while time.ticks_ms() - t0 < 3000:
        b = ser.read(1)
        if b:
            # 可能还有更多数据
            time.sleep_ms(5)
            rest = ser.read()
            data = b + (rest if rest else b'')
            print(f"[监听] ← {data.hex(' ')}")
        time.sleep_ms(10)

    print("\n[完成] 测试结束")
    print("如果所有命令均无响应，请检查：")
    print("  1. 电机 P_Serial 菜单是否为 UART_FUN")
    print("  2. 电机 UartBaud 是否为 115200")
    print("  3. 电机 ID_Addr 是否为 1")
    print("  4. TX/RX 是否交叉连接 (MaixCAM TX → 电机 RX)")
    print("  5. GND 是否共地")


if __name__ == "__main__":
    main()
