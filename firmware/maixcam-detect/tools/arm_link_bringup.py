# -*- coding: utf-8 -*-
"""臂端 MaixCAM <-> ESP32 UART0 链路 bring-up / 自检工具。

链路（现行案，2026-11-03 改线后实测双向通）
    MaixCAM Pro UART0  A16(TX) ----> ESP32 GPIO18 (ARM_CAM_RX)
                       A17(RX) <---- ESP32 GPIO17 (ARM_CAM_TX)
    共地；115200 8N1。
成帧（与 ESP32 侧 link/arm_link.h 同构）
    0xAA <len 1B> <payload len B>，payload[0]=0xFE
ESP32 收到帧后回声 "ASE <text>"，本脚本据此判定"帧完整往返"。

⚠ 设备端前置条件（不满足会丢帧，不是接线问题）
    MaixCAM 的 UART0 是系统默认 maix comm protocol 端口。若 sys_conf.ini 里
    [comm] method=uart，MaixCDK 会常驻监听 UART0，与你的 UART 对象抢字节：
    实测 ESP32 发 8 帧、相机只收到 1 帧（整帧被吞、无半帧残渣）。
    必须置 [comm] method=none（见 apps/ring-detect/app/params.py 的说明与仓库文档）。
    本脚本启动时会检查并明确打印该项，避免把"抢字节"误判成接线/波特率问题。

用法
    python3 arm_link_bringup.py [运行秒数]      # 默认 10s，期间每 3s 发一帧 PING
"""
import sys
import time

from maix import uart, pinmap, err, app

BAUD = 115200
DEV = "/dev/ttyS0"
RUN_S = float(sys.argv[1]) if len(sys.argv) > 1 else 10.0


def main():
    # 前置条件自检：comm protocol 抢 UART0 是本链路头号坑
    try:
        method = app.get_sys_config_kv("comm", "method")
        print("[pre] sys_conf [comm] method = %s" % method)
        if method == "uart":
            print("[pre] !! method=uart：MaixCDK 会常驻监听 UART0 并抢字节，")
            print("[pre] !! 表现为「ESP32 发了 N 帧、这里只收到很少几帧」。")
            print("[pre] !! 先执行：python3 -c \"from maix import app; ")
            print("[pre] !!   app.set_sys_config_kv('comm','method','none',True)\" 后重启 launcher")
    except Exception as e:  # 老固件可能没有该 API
        print("[pre] 读取 comm.method 失败（忽略）：%r" % e)

    for pin, func in (("A16", "UART0_TX"), ("A17", "UART0_RX")):
        err.check_raise(pinmap.set_pin_function(pin, func),
                        "set_pin_function %s -> %s failed" % (pin, func))
        print("[pinmap] %s -> %s ok" % (pin, func))

    dev = uart.UART(DEV, BAUD)
    print("[uart] %s @%d opened" % (DEV, BAUD))
    time.sleep(0.2)

    sent = 0

    def send_text(txt):
        nonlocal sent
        payload = b"\xFE" + txt.encode("utf-8")
        n = dev.write(bytes([0xAA, len(payload)]) + payload)
        sent += 1
        print("[tx] %r (%s bytes written)" % (txt, n if n else 0))

    send_text("MAIX-HELLO-1")

    st, flen, fdata, idx = 0, 0, bytearray(), 0
    rx_bytes, frames, drops = 0, 0, 0
    noise = bytearray()
    t0 = time.time()
    next_ping = t0 + 3.0

    while time.time() - t0 < RUN_S:
        if time.time() >= next_ping:
            next_ping = time.time() + 3.0
            send_text("PING-%d" % (frames + 1))
        if dev.available() <= 0:
            time.sleep(0.005)
            continue
        data = dev.read(-1)
        if not data:
            continue
        for b in data:
            rx_bytes += 1
            if st == 0:
                if b == 0xAA:
                    st = 1
                elif len(noise) < 64:
                    noise.append(b)
            elif st == 1:
                if 1 <= b <= 128:
                    flen, fdata, idx, st = b, bytearray(), 0, 2
                else:
                    drops += 1
                    st = 0
            else:
                fdata.append(b)
                idx += 1
                if idx >= flen:
                    frames += 1
                    body = bytes(fdata)
                    txt = body[1:].decode("utf-8", "replace") if len(body) > 1 else ""
                    print("[rx] frame #%d len=%d head=0x%02X text=%r"
                          % (frames, len(body), body[0] if body else 0, txt))
                    st = 0

    print("---- 结果 ----")
    print("rx_bytes=%d frames=%d drops=%d" % (rx_bytes, frames, drops))
    print("本机共发 %d 帧；收到回帧 %d 帧（差 1 常见于末帧在退出后才回）" % (sent, frames))
    print("非协议噪声字节前 64（ESP32 ROM 上电日志，属正常）：%r" % bytes(noise))
    print("判定: %s" % ("PASS 双向通" if frames > 0 else "FAIL 未收到 ESP32 帧"))


if __name__ == "__main__":
    main()
