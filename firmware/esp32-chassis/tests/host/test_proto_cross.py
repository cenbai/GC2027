# -*- coding: utf-8 -*-
"""主机回归 4b/4：固件上报帧 <-> 桥 protocol.py 逐字节交叉核对。

frame_dump（g++ 编真实 chassis_events.cpp/link.cpp）把真实组帧结果打到 stdout；
本脚本用固件产出的同一串字节喂桥的真实切帧/解析函数，断言两边对同一份字节的理解一致。
同时核对命令 pack_* 的字节布局与固件 main.cpp 的 len 口径。
"""
import os
import re
import struct
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
APP = os.path.abspath(os.path.join(HERE, "..", "..", "..", "maixcam-chassis", "app"))
sys.path.insert(0, APP)
import protocol  # noqa: E402  （真实桥协议实现）

FAILS = []


def check(cond, msg):
    if not cond:
        FAILS.append(msg)


def near(a, b, tol=1e-6):
    return abs(a - b) <= tol


def get_frames(binary):
    out = subprocess.run([binary], capture_output=True, text=True, check=True).stdout
    frames = []
    order = []
    for line in out.splitlines():
        if line.startswith("# "):
            order.append(line[2:].strip())
        elif line.startswith("FRAME "):
            frames.append(bytes.fromhex(line[6:].strip()))
    return frames, order


def expect_cmd(frame, cmd, name):
    check(len(frame) == protocol.REPORT_LEN,
          "%s: 帧长 %d != REPORT_LEN=%d" % (name, len(frame), protocol.REPORT_LEN))
    check(frame[0] == protocol.HEAD and frame[1] == 0x0D and frame[2] == protocol.STREAM,
          "%s: 帧头不是 AA 0D FE：%s" % (name, frame[:3].hex()))
    check(frame[3] == cmd, "%s: cmd=0x%02X 期望 0x%02X" % (name, frame[3], cmd))


def main():
    binary = sys.argv[1]
    frames, order = get_frames(binary)
    # 顺序：boot(0A,0B) / status(05) / arrived(09) / gyro(0B) / align(3B)
    check(len(frames) == 6, "预期 6 帧，实得 %d" % len(frames))
    if len(frames) != 6:
        print("FAIL test_proto_cross: 帧数不符"); return 1

    boot, boot_gyro, status, arrived, gyro, align = frames
    expect_cmd(boot, protocol.RPT_BOOT, "0x0A")
    expect_cmd(boot_gyro, protocol.RPT_GYRO_SCALE, "0x0B(boot)")
    expect_cmd(status, protocol.RPT_STATUS, "0x05")
    expect_cmd(arrived, protocol.RPT_ARRIVED, "0x09")
    expect_cmd(gyro, protocol.RPT_GYRO_SCALE, "0x0B")
    expect_cmd(align, protocol.RPT_STATION_ALIGN, "0x3B")

    # 一次性把 6 帧 + 混入的文字日志喂给桥侧切帧器：必须原样切回 6 帧、junk 只含日志
    stream = b"[M] Map seeded (2250, 150) heading 180 deg\n" + b"".join(frames) + \
             b"[Z] A1 STATUS=0x00\n"
    got, rest, junk = protocol.split_reports_ex(stream)
    check(got == frames, "split_reports_ex 切回帧与固件字节不一致")
    # 桥侧语义：末尾 <=KEEP_TAIL 字节作为"可能是跨读取帧头残片"留在 rest，
    # 之前的文字日志进 junk。这里两者都必须只是日志文本、不能吞掉任何帧字节。
    check(junk + b"".join(got) + rest == stream, "切帧把帧字节丢了/串了（junk/frames/rest 拼不回原流）")
    check(b"[M] Map seeded" in junk, "junk 未收集到串口文字日志：%r" % junk)
    check(b"[Z] A1 STATUS" in rest + junk, "尾部日志未保留：%r" % rest)

    # ── 0x0A BOOT ──
    r = protocol.parse_report(boot)
    check(r["kind"] == "boot", "0x0A kind=%r" % r)
    check(r["reason"] == 0, "0x0A reason(ESP_RST_POWERON)=%r" % r["reason"])
    check(r["seq"] == 1, "0x0A seq=%r" % r["seq"])

    # ── 0x0B 陀螺标度（单值 ×10000）──
    for f, tag in ((boot_gyro, "boot 0x0B"), (gyro, "0x0B")):
        r = protocol.parse_report(f)
        check(r["kind"] == "gyro_scale", "%s kind=%r" % (tag, r))
        check(near(r["scale"], 0.9987, 1e-4), "%s scale=%r" % (tag, r["scale"]))

    # ── 0x05 状态帧 ──
    r = protocol.parse_report(status)
    check(r["kind"] == "status", "0x05 kind=%r" % r)
    check(r["x"] == 1234 and r["y"] == 567, "0x05 位置=(%r,%r)" % (r["x"], r["y"]))
    check(near(r["yaw_deg"], 180.25, 1e-2), "0x05 yaw=%r" % r["yaw_deg"])
    check(r["moving"] is False, "0x05 moving=%r" % r["moving"])
    check(r["calibrated"] is True, "0x05 calibrated=%r" % r["calibrated"])
    check(r["radar_pose_ok"] is True, "0x05 radar_pose_ok=%r" % r["radar_pose_ok"])

    # ── 0x09 ARRIVED ──
    r = protocol.parse_report(arrived)
    check(r["kind"] == "arrived", "0x09 kind=%r" % r)
    check(r["reason"] == 1 and protocol.ARRIVED_REASON.get(r["reason"]) == "转向到位",
          "0x09 reason=%r" % r["reason"])
    check(r["x"] == 100 and r["y"] == 200, "0x09 位置=(%r,%r)" % (r["x"], r["y"]))
    check(near(r["yaw_deg"], -123.45, 1e-2), "0x09 yaw=%r" % r["yaw_deg"])

    # ── 0x3B 站点精定位 ──
    r = protocol.parse_report(align)
    check(r["kind"] == "station_align", "0x3B kind=%r" % r)
    check(r["code"] == 0 and r["iters"] == 2, "0x3B code/iters=%r/%r" % (r["code"], r["iters"]))
    check(near(r["du_px"], -3.21, 1e-2) and near(r["dv_px"], 4.56, 1e-2),
          "0x3B du/dv=%r/%r" % (r["du_px"], r["dv_px"]))
    check(near(r["df0_mm"], -57.8, 1e-2) and near(r["dr0_mm"], 78.9, 1e-2),
          "0x3B df0/dr0=%r/%r" % (r["df0_mm"], r["dr0_mm"]))
    check(r["code"] in protocol.STATION_ALIGN_CODE, "0x3B 结果码未登记")

    # ── ACK：0xAA 0x02 0x01 status 独立于 15B 定长帧 ──
    ack = b"junk" + protocol.wrap(bytes([0x01, 1])) + b"tail"
    status_byte, rest_ack = protocol.extract_ack(ack)
    check(status_byte == 1, "ACK status=%r" % status_byte)
    check(rest_ack == b"junktail", "ACK 剩余=%r" % rest_ack)

    # ── 命令字节布局：桥 pack_* vs 固件 main.cpp 的 len 口径 ────────────────
    # 期望值 = firmware/esp32-chassis/src/main.cpp 中每个 case 的 len（含 FE、cmd 共 2B）。
    pack_cases = [
        ("0x02 STOP",    protocol.pack_stop(),                    2, 0x02),
        ("0x06 CAL(2)",  protocol.pack_calibrate(10, 20),         10, 0x06),
        ("0x06 CAL(3)",  protocol.pack_calibrate(10, 20, 18000),  14, 0x06),
        ("0x07 MOVE_TO", protocol.pack_move_to(100, 200, 300),    12, 0x07),
        ("0x08 TURN_TO", protocol.pack_turn_to(-9000),            6, 0x08),
        ("0x11 IMU_CAL", protocol.pack_imu_calib(),               2, 0x11),
        ("0x12 SCALE",   protocol.pack_gyro_scale(0.9987),        4, 0x12),
        ("0x13 DUTY",    protocol.pack_set_radar_duty(50),        3, 0x13),
        ("0x16 ALIGN0",  protocol.pack_station_align(0),          3, 0x16),
        ("0x16 ALIGN1",  protocol.pack_station_align(1, 4, 8.0),  8, 0x16),
        ("0x16 ALIGN2",  protocol.pack_station_align(2),          3, 0x16),
        ("0x20 ACTION",  protocol.pack_manip_action(7, 2),        4, 0x20),
        ("0x21 SERVO",   protocol.pack_servo_set(0, 90.0),        5, 0x21),
        ("0x23 TRAY",    bytes([protocol.STREAM, 0x23, 1]),       3, 0x23),
        ("0x24 MAST",    bytes([protocol.STREAM, 0x24, 1]),       3, 0x24),
        ("0x25 ARM_CAL", protocol.pack_arm_calibrate(),           2, 0x25),
        ("0x26 ARM_MM",  protocol.pack_arm_move_mm(1, 50),        5, 0x26),
        ("0x27 ARM_POS", protocol.pack_arm_pos(0),                3, 0x27),
        ("0x2A SERVO_US", protocol.pack_servo_us(0, 1500),        5, 0x2A),
        ("0x2B LIMITS",  protocol.pack_arm_limits(1),             3, 0x2B),
        ("0x2E VIS0",    protocol.pack_arm_visual_center(0),      3, 0x2E),
        ("0x2E VIS3",    protocol.pack_arm_visual_center(3, 12000), 5, 0x2E),
        ("0x2E VIS4",    protocol.pack_arm_visual_center(4, 12000, 800), 9, 0x2E),
        ("0x2F CAM",     protocol.pack_arm_cam_ctl(0, 1),         4, 0x2F),
        ("0x37 RELEASE", protocol.pack_arm_release(1),            3, 0x37),
        ("0x38 SCAN0",   protocol.pack_arm_scan(0, 9000, 23000, 50, 1), 11, 0x38),
        ("0x3A CHAIN",   protocol.pack_chain_map([2, 1, 3]),      5, 0x3A),
    ]
    for name, payload, want_len, want_cmd in pack_cases:
        check(len(payload) == want_len,
              "%s: payload len=%d，固件分发要求 %d" % (name, len(payload), want_len))
        check(payload[0] == protocol.STREAM and payload[1] == want_cmd,
              "%s: 帧体首两字节=%s" % (name, payload[:2].hex()))
        wrapped = protocol.wrap(payload)
        check(len(wrapped) == want_len + 2 and wrapped[0] == protocol.HEAD
              and wrapped[1] == want_len,
              "%s: wrap() 帧头/长度不对：%s" % (name, wrapped[:2].hex()))

    # 0x01 MOVE（车体系相对）/0x04 TURN（相对角）固件侧有分发，但桥侧无 packer：
    # 只有 /move、/turn 走 MOVE_TO/TURN_TO（绝对坐标）。属兼容性缺口，这里只告警。
    if not hasattr(protocol, "pack_move") or not hasattr(protocol, "pack_turn"):
        print("WARN 桥侧无 pack_move/pack_turn：0x01/0x04 无法从唯一上位机链路下发"
              "（固件 main.cpp 仍有 case 0x01/0x04）")

    # 已删除命令不得复活：0x0C-0x0F / 0x15 / 0x3C 在桥源码里不能有活引用
    bridge_src = ""
    for fn in ("protocol.py", "httpd.py", "sequence.py", "routine.py", "bridge.py", "planner.py"):
        p = os.path.join(APP, fn)
        if os.path.exists(p):
            bridge_src += open(p, encoding="utf-8").read()
    # 只查"活引用"（路由分发/常量定义/函数名）；注释里的"已移除"说明不算。
    active_patterns = (
        r'startswith\("/run_path', r'startswith\("/path"', r'def\s+\w*run_path',
        r'CMD_PATH\s*=', r'pack_path\s*\(', r'station_kf',
        r'startswith\("/kf_param', r'CMD_KF\s*=', r'pack_kf\s*\(',
    )
    for pat in active_patterns:
        check(re.search(pat, bridge_src) is None, "桥源码仍有已删除命令的活引用：%r" % pat)

    if FAILS:
        print("FAIL test_proto_cross:")
        for f in FAILS:
            print("  -", f)
        return 1
    print("PASS test_proto_cross (%d frames, %d command layouts)" %
          (len(frames), len(pack_cases)))
    return 0


if __name__ == "__main__":
    sys.exit(main())
