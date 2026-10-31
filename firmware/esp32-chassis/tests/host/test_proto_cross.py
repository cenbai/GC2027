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
import time

# Windows 控制台默认 GBK：用例输出里的 °/帧/乱码替换符会让 print 直接崩
try:
    sys.stdout.reconfigure(encoding="utf-8", errors="replace")
    sys.stderr.reconfigure(encoding="utf-8", errors="replace")
except Exception:
    pass

HERE = os.path.dirname(os.path.abspath(__file__))
CHASSIS = os.path.abspath(os.path.join(HERE, "..", "..", "..", "maixcam-chassis"))
APP = os.path.join(CHASSIS, "app")
# 用**包导入**（app.protocol / app.bridge）：bridge 内部是 `from . import protocol`，
# 与顶层 import protocol 会是两个模块实例（LINK_STATS 分家）⇒ 必须统一成 app.protocol。
sys.path.insert(0, CHASSIS)
from app import protocol          # noqa: E402  （真实桥协议实现）
from app.bridge import Bridge     # noqa: E402  （真实桥状态机，混合流用例用）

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
    consts = {}
    selfcheck = {}
    for line in out.splitlines():
        if line.startswith("# link_max_payload "):
            consts["link_max_payload"] = int(line.split()[-1])
        elif line.startswith("# link_max_frame_len "):
            consts["link_max_frame_len"] = int(line.split()[-1])
        elif line.startswith("# link_report_len "):
            consts["link_report_len"] = int(line.split()[-1])
        elif line.startswith("# link_report_bytes "):
            consts["link_report_bytes"] = int(line.split()[-1])
        elif line.startswith("# link_ack_len "):
            consts["link_ack_len"] = int(line.split()[-1])
        elif line.startswith("# path_max_wp "):
            consts["path_max_wp"] = int(line.split()[-1])
        elif line.startswith("# path_corner_r_mm "):
            consts["path_corner_r_mm"] = float(line.split()[-1])
        elif line.startswith("# parser "):
            # 固件侧解析器自检（成帧 → 喂回 → 通过 / 翻字节 → 拒收 / 超时复位）
            for p in line[2:].split()[1:]:
                k, v = p.split("=")
                selfcheck[k] = int(v)
        elif line.startswith("# "):
            order.append(line[2:].strip())
        elif line.startswith("FRAME "):
            frames.append(bytes.fromhex(line[6:].strip()))
    return frames, order, consts, selfcheck


def expect_cmd(frame, cmd, name):
    check(len(frame) == protocol.REPORT_LEN,
          "%s: 帧长 %d != REPORT_LEN=%d（AA len FE cmd 11B crc）"
          % (name, len(frame), protocol.REPORT_LEN))
    check(frame[1] == protocol.REPORT_LEN_BYTE,
          "%s: len 字段 0x%02X != 0x%02X（len = payload + CRC）"
          % (name, frame[1], protocol.REPORT_LEN_BYTE))
    check(frame[0] == protocol.HEAD and frame[2] == protocol.STREAM,
          "%s: 帧头不是 AA .. FE：%s" % (name, frame[:3].hex()))
    check(frame[3] == cmd, "%s: cmd=0x%02X 期望 0x%02X" % (name, frame[3], cmd))
    # 固件算的 CRC 必须能被桥的 crc8 复现（CRC 参数两端口径一致）
    check(frame[-1] == protocol.frame_crc8(frame[1], frame[2:-1]),
          "%s: CRC 不符（帧 %s，桥算 %02X）"
          % (name, frame[-1:].hex(), protocol.frame_crc8(frame[1], frame[2:-1])))


class FakeSerial:
    """假串口：write() 记下命令线帧并立刻投一条真实 ACK 回桥（等价真机 ACK）。

    为什么要它：混合流用例必须证明"ACK 会计入 cmds.acked"，那就得走真实的
    bridge.send() 路径（写命令 → reader/consume → _ack → acked++），不能只测
    protocol 层。这里把"ACK 从串口进来"这一步同步投回 _consume 即可。
    """

    def __init__(self, bridge, ack_status=1):
        self.bridge = bridge
        self.ack_status = ack_status
        self.written = bytearray()

    def write(self, data):
        self.written += bytes(data)
        self.bridge._consume(protocol.wrap(bytes([protocol.RPT_ACK, self.ack_status])))
        return len(data)

    def read(self, _n):
        return b""

    def close(self):
        pass


def main():
    binary = sys.argv[1]
    frames, order, fw_consts, selfcheck = get_frames(binary)

    # ── 固件协议常量 ↔ 桥常量交叉核对（0x0C PATH_LEG 单帧上限/载荷上限）──
    check(fw_consts.get("link_max_payload") is not None, "frame_dump 未导出 LINK_MAX_PAYLOAD")
    check(fw_consts.get("path_max_wp") is not None, "frame_dump 未导出 CHASSIS_PATH_MAX_WP")
    if fw_consts.get("path_max_wp") is not None:
        check(protocol.MAX_PATH_LEG_POINTS == fw_consts["path_max_wp"],
              "桥 MAX_PATH_LEG_POINTS=%d != 固件 CHASSIS_PATH_MAX_WP=%d"
              % (protocol.MAX_PATH_LEG_POINTS, fw_consts["path_max_wp"]))
    if fw_consts.get("link_max_payload") is not None:
        need = 5 + 4 * protocol.MAX_PATH_LEG_POINTS
        check(need <= fw_consts["link_max_payload"],
              "0x0C 满载 payload %d > 固件 LINK_MAX_PAYLOAD=%d" % (need, fw_consts["link_max_payload"]))
        check(protocol.MAX_PAYLOAD == fw_consts["link_max_payload"],
              "桥 MAX_PAYLOAD=%d != 固件 LINK_MAX_PAYLOAD=%d"
              % (protocol.MAX_PAYLOAD, fw_consts["link_max_payload"]))
    # ── 帧长/CRC 口径交叉核对（len 语义、上报帧定长、ACK 线长）──
    if fw_consts.get("link_max_frame_len") is not None:
        check(protocol.MAX_FRAME_LEN == fw_consts["link_max_frame_len"],
              "桥 MAX_FRAME_LEN=%d != 固件 LINK_MAX_FRAME_LEN=%d"
              % (protocol.MAX_FRAME_LEN, fw_consts["link_max_frame_len"]))
    if fw_consts.get("link_report_len") is not None:
        check(protocol.REPORT_LEN_BYTE == fw_consts["link_report_len"],
              "桥 REPORT_LEN_BYTE=%d != 固件 LINK_REPORT_LEN=%d"
              % (protocol.REPORT_LEN_BYTE, fw_consts["link_report_len"]))
        check(protocol.REPORT_LEN_BYTE == protocol.REPORT_PAYLOAD + protocol.CRC_LEN,
              "上报帧 len 字段 %d != payload %d + CRC %d"
              % (protocol.REPORT_LEN_BYTE, protocol.REPORT_PAYLOAD, protocol.CRC_LEN))
    if fw_consts.get("link_report_bytes") is not None:
        check(protocol.REPORT_LEN == fw_consts["link_report_bytes"],
              "桥 REPORT_LEN=%d != 固件线上帧长 %d"
              % (protocol.REPORT_LEN, fw_consts["link_report_bytes"]))
    if fw_consts.get("link_ack_len") is not None:
        check(protocol.ACK_LEN_BYTE == fw_consts["link_ack_len"],
              "桥 ACK_LEN_BYTE=%d != 固件 LINK_ACK_LEN=%d"
              % (protocol.ACK_LEN_BYTE, fw_consts["link_ack_len"]))
    # 注：圆弧半径不再是跨端常量——固件连续路径已改为 κ 连续圆角（PATH_KAPPA_DOT_*），
    # 桥 params.CORNER_R_MM 只服务桥内 0x0C 调试通路的走廊复核，与固件几何不再同口径。
    # 顺序：boot(0A,0B) / status(05) / arrived(09) / gyro(0B) / align(3B) / attitude(3D) / turnmeas(3E)
    check(len(frames) == 8, "预期 8 帧，实得 %d" % len(frames))
    if len(frames) != 8:
        print("FAIL test_proto_cross: 帧数不符"); return 1

    # ── 固件解析器自检（真实 link.cpp：成帧 → 喂回 → 通过；翻字节 → 拒收）──
    check(bool(selfcheck), "frame_dump 未输出解析器自检行")
    for k in ("shape", "clean", "corrupt_rejected", "resync_crc", "len_rejected",
              "after_len", "short_rejected", "resync_timeout"):
        check(selfcheck.get(k) == 1, "固件解析器自检 %s=%r（应为 1）" % (k, selfcheck.get(k)))
    check(selfcheck.get("crc_err", 0) >= 1, "固件解析器未记录 CRC 失败：%r" % (selfcheck,))
    check(selfcheck.get("timeout_drop", 0) >= 1, "固件解析器未记录半帧超时：%r" % (selfcheck,))

    boot, boot_gyro, status, arrived, gyro, align, attitude, turnmeas = frames
    expect_cmd(boot, protocol.RPT_BOOT, "0x0A")
    expect_cmd(boot_gyro, protocol.RPT_GYRO_SCALE, "0x0B(boot)")
    expect_cmd(status, protocol.RPT_STATUS, "0x05")
    expect_cmd(arrived, protocol.RPT_ARRIVED, "0x09")
    expect_cmd(gyro, protocol.RPT_GYRO_SCALE, "0x0B")
    expect_cmd(align, protocol.RPT_STATION_ALIGN, "0x3B")
    expect_cmd(attitude, protocol.RPT_ATTITUDE, "0x3D")
    expect_cmd(turnmeas, protocol.RPT_TURNMEAS, "0x3E")

    # 一次性把 8 帧 + 混入的文字日志喂给桥侧切帧器：必须原样切回 8 帧、junk 只含日志
    stream = b"[M] Map seeded (2250, 150) heading 180 deg\n" + b"".join(frames) + \
             b"[Z] A1 STATUS=0x00\n"
    got, rest, junk = protocol.split_reports_ex(stream)
    check(got == frames, "split_reports_ex 切回帧与固件字节不一致")
    # 桥侧语义：帧外的字节全部当文字日志进 junk（错帧字节按设计丢弃，不进 junk）；
    # rest 只留"可能是跨读取帧头残片"的未完成帧。这里做一个精确的字节账：
    #   输入总字节 = junk + rest + 所有帧字节（一帧 16B）⇒ 没有丢/串任何帧字节。
    check(len(junk) + len(rest) + protocol.REPORT_LEN * len(got) == len(stream),
          "切帧字节账不平（丢/串字节）：junk=%d rest=%d frames=%d 输入=%d"
          % (len(junk), len(rest), len(got), len(stream)))
    check(b"[M] Map seeded" in junk, "junk 未收集到串口文字日志：%r" % junk)
    check(b"[Z] A1 STATUS" in junk + rest, "尾部日志未保留：%r" % (junk + rest))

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

    # ── 0x3D 姿态原始观测（转向误差标定的观测通道）──
    # 固件桩：yaw_imu=1.2340rad / yaw_enc=1.2000rad / rate=−2.50dps
    r = protocol.parse_report(attitude)
    check(r["kind"] == "attitude", "0x3D kind=%r" % r)
    check(r["yaw_imu_mrad"] == 1234, "0x3D yaw_imu_mrad=%r" % r["yaw_imu_mrad"])
    check(r["yaw_enc_mrad"] == 1200, "0x3D yaw_enc_mrad=%r" % r["yaw_enc_mrad"])
    check(r["rate_cdps"] == -250, "0x3D rate_cdps=%r" % r["rate_cdps"])
    check(near(r["yaw_imu_deg"], 70.7030, 1e-3), "0x3D yaw_imu_deg=%r" % r["yaw_imu_deg"])
    check(near(r["yaw_enc_deg"], 68.7549, 1e-3), "0x3D yaw_enc_deg=%r" % r["yaw_enc_deg"])
    check(near(r["rate_dps"], -2.5, 1e-6), "0x3D rate_dps=%r" % r["rate_dps"])

    # ── 0x3E 三环点集误差（0x18 op=1）──
    # 桩值 = 批次 B 样本 1 的原始帧：dpsi=−1.16° / dx=0.2mm / dy=4.7mm / rmse=1.6mm
    r = protocol.parse_report(turnmeas)
    check(r["kind"] == "turnmeas", "0x3E kind=%r" % r)
    check(r["valid"] is True, "0x3E valid=%r" % r["valid"])
    check(near(r["dpsi_deg"], -1.16, 1e-9) and near(r["dx_mm"], 0.2, 1e-9),
          "0x3E dpsi/dx=%r/%r" % (r["dpsi_deg"], r["dx_mm"]))
    check(near(r["dy_mm"], 4.7, 1e-9) and near(r["rmse_mm"], 1.6, 1e-9),
          "0x3E dy/rmse=%r/%r" % (r["dy_mm"], r["rmse_mm"]))

    # ── ACK：0xAA 0x03 0x01 status crc8（5B），独立于 16B 定长上报帧 ──
    ack = b"junk" + protocol.wrap(bytes([0x01, 1])) + b"tail"
    check(len(protocol.wrap(bytes([0x01, 1]))) == protocol.ACK_LEN,
          "ACK 线长 %d != ACK_LEN=%d" % (len(protocol.wrap(bytes([0x01, 1]))), protocol.ACK_LEN))
    status_byte, rest_ack = protocol.extract_ack(ack)
    check(status_byte == 1, "ACK status=%r" % status_byte)
    check(rest_ack == b"junktail", "ACK 剩余=%r" % rest_ack)
    # ACK 的 CRC 被改坏 ⇒ 不算 ACK（错帧绝不能冒充"命令已执行"）
    bad_ack = bytearray(protocol.wrap(bytes([0x01, 1])))
    bad_ack[-1] ^= 0xFF
    n0 = protocol.link_stats()["ack_crc_err"]
    st_bad, _rest_bad = protocol.extract_ack(bytes(bad_ack))
    check(st_bad is None, "CRC 错的 ACK 被当成有效 ACK：status=%r" % (st_bad,))
    check(protocol.link_stats()["ack_crc_err"] == n0 + 1, "ACK CRC 失败未计数")

    # ── 命令字节布局：桥 pack_* vs 固件 main.cpp 的 len 口径 ────────────────
    # 期望值 = firmware/esp32-chassis/src/main.cpp 中每个 case 的 len（含 FE、cmd 共 2B，
    # 即 **payload 长度**；帧内 len 字段 = payload + CRC = 该值 + 1）。
    pack_cases = [
        ("0x01 MOVE(rel)", protocol.pack_move(120, -30, 400),     12, 0x01),
        ("0x02 STOP",    protocol.pack_stop(),                    2, 0x02),
        ("0x03 ENABLE",  protocol.pack_enable(),                   3, 0x03),
        ("0x04 TURN(rel)", protocol.pack_turn(-90),                6, 0x04),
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
        ("0x23 TRAY",    protocol.pack_tray_set(1),               3, 0x23),
        ("0x24 MAST",    protocol.pack_mast_set(1),               3, 0x24),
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
        ("0x3C MM_POS",  protocol.pack_arm_move_mm_pos(0, 9.1, 100), 7, 0x3C),
        ("0x0C PATH(1pt)", protocol.pack_path_leg([(100, 200)], 600), 9, 0x0C),
        ("0x0C PATH(3pt)", protocol.pack_path_leg([(100, 200), (300, 400), (500, 600)], 1000), 17, 0x0C),
        ("0x0C PATH(14pt)", protocol.pack_path_leg([(100 + i * 10, 200) for i in range(14)], 0), 61, 0x0C),
        ("0x1A GOTO_ST(s0)", protocol.pack_goto_station(0, 600),   5, 0x1A),
        ("0x1A GOTO_ST(s5)", protocol.pack_goto_station(5, 0),     5, 0x1A),
    ]
    for name, payload, want_len, want_cmd in pack_cases:
        check(len(payload) == want_len,
              "%s: payload len=%d，固件分发要求 %d" % (name, len(payload), want_len))
        check(payload[0] == protocol.STREAM and payload[1] == want_cmd,
              "%s: 帧体首两字节=%s" % (name, payload[:2].hex()))
        # 线帧 = 0xAA [len=payload+CRC] payload crc8 ⇒ 长度 = payload + 3
        wrapped = protocol.wrap(payload)
        check(len(wrapped) == want_len + 1 + protocol.CRC_LEN + 1 and
              wrapped[0] == protocol.HEAD and wrapped[1] == want_len + 1,
              "%s: wrap() 帧头/长度不对：%s" % (name, wrapped[:2].hex()))
        check(wrapped[-1] == protocol.frame_crc8(wrapped[1], payload),
              "%s: wrap() CRC 不对：%s" % (name, wrapped.hex()))
        check(wrapped[2:-1] == payload, "%s: wrap() 改动了 payload：%s" % (name, wrapped.hex()))

    # ── 新用例：故意翻一个字节 ⇒ 桥必须拒绝该帧（不得当有效帧解析）──────────
    # 真实固件帧（0x05 状态帧）翻一个 payload 字节：这正是实测中 /status 变垃圾的形态。
    protocol.reset_link_stats()
    corrupt = bytearray(status)
    corrupt[9] ^= 0x40                      # 翻 y_i32 中间一个 bit
    n0 = protocol.link_stats()["crc_err"]
    got, rest, junk = protocol.split_reports_ex(bytes(corrupt))
    check(got == [], "翻字节的帧被当成有效帧切出来了：%r" % (got,))
    check(protocol.link_stats()["crc_err"] == n0 + 1,
          "翻字节的帧未计 CRC 失败：%r" % (protocol.link_stats(),))
    check(rest == b"", "错帧字节不该留在缓冲里：%r" % (rest,))
    check(junk == b"", "形态像帧的错帧字节不该塞进 rawlog 文本：%r" % (junk,))
    # 错帧后面紧跟干净帧 ⇒ 干净帧照常收（重同步成立），且只收到 1 帧
    got2, rest2, _junk2 = protocol.split_reports_ex(bytes(corrupt) + status)
    check(len(got2) == 1 and got2[0] == status,
          "错帧后的干净帧未被正确切出：%r" % ([f.hex() for f in got2],))
    # 同样翻帧头 len 字节 ⇒ 不能切出错帧（非法 len 只做单字节重同步）
    bad_len_frame = bytearray(status)
    bad_len_frame[1] = 0xFF
    got3, _rest3, _junk3 = protocol.split_reports_ex(bytes(bad_len_frame) + status)
    check(got3 == [status], "len 被改坏的帧未被丢弃：%r" % ([f.hex() for f in got3],))
    # 翻 CRC 字节本身 ⇒ 同样拒收
    bad_crc = bytearray(status)
    bad_crc[-1] ^= 0x01
    got4, _rest4, _junk4 = protocol.split_reports_ex(bytes(bad_crc))
    check(got4 == [], "CRC 字节被改的帧仍被接受：%r" % ([f.hex() for f in got4],))

    # ── 0x0C PATH_LEG 逐字节布局（与 main.cpp case 0x0C 的解析偏移对齐）──
    # 固件解析：d[2]=n；d[3..4]=speed_u16；点 i 在 d[5+4i]=x_i16、d[6+4i]=y_i16；len=5+4n。
    pts = [(1234, -567), (-32768, 32767), (0, 0)]
    # ── 0x1A GOTO_STATION 逐字节布局（与 main.cpp case 0x1A 的解析偏移对齐）──
    # 固件解析：d[2]=station_id_u8；d[3..4]=speed_u16；len==5。
    for sid in sorted(protocol.GOTO_STATIONS):
        gf = protocol.pack_goto_station(sid, 1234)
        check(gf == struct.pack(">BBBH", protocol.STREAM, protocol.CMD_GOTO_STATION, sid, 1234),
              "0x1A station_id=%d 布局不符：%s" % (sid, gf.hex()))
        check(len(gf) == 5, "0x1A payload len=%d，固件分发要求 5" % len(gf))
        check(gf[2] == sid and struct.unpack(">H", gf[3:5])[0] == 1234,
              "0x1A station_id/speed 偏移不符：%s" % gf.hex())
    for bad_sid in (6, 255, -1):
        try:
            protocol.pack_goto_station(bad_sid)
            check(False, "pack_goto_station 未拒绝 station_id=%r" % (bad_sid,))
        except ValueError:
            pass

    leg = protocol.pack_path_leg(pts, 1000)
    check(len(leg) == 5 + 4 * len(pts), "0x0C 帧长 %d != 5+4n" % len(leg))
    check(leg[0] == protocol.STREAM and leg[1] == protocol.CMD_PATH_LEG,
          "0x0C 帧体头=%s" % leg[:2].hex())
    check(leg[2] == len(pts), "0x0C n=%d" % leg[2])
    check(struct.unpack(">H", leg[3:5])[0] == 1000, "0x0C speed 字段=%r" % leg[3:5])
    for i, (x, y) in enumerate(pts):
        gx, gy = struct.unpack(">hh", leg[5 + 4 * i:9 + 4 * i])
        check((gx, gy) == (x, y), "0x0C 点位 %d 解析=(%d,%d) 期望 (%d,%d)" % (i, gx, gy, x, y))
    # 结构性拒绝：0 点 / 15 点 / i16 越界都必须报错（不得静默截断）
    for bad_args, why in ((([], 100), "0 点"), (([(i, 0) for i in range(15)], 100), "15 点"),
                          (([(40000, 0)], 100), "坐标越界")):
        try:
            protocol.pack_path_leg(*bad_args)
            check(False, "pack_path_leg 未拒绝 %s" % why)
        except ValueError:
            pass

    # ── 0x01 MOVE / 0x04 TURN 逐字节布局（与 main.cpp case 0x01/0x04 的解析偏移对齐）──
    # 固件解析：0x01 d[2..5]=dx_i32、d[6..9]=dy_i32、d[10..11]=speed_u16（len=12）；
    #           0x04 d[2..5]=delta_deg_i32（len=6）。
    mv = protocol.pack_move(1234, -567, 900)
    check(len(mv) == 12, "0x01 MOVE 帧长 %d != 12" % len(mv))
    check(struct.unpack(">ii", mv[2:10]) == (1234, -567), "0x01 MOVE dx/dy=%r" % mv[2:10])
    check(struct.unpack(">H", mv[10:12])[0] == 900, "0x01 MOVE speed=%r" % mv[10:12])
    turn = protocol.pack_turn(-90)
    check(len(turn) == 6 and struct.unpack(">i", turn[2:6])[0] == -90,
          "0x04 TURN 帧布局=%s" % turn.hex())
    # 结构性拒绝：speed 越 u16 必须报错（不得静默截断）
    for bad_args, why in (((0, 0, 70000), "speed 越 u16"),):
        try:
            protocol.pack_move(*bad_args)
            check(False, "pack_move 未拒绝 %s" % why)
        except ValueError:
            pass

    # 撤除的命令/端点不得复活（0x0D-0x0F、0x15、/run_path、/path、/kf_param、
    # 0x3D 兼容壳、0x33/0x32 三槽批任务）：桥源码里不能有活引用。
    # 注：桥端 /arm_move_mm_pos（0x3C 调试路由）2026-11-01 重新加入 —— 位置模式/速度闭环的
    # rpm 与过冲 A/B 需要从 PC 侧直接下发带 rpm 的绝对目标，属调试通路，不进赛时任务链。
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
        # 0x3D 兼容壳 / 0x33+0x32 三槽批任务：整链撤除，不得复活
        r'CMD_ARM_FAULT_CLEAR', r'pack_arm_fault_clear', r'startswith\("/arm_fault_clear',
        r'CMD_ONBOARD_BATCH', r'pack_onboard_batch', r'RPT_BATCH_PROGRESS',
        r'def\s+split_reports\s*\(',
    )
    for pat in active_patterns:
        check(re.search(pat, bridge_src) is None, "桥源码仍有已删除命令的活引用：%r" % pat)

    # ── 混合流端到端（实机回归守门用例：文本 / 0x05 / 0x09 / ACK / 坏帧）─────
    # 输入顺序严格按现场形态：文本 + 0x05帧 + 文本 + 0x09帧 + 文本 + ACK帧 + 坏CRC帧 + 文本。
    # 走**真实 Bridge 实例 + 真实 _consume()**（与 reader 线程同一入口），断言四件事：
    #   ① 文本行按序全部进 rawlog（一个字节都不丢）；② 0x05/0x09 入快照（含 arrived.at）；
    #   ③ ACK 经真实 send() 计入 cmds.acked；④ 坏 CRC 帧丢弃 + 计数，且不影响后面的文本与帧。
    bridge = Bridge()
    bridge._ser = FakeSerial(bridge)          # send() 走真实路径，ACK 由假串口投回
    bridge_events = []                        # 收桥事件日志（不往 stdout 打，避免污染回归输出）
    bridge.log = lambda text: bridge_events.append(text)
    txt = [
        b"[R] Route task OK (core0)\n",
        b"[M] Map seeded (2250, 2250) heading 180 deg\n",
        "[KF] h=180.00 b=-0.0400 sig=(1.00,0.0200) n=1234\n".encode("utf-8"),
        # 含中文：「验」= E9 AA 8C ⇒ 日志里真的会出现 0xAA 字节（帧头误判的来源）
        "[L] USB 帧校验失败 3 帧（CRC 3）\n".encode("utf-8"),
    ]
    f05 = protocol.wrap(bytes([0xFE, 0x05])
                        + (2250).to_bytes(4, "big", signed=True)
                        + (150).to_bytes(4, "big", signed=True)
                        + (18000).to_bytes(2, "big", signed=True) + b"\x06")
    f09 = protocol.wrap(bytes([0xFE, 0x09, 0])
                        + (2038).to_bytes(4, "big", signed=True)
                        + (1203).to_bytes(4, "big", signed=True)
                        + (9000).to_bytes(2, "big", signed=True))
    ack_frame = protocol.wrap(bytes([protocol.RPT_ACK, 1]))
    bad_frame = bytearray(f05)
    bad_frame[9] ^= 0x40                      # 翻一个 bit ⇒ CRC 不过
    stream = (txt[0] + f05 + txt[1] + f09 + txt[2] + ack_frame
              + bytes(bad_frame) + txt[3])

    protocol.reset_link_stats()
    t_before = time.time()
    for _i in range(0, len(stream), 3):       # 3 字节一块：最狠的跨读边界
        bridge._consume(stream[_i:_i + 3])

    # ① 文本行：按顺序、逐字不差地进 rawlog
    got_lines = [text for _ts, text in bridge.raw_lines]
    check(got_lines == [t.decode("utf-8").rstrip() for t in txt],
          "混合流 rawlog 行不符：%r" % (got_lines,))
    check(bridge.raw_bytes == sum(len(t) for t in txt),
          "混合流 rawlog 字节数不符：%r != %r"
          % (bridge.raw_bytes, sum(len(t) for t in txt)))
    # ② 0x05 → status；0x09 → arrived（reason/x/y/yaw + at 时间戳更新）
    check(bridge.status["x"] == 2250 and bridge.status["y"] == 150
          and abs(bridge.status["heading_deg"] - 180.0) < 1e-6,
          "混合流 0x05 未进 status：%r" % (bridge.status,))
    check(bridge.arrived is not None, "混合流 0x09 未进 arrived")
    if bridge.arrived:
        check(bridge.arrived["reason"] == 0 and bridge.arrived["x"] == 2038
              and bridge.arrived["y"] == 1203
              and abs(bridge.arrived["yaw_deg"] - 90.0) < 1e-6,
              "混合流 0x09 字段不符：%r" % (bridge.arrived,))
        check(bridge.arrived["at"] >= t_before, "混合流 0x09 的 at 没更新")
        la = bridge.last_arrived()
        check(la is not None and la.get("at") == bridge.arrived["at"],
              "last_arrived() 没带 at：%r" % (la,))
    # ③ ACK：真实 send() 必须 acked=1（不是 timeout）
    written, acked, st_ack = bridge.send("TEST_STOP", protocol.pack_stop())
    check(written and acked and st_ack == 1,
          "混合流 ACK 未计入 acked：written=%r acked=%r status=%r"
          % (written, acked, st_ack))
    check(bridge.cmds["acked"] == 1 and bridge.cmds["timeouts"] == 0,
          "混合流 ACK 计数不符：%r" % (bridge.cmds,))
    # ④ 坏 CRC 帧：丢弃 + 计数，且后面的文本行/帧都不受影响
    st_ls = protocol.link_stats()
    check(st_ls["crc_err"] == 1, "混合流坏帧计数不符：%r" % (st_ls,))
    check(st_ls["rx_frames"] == 2, "混合流上报帧计数不符：%r" % (st_ls,))
    check(st_ls["ack_frames"] >= 1, "混合流 ACK 帧计数不符：%r" % (st_ls,))
    check(st_ls["bad_len"] >= 1,
          "混合流没走到「文本里的 0xAA ⇒ 单字节重同步」路径：%r" % (st_ls,))
    # 快照里的完整性计数（排障入口：下次实机看这里就能区分"ACK 没来 vs ACK 来了没认"）
    snap = bridge.snapshot()
    check(snap["serial"]["integrity"]["crc_err"] == 1,
          "/status.serial.integrity 未暴露 CRC 计数：%r" % (snap["serial"]["integrity"],))
    check("pending" in snap["raw"], "/status.raw 缺 pending（未成行文本尾巴）")

    # ── 混合流用例 B：中文日志里的 0xAA + "合法 len 字节" ⇒ 旧实现会吞掉 34 字节 ──
    # 「个」= E4 B8 AA，紧跟一个空格(0x20) ⇒ 解析器看到 "AA 20"：
    #   len 字段 = 0x20 = 32（合法范围 2..65）⇒ 候选帧 34 字节。
    # 旧实现（CRC 不过就整段吞）会把后面紧跟的 ACK 与 0x09 帧头一起吃掉，
    # 症状正是实机那种「只有 10/50Hz 的状态帧活着，ACK/ARRIVED 全断」。
    # 新实现：形态不像帧（payload[0] 不是 0xFE）⇒ 只丢 0xAA 这 1 字节。
    zh = "[X] 3 个 32 字节\n".encode("utf-8")      # 含 E4 B8 AA 20
    check(b"\xaa\x20" in zh, "用例前提不成立：样例文本里没有 0xAA 后跟 0x20")

    def _old_rule(stream_bytes):
        """旧实现的字节处置（整段吞候选帧）——只用来证明旧写法会丢 ACK，不参与被测路径。"""
        out_frames, out_junk, pos = [], b"", 0
        while pos < len(stream_bytes):
            i = stream_bytes.find(protocol.HEAD, pos)
            if i < 0:
                out_junk += stream_bytes[pos:]
                break
            out_junk += stream_bytes[pos:i]
            if len(stream_bytes) - i < 2:
                break
            length = stream_bytes[i + 1]
            if not (protocol.FRAME_MIN_LEN <= length <= protocol.MAX_FRAME_LEN):
                pos = i + 1
                continue
            total = 2 + length
            if len(stream_bytes) - i < total:
                break
            payload = stream_bytes[i + 2:i + 1 + length]
            if protocol.frame_crc8(length, payload) == stream_bytes[i + 1 + length]:
                out_frames.append(bytes(stream_bytes[i:i + total]))
                pos = i + total
            else:
                pos = i + total          # ← 旧行为：整段吞
        return out_frames, out_junk

    case_b = zh + f09 + txt[2] + ack_frame
    old_frames, _old_junk = _old_rule(case_b)
    check(not any(f[3] == protocol.RPT_ARRIVED for f in old_frames),
          "旧规则模拟没复现吞帧（用例失效）：%r" % ([f.hex() for f in old_frames],))
    b2 = Bridge()
    b2.log = lambda text: None
    protocol.reset_link_stats()
    for _i in range(0, len(case_b), 1):     # 逐字节喂：最狠的边界
        b2._consume(case_b[_i:_i + 1])
    check(b2.arrived is not None and b2.arrived["x"] == 2038,
          "中文 0xAA 后的 ARRIVED 被吞：arrived=%r" % (b2.arrived,))
    check(protocol.link_stats()["ack_frames"] == 1,
          "中文 0xAA 后的 ACK 被吞：%r" % (protocol.link_stats(),))
    check(protocol.link_stats()["resync"] >= 1 and protocol.link_stats()["crc_err"] == 0,
          "文本里的假帧头应走「单字节重同步」而不是「整段丢弃」：%r"
          % (protocol.link_stats(),))
    check([t for _ts, t in b2.raw_lines] == [zh.decode("utf-8").rstrip(),
                                             txt[2].decode("utf-8").rstrip()],
          "中文 0xAA 后的文本行被吞/残缺：%r" % ([t for _ts, t in b2.raw_lines],))

    # ── 静态守卫：不存在绕过 CRC 的帧构造 ──────────────────────────────────
    # 1) 桥侧唯一成帧出口 = protocol.wrap()：串口只被 bridge.send() 里的
    #    ser.write(protocol.wrap(payload)) 写过，其它模块只能产出 payload。
    bridge_writes = []
    for fn in os.listdir(APP):
        if not fn.endswith(".py"):
            continue
        src = open(os.path.join(APP, fn), encoding="utf-8").read()
        for ln, line in enumerate(src.splitlines(), 1):
            if re.search(r"\bser\.write\s*\(|self\._ser\.write\s*\(", line):
                bridge_writes.append("%s:%d" % (fn, ln))
                check("wrap(payload)" in line or "frame" in line,
                      "桥侧串口写不是经 wrap 组好的帧：%s %s" % (fn, line.strip()))
    check([w.split(":")[0] for w in bridge_writes] == ["bridge.py"],
          "桥侧串口写入口不止/不在 bridge.py 的 send()：%r" % (bridge_writes,))
    check(len(re.findall(r"protocol\.wrap\(", bridge_src)) == 1,
          "bridge.py 里 wrap() 调用次数 %d != 1（成帧出口应唯一）"
          % len(re.findall(r"protocol\.wrap\(", bridge_src)))
    # 2) 固件唯一 USB 成帧写出口 = link/link.cpp 的 link_tx_usb()：
    #    Serial.write 只允许出现在那里（臂端 UART0 走 Serial0，是另一条链路）。
    fw_src_root = os.path.abspath(os.path.join(HERE, "..", "..", "src"))
    serial_write_files = []
    tx_call_files = set()
    for root, _dirs, files in os.walk(fw_src_root):
        for fn in files:
            if not fn.endswith((".c", ".cpp")):     # 只查实现文件（头文件只有声明）
                continue
            p = os.path.join(root, fn)
            rel = os.path.relpath(p, fw_src_root).replace("\\", "/")
            src = open(p, encoding="utf-8", errors="replace").read()
            if re.search(r"\bSerial\.write\s*\(", src):
                serial_write_files.append(rel)
            if re.search(r"\blink_tx_usb\s*\(", src):
                tx_call_files.add(rel)
    check(sorted(serial_write_files) == ["link/link.cpp"],
          "USB 口写字节的地方不止 link/link.cpp：%r" % (serial_write_files,))
    # 3) 所有上报帧都经 link_tx_usb（它内部加 CRC）——上报实现文件清单固定，
    #    新增上报路径必须落在这些文件里（否则就是绕过了成帧层）。
    allowed_tx = {"link/link.cpp", "app/chassis_events.cpp", "radar_obst.cpp",
                  "manip/arm/arm_cmd.cpp"}
    check(tx_call_files <= allowed_tx,
          "有上报帧不经 link_tx_usb 的成帧层：%r" % sorted(tx_call_files - allowed_tx))
    check({"app/chassis_events.cpp", "radar_obst.cpp", "manip/arm/arm_cmd.cpp"} <= tx_call_files,
          "上报帧实现文件未全部走 link_tx_usb：%r" % sorted(tx_call_files))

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
