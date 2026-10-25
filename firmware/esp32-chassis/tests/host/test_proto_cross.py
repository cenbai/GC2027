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
    consts = {}
    for line in out.splitlines():
        if line.startswith("# link_max_payload "):
            consts["link_max_payload"] = int(line.split()[-1])
        elif line.startswith("# path_max_wp "):
            consts["path_max_wp"] = int(line.split()[-1])
        elif line.startswith("# path_corner_r_mm "):
            consts["path_corner_r_mm"] = float(line.split()[-1])
        elif line.startswith("# "):
            order.append(line[2:].strip())
        elif line.startswith("FRAME "):
            frames.append(bytes.fromhex(line[6:].strip()))
    return frames, order, consts


def expect_cmd(frame, cmd, name):
    check(len(frame) == protocol.REPORT_LEN,
          "%s: 帧长 %d != REPORT_LEN=%d" % (name, len(frame), protocol.REPORT_LEN))
    check(frame[0] == protocol.HEAD and frame[1] == 0x0D and frame[2] == protocol.STREAM,
          "%s: 帧头不是 AA 0D FE：%s" % (name, frame[:3].hex()))
    check(frame[3] == cmd, "%s: cmd=0x%02X 期望 0x%02X" % (name, frame[3], cmd))


def main():
    binary = sys.argv[1]
    frames, order, fw_consts = get_frames(binary)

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
              "0x0C 满载帧长 %d > 固件 LINK_MAX_PAYLOAD=%d" % (need, fw_consts["link_max_payload"]))
    # 注：圆弧半径不再是跨端常量——固件连续路径已改为 κ 连续圆角（PATH_KAPPA_DOT_*），
    # 桥 params.CORNER_R_MM 只服务桥内 0x0C 调试通路的走廊复核，与固件几何不再同口径。
    # 顺序：boot(0A,0B) / status(05) / arrived(09) / gyro(0B) / align(3B) / attitude(3D) / turnmeas(3E)
    check(len(frames) == 8, "预期 8 帧，实得 %d" % len(frames))
    if len(frames) != 8:
        print("FAIL test_proto_cross: 帧数不符"); return 1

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

    # ── ACK：0xAA 0x02 0x01 status 独立于 15B 定长帧 ──
    ack = b"junk" + protocol.wrap(bytes([0x01, 1])) + b"tail"
    status_byte, rest_ack = protocol.extract_ack(ack)
    check(status_byte == 1, "ACK status=%r" % status_byte)
    check(rest_ack == b"junktail", "ACK 剩余=%r" % rest_ack)

    # ── 命令字节布局：桥 pack_* vs 固件 main.cpp 的 len 口径 ────────────────
    # 期望值 = firmware/esp32-chassis/src/main.cpp 中每个 case 的 len（含 FE、cmd 共 2B）。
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
        wrapped = protocol.wrap(payload)
        check(len(wrapped) == want_len + 2 and wrapped[0] == protocol.HEAD
              and wrapped[1] == want_len,
              "%s: wrap() 帧头/长度不对：%s" % (name, wrapped[:2].hex()))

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
    # 0x3D 兼容壳、0x33/0x32 三槽批任务、桥端 /arm_move_mm_pos 路由）：桥源码里不能有活引用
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
        # （0x3C 只删桥路由与 /arm_move_mm_pos 端点；协议常量与 packer 保留）
        r'CMD_ARM_FAULT_CLEAR', r'pack_arm_fault_clear', r'startswith\("/arm_fault_clear',
        r'CMD_ONBOARD_BATCH', r'pack_onboard_batch', r'RPT_BATCH_PROGRESS',
        r'startswith\("/arm_move_mm_pos',
        r'def\s+split_reports\s*\(',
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
