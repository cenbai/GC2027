# -*- coding: utf-8 -*-
"""主机回归（arm）6/6b：臂上报帧 <-> 桥 protocol.py 逐字段交叉核对。

arm_frame_dump（g++ 编真实 arm_cmd.cpp/link.cpp）把真实组帧结果 + 固件侧期望字段
打到 stdout；本脚本用桥的真实切帧/解析函数回读同一串字节，断言两边对同一份字节的
理解一致；同时核对 arm 命令的字节布局（桥 pack_* == 固件 arm_cmd_handle 实际受理的字节）。
"""
import os
import struct
import subprocess
import sys

try:
    sys.stdout.reconfigure(encoding="utf-8", errors="replace")
    sys.stderr.reconfigure(encoding="utf-8", errors="replace")
except Exception:
    pass

HERE = os.path.dirname(os.path.abspath(__file__))
APP = os.path.abspath(os.path.join(HERE, "..", "..", "..", "maixcam-chassis", "app"))
sys.path.insert(0, APP)
import protocol  # noqa: E402  （真实桥协议实现）

FAILS = []


def check(cond, msg):
    if not cond:
        FAILS.append(msg)


def get_output(binary):
    """跑固件侧 dump 程序并取其输出。编码用 utf-8+replace：C++ 的本地码页输出
    在中文 Windows 上可能是 GBK，回归脚本不能被编码问题打挂。"""
    res = subprocess.run([binary], capture_output=True, text=True,
                         encoding="utf-8", errors="replace", timeout=180)
    if res.returncode != 0 or res.stderr.strip():
        print("WARN arm_frame_dump returncode=%d" % res.returncode)
        print(res.stderr or "")
    return res.stdout or ""


def parse_expect(out):
    exp = {}
    frames = {}
    cmds = []
    tag = None
    for line in out.splitlines():
        if line.startswith("# FRAMES "):
            tag = line.split()[2]
            frames[tag] = []
        elif line.startswith("FRAME "):
            frames[tag].append(bytes.fromhex(line[6:].strip()))
        elif line.startswith("# CMD "):
            parts = line.split()
            cmds.append((parts[2], bytes.fromhex(parts[3]), int(parts[4].split("=")[1])))
        elif line.startswith("# A"):
            parts = line[2:].split()
            kv = {}
            for p in parts[1:]:
                k, v = p.split("=")
                kv[k] = int(v)
            exp[parts[0]] = kv
    return exp, frames, cmds


def expect_frame(frame, cmd, name):
    check(len(frame) == protocol.REPORT_LEN,
          "%s: 帧长 %d != REPORT_LEN=%d（AA len FE cmd 11B crc）"
          % (name, len(frame), protocol.REPORT_LEN))
    check(frame[1] == protocol.REPORT_LEN_BYTE,
          "%s: len 字段 0x%02X != 0x%02X（len = payload + CRC）"
          % (name, frame[1], protocol.REPORT_LEN_BYTE))
    check(frame[0] == protocol.HEAD and frame[2] == protocol.STREAM,
          "%s: 帧头不是 AA .. FE：%s" % (name, frame[:3].hex()))
    check(frame[3] == cmd, "%s: cmd=0x%02X 期望 0x%02X" % (name, frame[3], cmd))
    check(frame[-1] == protocol.frame_crc8(frame[1], frame[2:-1]),
          "%s: CRC 不符（帧内 %02X，桥算 %02X）"
          % (name, frame[-1], protocol.frame_crc8(frame[1], frame[2:-1])))


def main():
    binary = sys.argv[1]
    out = get_output(binary)
    exp, frames, cmds = parse_expect(out)

    # ── 帧数/顺序：校准 0x30 / 轴0 0x28 / 轴2 0x28 / 扫描 0x39 / 对中 0x31 / 动作 0x29 ──
    for tag, cmd, name in (("apos0", protocol.RPT_ARM_POS, "0x28 axis0"),
                           ("apos2", protocol.RPT_ARM_POS, "0x28 axis2"),
                           ("ascan", protocol.RPT_ARM_SCAN, "0x39"),
                           ("avis", protocol.RPT_ARM_VIS, "0x31"),
                           ("ares", protocol.RPT_ACTION_RESULT, "0x29")):
        check(tag in frames and len(frames[tag]) >= 1, "%s: 没有导出帧" % name)
        if tag in frames and frames[tag]:
            expect_frame(frames[tag][0], cmd, name)
    check("ACAL" in exp, "缺少 0x30 期望字段（校准帧在 0x25 应答里，未单独导出）")

    # 校准帧：单独从 0x25 的 dump 里取（这里直接核对期望值合法性 + 桥解析同构）
    check(exp.get("ACAL", {}).get("flags", 0) & 1 == 1, "0x30 flags bit0 未置（未执行）")
    check(exp["ACAL"]["lift_reason"] == 0 and exp["ACAL"]["ext_reason"] == 0,
          "0x30 reason 非 0：%r" % exp["ACAL"])

    # ── 0x28 轴回读：字段与固件期望一致 ──
    if "apos0" in frames and frames["apos0"]:
        r = protocol.parse_report(frames["apos0"][0])
        e = exp["APOS0"]
        check(r["kind"] == "arm_pos", "0x28 kind=%r" % r)
        check(r["axis"] == e["axis"], "0x28 axis=%r 期望 %r" % (r["axis"], e["axis"]))
        check(r["flags"] == e["flags"], "0x28 flags=%r 期望 %r" % (r["flags"], e["flags"]))
        check(r["pos"] == e["counts"], "0x28 counts=%r 期望 %r" % (r["pos"], e["counts"]))
        check(abs(r["pos_mm"] * 100 - e["mm100"]) <= 1,
              "0x28 mm100=%r 期望 %r" % (r["pos_mm"] * 100, e["mm100"]))
        check(r["calibrated"] is True and r["present"] is True, "0x28 flags 语义：%r" % r)
        # bit2 = 上一条动作异常收尾（动作结果位，不是跨命令锁存）
        check(r["failed"] == bool(e.get("failed", 0)),
              "0x28 failed=%r 期望 %r（bit2 动作结果位）" % (r["failed"], e.get("failed")))

    # 轴2 = 转臂命令角（0.01° 编码在 mm100 字段）
    if "apos2" in frames and frames["apos2"]:
        r = protocol.parse_report(frames["apos2"][0])
        check(r["axis"] == 2, "0x28 轴2 axis=%r" % r["axis"])
        check(abs(r["pos_mm"] - 90.0) < 0.01, "0x28 轴2 命令角=%r 期望 90.0" % r["pos_mm"])
        check(r["pos"] == 0, "0x28 轴2 counts 应为 0（无位置反馈）：%r" % r["pos"])

    # ── 0x39 扫描状态 ──
    if "ascan" in frames and frames["ascan"]:
        r = protocol.parse_report(frames["ascan"][0])
        e = exp["ASCAN"]
        check(r["kind"] == "arm_scan", "0x39 kind=%r" % r)
        for k in ("state", "reason", "psi_cmd", "steps", "rings_seen", "hints_pending", "elapsed_s"):
            check(r[k] == e[k], "0x39 %s=%r 期望 %r" % (k, r[k], e[k]))
        check(r["state"] == 3, "0x39 state 应为 DONE(3)：%r" % r["state"])

    # ── 0x31 对中状态 ──
    if "avis" in frames and frames["avis"]:
        r = protocol.parse_report(frames["avis"][0])
        e = exp["AVIS"]
        check(r["kind"] == "arm_vis", "0x31 kind=%r" % r)
        for k in ("state", "reason", "n_rings", "iters", "u_err", "v_err", "w_px", "ring_no"):
            check(r[k] == e[k], "0x31 %s=%r 期望 %r" % (k, r[k], e[k]))
        check(r["state"] == 10, "0x31 state 应为 DONE(10)：%r" % r["state"])
        check(r["w_px"] > 100, "0x31 w_px 应接近工作高度框宽：%r" % r["w_px"])

    # ── 0x29 动作结果 ──
    if "ares" in frames and frames["ares"]:
        r = protocol.parse_report(frames["ares"][0])
        e = exp["ARES"]
        check(r["kind"] == "action_result", "0x29 kind=%r" % r)
        check(r["action"] == e["action"] == 4, "0x29 action=%r" % r["action"])
        check(r["result"] == e["result"] == 0, "0x29 result=%r" % r["result"])

    # ── 切帧器：帧流混文字日志必须原样切回 ──
    stream = b"[A] arm init OK\n"
    for tag in ("apos0", "apos2", "ascan", "avis", "ares"):
        stream += b"".join(frames.get(tag, []))
    stream += b"[C] chain done\n"
    got, rest, junk = protocol.split_reports_ex(stream)
    check(got == [f for tag in ("apos0", "apos2", "ascan", "avis", "ares")
                  for f in frames.get(tag, [])],
          "split_reports_ex 切回帧与固件字节不一致")
    # 字节账：输入 = junk（文字日志）+ rest（未完成帧残片）+ 帧字节；不平说明丢/串了
    check(len(junk) + len(rest) + protocol.REPORT_LEN * len(got) == len(stream),
          "切帧字节账不平（丢/串字节）：junk=%d rest=%d frames=%d 输入=%d"
          % (len(junk), len(rest), len(got), len(stream)))

    # ── 新用例：翻一个字节 ⇒ 桥必须拒绝该帧（臂上报帧同一条成帧层）──
    all_frames = [f for tag in ("apos0", "apos2", "ascan", "avis", "ares")
                  for f in frames.get(tag, [])]
    if all_frames:
        real = all_frames[0]
        protocol.reset_link_stats()
        corrupt = bytearray(real)
        corrupt[5] ^= 0x10                     # 翻 payload 中间一个 bit
        got_c, rest_c, _junk_c = protocol.split_reports_ex(bytes(corrupt))
        check(got_c == [], "翻字节的臂上报帧被当成有效帧：%r" % ([f.hex() for f in got_c],))
        check(protocol.link_stats()["crc_err"] == 1,
              "翻字节未计 CRC 失败：%r" % (protocol.link_stats(),))
        # 错帧后紧跟干净帧 ⇒ 干净帧照常切出
        got_d, _rest_d, _junk_d = protocol.split_reports_ex(bytes(corrupt) + real)
        check(got_d == [real], "错帧后的干净帧未被正确切出：%r" % ([f.hex() for f in got_d],))

    # ── 命令布局：桥 pack_* == 固件实际受理的字节（ACK=1）──
    want = {
        "servo_set": protocol.pack_servo_set(0, 90.0),
        "tray_set": protocol.pack_tray_set(1),
        "mast_set": protocol.pack_mast_set(1),
        "move_mm": protocol.pack_arm_move_mm(3, 0),
        "arm_pos": protocol.pack_arm_pos(0),
        "servo_us": protocol.pack_servo_us(0, 1500),
        "arm_limits": protocol.pack_arm_limits(0),
        "vis_abort": protocol.pack_arm_visual_center(1),
        "vis_status": protocol.pack_arm_visual_center(2),
        "cam_ctl": protocol.pack_arm_cam_ctl(0, 0),
        "arm_release": protocol.pack_arm_release(0),
        "scan_abort": protocol.pack_arm_scan(1),
        "scan_status": protocol.pack_arm_scan(2),
        "chain_map": protocol.pack_chain_map([1, 2, 3]),
        "move_mm_pos": protocol.pack_arm_move_mm_pos(0, 9.1, 100),
    }
    for name, payload, ack in cmds:
        check(name in want, "未知命令布局 %s" % name)
        if name in want:
            check(payload == want[name],
                  "%s: 固件受理字节 %s != 桥 pack %s"
                  % (name, payload.hex(), want[name].hex()))
        check(ack == 1, "%s: 固件 ACK=%d（布局未被受理）" % (name, ack))
    check(len(cmds) == len(want), "命令布局条数 %d != %d" % (len(cmds), len(want)))

    if FAILS:
        print("FAIL test_arm_proto_cross:")
        for f in FAILS:
            print("  -", f)
        return 1
    print("PASS test_arm_proto_cross (%d frames, %d command layouts)"
          % (sum(len(v) for v in frames.values()), len(cmds)))
    return 0


if __name__ == "__main__":
    sys.exit(main())