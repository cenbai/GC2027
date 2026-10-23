#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""底盘固件主机回归（无硬件、无 PlatformIO 依赖）。

一条命令：
    (cd firmware/esp32-chassis && python tests/host/run.py)

做这些事（g++ 编真实固件源码 + Arduino/FreeRTOS 替身，不做任何"重写一份实现"）：
  1. test_pid_wrap  : src/chassis/Chassis_PID.cpp + Chassis.h 的 Wrap180
  2. test_chassis   : src/chassis/Chassis.cpp（剖面/控制拍符号/TurnTo/AlignRing J 反解）
  3. test_mecanum   : src/chassis/Mecanum.cpp（逆解/里程计往返/限幅）
  4. test_kf        : src/est/Chassis_KF.cpp（KF 基础设施：预测/量测/NEES/PlanBound）
  5. test_station   : src/est/Station_Error.cpp（三点刚体拟合：转角/平移符号/退化拒绝）
  6. frame_dump + test_proto_cross.py：src/app/chassis_events.cpp + src/link/link.cpp 的
     真实上报帧 → firmware/maixcam-chassis/app/protocol.py 逐字段回读
  6. arm 域（tests/host/stubs/arm_fakes.cpp 假 ZDT/舵机/相机，不编真驱动）：
     test_arm_geometry（安全地图/环几何纯函数）、test_arm_units（mm↔counts/rpm/脉冲/角度量化）、
     test_arm_servo（速度闭环/位置模式/准入拒绝）、test_arm_chain（13 步表结构 + 0x20 action=7 端到端）、
     test_arm_stop（0x02 STOP 打断阻塞动作）、arm_frame_dump + test_arm_proto_cross.py
     （0x28/0x29/0x30/0x31/0x39 真实帧 ↔ 桥 protocol.py 逐字段回读 + 命令布局交叉）
编译产物在 tests/host/.build/（临时，可删）。
"""
import argparse
import glob
import os
import subprocess
import sys

# Windows 控制台默认 GBK：用例输出里的 °/mm² 等字符会让 print 直接崩，
# 回归脚本必须在 GBK 与 UTF-8 控制台下都能一口气跑完。
try:
    sys.stdout.reconfigure(encoding="utf-8", errors="replace")
    sys.stderr.reconfigure(encoding="utf-8", errors="replace")
except Exception:
    pass

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", ".."))     # firmware/esp32-chassis
SRC = os.path.join(ROOT, "src")
BUILD = os.path.join(HERE, ".build")

CXXFLAGS = [
    "-std=gnu++17", "-O1", "-g",
    "-Wall", "-Wextra", "-Wno-unused-parameter", "-Wno-unused-variable",
    "-Wno-unused-function", "-Wno-unused-but-set-variable",
    "-I", os.path.join(HERE, "stubs"),
    "-I", SRC,
    "-I", os.path.join(SRC, "chassis"),
    "-I", os.path.join(SRC, "app"),
]

# 连续路径执行（task-6）：Chassis.cpp 引用 Chassis_Path_Build/At/Duration 后必须同链接；
# 文件尚未落地时先不追加，保证骨架期一条命令仍可跑。
_chassis_test_sources = ["test_chassis.cpp", os.path.join(SRC, "chassis", "Chassis_PID.cpp")]
_path_src = os.path.join(SRC, "chassis", "Chassis_Path.cpp")
if os.path.exists(_path_src):
    _chassis_test_sources.append(_path_src)

TARGETS = [
    # (输出名, 源文件列表)
    ("test_pid_wrap", ["test_pid_wrap.cpp", os.path.join(SRC, "chassis", "Chassis_PID.cpp")]),
    ("test_chassis", _chassis_test_sources),
    ("test_path", ["test_path.cpp", os.path.join(SRC, "chassis", "Chassis_Path.cpp")]),
    ("test_kf", ["test_kf.cpp", os.path.join(SRC, "chassis", "Chassis_Path.cpp")]),
    ("test_mecanum", ["test_mecanum.cpp"]),
    ("test_station", ["test_station.cpp", os.path.join(SRC, "est", "Station_Error.cpp")]),
    ("frame_dump", ["frame_dump.cpp",
                    os.path.join(SRC, "app", "chassis_events.cpp"),
                    os.path.join(SRC, "link", "link.cpp")]),
]


# ── arm 模块主机回归（tests/host/stubs/arm_fakes.cpp 假 ZDT/舵机/相机）──
# 只编 arm 域真实源码；**不编** src/zdt_motor.cpp、src/can.cpp、src/devices/servo/servo.cpp、
# src/link/arm_cam.cpp（这些由 stubs/arm_fakes.cpp 的假实现顶替）。假实现只进测试目标。
import glob as _glob

_ARM_DIR = os.path.join(SRC, "manip", "arm")
_ARM_REAL_SRC = sorted(_glob.glob(os.path.join(_ARM_DIR, "**", "*.cpp"), recursive=True))
_ARM_COMMON = _ARM_REAL_SRC + [
    os.path.join(SRC, "link", "link.cpp"),
    os.path.join(HERE, "stubs", "arm_fakes.cpp"),
]
# 链式用例白盒 #include task/chain.cpp（要断言 13 步表结构），同 TU 只编一次 ⇒ 源列表剔除。
_ARM_COMMON_NO_CHAIN = [
    s for s in _ARM_COMMON
    if not os.path.normpath(s).endswith(os.path.join("task", "chain.cpp"))
]
_ARM_UNIT_TARGETS = [
    ("test_arm_geometry", ["test_arm_geometry.cpp"] + _ARM_COMMON),
    ("test_arm_units", ["test_arm_units.cpp"] + _ARM_COMMON),
    ("test_arm_servo", ["test_arm_servo.cpp"] + _ARM_COMMON),
    ("test_arm_chain", ["test_arm_chain.cpp"] + _ARM_COMMON_NO_CHAIN),
    ("test_arm_stop", ["test_arm_stop.cpp"] + _ARM_COMMON),
    ("arm_frame_dump", ["arm_frame_dump.cpp"] + _ARM_COMMON),
]
TARGETS.extend(_ARM_UNIT_TARGETS)

# arm 上报帧交叉核对程序（0x28/0x29/0x30/0x31/0x39）：产出帧，Python 侧用桥 protocol.py 回读。
ARM_PROTO_BIN = "arm_frame_dump"
ARM_PROTO_PY = os.path.join(HERE, "test_arm_proto_cross.py")


def build_one(name, rel_sources, cxx):
    out = os.path.join(BUILD, name)
    srcs = [os.path.join(HERE, s) if not os.path.isabs(s) else s for s in rel_sources]
    cmd = [cxx] + CXXFLAGS + srcs + ["-o", out, "-lm"]
    print("[build]", name)
    res = subprocess.run(cmd, capture_output=True, text=True)
    if res.returncode != 0:
        print(res.stdout or "")
        print(res.stderr or "")
        return None
    if (res.stderr or "").strip():
        print(res.stderr.strip())
    return out


def run_one(name, exe, timeout=120):
    """跑一个用例。用例挂起不能让整条回归崩掉：超时按 FAIL 如实上报后继续。"""
    print("[run]  ", name)
    try:
        res = subprocess.run([exe], capture_output=True, text=True, timeout=timeout,
                             encoding="utf-8", errors="replace")
    except subprocess.TimeoutExpired as e:
        sys.stdout.write(e.stdout or "")
        sys.stderr.write(e.stderr or "")
        print("[FAIL] %s（超时 %ds，已按 FAIL 继续）" % (name, timeout))
        return False
    sys.stdout.write(res.stdout or "")
    if (res.stderr or "").strip():
        sys.stderr.write(res.stderr)
    ok = res.returncode == 0
    print(("[ok]   " if ok else "[FAIL] ") + name)
    return ok


def _find_cxx(requested):
    """找编译器：显式 --cxx / CXX 优先；否则 PATH 上的 g++；再退到本机 WinGet mingw。
    测试机上 g++ 未必在 PATH（WinGet 安装的 mingw64），文档里的一条命令也要能直接跑。
    返回 None = 找不到。"""
    import shutil
    if os.path.exists(requested):
        return requested
    found = shutil.which(requested)
    if found:
        return found
    local = os.environ.get("LOCALAPPDATA", "")
    if local:
        pat = os.path.join(local, "Microsoft", "WinGet", "Packages",
                           "BrechtSanders.WinLibs.POSIX.UCRT*", "mingw64", "bin", "g++.exe")
        hits = sorted(glob.glob(pat))
        if hits:
            return hits[0]
    return None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--cxx", default=os.environ.get("CXX", "g++"), help="C++ 编译器（默认 g++）")
    args = ap.parse_args()
    cxx = _find_cxx(args.cxx)
    if cxx is None:
        print("找不到 C++ 编译器 %r：请用 --cxx 指定，或把 g++ 放进 PATH / 设 CXX" % args.cxx)
        return 2
    args.cxx = cxx

    os.makedirs(BUILD, exist_ok=True)
    results = []
    built = {}
    for name, sources in TARGETS:
        exe = build_one(name, sources, args.cxx)
        if exe is None:
            print("FAIL 编译 %s" % name)
            results.append((name, False))
            continue
        built[name] = exe
        if name not in ("frame_dump", ARM_PROTO_BIN):
            results.append((name, run_one(name, exe)))

    # 协议交叉核对：C++ 真实组帧 → Python 真实桥解析
    py = sys.executable or "python3"
    proto = os.path.join(HERE, "test_proto_cross.py")
    if "frame_dump" in built:
        print("[run]   test_proto_cross.py")
        try:
            res = subprocess.run([py, proto, built["frame_dump"]], capture_output=True,
                                 text=True, timeout=120, encoding="utf-8", errors="replace")
        except subprocess.TimeoutExpired:
            print("[FAIL] test_proto_cross（超时）")
            results.append(("test_proto_cross", False))
        else:
            sys.stdout.write(res.stdout or "")
            if (res.stderr or "").strip():
                sys.stderr.write(res.stderr)
            results.append(("test_proto_cross", res.returncode == 0))
    else:
        results.append(("test_proto_cross", False))

    # arm 上报帧交叉核对：固件真实 0x28/0x29/0x30/0x31/0x39 → 桥 protocol.py 回读
    if ARM_PROTO_BIN in built:
        print("[run]   test_arm_proto_cross.py")
        try:
            res = subprocess.run([py, ARM_PROTO_PY, built[ARM_PROTO_BIN]], capture_output=True,
                                 text=True, timeout=120, encoding="utf-8", errors="replace")
        except subprocess.TimeoutExpired:
            print("[FAIL] test_arm_proto_cross（超时）")
            results.append(("test_arm_proto_cross", False))
        else:
            sys.stdout.write(res.stdout or "")
            if (res.stderr or "").strip():
                sys.stderr.write(res.stderr)
            results.append(("test_arm_proto_cross", res.returncode == 0))
    else:
        results.append(("test_arm_proto_cross", False))

    bad = [n for n, ok in results if not ok]
    print("\n==== host regression: %d/%d passed ====" % (len(results) - len(bad), len(results)))
    if bad:
        print("FAILED: " + ", ".join(bad))
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())