#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""底盘固件主机回归（无硬件、无 PlatformIO 依赖）。

一条命令：
    (cd firmware/esp32-chassis && python tests/host/run.py)

做四件事（g++ 编真实固件源码 + Arduino/FreeRTOS 替身，不做任何"重写一份实现"）：
  1. test_pid_wrap  : src/chassis/Chassis_PID.cpp + Chassis.h 的 Wrap180
  2. test_chassis   : src/chassis/Chassis.cpp（剖面/控制拍符号/TurnTo/AlignRing J 反解）
  3. test_mecanum   : src/chassis/Mecanum.cpp（逆解/里程计往返/限幅）
  4. test_kf        : src/est/Chassis_KF.cpp（KF 基础设施：预测/量测/NEES/PlanBound）
  5. test_station   : src/est/Station_Error.cpp（三点刚体拟合：转角/平移符号/退化拒绝）
  6. frame_dump + test_proto_cross.py：src/app/chassis_events.cpp + src/link/link.cpp 的
     真实上报帧 → firmware/maixcam-chassis/app/protocol.py 逐字段回读
编译产物在 tests/host/.build/（临时，可删）。
"""
import argparse
import os
import subprocess
import sys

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


def build_one(name, rel_sources, cxx):
    out = os.path.join(BUILD, name)
    srcs = [os.path.join(HERE, s) if not os.path.isabs(s) else s for s in rel_sources]
    cmd = [cxx] + CXXFLAGS + srcs + ["-o", out, "-lm"]
    print("[build]", name)
    res = subprocess.run(cmd, capture_output=True, text=True)
    if res.returncode != 0:
        print(res.stdout)
        print(res.stderr)
        return None
    if res.stderr.strip():
        print(res.stderr.strip())
    return out


def run_one(name, exe):
    print("[run]  ", name)
    res = subprocess.run([exe], capture_output=True, text=True)
    sys.stdout.write(res.stdout)
    if res.stderr.strip():
        sys.stderr.write(res.stderr)
    ok = res.returncode == 0
    print(("[ok]   " if ok else "[FAIL] ") + name)
    return ok


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--cxx", default=os.environ.get("CXX", "g++"), help="C++ 编译器（默认 g++）")
    args = ap.parse_args()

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
        if name != "frame_dump":
            results.append((name, run_one(name, exe)))

    # 协议交叉核对：C++ 真实组帧 → Python 真实桥解析
    py = sys.executable or "python3"
    proto = os.path.join(HERE, "test_proto_cross.py")
    if "frame_dump" in built:
        print("[run]   test_proto_cross.py")
        res = subprocess.run([py, proto, built["frame_dump"]], capture_output=True, text=True)
        sys.stdout.write(res.stdout)
        if res.stderr.strip():
            sys.stderr.write(res.stderr)
        results.append(("test_proto_cross", res.returncode == 0))
    else:
        results.append(("test_proto_cross", False))

    bad = [n for n, ok in results if not ok]
    print("\n==== host regression: %d/%d passed ====" % (len(results) - len(bad), len(results)))
    if bad:
        print("FAILED: " + ", ".join(bad))
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
