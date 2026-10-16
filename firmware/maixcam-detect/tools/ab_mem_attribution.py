#!/usr/bin/env python3
# 由 temp/camsafety/ab2.py 提升入库（2026-10-16）。
# ⚠ 设备端脚本：会修改 /maixapp/apps/ring-detect/app/params.py 并重启 app，
#   结束时会从 /maixapp/tmp/params.py.bak 恢复。请在维护窗口运行。

# -*- coding: utf-8 -*-
"""臂端相机 OOM 归因 A/B（跑在设备上，直接改生产 app 的参数，一次一变量）。

A 基线(检测+上屏) / B 关检测(只剩取帧+上屏) / C 关上屏(只剩取帧+检测)
每臂：重启 app -> 稳态 12s -> 采样 120s 的 VmRSS/VmPeak 斜率。结束恢复 params.py。
"""
import os, sys, time, shutil

APP = "/maixapp/apps/ring-detect"
PARAMS = APP + "/app/params.py"
BAK = "/maixapp/tmp/params.py.bak"

shutil.copy(PARAMS, BAK)

def set_param(key, value):
    lines = open(PARAMS, encoding="utf-8").read().splitlines(True)
    out, hit = [], 0
    for l in lines:
        if l.startswith(key + " ") or l.startswith(key + "="):
            out.append("%s = %s\n" % (key, value)); hit += 1
        else:
            out.append(l)
    assert hit == 1, (key, hit)
    open(PARAMS, "w", encoding="utf-8").writelines(out)

def app_pid():
    for d in os.listdir("/proc"):
        if not d.isdigit():
            continue
        try:
            cl = open("/proc/%s/cmdline" % d, "rb").read().decode("utf-8", "replace")
        except Exception:
            continue
        if "ring-detect/main.py" in cl:
            return d
    return None

def restart_app():
    p = app_pid()
    if p:
        os.system("kill %s 2>/dev/null" % p)
    time.sleep(3)
    os.system("killall -q launcher_daemon")
    time.sleep(1)
    os.system("/maixapp/apps/launcher/launcher_daemon > /dev/null 2>&1 &")
    for _ in range(45):
        time.sleep(1)
        if app_pid():
            return True
    return False

def vm(pid, key):
    try:
        for l in open("/proc/%s/status" % pid):
            if l.startswith(key):
                return int(l.split()[1])
    except Exception:
        pass
    return -1

def rss_of(pid): return vm(pid, "VmRSS")
def peak_of(pid): return vm(pid, "VmPeak")

def arm(name, kvs, secs=120):
    for k, v in kvs.items():
        set_param(k, v)
    if not restart_app():
        print("[AB2] %-14s RESTART FAILED" % name, flush=True); return
    time.sleep(12)
    pid = app_pid()
    if not pid:
        print("[AB2] %-14s NO PID" % name, flush=True); return
    r0, p0 = rss_of(pid), peak_of(pid)
    t0 = time.monotonic()
    while time.monotonic() - t0 < secs:
        time.sleep(15)
    d = time.monotonic() - t0
    r1, p1 = rss_of(pid), peak_of(pid)
    print("[AB2] %-14s rss %6d->%6d (%+6.2f kB/s)  peak %6d->%6d (%+6.2f kB/s)  %.0fs"
          % (name, r0, r1, (r1 - r0) / d, p0, p1, (p1 - p0) / d, d), flush=True)

print("[AB2] start; params backed up to %s" % BAK, flush=True)
arm("A_baseline",   {"DETECT_ENABLE": "True",  "SHOW_DISPLAY": "True"},  120)
arm("B_no_detect",  {"DETECT_ENABLE": "False", "SHOW_DISPLAY": "True"},  120)
arm("C_no_display", {"DETECT_ENABLE": "True",  "SHOW_DISPLAY": "False"}, 120)
shutil.copy(BAK, PARAMS)
restart_app()
print("[AB2] done; params 已恢复并重启 app", flush=True)
