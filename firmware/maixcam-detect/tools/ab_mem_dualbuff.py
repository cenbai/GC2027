#!/usr/bin/env python3
# 由 temp/camsafety/ab3.py 提升入库（2026-10-16）。
# ⚠ 设备端脚本：会修改 params.py 并重启 app，结束时会恢复。

# -*- coding: utf-8 -*-
"""第二轮 A/B：泄漏是否来自 nn.YOLOv8 的 dual_buff 流水线。"""
import os, sys, time, shutil
APP = "/maixapp/apps/ring-detect"; PARAMS = APP + "/app/params.py"; BAK = "/maixapp/tmp/params.py.bak"
shutil.copy(PARAMS, BAK)

def set_param(key, value):
    lines = open(PARAMS, encoding="utf-8").read().splitlines(True)
    out, hit = [], 0
    for l in lines:
        if l.startswith(key + " ") or l.startswith(key + "="):
            out.append("%s = %s\n" % (key, value)); hit += 1
        else: out.append(l)
    assert hit == 1, (key, hit)
    open(PARAMS, "w", encoding="utf-8").writelines(out)

def app_pid():
    for d in os.listdir("/proc"):
        if not d.isdigit(): continue
        try: cl = open("/proc/%s/cmdline" % d, "rb").read().decode("utf-8", "replace")
        except Exception: continue
        if "ring-detect/main.py" in cl: return d
    return None

def restart_app():
    p = app_pid()
    if p: os.system("kill %s 2>/dev/null" % p)
    time.sleep(3); os.system("killall -q launcher_daemon"); time.sleep(1)
    os.system("/maixapp/apps/launcher/launcher_daemon > /dev/null 2>&1 &")
    for _ in range(45):
        time.sleep(1)
        if app_pid(): return True
    return False

def vm(pid, key):
    try:
        for l in open("/proc/%s/status" % pid):
            if l.startswith(key): return int(l.split()[1])
    except Exception: pass
    return -1

def arm(name, kvs, secs=120):
    for k, v in kvs.items(): set_param(k, v)
    if not restart_app():
        print("[AB3] %-16s RESTART FAILED" % name, flush=True); return
    time.sleep(12)
    pid = app_pid()
    r0, p0 = vm(pid, "VmRSS"), vm(pid, "VmPeak")
    # 同时统计帧率：日志 [detect] 行数
    os.system(": > /maixapp/tmp/last_run.log")
    t0 = time.monotonic()
    while time.monotonic() - t0 < secs: time.sleep(15)
    d = time.monotonic() - t0
    r1, p1 = vm(pid, "VmRSS"), vm(pid, "VmPeak")
    print("[AB3] %-16s rss %6d->%6d (%+6.2f kB/s)  peak %6d->%6d (%+6.2f kB/s)  %.0fs"
          % (name, r0, r1, (r1 - r0) / d, p0, p1, (p1 - p0) / d, d), flush=True)

print("[AB3] start", flush=True)
arm("D_dual_off",   {"DETECT_ENABLE": "True", "SHOW_DISPLAY": "True", "DET_DUAL_BUFF": "False"}, 120)
arm("E_dual_repeat",{"DETECT_ENABLE": "True", "SHOW_DISPLAY": "True", "DET_DUAL_BUFF": "True"},  120)
shutil.copy(BAK, PARAMS)
restart_app()
print("[AB3] done; params 已恢复并重启 app", flush=True)
