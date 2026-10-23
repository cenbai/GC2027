# -*- coding: utf-8 -*-
"""安装/卸载臂端相机进程监督（可重复执行）。

用法（在 firmware/maixcam-detect 下；默认按设备名连臂端相机，IP 漂了不用改）:
  python tools/install_watchdog.py                 # 安装 + 启动
  python tools/install_watchdog.py --status
  python tools/install_watchdog.py --uninstall
  python tools/install_watchdog.py --host <IP>     # 临时指定地址

⚠ deploy.py --full 会 rm -rf 整个 app 目录，之后必须重新跑本脚本。
"""
import os
import sys
import time

import paramiko

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SRC = os.path.join(ROOT, "tools", "ring_detect_watchdog.sh")
REMOTE_SH = "/maixapp/apps/ring-detect/tools/ring_detect_watchdog.sh"
INITD = "/etc/init.d/S99ring-detect-watchdog"
PIDFILE = "/var/run/ring_detect_watchdog.pid"
LOG = "/maixapp/tmp/watchdog.log"

INITD_BODY = """#!/bin/sh
# 臂端相机进程监督 —— 由 firmware/maixcam-detect/tools/install_watchdog.py 安装
SH=/maixapp/apps/ring-detect/tools/ring_detect_watchdog.sh
PIDFILE=/var/run/ring_detect_watchdog.pid
case "$1" in
  start)
    if [ -f "$PIDFILE" ] && kill -0 "$(cat $PIDFILE)" 2>/dev/null; then exit 0; fi
    "$SH" >/dev/null 2>&1 &
    echo $! > "$PIDFILE"
    ;;
  stop)
    if [ -f "$PIDFILE" ]; then kill "$(cat $PIDFILE)" 2>/dev/null; rm -f "$PIDFILE"; fi
    ;;
  restart) "$0" stop; sleep 1; "$0" start ;;
  *) echo "usage: $0 {start|stop|restart}"; exit 1 ;;
esac
"""


def connect(host):
    c = paramiko.SSHClient()
    c.set_missing_host_key_policy(paramiko.AutoAddPolicy())
    c.connect(host, username="root", password="root", timeout=10,
              banner_timeout=15, allow_agent=False, look_for_keys=False)
    return c


def run(c, cmd, timeout=20):
    _, so, _ = c.exec_command(cmd, timeout=timeout)
    so.channel.settimeout(timeout)
    try:
        return so.read().decode(errors="replace").strip()
    except Exception:
        return "<timeout>"


def status(c):
    print("[状态] 监督进程:", run(c, "cat %s 2>/dev/null" % PIDFILE) or "<none>")
    print("[状态] 脚本存在:", run(c, "[ -f %s ] && echo yes || echo no" % REMOTE_SH))
    print("[状态] init.d   :", run(c, "[ -f %s ] && echo yes || echo no" % INITD))
    print("[状态] 日志尾部 :")
    print(run(c, "tail -6 %s 2>/dev/null" % LOG) or "<empty>")


def install(host):
    if not os.path.isfile(SRC):
        sys.exit("找不到 %s" % SRC)
    c = connect(host)
    print("[安装] 推送监督脚本 -> %s" % REMOTE_SH)
    run(c, "mkdir -p /maixapp/apps/ring-detect/tools", 10)
    sftp = c.open_sftp()
    sftp.put(SRC, REMOTE_SH)
    with sftp.file(INITD, "w") as f:
        f.write(INITD_BODY)
    sftp.close()
    run(c, "chmod +x %s %s" % (REMOTE_SH, INITD), 10)
    run(c, "rm -f /maixapp/tmp/watchdog.pause", 10)
    print("[安装] 启动:", run(c, "%s restart; sleep 2; cat %s" % (INITD, PIDFILE), 30))
    time.sleep(6)
    status(c)
    c.close()
    print("[完成] 监督已安装并随开机启动（%s）" % INITD)


def uninstall(host):
    c = connect(host)
    print("[卸载]", run(c, "%s stop; rm -f %s; echo done" % (INITD, INITD), 20))
    status(c)
    c.close()
    print("[完成] 监督已停止并卸载")


def main():
    host = os.environ.get("MAIXCAM_IP",
                          os.environ.get("MAIXCAM_ARM_HOST", "maixcam-a248") + ".local")
    args = sys.argv[1:]
    i = 0
    while i < len(args):
        if args[i] == "--host" and i + 1 < len(args):
            host = args[i + 1]; i += 2
        elif args[i] == "--status":
            c = connect(host); status(c); c.close(); return
        elif args[i] == "--uninstall":
            uninstall(host); return
        else:
            sys.exit("未知参数: %s" % args[i])
    install(host)


if __name__ == "__main__":
    main()
