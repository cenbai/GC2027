# -*- coding: utf-8 -*-
"""底盘调试桥部署工具 —— 上传 + 注册开机自启动（MaixCAM launcher app 机制）。

用法:
    python deploy.py upload            # 上传 server.py/index.html 到 /maixapp/web/
    python deploy.py register          # 注册 chassis_bridge 到 auto_start.txt（幂等）
    python deploy.py verify            # 检查进程 / 8080 / API 状态
    python deploy.py all               # 依次 upload + register（默认）

可选环境变量:
    MAIXCAM_IP=192.168.43.28           # 覆盖默认设备 IP

部署目标（设备上）:
    /maixapp/web/                      桥代码（server.py + index.html）
    /maixapp/apps/chassis_bridge/      自启动 app（main.py 启动器 + app.yaml）
    /maixapp/auto_start.txt            注册 chassis_bridge

自启动链路: 开机 → launcher 读 auto_start.txt → 跑 chassis_bridge/main.py
            → 等 /dev/ttyACM0 → 起 server.py（HTTP :8080），崩溃自动重启
"""
import os
import sys

import paramiko

HOST = os.environ.get("MAIXCAM_IP", "192.168.43.28")
USER = "root"
PWD = "root"

WEB_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "web")

BRIDGE_MAIN = r'''"""底盘调试桥自启动入口（launcher app）。

启动 /maixapp/web/server.py（HTTP :8080 <-> ESP32 USB 串口）。
- 等待 /dev/ttyACM0 枚举（上电晚于脚本启动时兜底）
- server 异常退出后 3 秒自动重启
"""
import os
import subprocess
import time

SERVER = "/maixapp/web/server.py"
LOG = "/maixapp/web/server.log"


def main():
    log = open(LOG, "ab")
    while True:
        if os.path.exists("/dev/ttyACM0"):
            try:
                subprocess.run(["python3", SERVER, "--http", "8080"],
                               stdout=log, stderr=log)
            except Exception as e:
                log.write(("bridge crash: %s\n" % e).encode())
                log.flush()
        time.sleep(3)


if __name__ == "__main__":
    main()
'''

APP_YAML = """id: chassis_bridge
name: Chassis Debug Bridge
name[zh]: 底盘调试桥
version: 1.0.0
author: local
desc: HTTP :8080 <-> ESP32 USB serial bridge
"""


def connect():
    c = paramiko.SSHClient()
    c.set_missing_host_key_policy(paramiko.AutoAddPolicy())
    c.connect(HOST, username=USER, password=PWD, timeout=8)
    return c


def upload():
    c = connect()
    sftp = c.open_sftp()
    for name in ("server.py", "index.html"):
        sftp.put(os.path.join(WEB_DIR, name), f"/maixapp/web/{name}")
        print(f"[upload] /maixapp/web/{name}")
    try:
        sftp.mkdir("/maixapp/apps/chassis_bridge")
    except OSError:
        pass  # 已存在
    with sftp.file("/maixapp/apps/chassis_bridge/main.py", "w") as f:
        f.write(BRIDGE_MAIN)
    with sftp.file("/maixapp/apps/chassis_bridge/app.yaml", "w") as f:
        f.write(APP_YAML)
    print("[upload] /maixapp/apps/chassis_bridge/{main.py,app.yaml}")
    sftp.close()
    c.close()


def register():
    c = connect()
    _, out, _ = c.exec_command("cat /maixapp/auto_start.txt")
    cur = out.read().decode()
    if "chassis_bridge" in cur:
        print("[register] 已在 auto_start.txt 中，跳过")
    else:
        c.exec_command("printf 'chassis_bridge\\n' >> /maixapp/auto_start.txt")
        print("[register] auto_start.txt 追加 chassis_bridge")
    _, out, _ = c.exec_command("cat /maixapp/auto_start.txt")
    print("[register] 当前内容:", repr(out.read().decode()))
    c.close()


def verify():
    c = connect()
    _, out, _ = c.exec_command(
        "ps -ef | grep -E 'server.py|chassis_bridge' | grep -v grep; "
        "netstat -tln 2>/dev/null | grep 8080; "
        "python3 -c \"import urllib.request;print(urllib.request.urlopen("
        "'http://127.0.0.1:8080/ping',timeout=3).read().decode())\" 2>&1")
    print(out.read().decode())
    c.close()


if __name__ == "__main__":
    mode = sys.argv[1] if len(sys.argv) > 1 else "all"
    if mode in ("all", "upload"):
        upload()
    if mode in ("all", "register"):
        register()
    if mode in ("all", "verify"):
        verify()
