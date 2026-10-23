# -*- coding: utf-8 -*-
"""底盘调试桥部署工具 —— 推送 app / 注册自启动 / 启动 / 停 / 拉屏幕截图。

app 是标准 MaixCAM 应用（/maixapp/apps/chassis_bridge），由 launcher 拉起：
屏幕上有退出按钮和调试信息，HTTP :8080 API 由 app 自己提供（不再有单独的
/maixapp/web/server.py 后台脚本）。

用法：
    python deploy.py                      # 推送 + 注册 + 启动（默认）
    python deploy.py --full               # 先清空远端 app 目录再全量推送
    python deploy.py --stop               # 停 app + 清 auto_start + 恢复桌面
    python deploy.py --run                # 推送后前台实时跟日志（Ctrl+C 退出）
    python deploy.py --keep               # 推送后启动，不跟日志
    python deploy.py --shot               # 拉一张当前屏幕截图到 temp/bridge_ui.png
    python deploy.py --shot out.png       # 指定本地输出路径
    python deploy.py --host 192.168.100.101  # 指定设备 IP（一般不用给，默认自动发现）

环境变量：MAIXCAM_IP 覆盖默认目标 IP（优先级低于 --host）。

目标 IP 不写死，按下面顺序解析（换网段/换 DHCP 地址都不用改代码）：
    1) --host
    2) 环境变量 MAIXCAM_IP
    3) mDNS 自动发现底盘相机（maixcam-ssh 技能 discover --role chassis，与 MaixVision 同机制）
    4) 设备名 maixcam-714d.local（系统 mDNS 解析）
    5) 历史候选地址兜底（USB RNDIS / 旧热点网段）
"""

import os
import socket
import subprocess
import sys
import time
import urllib.request

import paramiko

ROOT = os.path.dirname(os.path.abspath(__file__))

# 设备名（avahi 主机名，出厂 maixcam-xxxx，设备上固定不变；只有 IP 会漂）
CHASSIS_NAME = os.environ.get("MAIXCAM_CHASSIS_HOST", "maixcam-714d")
# 历史地址兜底（mDNS 全不可用时的最后退路）：旧热点网段 + USB RNDIS 固定地址
HOST_CANDIDATES = (CHASSIS_NAME + ".local", "10.42.0.1",
                   "192.168.43.28", "192.168.43.8", "192.168.43.29")
# 发现逻辑在技能脚本里（与 MaixVision 同机制，纯标准库）：maixcam-ssh 的 discover 子命令
DISCOVER = os.path.join(ROOT, "..", "..", ".agents", "skills", "maixcam-ssh",
                        "scripts", "maixcam_ssh.py")
USER = "root"
PWD = "root"
APP_ID = "chassis_bridge"
REMOTE = "/maixapp/apps/" + APP_ID
AUTO_START = "/maixapp/auto_start.txt"
LAUNCHER_DAEMON = "/maixapp/apps/launcher/launcher_daemon"
RUN_LOG = "/maixapp/tmp/last_run.log"
LEGACY_WEB = "/maixapp/web"          # 旧桥（独立 server.py 后台脚本）已废弃
SHOT_REMOTE = "/maixapp/tmp/" + "bridge_ui.png"
SHOT_LOCAL = os.path.join(ROOT, "..", "..", "temp", "bridge_ui.png")

PRODUCTION_FILES = (
    "app.yaml",
    "main.py",
    "app/__init__.py",
    "app/__main__.py",
    "app/params.py",
    "app/protocol.py",
    "app/bridge.py",
    "app/sequence.py",
    "app/routine.py",     # 场景序列执行器（KF 收敛用：桥本机跑预定义序列）
    "app/planner.py",     # 避障规划（决策核在桥内；app/planner.py / app/sequence.py 头注（行为以源码为准））
    "app/flash.py",
    "app/httpd.py",
    "app/ui.py",
)


def log(msg):
    print(msg, flush=True)


def _exec(ssh, cmd, timeout=8):
    try:
        _, out, _ = ssh.exec_command(cmd, timeout=timeout)
        out.channel.settimeout(timeout)
        return out.read().decode(errors="replace")
    except Exception:
        return ""


def mdns_discover():
    """调 maixcam-ssh 技能的 discover 子命令，拿底盘相机当前 IP（纯标准库 mDNS）。

    与 MaixVision 的发现机制相同（_ssh._tcp.local PTR + A）。拿不到就返回 None，
    交给后面的设备名/候选地址兜底，不在这里判失败。
    """
    path = os.path.abspath(DISCOVER)
    if not os.path.isfile(path):
        return None
    try:
        out = subprocess.run([sys.executable, path, "discover", "--role", "chassis",
                              "--wait", "3"],
                             capture_output=True, text=True, timeout=20)
    except (OSError, subprocess.TimeoutExpired):
        return None
    ip = (out.stdout or "").strip().splitlines()[-1] if out.stdout.strip() else ""
    if out.returncode == 0 and ip:
        log("[发现] mDNS 命中底盘相机 %s" % ip)
        return ip
    return None


def resolve_host(explicit=None):
    """--host > MAIXCAM_IP > mDNS 自动发现 > 设备名/候选地址探测（SSH 22 端口）。"""
    if explicit:
        return explicit
    env = os.environ.get("MAIXCAM_IP")
    if env:
        return env
    found = mdns_discover()
    if found:
        return found
    for host in HOST_CANDIDATES:
        s = socket.socket()
        s.settimeout(1.0)
        try:
            s.connect((host, 22))
            log("[探测] 命中 %s" % host)
            return host
        except Exception:
            continue
        finally:
            s.close()
    log("错误：mDNS 没发现、候选地址也连不上（%s）；用 --host 指定或设 MAIXCAM_IP"
        % ", ".join(HOST_CANDIDATES))
    sys.exit(1)


def connect(host):
    c = paramiko.SSHClient()
    c.set_missing_host_key_policy(paramiko.AutoAddPolicy())
    log("[SSH] 连接 %s …" % host)
    try:
        c.connect(host, username=USER, password=PWD, timeout=8,
                  banner_timeout=12, auth_timeout=8,
                  allow_agent=False, look_for_keys=False)
    except Exception as exc:
        log("错误：无法连接 %s — %s" % (host, exc))
        sys.exit(1)
    log("[SSH] OK")
    return c


def collect_files():
    missing = [rel for rel in PRODUCTION_FILES
               if not os.path.isfile(os.path.join(ROOT, rel.replace("/", os.sep)))]
    if missing:
        raise SystemExit("推送清单缺文件: " + ", ".join(missing))
    return sorted(PRODUCTION_FILES)


def app_pids(ssh):
    """只匹配从本 app 目录启动的进程，不误伤别的 python。"""
    cmd = ("self=$$; for p in /proc/[0-9]*; do pid=$(basename \"$p\"); "
           "[ \"$pid\" = \"$self\" ] && continue; "
           "cmd=$(tr '\\000' ' ' < \"$p/cmdline\" 2>/dev/null) || continue; "
           "cwd=$(readlink \"$p/cwd\" 2>/dev/null); "
           "case \"$cmd $cwd\" in *'%s'*) printf '%%s\\n' \"$pid\";; esac; done" % REMOTE)
    return _exec(ssh, cmd, timeout=5).split()


def remote_preflight(ssh):
    errors = []
    if "MAIX_OK" not in _exec(ssh, "python -c 'import maix' >/dev/null 2>&1 && echo MAIX_OK", 12):
        errors.append("设备上 python 无法 import maix")
    if "SERIAL_OK" not in _exec(ssh, "python -c 'import serial' >/dev/null 2>&1 && echo SERIAL_OK", 12):
        errors.append("设备上缺 pyserial（桥开不了串口）")
    if errors:
        log("[预检] 失败：")
        for e in errors:
            log("  - " + e)
        return False
    log("[预检] maix + pyserial 就绪")
    return True


def stop_app(ssh):
    """停 app + 清 auto_start + 重启 launcher_daemon 恢复桌面。"""
    _exec(ssh, "rm -f %s" % AUTO_START, timeout=3)
    pids = app_pids(ssh)
    if pids:
        for pid in pids:
            _exec(ssh, "kill %s 2>/dev/null" % pid, timeout=3)
        for _ in range(25):
            time.sleep(0.2)
            if not app_pids(ssh):
                break
        left = app_pids(ssh)
        if left:
            # 死锁过的桥对 SIGTERM 无反应却仍攥着 /dev/ttyACM0（实测），
            # 必须 SIGKILL 收尾，否则留下"两个桥抢一个串口"的烂摊子。
            log("[停止] SIGTERM 后仍存活 (PID %s)，发 SIGKILL" % ",".join(left))
            for pid in left:
                _exec(ssh, "kill -9 %s 2>/dev/null" % pid, timeout=3)
            time.sleep(0.6)
            left = app_pids(ssh)
            if left:
                log("[停止] 失败：SIGKILL 后仍存活 (PID %s)，请人工检查" % ",".join(left))
                return False
            log("[停止] 已强制停止")
        else:
            log("[停止] 已优雅停止")
    else:
        log("[停止] 无本 app 进程")
    _exec(ssh, "killall launcher_daemon 2>/dev/null; %s > /dev/null 2>&1 &" % LAUNCHER_DAEMON, timeout=3)
    time.sleep(1.0)
    _exec(ssh, "rm -f %s" % AUTO_START, timeout=3)
    return True


def push(ssh, files, full=False):
    if full:
        log("[清空] %s" % REMOTE)
        _exec(ssh, "rm -rf %s" % REMOTE, timeout=15)
    _exec(ssh, "mkdir -p %s %s/app" % (REMOTE, REMOTE), timeout=8)
    sftp = ssh.open_sftp()
    try:
        for rel in files:
            local = os.path.join(ROOT, rel.replace("/", os.sep))
            sftp.put(local, REMOTE + "/" + rel)
            log("  [推] %s (%d B)" % (rel, os.path.getsize(local)))
    finally:
        sftp.close()
    # 陈旧字节码会让"改了没生效"这种鬼故事发生，一律清掉
    _exec(ssh, "rm -rf %s/__pycache__ %s/app/__pycache__" % (REMOTE, REMOTE), timeout=8)


def drop_legacy(ssh):
    """删掉旧桥的独立后台脚本与它 3MB 的陈旧日志（新 app 自带 HTTP，无引用）。"""
    if _exec(ssh, "test -d %s && echo YES" % LEGACY_WEB, timeout=5).strip() == "YES":
        _exec(ssh, "rm -rf %s" % LEGACY_WEB, timeout=15)
        log("[清理] 已删除旧桥部署目录 %s（含陈旧 server.log）" % LEGACY_WEB)


def start_app(ssh, wait_ready=True):
    """通过 launcher_daemon + auto_start.txt 启动 app（launcher 会先释放显示/相机）。"""
    _exec(ssh, ": > %s" % RUN_LOG, timeout=5)
    _exec(ssh, "echo %s > %s" % (APP_ID, AUTO_START), timeout=5)
    _exec(ssh, "killall launcher_daemon 2>/dev/null", timeout=5)
    time.sleep(0.5)
    _exec(ssh, "%s > /dev/null 2>&1 &" % LAUNCHER_DAEMON, timeout=5)
    if not wait_ready:
        return True
    deadline = time.monotonic() + 30
    while time.monotonic() < deadline:
        pids = app_pids(ssh)
        text = _exec(ssh, "cat %s 2>/dev/null" % RUN_LOG, timeout=8)
        if pids and "HTTP 已监听" in text:
            log("[运行] app 已就绪 (PID %s)" % pids[0])
            return True
        if not pids and "Traceback" in text:
            break
        time.sleep(0.5)
    log("[运行] 启动失败或未就绪，最近日志：")
    for line in _exec(ssh, "tail -20 %s 2>/dev/null" % RUN_LOG, timeout=8).splitlines()[-14:]:
        log("  | " + line)
    return False


def follow_log(ssh):
    chan = ssh.get_transport().open_session(timeout=10)
    chan.exec_command("tail -f %s 2>&1" % RUN_LOG)
    log("=" * 52)
    log("[日志] 实时输出（Ctrl+C 停止，app 继续运行）")
    log("=" * 52)
    try:
        while not chan.exit_status_ready():
            if chan.recv_ready():
                data = chan.recv(4096)
                if data:
                    sys.stdout.buffer.write(data)
                    sys.stdout.buffer.flush()
            time.sleep(0.05)
    except (KeyboardInterrupt, socket.timeout, EOFError, OSError):
        pass
    finally:
        chan.close()
        log("")


# 直连 opener：系统代理（Clash 等）只对纯 IP 放行，对 .local 主机名会把请求转给代理
# 得到 502，导致按设备名访问桥失败。
_OPENER = urllib.request.build_opener(urllib.request.ProxyHandler({}))


def fetch_shot(host, ssh, local_path):
    """让 app 把当前帧落盘（GET /screenshot），再用 SFTP 拉回来。"""
    url = "http://%s:%d/screenshot" % (host, 8080)
    try:
        with _OPENER.open(url, timeout=6) as resp:
            import json
            data = json.loads(resp.read().decode())
    except Exception as exc:
        log("错误：GET /screenshot 失败 — %s（app 在跑吗？）" % exc)
        return False
    if not data.get("ok"):
        log("错误：app 返回 %s" % data)
        return False
    remote = data["path"]
    os.makedirs(os.path.dirname(os.path.abspath(local_path)), exist_ok=True)
    sftp = ssh.open_sftp()
    try:
        sftp.get(remote, local_path)
    finally:
        sftp.close()
    log("[截图] %s:%s → %s (%d B)" % (host, remote, local_path, os.path.getsize(local_path)))
    return True


def main():
    args, flags, shot_path = [], set(), None
    host_arg = None
    argv = sys.argv[1:]
    i = 0
    while i < len(argv):
        a = argv[i]
        if a == "--host":
            i += 1
            if i >= len(argv):
                raise SystemExit("错误：--host 缺少 IP")
            host_arg = argv[i]
        elif a == "--shot":
            if i + 1 < len(argv) and not argv[i + 1].startswith("--"):
                i += 1
                shot_path = argv[i]
            else:
                shot_path = SHOT_LOCAL
        elif a.startswith("--"):
            flags.add(a)
        else:
            args.append(a)
        i += 1

    unknown = sorted(flags - {"--full", "--run", "--stop", "--keep"})
    if unknown:
        raise SystemExit("错误：未知参数 " + ", ".join(unknown))

    host = resolve_host(host_arg)

    if shot_path:
        ssh = connect(host)
        try:
            ok = fetch_shot(host, ssh, shot_path)
        finally:
            ssh.close()
        sys.exit(0 if ok else 1)

    stop_only = "--stop" in flags and not (flags & {"--run", "--keep", "--full"})
    files = [] if stop_only else collect_files()

    ssh = connect(host)
    try:
        if not remote_preflight(ssh):
            sys.exit(1)
        if "--stop" in flags:
            if not stop_app(ssh):
                sys.exit(1)
            if stop_only:
                log("[完成]")
                return
        elif not ("--keep" in flags or "--run" in flags):
            stop_app(ssh)          # 默认路径也要先停旧实例，避免两个进程抢 8080/串口
        push(ssh, files, full="--full" in flags)
        drop_legacy(ssh)
        _exec(ssh, "python /maixapp/apps/gen_app_info.py 2>/dev/null", timeout=15)
        log("[注册] 桌面应用列表已刷新")

        if "--run" in flags or "--keep" in flags or "--stop" not in flags:
            if not start_app(ssh):
                sys.exit(1)
            if "--run" in flags:
                follow_log(ssh)
    finally:
        ssh.close()
    log("[完成]")


if __name__ == "__main__":
    main()
