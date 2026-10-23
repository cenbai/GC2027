#!/usr/bin/env python3
"""通过 MaixCAM 的底盘桥烧录 ESP32-S3 固件（桥内 esptool，链路常驻）。

默认链路（推荐）：**烧录走桥**，桥自己让出串口 → 跑 esptool → 收回重连：

    本机 PlatformIO 构建
      → HTTP POST http://<MaixCAM>:8080/esp/firmware   （上传 firmware.bin）
      → HTTP POST http://<MaixCAM>:8080/esp/flash      （桥内让出串口并烧录）
      → 轮询 GET  /esp/state                           （进度/结果）
      → 校验 /status                                    （串口自动重连）

不再需要"停桥 + 重启 MaixCAM"：桥进程全程存活，烧完自动重连 ESP32。

备用链路：--via ssh 走老流程（SSH 上传 + 远端 esptool 直烧），
仅在桥不可用时使用（此路径需要串口空闲，必要时先用 deploy.py --stop 停桥）。
"""

import argparse
import json
import os
import shlex
import socket
import subprocess
import sys
import time
import urllib.error
import urllib.request
from pathlib import Path

import paramiko

def _discover_chassis():
    """mDNS 自动发现底盘相机当前 IP（与 MaixVision 同机制），拿不到返回 None。

    复用 maixcam-ssh 技能的 discover 子命令，发现逻辑只有那一处实现。
    """
    # 本文件：<repo>/.agents/skills/maixcam-esp-flash/scripts/maixcam_esp_flash.py
    path = (Path(__file__).resolve().parents[2]
            / "maixcam-ssh" / "scripts" / "maixcam_ssh.py")
    if not path.is_file():
        return None
    try:
        out = subprocess.run([sys.executable, str(path), "discover",
                              "--role", "chassis", "--wait", "3"],
                             capture_output=True, text=True, timeout=20)
    except (OSError, subprocess.TimeoutExpired):
        return None
    lines = (out.stdout or "").strip().splitlines()
    return lines[-1] if out.returncode == 0 and lines else None


def default_host():
    """桥/烧录都在底盘相机上：MAIXCAM_HOST > 角色 mDNS 自动发现 > 设备名（系统 mDNS）。

    延迟到真正要连设备时才解析——否则连 --help 都要等一轮 mDNS。
    """
    return (os.environ.get("MAIXCAM_HOST")
            or _discover_chassis()
            or os.environ.get("MAIXCAM_CHASSIS_HOST", "maixcam-714d") + ".local")
DEFAULT_USER = os.environ.get("MAIXCAM_USER", "root")
DEFAULT_PASS = os.environ.get("MAIXCAM_PASS", "root")
DEFAULT_HTTP_PORT = int(os.environ.get("MAIXCAM_HTTP_PORT", "8080"))
DEFAULT_PORT = "/dev/ttyACM0"
DEFAULT_CHIP = "esp32s3"
DEFAULT_ADDRESS = "0x10000"
DEFAULT_BAUD = 460800
DEFAULT_REMOTE_BIN = "/tmp/esp32-firmware.bin"


def fail(message):
    print(f"FAIL: {message}", file=sys.stderr)
    raise SystemExit(1)


# ── 桥 HTTP 客户端 ────────────────────────────────────────────
def http_url(args, path):
    return f"http://{args.host}:{args.http_port}{path}"


# 直连 opener：系统代理（Clash 等）只对纯 IP 放行，对 .local 主机名会转给代理得到 502
_OPENER = urllib.request.build_opener(urllib.request.ProxyHandler({}))


def http_json(args, path, timeout=10, data=None, headers=None):
    """返回 (status_code, json_obj)；HTTP 错误码也返回 body（接口错误信息在里面）。"""
    req = urllib.request.Request(http_url(args, path), data=data,
                                 headers=headers or {}, method="POST" if data is not None else "GET")
    try:
        with _OPENER.open(req, timeout=timeout) as resp:
            return resp.status, json.loads(resp.read().decode())
    except urllib.error.HTTPError as exc:
        try:
            return exc.code, json.loads(exc.read().decode())
        except Exception:
            return exc.code, {}
    except Exception as exc:
        return None, {"error": str(exc)}


def bridge_alive(args):
    code, body = http_json(args, "/ping", timeout=5)
    return code == 200 and body.get("ok")


# ── SSH（仅备用链路与 check/log 用）──────────────────────────
def ssh_connect(args):
    client = paramiko.SSHClient()
    client.set_missing_host_key_policy(paramiko.AutoAddPolicy())
    try:
        client.connect(args.host, username=args.user, password=args.password, timeout=5)
    except Exception as exc:
        fail(f"cannot connect to MaixCAM {args.host}: {exc}")
    return client


def remote_run(client, command, timeout=30):
    _, stdout, stderr = client.exec_command(command, timeout=timeout)
    output = stdout.read().decode(errors="replace")
    errors = stderr.read().decode(errors="replace")
    return stdout.channel.recv_exit_status(), output + errors


def stream_run(client, command, timeout=None):
    _, stdout, _ = client.exec_command(command, timeout=timeout)
    channel = stdout.channel
    channel.settimeout(0.5)
    buf = b""
    status = None
    try:
        while True:
            try:
                chunk = channel.recv(4096)
            except socket.timeout:
                if channel.exit_status_ready():
                    status = channel.recv_exit_status()
                    break
                continue
            if chunk:
                buf += chunk
                while b"\n" in buf:
                    line, buf = buf.split(b"\n", 1)
                    print(line.decode(errors="replace"), flush=True)
            elif channel.exit_status_ready():
                status = channel.recv_exit_status()
                break
    except KeyboardInterrupt:
        print("\n[LOG] interrupted, closing remote capture...", flush=True)
        channel.close()
        return 130
    if buf:
        print(buf.decode(errors="replace"), end="", flush=True)
    return status if status is not None else 0


def run_build(project):
    print(f"Building: {project}")
    result = subprocess.run(["pio", "run", "-d", str(project)], text=True)
    if result.returncode != 0:
        fail("PlatformIO build failed; firmware was not uploaded")


def resolve_firmware(project, environment, firmware):
    if firmware:
        path = Path(firmware).resolve()
    else:
        path = project / ".pio" / "build" / environment / "firmware.bin"
    if not path.is_file():
        fail(f"firmware not found: {path}")
    return path


# ── check ────────────────────────────────────────────────────
def check(args):
    """只检查链路（不写固件）：桥 HTTP + 串口/ESP 识别。"""
    ok = True
    code, body = http_json(args, "/esp/state", timeout=6)
    if code == 200:
        esp = body.get("esp", {})
        print(f"[桥] HTTP OK  phase={esp.get('phase')}  "
              f"bin={os.path.basename(str(esp.get('firmware_path')))} "
              f"exists={esp.get('bin_exists')}")
    elif code is None:
        ok = False
        print(f"[桥] HTTP 不可达（{body.get('error')}）—— 桥没起？用 deploy.py 启动")
    else:
        ok = False
        print(f"[桥] /esp/state 返回 {code}：{body.get('error')}")
    code, body = http_json(args, "/status", timeout=6)
    if code == 200:
        s = body["serial"]
        print(f"[串口] open={s['open']} port={s['port']} frames={s['frames']} "
              f"maintenance={s.get('maintenance')} | ESP connected={body['connected']}")
    else:
        ok = False
        print(f"[串口] /status 返回 {code}")
    if ok:
        print("CHECK OK: 桥 HTTP 与 ESP 串口链路就绪。")
    else:
        print("CHECK FAILED: 见上面输出。")
        raise SystemExit(1)


# ── 备用：SSH 直烧 ───────────────────────────────────────────
def flash_via_ssh(args, firmware):
    client = ssh_connect(args)
    try:
        check_command = (
            f"test -c {shlex.quote(args.port)} && "
            f"python3 -m esptool --chip {shlex.quote(args.chip)} "
            f"--port {shlex.quote(args.port)} chip-id 2>&1"
        )
        status, output = remote_run(client, check_command, timeout=45)
        print(output, end="" if output.endswith("\n") else "\n")
        if status != 0 or "Connected to ESP32-S3" not in output:
            fail("ESP32-S3 identification failed（桥在跑的话先停桥：deploy.py --stop）")

        print(f"Uploading to MaixCAM: {args.remote_bin}")
        sftp = client.open_sftp()
        try:
            sftp.put(str(firmware), args.remote_bin)
        finally:
            sftp.close()

        command = (
            f"python3 -m esptool --chip {shlex.quote(args.chip)} "
            f"--port {shlex.quote(args.port)} --baud {args.baud} "
            f"write-flash {shlex.quote(args.address)} {shlex.quote(args.remote_bin)} 2>&1"
        )
        print(f"Flashing {args.address} through {args.port} (ssh route)...")
        status, output = remote_run(client, command, timeout=240)
        print(output, end="" if output.endswith("\n") else "\n")
        if status != 0 or "Hash of data verified." not in output:
            fail("flash verification failed")
        print("FLASH OK (ssh route): Hash of data verified.")
    finally:
        client.close()


# ── 主链路：桥内烧录 ─────────────────────────────────────────
def flash_via_bridge(args, firmware):
    data = firmware.read_bytes()
    print(f"Firmware: {firmware} ({len(data)} bytes)")
    if not bridge_alive(args):
        fail(f"桥不可达（http://{args.host}:{args.http_port}/ping）—— "
             "先 python firmware/maixcam-chassis/deploy.py 启动，或用 --via ssh")

    print(f"上传固件 → http://{args.host}:{args.http_port}/esp/firmware")
    code, body = http_json(args, "/esp/firmware", timeout=60, data=data,
                           headers={"Content-Type": "application/octet-stream"})
    if code != 200 or not body.get("ok"):
        fail(f"上传失败（HTTP {code}）：{body.get('error')}")
    info = body["firmware"]
    print(f"  已接收 {info['bytes']} 字节 sha256={info['sha256'][:16]}…")

    code, body = http_json(args, "/esp/flash", timeout=20,
                           data=json.dumps({"address": args.address,
                                            "baud": args.baud}).encode(),
                           headers={"Content-Type": "application/json"})
    if code != 200 or not body.get("ok"):
        fail(f"启动烧录失败（HTTP {code}）：{body.get('error')}")
    print(f"桥内烧录已启动：{args.address} @ {args.baud}，轮询进度…")

    printed = 0
    last_pct = None
    t0 = time.time()
    while True:
        time.sleep(1.0)
        code, body = http_json(args, "/esp/state", timeout=10)
        if code != 200:
            print(f"  [warn] /esp/state 返回 {code}，继续重试")
            continue
        esp = body["esp"]
        phase = esp["phase"]
        pct = esp.get("progress")
        if phase in ("holding", "running"):
            if pct != last_pct:
                last_pct = pct
                print(f"  [{phase}] {('%3.0f%%' % pct) if pct is not None else '  …'} "
                      f"({time.time() - t0:.0f}s)", flush=True)
            # 只打印新增的 esptool 输出
            tail = esp.get("log_tail", [])
            if len(tail) > printed:
                for line in tail[printed:]:
                    print("        " + line, flush=True)
                printed = len(tail)
            continue

        for line in esp.get("log_tail", [])[printed:]:
            print("        " + line, flush=True)
        print(f"  [结果] phase={phase} ok={esp.get('ok')} "
              f"elapsed={esp.get('elapsed_s') and round(esp['elapsed_s'], 1)}s")
        if phase == "done" and esp.get("ok"):
            print("FLASH OK: 桥内 esptool 报告 Hash of data verified。")
            print(f"完整日志：GET /esp/log （设备端 {esp.get('log_path')}）")
        else:
            fail(f"烧录未成功：{esp.get('error')}")
        break

    # 等桥把串口收回来并重连 ESP32（复位后重枚举，通常几秒）
    deadline = time.time() + 30
    while time.time() < deadline:
        code, body = http_json(args, "/status", timeout=6)
        if code == 200:
            s = body["serial"]
            if s["open"] and body.get("connected"):
                print(f"桥已重连：{s['port']} @{s['baud']}（第 {s['reopens']} 次），"
                      f"标定={body['calibrated']}")
                return
        time.sleep(1.0)
    print("[warn] 30s 内桥未恢复 connected：烧录本身成功，但 ESP32 状态帧没回来，"
          "看 GET /rawlog 与 GET /esp/log")


def do_flash(args):
    project = Path(args.project).resolve()
    if args.build:
        run_build(project)
    firmware = resolve_firmware(project, args.environment, args.firmware)
    if args.via == "ssh":
        print(f"Firmware: {firmware} ({firmware.stat().st_size} bytes)")
        flash_via_ssh(args, firmware)
    else:
        flash_via_bridge(args, firmware)


def main():
    parser = make_parser()
    args = parser.parse_args()
    args.host = args.host or default_host()
    if args.command == "check":
        check(args)
    elif args.command == "log":
        log(args)
    else:
        do_flash(args)


def log(args):
    """抓取 ESP32 串口日志（只读，SSH 直读；与桥同时读会互抢，必要时用 /rawlog）。"""
    client = ssh_connect(args)
    try:
        precheck = (
            f"test -c {shlex.quote(args.port)} && "
            f"python3 -c 'import serial'"
        )
        status, output = remote_run(client, precheck, timeout=20)
        if status != 0:
            if "No such file" in output or "No such device" in output:
                fail(f"ESP serial port {args.port} not found on MaixCAM "
                     "(check USB cable/power/Host mode)")
            if "No module named 'serial'" in output:
                fail("pyserial not installed on MaixCAM")
            fail(f"serial precheck failed: {output.strip() or '(empty)'}")

        print("[hint] 桥在跑时用 GET /rawlog 更省事（不会与桥抢串口）")
        remote_script = "/tmp/esp_log_capture.py"
        script_path = Path(__file__).resolve().parent / "esp_log_capture.py"
        sftp = client.open_sftp()
        try:
            sftp.put(str(script_path), remote_script)
        finally:
            sftp.close()

        command = (
            f"python3 {shlex.quote(remote_script)} "
            f"{shlex.quote(args.port)} {args.baud} {args.duration}"
        )
        mode = "monitor (Ctrl+C to stop)" if args.duration == 0 else f"{args.duration}s"
        print(f"[LOG] capturing {args.port} @ {args.baud} baud, {mode}...")
        status = stream_run(client, command, timeout=None)
        if status != 0 and status != 130:
            fail(f"remote capture exited with status {status}")
    finally:
        client.close()


def make_parser():
    parser = argparse.ArgumentParser(
        description="Build and flash ESP32-S3 through the MaixCAM chassis bridge")
    parser.add_argument("--host",
                        help="MaixCAM host（默认自动解析：MAIXCAM_HOST > mDNS 发现底盘相机 "
                             "> maixcam-714d.local）")
    parser.add_argument("--user", default=DEFAULT_USER, help=f"SSH user (default: {DEFAULT_USER})")
    parser.add_argument("--password", default=DEFAULT_PASS, help="SSH password")
    parser.add_argument("--http-port", type=int, default=DEFAULT_HTTP_PORT,
                        help=f"bridge HTTP port (default: {DEFAULT_HTTP_PORT})")
    parser.add_argument("--port", default=DEFAULT_PORT,
                        help=f"MaixCAM USB serial node (default: {DEFAULT_PORT})")
    parser.add_argument("--chip", default=DEFAULT_CHIP, help=f"ESP chip type (default: {DEFAULT_CHIP})")

    commands = parser.add_subparsers(dest="command", required=True)
    commands.add_parser("check", help="Only check bridge HTTP + serial link")

    log_parser = commands.add_parser("log", help="Capture ESP32 serial log over SSH (read-only)")
    log_parser.add_argument("--duration", type=float, default=8.0,
                            help="Capture seconds (0 = monitor until Ctrl+C; default: 8)")
    log_parser.add_argument("--baud", type=int, default=115200, help="Serial baud rate")

    flash_parser = commands.add_parser("flash", help="Build (optional) then flash via bridge")
    flash_parser.add_argument("--project", required=True, help="PlatformIO project directory")
    flash_parser.add_argument("--environment", default="esp32-s3-devkitc-1",
                              help="PlatformIO environment name")
    flash_parser.add_argument("--firmware", help="Existing firmware.bin path")
    flash_parser.add_argument("--no-build", dest="build", action="store_false",
                              help="Skip PlatformIO build")
    flash_parser.set_defaults(build=True)
    flash_parser.add_argument("--via", choices=("bridge", "ssh"), default="bridge",
                              help="bridge = 桥内 esptool（默认）；ssh = 老流程（需串口空闲）")
    flash_parser.add_argument("--remote-bin", default=DEFAULT_REMOTE_BIN,
                              help="(ssh route) temporary firmware path on MaixCAM")
    flash_parser.add_argument("--address", default=DEFAULT_ADDRESS,
                              help=f"Flash address (default: {DEFAULT_ADDRESS})")
    flash_parser.add_argument("--baud", type=int, default=DEFAULT_BAUD,
                              help=f"Flash baud rate (default: {DEFAULT_BAUD})")
    return parser


if __name__ == "__main__":
    main()
