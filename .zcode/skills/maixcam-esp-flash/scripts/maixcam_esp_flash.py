#!/usr/bin/env python3
"""通过 MaixCAM Pro 的 USB Host 构建并烧录 ESP32-S3 PlatformIO 固件。"""

import argparse
import os
import shlex
import socket
import subprocess
import sys
from pathlib import Path

import paramiko

DEFAULT_HOST = os.environ.get("MAIXCAM_HOST", "192.168.43.28")
DEFAULT_USER = os.environ.get("MAIXCAM_USER", "root")
DEFAULT_PASS = os.environ.get("MAIXCAM_PASS", "root")
DEFAULT_PORT = "/dev/ttyACM0"
DEFAULT_CHIP = "esp32s3"
DEFAULT_ADDRESS = "0x10000"
DEFAULT_BAUD = 460800
DEFAULT_REMOTE_BIN = "/tmp/esp32-firmware.bin"


def fail(message):
    print(f"FAIL: {message}", file=sys.stderr)
    raise SystemExit(1)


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
    """执行远端命令并实时逐行打印输出，用于长时监控（如串口日志）。

    返回远端退出码。本地 Ctrl+C 时关闭通道结束远端进程。
    """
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
                    # flush 保证重定向到文件/管道时也实时落盘（否则被块缓冲吞掉）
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


def check(args):
    client = ssh_connect(args)
    try:
        command = (
            f"ls -l {shlex.quote(args.port)} && "
            f"python3 -m esptool version && "
            f"python3 -m esptool --chip {shlex.quote(args.chip)} "
            f"--port {shlex.quote(args.port)} chip-id 2>&1"
        )
        status, output = remote_run(client, command, timeout=45)
        print(output, end="" if output.endswith("\n") else "\n")
        if status != 0 or f"Connected to ESP32-S3" not in output:
            fail("ESP32-S3 identification failed")
        print("CHECK OK: MaixCAM, USB port, esptool, and ESP32-S3 are ready.")
    finally:
        client.close()


def log(args):
    """抓取 ESP32 串口日志（只读）。上传远端捕获脚本后流式打印输出。"""
    client = ssh_connect(args)
    try:
        # 先做快速前置检查，把端口缺失 / pyserial 缺失等错误明确报出来。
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
                fail("pyserial not installed on MaixCAM: ssh in and "
                     "`pip install pyserial`")
            fail(f"serial precheck failed: {output.strip() or '(empty)'}")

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
        mode = "monitor (Ctrl+C to stop)" if args.duration == 0 \
            else f"{args.duration}s"
        print(f"[LOG] capturing {args.port} @ {args.baud} baud, {mode}...")
        status = stream_run(client, command, timeout=None)
        if status != 0 and status != 130:
            fail(f"remote capture exited with status {status}")
    finally:
        client.close()


def flash(args):
    project = Path(args.project).resolve()
    if args.build:
        run_build(project)

    firmware = resolve_firmware(project, args.environment, args.firmware)
    print(f"Firmware: {firmware} ({firmware.stat().st_size} bytes)")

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
            fail("ESP32-S3 identification failed; firmware was not uploaded")

        print(f"Uploading to MaixCAM: {args.remote_bin}")
        sftp = client.open_sftp()
        try:
            sftp.put(str(firmware), args.remote_bin)
        finally:
            sftp.close()

        status, output = remote_run(client, f"ls -lh {shlex.quote(args.remote_bin)}", timeout=15)
        print(output, end="" if output.endswith("\n") else "\n")
        if status != 0:
            fail("remote firmware file check failed")

        command = (
            f"python3 -m esptool --chip {shlex.quote(args.chip)} "
            f"--port {shlex.quote(args.port)} --baud {args.baud} "
            f"write-flash {shlex.quote(args.address)} {shlex.quote(args.remote_bin)} 2>&1"
        )
        print(f"Flashing {args.address} through {args.port}...")
        status, output = remote_run(client, command, timeout=240)
        print(output, end="" if output.endswith("\n") else "\n")
        if status != 0 or "Hash of data verified." not in output:
            fail("flash verification failed")
        print("FLASH OK: Hash of data verified; ESP was reset by esptool.")
    finally:
        client.close()


def make_parser():
    parser = argparse.ArgumentParser(description="Build/check/flash ESP32-S3 through MaixCAM USB Host")
    parser.add_argument("--host", default=DEFAULT_HOST, help=f"MaixCAM host (default: {DEFAULT_HOST})")
    parser.add_argument("--user", default=DEFAULT_USER, help=f"SSH user (default: {DEFAULT_USER})")
    parser.add_argument("--password", default=DEFAULT_PASS, help="SSH password")
    parser.add_argument("--port", default=DEFAULT_PORT, help=f"MaixCAM USB serial node (default: {DEFAULT_PORT})")
    parser.add_argument("--chip", default=DEFAULT_CHIP, help=f"ESP chip type (default: {DEFAULT_CHIP})")

    commands = parser.add_subparsers(dest="command", required=True)
    commands.add_parser("check", help="Only check MaixCAM, esptool, USB port, and ESP chip")

    log_parser = commands.add_parser("log", help="Capture ESP32 serial log (read-only)")
    log_parser.add_argument("--duration", type=float, default=8.0,
                            help="Capture seconds (0 = monitor until Ctrl+C; default: 8)")
    log_parser.add_argument("--baud", type=int, default=115200,
                            help=f"Serial baud rate (default: 115200)")

    flash_parser = commands.add_parser("flash", help="Optionally build, then upload and flash firmware")
    flash_parser.add_argument("--project", required=True, help="PlatformIO project directory")
    flash_parser.add_argument("--environment", default="esp32-s3-devkitc-1", help="PlatformIO environment name")
    flash_parser.add_argument("--firmware", help="Existing firmware.bin path; defaults to project build output")
    flash_parser.add_argument("--no-build", dest="build", action="store_false", help="Skip PlatformIO build")
    flash_parser.set_defaults(build=True)
    flash_parser.add_argument("--remote-bin", default=DEFAULT_REMOTE_BIN, help="Temporary firmware path on MaixCAM")
    flash_parser.add_argument("--address", default=DEFAULT_ADDRESS, help=f"Flash address (default: {DEFAULT_ADDRESS})")
    flash_parser.add_argument("--baud", type=int, default=DEFAULT_BAUD, help=f"Flash baud rate (default: {DEFAULT_BAUD})")
    return parser


def main():
    args = make_parser().parse_args()
    if args.command == "check":
        check(args)
    elif args.command == "log":
        log(args)
    else:
        flash(args)


if __name__ == "__main__":
    main()
