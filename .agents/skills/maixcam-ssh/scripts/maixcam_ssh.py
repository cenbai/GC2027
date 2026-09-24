#!/usr/bin/env python3
"""MaixCAM Pro SSH helper for gimbal control.

Usage:
  python maixcam_ssh.py cmd "print('hello')"
        Execute a Python one-liner on the MaixCAM.

  python maixcam_ssh.py push /path/to/main.py [--run]
        Upload a script to /tmp/maixpy_run/main.py.
        With --run, execute it immediately and print output.

  python maixcam_ssh.py run /remote/path.py
        Run an existing script on the MaixCAM.

  python maixcam_ssh.py shell
        Open an interactive paramiko shell (best-effort).

Environment variables (optional):
  MAIXCAM_HOST  – default 10.42.0.1 (USB RNDIS); 192.168.43.29 = Wi-Fi fallback
  MAIXCAM_USER  – default root
  MAIXCAM_PASS  – default root
"""

import sys
import os
import paramiko

HOST = os.environ.get("MAIXCAM_HOST", "10.42.0.1")  # USB RNDIS; "192.168.43.29" = Wi-Fi
USER = os.environ.get("MAIXCAM_USER", "root")
PASS = os.environ.get("MAIXCAM_PASS", "root")


def connect() -> paramiko.SSHClient:
    c = paramiko.SSHClient()
    c.set_missing_host_key_policy(paramiko.AutoAddPolicy())
    c.connect(HOST, port=22, username=USER, password=PASS, timeout=5)
    return c


def cmd(python_code: str, timeout: int = 15) -> str:
    """Execute Python code on the device and return stdout."""
    c = connect()
    try:
        _, stdout, stderr = c.exec_command(
            f"python -c {_shell_quote(python_code)} 2>&1", timeout=timeout
        )
        out = stdout.read().decode(errors="replace")
        err = stderr.read().decode(errors="replace")
        if err:
            out += "\n[STDERR]\n" + err
        return out
    finally:
        c.close()


def push(local_path: str, remote_path: str = "/tmp/maixpy_run/main.py") -> None:
    """Upload a file via SFTP."""
    c = connect()
    try:
        sftp = c.open_sftp()
        with open(local_path, "rb") as src:
            with sftp.file(remote_path, "wb") as dst:
                dst.write(src.read())
        sftp.close()
        print(f"Pushed {local_path} -> {HOST}:{remote_path}")
    finally:
        c.close()


def run_remote(remote_path: str, timeout: int = 20) -> str:
    """Run a script on the device and return stdout."""
    c = connect()
    try:
        _, stdout, stderr = c.exec_command(
            f"python {remote_path} 2>&1", timeout=timeout
        )
        out = stdout.read().decode(errors="replace")
        err = stderr.read().decode(errors="replace")
        if err:
            out += "\n[STDERR]\n" + err
        return out
    finally:
        c.close()


def shell():
    """Interactive-ish shell (each line sent as a command)."""
    import readline  # noqa: F401 – enables line editing
    print(f"MaixCAM shell @ {HOST}  (type 'exit' or Ctrl+D to quit)")
    c = connect()
    try:
        while True:
            try:
                line = input("maix$ ")
            except EOFError:
                break
            if line.strip() in ("exit", "quit"):
                break
            _, stdout, stderr = c.exec_command(line + " 2>&1", timeout=30)
            out = stdout.read().decode(errors="replace")
            err = stderr.read().decode(errors="replace")
            if out:
                sys.stdout.write(out)
            if err:
                sys.stderr.write(err)
    finally:
        c.close()


def _shell_quote(code: str) -> str:
    """Single-quote escape for shell."""
    return "'" + code.replace("\\", "\\\\").replace("'", "'\\''") + "'"


# ── CLI ────────────────────────────────────────────────────────
if __name__ == "__main__":
    import argparse

    p = argparse.ArgumentParser(description="MaixCAM Pro SSH helper")
    sub = p.add_subparsers(dest="action", required=True)

    cmd_p = sub.add_parser("cmd", help="Execute a Python one-liner")
    cmd_p.add_argument("code", help="Python code to run")

    push_p = sub.add_parser("push", help="Upload a file")
    push_p.add_argument("local", help="Local file path")
    push_p.add_argument("--run", action="store_true", help="Run after upload")
    push_p.add_argument("--remote", default="/tmp/maixpy_run/main.py", help="Remote path")

    run_p = sub.add_parser("run", help="Run a script on the device")
    run_p.add_argument("remote", help="Remote script path")

    sub.add_parser("shell", help="Open an interactive shell")

    args = p.parse_args()

    if args.action == "cmd":
        print(cmd(args.code))
    elif args.action == "push":
        push(args.local, args.remote)
        if args.run:
            print(run_remote(args.remote))
    elif args.action == "run":
        print(run_remote(args.remote))
    elif args.action == "shell":
        shell()
