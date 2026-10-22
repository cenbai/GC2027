#!/usr/bin/env python3
"""MaixCAM Pro SSH helper + LAN 设备发现（mDNS，与 MaixVision 同一机制）。

Usage:
  python maixcam_ssh.py discover [--role chassis|arm] [--json] [--check] [--wait 3]
        列出局域网内所有 MaixCAM（设备名 / IP / 角色），或只输出某个角色的地址。
        这就是 MaixVision 找设备用的那套：查 _ssh._tcp.local 的 PTR，再查 A 记录。

  python maixcam_ssh.py cmd "print('hello')"
        在设备上执行一段 Python。

  python maixcam_ssh.py push /path/to/main.py [--run]
        上传脚本到 /tmp/maixpy_run/main.py；--run 立即执行并打印输出。

  python maixcam_ssh.py run /remote/path.py
        运行设备上已有脚本。

  python maixcam_ssh.py shell
        交互式 shell（逐行下发命令）。

目标设备解析顺序（所有子命令通用）：
  --host > MAIXCAM_HOST 环境变量 > --role/MAIXCAM_ROLE 的 mDNS 自动发现 >
  设备名 maixcam-714d.local（系统自带 mDNS 解析）
  都不通时手动指定：--host 10.42.0.1（USB RNDIS 直连）

Environment variables (optional):
  MAIXCAM_HOST  – 设备名或 IP；给了就不再自动发现
  MAIXCAM_ROLE  – chassis | arm；按角色 mDNS 自动发现当前 IP（IP 漂了也不用改）
  MAIXCAM_NAME  – 无角色时的默认设备名（默认 maixcam-714d）
  MAIXCAM_USER  – default root
  MAIXCAM_PASS  – default root
"""

import json
import os
import socket
import struct
import subprocess
import sys
import time

try:                                  # 发现功能不依赖 SSH，没装 paramiko 也能用
    import paramiko
except ImportError:                   # pragma: no cover
    paramiko = None

# ─────────────────────────── 设备角色 ───────────────────────────
# 设备名 = 设备上 hostname 的输出（MaixCAM 出厂为 maixcam-xxxx）。
# 名字在设备上固定不变，只有 IP 会随 DHCP 漂移，所以按名字认设备。
CHASSIS_NAME = os.environ.get("MAIXCAM_CHASSIS_HOST", "maixcam-714d")   # 底盘相机（跑 chassis_bridge）
ARM_NAME = os.environ.get("MAIXCAM_ARM_HOST", "maixcam-a248")           # 臂端相机（跑 ring-detect）
DEFAULT_NAME = os.environ.get("MAIXCAM_NAME", CHASSIS_NAME)
ROLES = {"chassis": CHASSIS_NAME, "arm": ARM_NAME}

MDNS_GROUP = "224.0.0.251"
MDNS_PORT = 5353
SERVICE = "_ssh._tcp.local"      # MaixCAM 的 avahi 广播的服务类型（MaixVision 用的同一个）
NAME_PREFIX = "maixcam"          # avahi 主机名前缀（MaixVision 也按这个过滤）
SSH_PORT = 22
BRIDGE_PORT = 8080               # 只有底盘桥 app 监听，用来判定角色


# ─────────────────────────── mDNS 收发 ───────────────────────────

def _encode_name(name):
    """域名 -> DNS 线上格式（length-prefixed labels + 结尾 0）。"""
    out = b""
    for part in name.split("."):
        if part:
            out += bytes([len(part)]) + part.encode("utf-8")
    return out + b"\x00"


def _query_packet(qname, qtype=12):
    """构造一条标准查询（PTR=12）。id=0，flags=0，1 个 question。"""
    header = struct.pack(">HHHHHH", 0, 0, 1, 0, 0, 0)
    return header + _encode_name(qname) + struct.pack(">HH", qtype, 1)


def _read_name(buf, off):
    """读一个域名，处理 DNS 压缩指针。返回 (name, 下一个 offset)。"""
    labels, jumped, ret = [], False, off
    for _ in range(128):
        length = buf[off]
        if length == 0:
            off += 1
            if not jumped:
                ret = off
            break
        if length & 0xC0 == 0xC0:                      # 压缩指针
            ptr = ((length & 0x3F) << 8) | buf[off + 1]
            if not jumped:
                ret = off + 2
            jumped = True
            off = ptr
            continue
        labels.append(buf[off + 1:off + 1 + length].decode("utf-8", "replace"))
        off += 1 + length
        if not jumped:
            ret = off
    return ".".join(labels), ret


def _parse_response(buf):
    """解析响应包，返回 [(name, type, data)]。data: PTR=名字, A=IPv4, SRV=(port, target)。"""
    if len(buf) < 12:
        return []
    qd, an, ns, ar = struct.unpack(">HHHH", buf[4:12])
    off = 12
    for _ in range(qd):
        _, off = _read_name(buf, off)
        off += 4
    records = []
    for _ in range(an + ns + ar):
        try:
            name, off = _read_name(buf, off)
            rtype, _rclass, _ttl, rdlen = struct.unpack(">HHIH", buf[off:off + 10])
            off += 10
            if off + rdlen > len(buf):
                break
            data = None
            if rtype == 12:                            # PTR
                data, _ = _read_name(buf, off)
            elif rtype == 1:                           # A
                data = socket.inet_ntoa(buf[off:off + 4])
            elif rtype == 33:                          # SRV
                port = struct.unpack(">H", buf[off + 4:off + 6])[0]
                target, _ = _read_name(buf, off + 6)
                data = (port, target)
            records.append((name, rtype, data))
            off += rdlen
        except (IndexError, struct.error):
            break
    return records


def _local_ipv4s():
    """枚举本机 IPv4 地址。

    不能用 socket.gethostbyname_ex(gethostname())：多网卡机器上它可能只返回一部分
    地址（本机实测就漏掉了 Wi-Fi 网段），会漏掉设备所在网段。
    """
    ips = []
    try:
        import psutil                                  # 有 psutil 就用，最准
        for addrs in psutil.net_if_addrs().values():
            for addr in addrs:
                if addr.family == socket.AF_INET and not addr.address.startswith("127."):
                    ips.append(addr.address)
        return sorted(set(ips))
    except ImportError:
        pass
    for probe_ip in ("8.8.8.8", "114.114.114.114"):    # 退化：默认路由出口
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            sock.connect((probe_ip, 80))
            ips.append(sock.getsockname()[0])
            break
        except OSError:
            continue
        finally:
            sock.close()
    return sorted(set(ip for ip in ips if not ip.startswith("127.")))


def _records_to_devices(records, from_ip):
    """把一条响应的记录整理成 {设备名: ip}。"""
    out = {}
    a_records = {}
    for name, rtype, data in records:
        if rtype == 1 and isinstance(data, str):
            a_records[name] = data
    for _name, rtype, data in records:
        if rtype != 12 or not isinstance(data, str):
            continue
        if not data.startswith(NAME_PREFIX):
            continue                                   # 非 MaixCAM（打印机/树莓派等）
        instance = data.split(".")[0]                  # maixcam-xxxx
        out[instance] = a_records.get(instance + ".local") or from_ip
    return out


def discover(wait=3.0, query_every=1.0, verbose=False):
    """发 mDNS 查询并收响应，返回 {设备名: ipv4}。

    两个实测要点（2026-10-23，本机两网卡 + 两台相机）：
    1) **必须绑临时端口（bind 0），不能绑 5353**：绑 5353 后查询包发得出去，
       但一个响应都收不到（设备把回复单播回查询源端口，本机 5353 上收不到）。
    2) **必须对每块网卡单独发（IP_MULTICAST_IF）**：只从非相机网段的网卡发
       （实测 172.20.165.x）收到 0 个响应；相机网段（192.168.100.x）才收得到。
       因此逐网卡发是稳的，也是唯一能覆盖多网段的做法。
    """
    found = {}
    socks = {}                                         # ip -> socket
    skipped = set()                                    # 已提示过的坏网卡（避免每轮刷屏）
    packet = _query_packet(SERVICE)
    deadline = time.time() + wait
    next_query = 0.0
    while time.time() < deadline:
        if time.time() >= next_query:
            for ip in _local_ipv4s():                  # 每轮重扫：新插的 USB/RNDIS 网卡也跟上
                sock = socks.get(ip)
                if sock is None:
                    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM, socket.IPPROTO_UDP)
                    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
                    try:
                        sock.bind(("", 0))
                        sock.setsockopt(socket.IPPROTO_IP, socket.IP_MULTICAST_IF,
                                        socket.inet_aton(ip))
                        sock.setsockopt(socket.IPPROTO_IP, socket.IP_MULTICAST_TTL, 255)
                    except OSError as exc:
                        if verbose and ip not in skipped:
                            skipped.add(ip)
                            print("[发现] 网卡 %s 跳过：%s" % (ip, exc), file=sys.stderr)
                        sock.close()
                        continue
                    sock.settimeout(0.3)
                    socks[ip] = sock
                try:
                    sock.sendto(packet, (MDNS_GROUP, MDNS_PORT))
                except OSError as exc:
                    if verbose:                        # 网卡临时不可用不致命，下轮再试
                        print("[发现] 网卡 %s 发送失败：%s" % (ip, exc), file=sys.stderr)
            next_query = time.time() + query_every
        for sock in list(socks.values()):
            try:
                data, addr = sock.recvfrom(9000)
            except (socket.timeout, OSError):
                continue
            found.update(_records_to_devices(_parse_response(data), addr[0]))
    for sock in socks.values():
        sock.close()
    return found


def probe(ip, port, timeout=1.0):
    sock = socket.socket()
    sock.settimeout(timeout)
    try:
        return sock.connect_ex((ip, port)) == 0
    finally:
        sock.close()


def role_of(name, ip):
    """按设备名判角色；名字对不上时退化为端口探测（只有底盘桥有 :8080）。"""
    for role, expect in ROLES.items():
        if name == expect:
            return role
    if probe(ip, BRIDGE_PORT, 0.6):
        return "chassis"
    return "arm" if probe(ip, SSH_PORT, 0.6) else "unknown"


def resolve_role(role, wait=3.0, prefer_name=False):
    """按角色拿地址：优先设备名匹配，名字不符按端口特征兜底。找不到返回 None。"""
    want = ROLES.get(role)
    if not want:
        raise ValueError("unknown role: %r (expect %s)" % (role, sorted(ROLES)))
    devices = discover(wait=wait)
    if want in devices:
        return (want + ".local") if prefer_name else devices[want]
    for name, ip in devices.items():
        if role_of(name, ip) == role:
            return (name + ".local") if prefer_name else ip
    return None


def resolve_host(explicit=None, role=None, wait=3.0):
    """目标设备解析：explicit > MAIXCAM_HOST > 角色发现 > 默认设备名 > USB RNDIS。"""
    if explicit:
        return explicit
    env = os.environ.get("MAIXCAM_HOST")
    if env:
        return env
    role = role or os.environ.get("MAIXCAM_ROLE")
    if role:
        found = resolve_role(role, wait=wait)
        if found:
            return found
    return DEFAULT_NAME + ".local"


# ─────────────────────────── SSH ───────────────────────────

HOST = resolve_host()               # __main__ 里按命令行参数覆盖
USER = os.environ.get("MAIXCAM_USER", "root")
PASS = os.environ.get("MAIXCAM_PASS", "root")


def connect() -> "paramiko.SSHClient":
    if paramiko is None:
        raise SystemExit("缺少 paramiko：pip install paramiko（只有 SSH 类操作需要）")
    c = paramiko.SSHClient()
    c.set_missing_host_key_policy(paramiko.AutoAddPolicy())
    try:
        c.connect(HOST, port=22, username=USER, password=PASS, timeout=5)
    except Exception as exc:
        c.close()
        raise SystemExit(
            "连接 %s 失败：%s\n提示：先跑 discover 确认设备在线；"
            "地址可用 --host / MAIXCAM_HOST / --role 指定。" % (HOST, exc))
    return c


def _fix_msys_path(path):
    """还原 Git Bash / MSYS 对"以 / 开头的参数"的路径改写。

    这些参数是**设备上**的路径，但 Git Bash 会把它们当本机 POSIX 路径翻译：
    /tmp/x.py -> %TEMP%\\x.py，/maixapp/y.py -> <MSYS 根>\\maixapp\\y.py。
    用 cygpath -u 反向翻译（它认得 /tmp 这类挂载点）；没有 cygpath 就按挂载根
    和 %TEMP% 手算。只在 Windows + MSYS、且参数确实被改写时动手，其余原样返回。
    """
    if os.name != "nt" or path.startswith("/") or not os.environ.get("MSYSTEM"):
        return path
    try:
        out = subprocess.run(["cygpath", "-u", path], capture_output=True,
                             text=True, timeout=5)
        fixed = out.stdout.strip()
        if out.returncode == 0 and fixed.startswith("/"):
            return fixed
    except (OSError, subprocess.SubprocessError):
        pass
    norm = os.path.normcase(os.path.abspath(path))
    for root in (os.environ.get("TEMP"), os.environ.get("TMP")):
        if not root:
            continue
        root = os.path.normcase(os.path.abspath(root))
        if norm.startswith(root + os.sep):
            return "/tmp/" + norm[len(root) + 1:].replace(os.sep, "/")
    return path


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
        remote_dir = os.path.dirname(remote_path)
        if remote_dir:
            c.exec_command("mkdir -p %s" % remote_dir, timeout=5)[1].channel.recv_exit_status()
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


# ─────────────────────────── CLI ───────────────────────────

def _print_devices(args) -> int:
    devices = discover(wait=args.wait, verbose=args.verbose)
    rows = []
    for name, ip in sorted(devices.items()):
        row = {"name": name, "ip": ip, "local": name + ".local",
               "role": role_of(name, ip) if (args.check or args.role) else None}
        if args.check:
            row["ssh"] = probe(ip, SSH_PORT)
            row["bridge"] = probe(ip, BRIDGE_PORT)
        rows.append(row)

    if args.role:                                      # 只输出一个地址，给脚本用
        want = ROLES[args.role]
        hit = [r for r in rows if r["name"] == want]
        if not hit:                                    # 名字不符（刷过机/改过名）按角色兜底
            hit = [r for r in rows if r["role"] == args.role]
        if not hit:
            print("未发现 %s（期望设备名 %s）；当前可见：%s"
                  % (args.role, want, ", ".join(r["name"] for r in rows) or "无"),
                  file=sys.stderr)
            return 1
        print(hit[0]["local"] if args.name else hit[0]["ip"])
        return 0

    if args.json:
        print(json.dumps(rows, indent=2, ensure_ascii=False))
        return 0 if rows else 1

    if not rows:
        print("未发现 MaixCAM（%.0f 秒内无 mDNS 响应）。检查：设备是否上电、是否在同一网段、"
              "5353/UDP 是否被防火墙拦；可先 --wait 8 重试。" % args.wait, file=sys.stderr)
        return 1
    print("%-16s %-15s %-8s %s" % ("设备名", "IPv4", "角色", ".local（推荐）"))
    for row in rows:
        extra = ("  ssh=%s bridge=%s" % (row["ssh"], row["bridge"])) if args.check else ""
        print("%-16s %-15s %-8s %s%s"
              % (row["name"], row["ip"], row["role"] or "-", row["local"], extra))
    return 0


if __name__ == "__main__":
    import argparse

    p = argparse.ArgumentParser(description="MaixCAM Pro SSH helper + mDNS 设备发现")
    p.add_argument("--host", help="目标设备名/IP（默认自动解析）")
    p.add_argument("--role", choices=sorted(ROLES), help="按角色 mDNS 自动发现目标")
    sub = p.add_subparsers(dest="action", required=True)

    disc_p = sub.add_parser("discover", help="列出局域网内的 MaixCAM（mDNS）")
    # default=SUPPRESS：不写 --role 时沿用全局 --role，而不是覆盖成 None
    disc_p.add_argument("--role", choices=sorted(ROLES), default=argparse.SUPPRESS,
                        help="只输出某个角色的地址（也可写在全局 --role）")
    disc_p.add_argument("--json", action="store_true", help="输出 JSON")
    disc_p.add_argument("--name", action="store_true", help="输出 maixcam-xxxx.local")
    disc_p.add_argument("--check", action="store_true", help="额外探测 SSH:22 / 桥:8080")
    disc_p.add_argument("--wait", type=float, default=3.0, help="监听时长，秒（默认 3）")
    disc_p.add_argument("-v", "--verbose", action="store_true")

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

    # Git Bash / MSYS 会把 "/tmp/x.py" 这类参数改写成 Windows 本地路径
    # （/tmp -> C:/Users/.../AppData/Local/Temp），远程路径就错了。这里还原回去。
    for attr in ("remote",):
        if getattr(args, attr, None):
            setattr(args, attr, _fix_msys_path(getattr(args, attr)))

    if args.action == "discover":
        sys.exit(_print_devices(args))

    HOST = resolve_host(getattr(args, "host", None),
                        getattr(args, "role", None))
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
