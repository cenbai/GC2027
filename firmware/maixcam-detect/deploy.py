"""
deploy.py - 部署/运行/停止圆环检测 app 到臂端 MaixCAM

app 通过 launcher_daemon 的 auto_start.txt 机制启动，launcher 会在
fork 前释放 camera/display 资源，使 app 获得完整权限。

本 app 在设备端跑 V4 两级检测（YOLO ring/ball/num + 分类器读环号），检测结果画框后上屏，
并按需经 UART0 向 ESP32 上行 VISION_RESULT（协议 docs/机械臂模块设计.md §7）。
抓帧模式由 ESP32 的 0x05 CMD_CAPTURE_MODE 控制，默认 STANDBY（公理 A5）。

模型随仓库入库在 models/ 下；重新训练后按 models/README.md 覆盖即可。
缺文件时本脚本会拒绝推送（推一半会让 app 在加载时炸）。

用法:
  python deploy.py                           # 增量推送
  python deploy.py --full                    # 全量推送 + 桌面注册
  python deploy.py --run                     # 推送 + launcher 启动 + 实时日志
  python deploy.py --full --run              # 全量推送 + 启动
  python deploy.py app/params.py             # 推送指定文件
  python deploy.py --keep                    # 推送 + 启动 + 保持运行
  python deploy.py --host 192.168.100.103    # 指定目标 IP（一般不用给，默认自动发现）
  python deploy.py --stop                    # 停止 app + 清除 auto_start
  python deploy.py --stop --run              # 停止 -> 推送 -> 启动

目标 IP 不写死，解析顺序：--host > 环境变量 MAIXCAM_IP >
mDNS 自动发现臂端相机（maixcam-ssh 技能 discover --role arm，与 MaixVision 同机制）>
设备名 maixcam-a248.local（系统 mDNS）> 历史候选地址。
"""
import os
import socket
import subprocess
import sys
import time

import paramiko

ROOT = os.path.dirname(os.path.abspath(__file__))

# 设备名（avahi 主机名，出厂 maixcam-xxxx，设备上固定；IP 会随 DHCP 漂）
ARM_NAME = os.environ.get('MAIXCAM_ARM_HOST', 'maixcam-a248')
# 历史地址兜底（mDNS 全不可用时的最后退路）
HOST_CANDIDATES = (ARM_NAME + '.local', '10.42.0.1',
                   '192.168.43.5', '192.168.43.35')
# 发现逻辑在技能脚本里（与 MaixVision 同机制，纯标准库）：maixcam-ssh 的 discover 子命令
DISCOVER = os.path.join(ROOT, '..', '..', '.agents', 'skills', 'maixcam-ssh',
                        'scripts', 'maixcam_ssh.py')
HOST = ARM_NAME + '.local'      # 臂端 MaixCAM（环检测板）；main() 里再按需解析成 IP
USER = 'root'
PWD = 'root'
APP_ID = 'ring-detect'
REMOTE = '/maixapp/apps/' + APP_ID
AUTO_START = '/maixapp/auto_start.txt'
LAUNCHER_DAEMON = '/maixapp/apps/launcher/launcher_daemon'
RUN_LOG = '/maixapp/tmp/last_run.log'
# 进程监督（tools/ring_detect_watchdog.sh）的暂停开关：本脚本停 app 时按下、
# 启动 app 时松开，避免监督者把维护操作当成"app 挂了"而立刻拉回来。
WATCHDOG_PAUSE = '/maixapp/tmp/watchdog.pause'

# 本 app 的文件清单：入口 + app 包 + fw 框架 + 模型。
PRODUCTION_FILES = frozenset({
    'app.yaml',
    'icon.png',
    'main.py',
    'app/__init__.py',
    'app/__main__.py',
    'app/params.py',
    'app/illumination.py',
    'app/vision_trace.py',
    'app/run.py',
    'app/detect_stream.py',
    'app/arm_uart.py',
    'app/smoother.py',
    'app/ring_detector_v4.py',
    # V5-3 融合检测器与运行时定色（已上板验证，未接进 detect_stream）。
    # 列进清单是为了「换模型」变成只改 detect_stream 的 import 与构造一处，
    # 不必再动部署脚本；不列会让换模型那天设备缺文件、app 在 import 时炸。
    'app/ring_detector_v5.py',
    'app/material_color.py',
    'fw/__init__.py',
    'fw/channel.py',
    'fw/component.py',
    'fw/runtime.py',
    'models/v4-2.mud',
    'models/v4-2_int8.cvimodel',
    'models/v4-2-cls-ls.mud',
    'models/v4-2-cls-ls_int8.cvimodel',
    'models/v5-3.mud',
    'models/v5-3_int8.cvimodel',
})

MODEL_FILES = frozenset(f for f in PRODUCTION_FILES if f.startswith('models/'))


def collect_files(root):
    """返回确定的推送清单。清单里每个文件都必须存在：缺文件说明清单和
    代码已经漂移，推一半会让 app 在 import/加载时炸，所以直接报错而不是跳过。"""
    missing = sorted(rel for rel in PRODUCTION_FILES
                     if not os.path.isfile(os.path.join(root, rel.replace('/', os.sep))))
    if missing:
        msg = ['推送清单缺文件: ' + ', '.join(missing)]
        if any(m in MODEL_FILES for m in missing):
            msg.append('模型缺失：按 firmware/maixcam-detect/models/README.md '
                       '重新生成，或从仓库恢复这几个文件')
        raise SystemExit('\n'.join(msg))
    return sorted(PRODUCTION_FILES)


def _exec(ssh, cmd, timeout=5):
    """短命令执行 + 可靠读取（带超时保护）。"""
    try:
        _, so, _ = ssh.exec_command(cmd, timeout=timeout)
        so.channel.settimeout(timeout)
        return so.read().decode(errors='replace')
    except Exception:
        return ''


def _app_pid_command():
    """只匹配从本 app 目录启动的进程，不误伤其它 main.py。"""
    return (
        "self=$$; for p in /proc/[0-9]*; do "
        "pid=$(basename \"$p\"); [ \"$pid\" = \"$self\" ] && continue; "
        "cmd=$(tr '\\000' ' ' < \"$p/cmdline\" 2>/dev/null) || continue; "
        "cwd=$(readlink \"$p/cwd\" 2>/dev/null); "
        "case \"$cmd $cwd\" in *'%s'*) printf '%%s\\n' \"$pid\";; esac; "
        "done" % REMOTE)


def _app_pids(ssh):
    return _exec(ssh, _app_pid_command(), timeout=3).split()


def remote_preflight(ssh):
    """推送前校验运行依赖，避免把旧实例停掉之后才发现跑不起来。"""
    errors = []
    if 'MAIX_OK' not in _exec(
            ssh, "python -c 'import maix' >/dev/null 2>&1 && echo MAIX_OK",
            timeout=10):
        errors.append('设备上 python 无法 import maix（MaixPy 缺失？）')
    if errors:
        print('[预检] 失败，未停止现有 app：')
        for e in errors:
            print('  -', e)
        return False
    print('[预检] maix 模块就绪')
    return True


def get_remote_subdir(rel):
    d = os.path.dirname(rel)
    if not d:
        return REMOTE
    return '/'.join([REMOTE.rstrip('/'), d.replace('\\', '/')])


def push_files(sftp, files):
    for rel in files:
        local = os.path.join(ROOT, rel.replace('/', os.sep))
        remote = '/'.join([REMOTE.rstrip('/'), rel.replace('\\', '/')])
        sftp.put(local, remote)
        print('  [推] %s (%d B)' % (rel, os.path.getsize(local)))


def mdns_discover(role):
    """调 maixcam-ssh 技能的 discover 子命令，拿角色对应的当前 IP（纯标准库 mDNS）。

    与 MaixVision 的发现机制相同（_ssh._tcp.local PTR + A）。拿不到返回 None。
    """
    path = os.path.abspath(DISCOVER)
    if not os.path.isfile(path):
        return None
    try:
        out = subprocess.run([sys.executable, path, 'discover', '--role', role,
                              '--wait', '3'],
                             capture_output=True, text=True, timeout=20)
    except (OSError, subprocess.TimeoutExpired):
        return None
    ip = (out.stdout or '').strip().splitlines()[-1] if out.stdout.strip() else ''
    if out.returncode == 0 and ip:
        print('[发现] mDNS 命中 %s 相机 %s' % (role, ip))
        return ip
    return None


def resolve_host(explicit=None):
    """--host > MAIXCAM_IP > mDNS 自动发现 > 设备名/候选地址探测（SSH 22 端口）。"""
    if explicit:
        return explicit
    env = os.environ.get('MAIXCAM_IP')
    if env:
        return env
    found = mdns_discover('arm')
    if found:
        return found
    for host in HOST_CANDIDATES:
        s = socket.socket()
        s.settimeout(1.0)
        try:
            s.connect((host, 22))
            print('[探测] 命中 %s' % host)
            return host
        except Exception:
            continue
        finally:
            s.close()
    print('错误：mDNS 没发现、候选地址也连不上（%s）；用 --host 指定或设 MAIXCAM_IP'
          % ', '.join(HOST_CANDIDATES))
    sys.exit(1)


def connect():
    c = paramiko.SSHClient()
    c.set_missing_host_key_policy(paramiko.AutoAddPolicy())
    print('[SSH] 连接 %s …' % HOST, end=' ', flush=True)
    try:
        c.connect(HOST, username=USER, password=PWD, timeout=8,
                  banner_timeout=12, auth_timeout=8,
                  allow_agent=False, look_for_keys=False)
    except Exception as e:
        print('\n错误：无法连接 %s — %s' % (HOST, e))
        sys.exit(1)
    print('OK')
    return c


def stop_app(ssh):
    """停止 app + 清 auto_start + 恢复桌面。"""
    _exec(ssh, 'touch %s' % WATCHDOG_PAUSE, timeout=3)   # 先暂停监督者
    _exec(ssh, 'rm -f %s' % AUTO_START, timeout=3)
    pids = _app_pids(ssh)
    if pids:
        for pid in pids:
            ssh.exec_command('kill %s 2>/dev/null' % pid, timeout=3)
        # 等 app 走完 SIGTERM -> teardown（释放相机/display）。
        # 等不够久会导致下个进程 camera 初始化失败。
        for _ in range(15):
            time.sleep(0.2)
            if not _app_pids(ssh):
                break
        remaining = _app_pids(ssh)
        if remaining:
            print('[停止] 失败：SIGTERM 后进程仍存活 (PID %s)' % ','.join(remaining))
            print('[停止] 不发 SIGKILL；请检查日志或给设备断电重启')
            return False
        print('[停止] 已优雅停止')
    else:
        print('[停止] 无本 app 进程在运行')
    _exec(ssh, 'killall launcher_daemon 2>/dev/null; %s > /dev/null 2>&1 &'
          % LAUNCHER_DAEMON, timeout=3)
    time.sleep(1)
    _exec(ssh, 'rm -f %s' % AUTO_START, timeout=3)
    return True


def _tail_log(ssh, lines=20):
    return _exec(ssh, 'tail -%d %s 2>/dev/null' % (lines, RUN_LOG), timeout=5).strip()


def _read_log(ssh):
    """读完整日志。就绪判据不能只看 tail：模型加载那行会被后续检测日志挤出窗口。"""
    return _exec(ssh, 'cat %s 2>/dev/null' % RUN_LOG, timeout=8)


def run_app(ssh):
    """通过 launcher_daemon + auto_start.txt 启动 app，输出重定向到 last_run.log。

    本 app 没有可探的监听端口，就绪判据取进程存活 + 日志里出现模型加载结果。

    启动前先清空日志：launcher 是追加写的，不清空则上一轮的日志会让判据命中
    早已改掉的旧标记，报出假的"已就绪"（实机踩过）。
    """
    _exec(ssh, ': > %s' % RUN_LOG, timeout=3)
    _exec(ssh, 'rm -f %s' % WATCHDOG_PAUSE, timeout=3)   # 松开监督者
    _exec(ssh, 'echo %s > %s' % (APP_ID, AUTO_START), timeout=3)
    _exec(ssh, 'killall launcher_daemon 2>/dev/null', timeout=3)
    time.sleep(0.5)
    _exec(ssh, '%s > /dev/null 2>&1 &' % LAUNCHER_DAEMON, timeout=3)

    deadline = time.monotonic() + 25.0
    pids = []
    log = ''
    while time.monotonic() < deadline:
        pids = _app_pids(ssh)
        log = _read_log(ssh)
        if pids and 'V4 模型加载完成' in log:
            print('[运行] app 已就绪 (PID %s)' % pids[0])
            if '退化为纯预览' in log:
                print('[运行] 注意：模型加载失败，当前是纯预览模式')
            print('[运行] 画面应出现在 MaixCAM 屏幕')
            return True
        if not pids and 'Traceback' in log:
            break
        time.sleep(0.5)

    print('[运行] 启动失败：PID=%s' % (','.join(pids) if pids else '<none>'))
    tail = _tail_log(ssh, 25)
    if tail:
        print('[运行] 最近日志：')
        for line in tail.split('\n')[-12:]:
            print('  |', line)
    else:
        print('[运行] 日志为空')
    return False


def follow_log(ssh):
    """前台尾随 app 日志，实时输出，Ctrl+C 停止。"""
    transport = ssh.get_transport()
    chan = transport.open_session(timeout=10)
    chan.exec_command('tail -f %s 2>&1' % RUN_LOG)
    print()
    print('=' * 50)
    print('[日志] 实时输出 (Ctrl+C 停止)')
    print('=' * 50)
    try:
        while not chan.exit_status_ready():
            if chan.recv_ready():
                data = chan.recv(4096)
                if data:
                    sys.stdout.buffer.write(data)
                    sys.stdout.buffer.flush()
            time.sleep(0.05)
        while chan.recv_ready():
            data = chan.recv(4096)
            if data:
                sys.stdout.buffer.write(data)
                sys.stdout.buffer.flush()
    except KeyboardInterrupt:
        print('\n[停止] 用户中断')
    except (socket.timeout, EOFError, OSError):
        pass
    finally:
        chan.close()


def main():
    global HOST

    args, flags = [], set()
    it = iter(sys.argv[1:])
    for a in it:
        if a == '--host':
            try:
                HOST = next(it)
            except StopIteration:
                print('错误：--host 缺少 IP 参数')
                sys.exit(1)
        elif a.startswith('--'):
            flags.add(a)
        else:
            args.append(a)

    do_full = '--full' in flags
    do_run = '--run' in flags
    do_stop = '--stop' in flags
    do_keep = '--keep' in flags
    known = {'--full', '--run', '--stop', '--keep', '--nostop'}
    unknown = sorted(flags - known)
    if unknown:
        print('错误：未知参数 ' + ', '.join(unknown))
        sys.exit(2)

    HOST = resolve_host(HOST if '--host' in sys.argv else None)

    stop_only = do_stop and not (do_run or do_full or do_keep or args)
    push_list = None
    if not stop_only:
        push_list = ([a.replace('\\', '/') for a in args]
                     if args else collect_files(ROOT))

    if do_stop:
        c = connect()
        try:
            if not stop_only and not remote_preflight(c):
                sys.exit(1)
            stopped = stop_app(c)
        finally:
            c.close()
        if not stopped:
            sys.exit(1)
        if stop_only:
            print('[完成]')
            return

    run_ok = True
    if not stop_only:
        c = connect()
        try:
            if not remote_preflight(c):
                sys.exit(1)
            if do_stop:
                pass
            elif '--nostop' in flags:
                print('[nostop] 跳过停止旧实例（假设设备刚重启无旧进程）')
            else:
                if not stop_app(c):
                    sys.exit(1)

            if do_full:
                print('[清空] %s' % REMOTE)
                _exec(c, 'rm -rf %s' % REMOTE, timeout=10)

            need_mkdir = {get_remote_subdir(rel) for rel in push_list}
            if need_mkdir:
                dirs = ' '.join('"%s"' % d for d in sorted(need_mkdir))
                _exec(c, 'mkdir -p %s' % dirs, timeout=10)

            sftp = c.open_sftp()
            try:
                push_files(sftp, push_list)
            finally:
                sftp.close()

            if do_full or ('app.yaml' in push_list):
                print('[注册] 触发桌面扫描 …')
                _exec(c, 'python /maixapp/apps/gen_app_info.py 2>/dev/null',
                      timeout=10)

            if do_run or do_keep:
                run_ok = run_app(c)
        finally:
            c.close()

    if not run_ok:
        sys.exit(1)

    if do_keep:
        print('[keep] app 已保持运行，看板子屏幕即可')
        print('[keep] 停止用: python deploy.py --stop')
        print('[完成]')
        return

    if do_run:
        log_conn = connect()
        try:
            follow_log(log_conn)
        finally:
            log_conn.close()

    print('[完成]')


if __name__ == '__main__':
    main()
