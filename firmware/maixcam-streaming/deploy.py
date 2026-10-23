"""
deploy.py - 部署/运行/停止 streaming app 到图传 MaixCAM

app 通过 launcher_daemon 的 auto_start.txt 机制启动，launcher 会在
fork 前释放 camera/display 资源，使 app 获得完整权限。
本 app 是 WebSocket+JPEG 纯推流图传（设备端不检测，检测在 PC 端）。

用法:
  python deploy.py                           # 增量推送
  python deploy.py --full                    # 全量推送 + 桌面注册
  python deploy.py --run                     # 推送 + launcher 启动 + 实时日志
  python deploy.py --full --run              # 全量推送 + 启动
  python deploy.py app/cam_ws_stream.py      # 推送指定文件
  python deploy.py app/cam_ws_stream.py --run # 推送指定文件 + 启动
  python deploy.py --keep                    # 推送 + 启动 + 保持运行
  python deploy.py --host <IP>               # 指定目标（默认按环境变量/设备名解析）
  python deploy.py --stop                    # 停止 app + 清除 auto_start + 恢复桌面
  python deploy.py --stop --run              # 停止 -> 推送 -> 启动

目标设备解析：--host > MAIXCAM_HOST / MAIXCAM_IP > 设备名 MAIXCAM_STREAM_HOST（默认
maixcam-stream.local）。图传是独立相机、没有底盘/臂端那样的固定角色，所以默认值只能
靠环境变量或 --host。查当前在线的相机：
  python ../../.agents/skills/maixcam-ssh/scripts/maixcam_ssh.py discover
"""
import os, sys, paramiko, time, socket

ROOT = os.path.dirname(os.path.abspath(__file__))
if ROOT not in sys.path:
    sys.path.insert(0, ROOT)
from app import params as app_params

# 图传是独立相机，没有固定角色名；优先环境变量/--host，默认退到设备名（系统 mDNS）
HOST = (os.environ.get('MAIXCAM_HOST')
        or os.environ.get('MAIXCAM_IP')
        or os.environ.get('MAIXCAM_STREAM_HOST', 'maixcam-stream') + '.local')
USER = 'root'
PWD  = 'root'
REMOTE = '/maixapp/apps/streaming'
AUTO_START = '/maixapp/auto_start.txt'
LAUNCHER_DAEMON = '/maixapp/apps/launcher/launcher_daemon'
TARGET_OS = 'linux'  # MaixCAM runs Linux; do not ship Windows build artifacts.
WS_PORT = int(app_params.WS_STREAM_PORT)

# 纯图传 app 文件清单：cam_ws_stream 组件 + fw 框架 + 入口，无检测/无 UART。
PRODUCTION_FILES = frozenset({
    'app.yaml',
    'icon.png',
    'main.py',
    'app/__init__.py',
    'app/__main__.py',
    'app/params.py',
    'app/run.py',
    'app/cam_ws_stream.py',
    'fw/__init__.py',
    'fw/channel.py',
    'fw/component.py',
    'fw/runtime.py',
})
TARGET_NATIVE_FILES = {}   # 图传 app 无 native .so


def collect_files(root, target_os=TARGET_OS):
    """Return the deterministic production manifest for the target OS.

    Every allow-listed file must exist: a missing entry means the manifest
    has drifted from the code and a partial push would break the app at
    import time, so fail loudly instead of silently skipping.  A caller
    that names a file on the command line intentionally bypasses this
    manifest.
    """
    allowed = PRODUCTION_FILES | TARGET_NATIVE_FILES.get(target_os, frozenset())
    missing = sorted(rel for rel in allowed
                     if not os.path.isfile(os.path.join(root, rel.replace('/', os.sep))))
    if missing:
        raise SystemExit(
            'deploy manifest drift, missing files: ' + ', '.join(missing))
    return sorted(allowed)


def _app_pid_command():
    """Return a target-shell command that finds only this app's processes."""
    # /proc/cmdline preserves the complete executable/argument path even when
    # `ps` truncates it.  The cwd fallback also identifies launchers that use
    # `cd streaming && python main.py`.  Both checks are app-path-specific.
    return (
        "self=$$; for p in /proc/[0-9]*; do "
        "pid=${p##*/}; [ \"$pid\" = \"$self\" ] && continue; "
        "cmd=$(tr '\\000' ' ' < \"$p/cmdline\" 2>/dev/null) || continue; "
        "cwd=$(readlink \"$p/cwd\" 2>/dev/null); "
        "case \"$cmd $cwd\" in *'%s'*) printf '%%s\\n' \"$pid\";; esac; "
        "done" % REMOTE)


def _app_pids(ssh):
    """Return PIDs for processes launched from the streaming app path."""
    return _exec(ssh, _app_pid_command(), timeout=3).split()


def _port_is_listening(ssh, port=WS_PORT):
    """Check LISTEN state through /proc without depending on ss/netstat."""
    port_hex = '%04X' % int(port)
    command = (
        "awk '$2 ~ /:%s$/ && $4 == \"0A\" { found=1 } "
        "END { if (found) print \"LISTENING\" }' "
        "/proc/net/tcp /proc/net/tcp6 2>/dev/null" % port_hex)
    return 'LISTENING' in {
        line.strip() for line in _exec(ssh, command, timeout=3).splitlines()
    }


def remote_preflight(ssh):
    """Validate runtime dependencies before stopping an existing app."""
    errors = []
    ws_marker = '__CODEX_WS_READY__'
    has_websockets = ws_marker in {
        line.strip() for line in _exec(
        ssh,
        "python -c 'import websockets' >/dev/null 2>&1 && echo %s" % ws_marker,
        timeout=8).splitlines()
    }
    if not has_websockets:
        errors.append('Python package websockets is unavailable')

    if errors:
        print('[预检] 失败，未停止现有 app：')
        for error in errors:
            print('  -', error)
        return False
    print('[预检] websockets 就绪')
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
        if not os.path.exists(local):
            print(f'  [跳过] {rel} (本地不存在)')
            continue
        sftp.put(local, remote)
        print(f'  [推] {rel}')


def _exec(ssh, cmd, timeout=5):
    """短命令执行 + 可靠读取（带超时保护）。"""
    try:
        _, so, _ = ssh.exec_command(cmd, timeout=timeout)
        so.channel.settimeout(timeout)
        return so.read().decode(errors='replace')
    except (socket.timeout, EOFError, OSError):
        return ''
    except Exception:
        return ''


def connect():
    """建立 SSH 连接。"""
    c = paramiko.SSHClient()
    c.set_missing_host_key_policy(paramiko.AutoAddPolicy())
    print(f'[SSH] 连接 {HOST} …', end=' ', flush=True)
    try:
        c.connect(
            HOST, username=USER, password=PWD, timeout=8,
            banner_timeout=12, auth_timeout=8,
            allow_agent=False, look_for_keys=False)
    except Exception as e:
        print(f'\n错误：无法连接 {HOST} — {e}')
        sys.exit(1)
    print('OK')
    return c


def stop_app(ssh):
    """停止 streaming 应用 + 清除 auto_start.txt + 恢复桌面。"""
    # 清除 auto_start.txt，防止下次 launcher 重启又启动 app
    _exec(ssh, 'rm -f %s' % AUTO_START, timeout=3)

    # Only kill processes launched from this app's remote directory.  Do not
    # match every Python main.py process: other MaixCAM apps use that name too.
    pids = _app_pids(ssh)
    if pids:
        for pid in pids:
            ssh.exec_command('kill %s 2>/dev/null' % pid, timeout=3)
        # 等 app 走完 SIGTERM -> teardown（关闭 RTSP/释放相机/venc）。
        # app 现已捕获 SIGTERM 走正常 rt.stop()，但 teardown 需要时间。
        # 等不够久会导致 venc 未释放 -> 下个进程 bind_camera 失败。
        for _ in range(15):   # 最多等 3s
            time.sleep(0.2)
            if not _app_pids(ssh):
                break
        remaining = _app_pids(ssh)
        if remaining:
            print('[停止] 失败：SIGTERM 后进程仍存活 (PID %s)' % ','.join(remaining))
            print('[停止] 不会发送 SIGKILL；请检查日志或给设备断电重启')
            return False
        print('[停止] 已优雅停止')
    else:
        print('[停止] 无 streaming 进程在运行')

    # 重启 launcher_daemon（如被杀）
    _exec(ssh, 'killall launcher_daemon 2>/dev/null; %s > /dev/null 2>&1 &' % LAUNCHER_DAEMON, timeout=3)
    time.sleep(1)
    _exec(ssh, 'rm -f %s' % AUTO_START, timeout=3)  # 二次确保清除
    return True


def run_app(ssh):
    """通过 launcher_daemon 的 auto_start.txt 机制启动 app。

    launcher_daemon 会在 fork 前释放 camera/display 资源，
    使 app 获得完整硬件权限。app 输出重定向到 last_run.log。
    """
    # 确保 auto_start.txt 写入
    _exec(ssh, 'echo streaming > %s' % AUTO_START, timeout=3)

    # 重启 launcher_daemon → 它读取 auto_start.txt → fork+exec app
    _exec(ssh, 'killall launcher_daemon 2>/dev/null', timeout=3)
    time.sleep(0.5)
    _exec(ssh, '%s > /dev/null 2>&1 &' % LAUNCHER_DAEMON, timeout=3)
    # Camera/venc setup can take several seconds. A PID alone is insufficient:
    # setup now reports success only after the WebSocket port is listening.
    deadline = time.monotonic() + 15.0
    pids = []
    listening = False
    while time.monotonic() < deadline:
        pids = _app_pids(ssh)
        listening = _port_is_listening(ssh)
        if pids and listening:
            print('[运行] app 与 WebSocket 均已就绪 (PID %s, port %d)' % (
                pids[0], WS_PORT))
            print('[运行] 画面应出现在 MaixCAM 屏幕')
            return True
        time.sleep(0.5)

    log = _exec(ssh, 'tail -20 /maixapp/tmp/last_run.log 2>/dev/null', timeout=5).strip()
    print('[运行] 启动失败：PID=%s，port %d listening=%s' % (
        ','.join(pids) if pids else '<none>', WS_PORT, listening))
    if log:
        print('[运行] 最近日志：')
        for line in log.split('\n')[-10:]:
            print('  |', line)
    else:
        print('[运行] 日志为空')
    return False


def follow_log(ssh):
    """前台尾随 app 日志，实时输出，Ctrl+C 停止。

    使用单独的 SSH 连接 + channel 实现实时流式 tail。
    """
    transport = ssh.get_transport()
    chan = transport.open_session(timeout=10)
    chan.exec_command('tail -f /maixapp/tmp/last_run.log 2>&1')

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
        chan.close()
    except (socket.timeout, EOFError, OSError):
        pass


def main():
    global HOST

    # ── 解析参数 ──────────────────────────────────────────────
    args = []
    flags = set()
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
    do_keep = '--keep' in flags   # 启动后保持运行，不 follow 不 stop（图传验证用）

    known_flags = {'--full', '--run', '--stop', '--keep', '--nostop'}
    unknown_flags = sorted(flags - known_flags)
    if unknown_flags:
        print('错误：未知参数 ' + ', '.join(unknown_flags))
        sys.exit(2)

    stop_only = do_stop and not (do_run or do_full or do_keep or args)
    # Validate every local file before making any remote lifecycle change.
    push_list = None
    if not stop_only:
        push_list = ([a.replace('\\', '/') for a in args]
                     if args else collect_files(ROOT))

    # ── 停止（需要独立连接） ────────────────────────────────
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

    # ── 推送 + 启动 ──────────────────────────────────────────
    run_ok = True
    if not stop_only:
        c = connect()
        try:
            if not remote_preflight(c):
                sys.exit(1)

            # 停止旧实例（--nostop 跳过：用于设备刚重启、确认无旧进程时，
            # 避免 stop_app 杀进程导致 venc 等硬件资源残留）
            if do_stop:
                pass  # 上面已经 stop 过了
            elif '--nostop' in flags:
                print('[nostop] 跳过停止旧实例（假设设备刚重启无旧进程）')
            else:
                if not stop_app(c):
                    sys.exit(1)

            if do_full:
                print(f'[清空] {REMOTE}')
                _exec(c, 'rm -rf %s' % REMOTE, timeout=10)

            need_mkdir = set()
            for rel in push_list:
                sub = get_remote_subdir(rel)
                need_mkdir.add(sub)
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
                _exec(c, 'python /maixapp/apps/gen_app_info.py 2>/dev/null', timeout=10)

            # 启动 app（通过 launcher_daemon 的 auto_start.txt）
            if do_run or do_keep:
                run_ok = run_app(c)

        finally:
            c.close()

    if not run_ok:
        sys.exit(1)

    # --keep：启动后保持运行，不 follow 不 stop。用于图传常驻验证。
    # 接收端用浏览器打开 viewer.html 连 ws://<MaixCAM_IP>:8080/ 看画面，stop 用 deploy.py --stop。
    if do_keep:
        print('[keep] app 已保持运行，PC 端用 viewer.html 连 ws://%s:8080/ 看画面' % HOST)
        print('[keep] 停止用: python deploy.py --stop')
        print('[完成]')
        return

    # ── 日志尾随（需要独立连接，前台阻塞） ─────────────────
    if do_run:
        log_conn = connect()
        try:
            follow_log(log_conn)
        finally:
            log_conn.close()
            # 自动清理
            try:
                cleanup = connect()
                try:
                    stop_app(cleanup)
                finally:
                    cleanup.close()
            except Exception:
                pass

    print('[完成]')


if __name__ == '__main__':
    main()
