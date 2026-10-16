#!/bin/sh
# 臂端相机进程监督（长时运行自愈）—— firmware/maixcam-detect/tools/
#
# 为什么需要（2026-10-16 实机取证）：
#   128MB 的 MaixCAM 上 app 会被内核 OOM 强杀，而设备上原本**没有任何**重启机制
#   （launcher_daemon 只负责开机启动一次；/etc/inittab 只有 ttyGS0；无 cron）。
#   app 一死，臂端视觉永久失明，且 ESP32 侧无手段把它拉起来。
#
# 两条恢复路径（都是"永不放弃"，不设次数/时长上限）：
#   1) 进程不存在            -> 经 launcher_daemon 重新拉起
#   2) 进程在但心跳超时（卡死）-> kill 后重新拉起
#
# 暂停开关：/maixapp/tmp/watchdog.pause 存在时不动手（deploy.py --stop 会创建它，
# --run/--keep 会删除它），避免与维护操作互相打架。
APP_MATCH="ring-detect/main.py"
AUTO_START=/maixapp/auto_start.txt
LAUNCHER=/maixapp/apps/launcher/launcher_daemon
HB=/maixapp/tmp/ring-detect.heartbeat
PAUSE=/maixapp/tmp/watchdog.pause
LOG=/maixapp/tmp/watchdog.log
HB_STALE_S=180

log() { echo "$(date '+%Y-%m-%d %H:%M:%S') [watchdog] $*" >> "$LOG"; }

app_pid() {
  for p in /proc/[0-9]*; do
    c=$(tr '\000' ' ' < "$p/cmdline" 2>/dev/null)
    case "$c" in
      *"$APP_MATCH"*) basename "$p"; return 0 ;;
    esac
  done
  return 1
}

restart_app() {
  log "$1 -> 重新拉起"
  [ -s "$AUTO_START" ] || echo ring-detect > "$AUTO_START"
  "$LAUNCHER" >/dev/null 2>&1 &
  sleep 10
  if app_pid >/dev/null; then log "已恢复 (pid $(app_pid))"; else log "本次未成功，继续重试"; fi
}

log "start (pid $$)"
while true; do
  if [ -e "$PAUSE" ]; then sleep 5; continue; fi
  pid=$(app_pid)
  if [ -z "$pid" ]; then
    restart_app "app 不在"
  else
    now=$(date +%s)
    hb=0
    [ -f "$HB" ] && hb=$(cat "$HB" 2>/dev/null || echo 0)
    case "$hb" in ''|*[!0-9]*) hb=0 ;; esac
    if [ "$hb" -gt 0 ] && [ $((now - hb)) -gt "$HB_STALE_S" ]; then
      log "心跳超时 $((now - hb))s (pid $pid) -> kill 后拉起"
      kill "$pid" 2>/dev/null
      sleep 3
      kill -9 "$pid" 2>/dev/null
      restart_app "卡死"
    fi
  fi
  sleep 5
done
