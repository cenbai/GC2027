"""params.py - 图传 app 全部可调参数集中于此。

本 app 是 WebSocket+JPEG 软件图传，跑在 MaixCAM 上，
设备端只推流不做检测（检测在 PC 端跑）。
现场调参流程：改本文件 -> 推到设备 -> 重跑。
"""

# ═══════════════════════════════════════════════════════════════════
#  显示
# ═══════════════════════════════════════════════════════════════════

# 实机是否在屏幕显示相机画面（确认相机在工作）。
SHOW_DISPLAY = True  # 屏幕显示画面 + 退出按钮（触控退出）

# ═══════════════════════════════════════════════════════════════════
#  相机
# ═══════════════════════════════════════════════════════════════════

# 图传相机分辨率。必须是 ISP 标准模式（非标准会 vi get frame timeout）。
# 320×320：检测在 PC 端做，此分辨率足够；编码 12ms vs 640×480 的 15ms，
# 帧体积 8KiB vs 19KiB，网络传输更快。延迟更优。
STREAM_WIDTH  = 320
STREAM_HEIGHT = 320

# Runtime 调度上限，不是固定输出帧率。60Hz 只移除 20/30Hz 人为睡眠，
# 实际输出由 JPEG 编码链路决定，当前 640x480 实机约 45-50fps。
STREAM_FPS = 60

# ═══════════════════════════════════════════════════════════════════
#  WebSocket + JPEG 图传
#  接收端：PC 端脚本或浏览器 viewer.html，连 ws://<MaixCAM_IP>:<port>/
# ═══════════════════════════════════════════════════════════════════

# WebSocket 服务端口。8080 通用；被占用换 8081 等。
WS_STREAM_PORT = 8080

# JPEG 压缩质量（maixcam 硬件范围 51-99）。51 用于在 2.4GHz AP
# 双跳链路上维持约 30fps；分辨率仍保持 640x480。
WS_JPEG_QUALITY = 51

# 图传为持续上行流量，关闭 station 省电以避免发送速率长期卡在低 MCS。
WIFI_POWER_SAVE = False

# Enhanced path: package MXT1 only when the WebSocket thread will send a frame.
# Set False to restore the standard eager-packing path without changing protocol.
DEFER_FRAME_PACKING = False
