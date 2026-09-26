# -*- coding: utf-8 -*-
"""底盘调试桥 —— 全部可调参数与界面布局常量（只改这里，不散落在逻辑里）。

屏幕坐标基于 MaixCAM Pro 面板 640x480（实测 display.Display().width/height）。
"""

APP_ID = "chassis_bridge"
APP_NAME = "底盘调试桥"
APP_VERSION = "2.1.0"

# ── 链路参数 ───────────────────────────────────────────────
HTTP_BIND = "0.0.0.0"
HTTP_PORT = 8080
SERIAL_BAUD = 115200
# ESP32 USB CDC 重枚举后可能是 ttyACM0/1/...（实测），按顺序取第一个存在的
SERIAL_GLOBS = ("/dev/ttyACM*", "/dev/ttyUSB*")
SERIAL_RETRY_S = 1.0            # 无串口/串口掉线后的重试间隔
CMD_TIMEOUT_S = 1.5             # 命令 ACK 等待上限
STATUS_TTL_S = 1.0              # 状态帧超过该时间未刷新 → connected=false
DEFAULT_SPEED_MM_S = 250        # /move 未带 speed 时的默认速度
EVENT_KEEP = 40                 # 内存事件环形缓冲（屏幕上只画最近几条）
RAWLOG_LINES = 150              # ESP32 串口文字日志（printf）保留行数（诊断时够翻）
RAWLOG_LINE_MAX = 200           # 单行截断长度（防一条超长行刷屏）
RAWLOG_TEXT_MAX = 512           # 未成行文本的暂存上限
SHOT_TIMEOUT_S = 2.0

# ── 标定契约（与 firmware/esp32-chassis/src/map.cpp 对齐，勿当普通参数改）──
# "重置标定"= 把小车【当前朝向】定义为指定场地朝向，是【软件操作】：
#   POST /calibrate {"x":mm,"y":mm,"heading_deg":180}  → 0x06 带航向 → 就地重定义航向零点，
#   【不需要】复位 ESP32/断电（boot 只是零点的默认来源，不是唯一来源）。
# 只发 {x,y} 走的是位置专用分支：播位置 + 重置显示基准，不重置世界系旋转基准
# （因此不改变"当前朝向=哪个场地方向"的定义）。
CALIB_HEADING_TOL_DEG = 1.0     # 标定后自检容差：|yaw − 期望朝向| 超过即视为未标定

# ── 桥内烧录 ESP32（不复用外部脚本独占串口的临时方案）─────────
# 烧录是高频操作：桥自己让出串口、跑 esptool、再收回，全程不停桥、不重启 MaixCAM。
FLASH_ENABLE = True             # 关掉则 /esp/* 接口直接 404（排查问题时用）
FLASH_DIR = "/maixapp/tmp"      # 上传固件与日志落盘目录（tmpfs，重启即清）
FLASH_BIN = "esp32-firmware.bin"
FLASH_LOG = "esp_flash.log"
FLASH_PY = "python3"            # 远端 esptool 是 python 模块：python3 -m esptool
FLASH_CMD = "esptool"
FLASH_ADDRESS = "0x10000"       # ESP32-S3 应用分区（与 partitions 表一致）
FLASH_BAUD = 460800
FLASH_CHIP = "esp32s3"
FLASH_PORT_GLOB = "/dev/ttyACM*"
FLASH_TIMEOUT_S = 300           # esptool 整体超时（392KB @460800 实测 ~55s）
FLASH_TAIL_LINES = 8            # 屏幕/接口只回最近几行输出
FLASH_LOG_LINES = 400           # 完整日志环形缓冲上限
FLASH_MAX_UPLOAD = 8 << 20      # 上传固件上限 8MB（实际 ~400KB）

# ── 界面刷新 ───────────────────────────────────────────────
UI_FPS = 10

# ── 界面布局（屏幕像素）─────────────────────────────────────
# 退出按钮固定在左上角；顶栏右侧才放标题，顶栏之下才是调试信息，
# 三块区域互不相交（按钮底边 < 顶栏底边 < 信息区顶边）。
BTN_X, BTN_Y, BTN_W, BTN_H = 6, 5, 88, 36
BTN_BORDER = 2
TOP_BAR_H = 47                  # 顶栏高度：按钮只占顶栏左侧
TITLE_X = BTN_X + BTN_W + 14    # 标题左边界 = 按钮右边界 + 14px
TITLE_Y = 12
BODY_X = 12                     # 调试信息左边界（在顶栏之下）
LABEL_X = 12
LABEL_MIN_W = 116               # 标签列最小宽度（按实际文字测量后取大）
BODY_TOP_GAP = 8
LINE_H = 21
EVENT_LINES = 5
FOOTER_MARGIN = 26

# ── 字体 ───────────────────────────────────────────────────
FONT_PATH = "/maixapp/share/font/SourceHanSansCN-Regular.otf"
FONT_BODY, FONT_BODY_SIZE = "cjk20", 20
FONT_TITLE, FONT_TITLE_SIZE = "cjk26", 26
SHOT_FILE = "bridge_ui.png"     # 落盘到 app.get_tmp_path()（/maixapp/tmp）
