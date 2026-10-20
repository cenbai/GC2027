# -*- coding: utf-8 -*-
"""底盘调试桥 —— 全部可调参数与界面布局常量（只改这里，不散落在逻辑里）。

屏幕坐标基于 MaixCAM Pro 面板 640x480（实测 display.Display().width/height）。
"""

APP_ID = "chassis_bridge"
APP_NAME = "底盘调试桥"
APP_VERSION = "2.2.0"

# ── 链路参数 ───────────────────────────────────────────────
HTTP_BIND = "0.0.0.0"
HTTP_PORT = 8080
SERIAL_BAUD = 115200
# ESP32 USB CDC 重枚举后可能是 ttyACM0/1/...（实测），按顺序取第一个存在的
SERIAL_GLOBS = ("/dev/ttyACM*", "/dev/ttyUSB*")
SERIAL_RETRY_S = 1.0            # 无串口/串口掉线后的重试间隔
CMD_TIMEOUT_S = 1.5             # 命令 ACK 等待上限
# 串口断链确认窗：连续断开超过该时长才判序列不可继续（USB 重枚举瞬间不断言）
LINK_LOST_ABORT_S = 2.0
# 0x28 轴回读的"轴匹配"等待上限。为什么需要：bridge._reader 先 extract_ack
# （放行 send 的 ACK 等待）再 split_reports_ex（把 0x28 入库），两条路径不同拍 ⇒
# /arm_pos 一拿到 ACK 就读快照，会读到**上一次请求那条轴**（实测交替查 14 次错 5 次）。
# 桥按请求的 axis 匹配到才返回；超时则如实返回最后一条，由调用方看 axis 字段自判。
ARM_POS_MATCH_S = 0.6
ARM_CALIB_TIMEOUT_S = 100.0     # 完整校准 ACK 上限：固件同步阻塞（升降最长 45s + 伸缩 25s + 舵机）
                                # ⚠ 本机 ACK 延迟尾部远超此值：实测桥侧 p99=1583ms、max=2710ms
                                # （根因：MaixCAM 单核被 UI 全量重绘打满，reader 线程饿死，
                                #  见 2026-10-07 事故与技术债 §9.33）。故超时**不等于**执行失败，
                                #  sequence.py 会重发并以"实际是否到位"为准。
# ACK 超时后重发次数。**默认 0 = 不重发**（2026-10-07 定案，勿随手调大）。
# 为什么默认不重发：MOVE_TO/TURN_TO 的**目标**是幂等的，但"重发"会在 NAV 忙时
# 往**单槽** pending_cmd 里塞一条重复命令（nav.cpp：nav_state!=NAV_IDLE 时排队），
# 原命令完成后这条重复命令会**再发一次 ARRIVED**；而 sequence 靠"新出现的 ARRIVED"
# 判定每一步完成，多出来的那个 ARRIVED 会被**下一步误当成自己的到位**（错位）。
# 正确做法是：ACK 丢了就**以 ARRIVED 为准**（ARRIVED 是 15B、可恢复的权威完成信号，
# 且实机证明 ACK 丢失时命令照样执行、照样发 ARRIVED）。只有将来 ACK 帧带上命令号，
# 才有条件安全重发。
# 若确要重发（例如确认了 pending_cmd 语义），再把它设为 1 并重跑 tests/test_sequence.py。
CMD_ACK_RETRY = 0
STATUS_TTL_S = 1.0              # 状态帧超过该时间未刷新 → connected=false
DEFAULT_SPEED_MM_S = 500        # /move 未带 speed 时的默认速度（2026-09-30 提速 2×，原 250）
EVENT_KEEP = 40                 # 内存事件环形缓冲（屏幕上只画最近几条）
RAWLOG_LINES = 1200             # ESP32 串口文字日志（printf）保留行数
                                # 150 行不够：[ROD] 的一次原始点云导出就有 ~470 行，
                                # 只留 150 行会把 [ROD] 头挤掉、拿不到整圈（2026-10-07 排障实测）。
RAWLOG_LINE_MAX = 400           # 单行截断长度（防一条超长行刷屏）
                                # 200 会把 [RO] 的第二个簇字段截掉（一行要放 2 个簇的
                                # raw/rng/path，2026-10-07 排障时实测丢失），放宽到 400。
RAWLOG_TEXT_MAX = 512           # 未成行文本的暂存上限
LOCATE_LOG_KEEP = 400           # 定位计时埋点 [T] 行保留条数（/locate_start 的 T_loc 证据）
                                # 一条 [T] 行 ≈ 60 字节；整轮三环的 SCAN/ALIGN 事件
                                # 量级为几十行，400 足够一轮完整记录，且不会挤爆内存。
SHOT_TIMEOUT_S = 2.0

# ── 标定序列（POST /run）："入口即重置 + 一串基础动作"的包装 ──────────
# 语义（根治"忘重置/基准陈旧"导致的绝对航向整体偏移）：
#   · 序列开头用【带航向】的 0x06 CALIBRATE(启停区中心, heading) —— 一次把
#     航向与 odom 一起重定义（map_calibrate_heading：位置重播种 +
#     heading_origin/world_heading 锚定 + 世界系旋转基准重置）；
#   · 之后逐条执行传入的 turn/move，【原样下发、不做任何加工】
#     （不量化、不改向、不插值、不插额外动作），每条等 ESP32 的 ARRIVED 再发下一条；
#   · 任一步失败/看门狗(reason=2) → 立即中止并如实回报，不继续跑剩下的。
# 注意：本接口只保证"运行时的内部状态干净"；车的【物理摆放】仍由调用方负责
# （重置把"车当前朝向"定义成 heading——摆错了就是定义错了，这点无法由软件自查）。
ZONES = {
    1: {"x": 2250, "y": 150},     # 启停区1 中心（docs/06 §2.2）
    2: {"x": 2250, "y": 2250},    # 启停区2 中心
}
# 发车朝向【不是启停区的属性】：它是"车怎么摆"的属性，跟车在哪个区无关。
# 约定上电车头朝西（MAP_HEADING_DEG=180）；实际摆放不是朝西时必须显式传 heading_deg。
RUN_DEFAULT_HEADING_DEG = 180.0
# ARRIVED等待无累计截止，STOP/BOOT/维护才使上下文失效。
SEQ_RESET_WAIT_S = 0.4          # 重置后等状态帧刷新再回读校验
SEQ_RESET_TOL_DEG = 1.0         # 重置后航向回读容差（超过即中止，不带坏基准跑）

# ── 避障规划（app/planner.py / app/sequence.py 头注（行为以源码为准）；用户裁决 K1–K7 优先）──────────
# 决策在桥内 planner.py（不在前端、不在 ESP32）。
# ⚠ **门限常量只有一份事实源：app/planner.py**（它不 import 本文件，保证可离线单测）。
#   这里只放"桥编排层"自己的参数；若需要 planner 的常量，用 planner.<NAME> 引用，
#   **不要在这里重复定义**——2026-10-06 曾出现 PLAN_EXPIRE_S 两处不一致（params=3.0 /
#   planner=1.0），两套门限会让"雷达过期"判定在桥内自相矛盾。
PLAN_TICK_MS = 200              # 规划节流（与雷达批次同频）
PLAN_BATCH_MAX_GAP_S = 1.0      # 完整批次最大间隔：超时则 complete 视为失效
PLAN_FRESH_GUARD = True         # 真实运行前校验障碍时效（关掉仅供排障）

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
# ⚠ 2026-10-07 事故根因相关：MaixCAM 只有 **1 个 CPU 核**，而 panel.step() 每帧都在
# 新建并全量重绘 640×480 RGB888 图（≈921KB）再 disp.show()。10 FPS ⇒ ≈9.2MB/s 纯软件
# 光栅化，直接把单核吃到 **99%**（实测 /proc/<pid>/stat：598 ticks/6s；loadavg≈5.3，
# 0% idle）。后果：串口 reader 线程拿不到调度 ⇒ 4 字节的 ACK 帧晚到甚至超时
# （实测桥侧 ACK 延迟 p99=1583ms、max=2710ms，> CMD_TIMEOUT_S=1.5s）
# ⇒ /run 误判"无应答"并中止整条路径（实机停在 (1198,2052)）。
# 【2026-10-07 二次实测·精确数字】单帧 _compose 实测 ≈**570ms**（640×480）：
#   _draw_events ≈600ms（5 行中文事件）、_draw_rows ≈450ms、页脚/顶栏 ≈70ms。
#   其中 draw_string 是纯软件渲染，且**与字数成正比**：
#     3 字符 = 3.2ms/次，50 字符 = 39ms/次 ⇒ 每字符约 0.7ms（cjk20）。
#   即"画一屏文字"本身就要半秒——这与 _clip 无关（_clip 上一轮已改二分+缓存，
#   实测只占 43 次调用；真正的开销在 draw_string 本身）。
# 屏幕只是调试面板，**不该与运动控制抢那唯一的核**，采用三重限流：
#   · UI_FPS 10 → 2（面板仍可用）
#   · UI_REDRAW_ONLY_ON_CHANGE=1：内容无变化时不再重绘
#   · UI_MIN_PERIOD_MS：两帧之间的**最小间隔**（硬占空比上限，见下）
# 若现场需要更顺滑的面板，优先调这三个值，不要恢复成"每帧无条件全量重绘"。
UI_FPS = 2
# 仅在画面内容变化时才重绘（状态行/事件变了才画）。这是把"空闲 CPU"降到接近 0 的关键：
# 车静止且无事件时，面板每秒只需 0 次重绘，而不是 UI_FPS 次。
UI_REDRAW_ONLY_ON_CHANGE = 1
# 两帧之间的**硬性最小间隔**（ms）：与 UI_FPS 取更严者。
# 为什么还需要它：单帧 _compose 实测 ≈570ms，光靠 UI_FPS=2（500ms）**挡不住**——
# 一帧 570ms 已把周期撑满，若内容恰好在变（例如日志每 200ms 一行），
# 面板会连续重绘、把 CPU 长时间吃住，串口 reader 仍可能饿到 >1.5s。
# 取 1500ms（= CMD_TIMEOUT_S）：保证**任意两个重绘之间至少留 1.5s 给串口**，
# 这是"UI 永远不能把 ACK 收帧窗口挤爆"的结构性保证；
# 正常重绘耗时 ~0.6s ⇒ 占空比 ≤ ~40%，其余时间归串口/HTTP。
UI_MIN_PERIOD_MS = 1500
# ── 任务执行期间暂停屏幕刷新（用户 2026-10-07 定案，最彻底的一招）──────────────
# 上面两条（UI_FPS / UI_MIN_PERIOD_MS）都是"限额"，仍会周期性占用那唯一的核。
# 用户提出更好的办法：**MaixCAM 在执行任务时不更新 UI**——直接消除竞争，而不是调和它。
# 依据：任务期间真正需要看实时数据时看**网页**（http://<ip>:8080，HTTP 通道，
# 不占这块屏）；屏幕只是本机调试面板，任务期间让位给串口/NAV 是最优选择。
# 语义：/run 序列执行期间零重绘（只保留廉价的触控轮询），任务结束后自动恢复并补画一帧。
UI_PAUSE_WHILE_RUNNING = 1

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