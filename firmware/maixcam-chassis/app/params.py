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
# 0x28 轴回读的"轴匹配"等待上限：bridge._reader 先放行 ACK、后才把 0x28 入库，
# /arm_pos 一拿到 ACK 就读快照会读到上一次那条轴；桥按请求 axis 匹配到才返回，
# 超时则如实返回最后一条，由调用方看 axis 字段自判。
ARM_POS_MATCH_S = 0.6
ARM_CALIB_TIMEOUT_S = 100.0     # 完整校准 ACK 上限：固件同步阻塞（升降 + 伸缩 + 舵机）
                                # 单核桥的 ACK 延迟尾部可达数秒，超时**不等于**执行失败，
                                #  sequence.py 以"实际是否到位"为准。
# ACK 超时后重发次数。默认 0 = 不重发：目标命令幂等，但无命令号的 ACK 无法区分
# 迟到应答，重发会在"等 ARRIVED"处错位。要重发必须先给 ACK 帧加命令号。
CMD_ACK_RETRY = 0
STATUS_TTL_S = 1.0              # 状态帧超过该时间未刷新 → connected=false
# 帧 CRC 失败的日志降频（桥侧）：错帧一律丢弃并计数，但日志最多每 5s 一行——
# 串口错位是成段发生的，逐帧打印会把真正要看的事件行冲掉。
CRC_LOG_S = 5.0
DEFAULT_SPEED_MM_S = 500        # /move 与 /goto 未带 speed 时的默认速度；
                                # 赛时 /run 的 0x1A 腿速 = planner.ROUTE_SPEED（1000），不用本值
EVENT_KEEP = 40                 # 内存事件环形缓冲（屏幕上只画最近几条）
RAWLOG_LINES = 20000            # ESP32 串口文字日志（printf）保留行数；调试全图轨迹时临时抬高
                                # 一次 [ROD] 原始点云导出约 470 行，留够一圈。
RAWLOG_LINE_MAX = 400           # 单行截断长度（防一条超长行刷屏）；[RO] 一行要放两个簇的字段
RAWLOG_TEXT_MAX = 512           # 未成行文本的暂存上限
LOCATE_LOG_KEEP = 400           # 定位计时埋点 [T] 行保留条数（/locate_start 的 T_loc 证据）
                                # 一条 [T] 行 ≈ 60 字节；整轮三环的 SCAN/ALIGN 事件
                                # 量级为几十行，400 足够一轮完整记录，且不会挤爆内存。
SHOT_TIMEOUT_S = 2.0

# ── 标定序列（POST /goto 调试执行）："入口即重置 + 一串基础动作"的包装 ──────
# 绝对航向命令依赖"标定基准 = 车的物理位姿"，所以把重置收进入口：
#   · 序列开头用【带航向】的 0x06 CALIBRATE(启停区中心, heading) —— 一次把
#     航向与 odom 一起重定义（Map_CalibrateHeading：位置重播种 + 航向基准锚定）；
#   · 之后逐条执行传入的 turn/move，原样下发（不量化、不改向、不插值、不加动作），
#     每条等 ESP32 的 ARRIVED 再发下一条；
#   · 拒绝/STOP/BOOT/维护使序列中止，如实回报未完成步骤。
# 车的物理摆放由调用方负责（重置把"车当前朝向"定义成 heading——摆错了就是定义错了）。
ZONES = {
    1: {"x": 2250, "y": 150},     # 启停区1 中心（docs/跑图方案.md §二）
    2: {"x": 2250, "y": 2250},    # 启停区2 中心
}
# 发车朝向不是启停区的属性，而是"车怎么摆"：约定上电车头朝西（MAP_BOOT_HEADING_DEG=180），
# 实际摆放不是朝西时必须显式传 heading_deg。
RUN_DEFAULT_HEADING_DEG = 180.0

# ── 站点动作表（生产动作定义唯一来源；验收 v2 与任务 FSM 同批引用）─────────
# 0x16 STATION_ALIGN 只在 KF 量测站执行（环参考位姿已标定；2026-10-20 实机 22/22、残差 ≤4.6mm）。
# 站点 0/1/2/3 无 0x16 目标（启停区/二维码无环、原料区色环未确认），验收记 skip_no_align_target，不调用、不算 FAIL。
ALIGN_STATION_IDS = (4, 5)      # 4=粗加工区（3 圆环）、5=暂存区（3 圆环）
# 站点名义到站航向（0.01° 口径的整度值；与 protocol.GOTO_STATIONS 注释同批维护，验收 v2 的航向判据来源）。
#   启停区1/2=180（朝西）、二维码=90（朝南）、原料区=180（朝西）、粗加工区=0（朝东）、暂存区=90（朝南）
STATION_ARRIVAL_HEADING_DEG = {
    0: 180.0, 1: 180.0, 2: 90.0, 3: 180.0, 4: 0.0, 5: 90.0,
}

# 站点名义停靠点（场地系 mm；唯一来源对标固件 Chassis_Route.cpp 的 RT_ST，必须同值）。
# 用途：验收/KF 起点门判定"当前位姿落在哪个站点声明区"（ROUTE_ST_ZONE 口径）。
STATION_POS_MM = {
    0: (2250.0, 150.0), 1: (2250.0, 2250.0), 2: (2050.0, 1200.0),
    3: (1200.0, 350.0), 4: (1200.0, 2050.0), 5: (350.0, 1200.0),
}
# 站点声明区（桥侧调试/验收口径）：停靠点 ± 半宽（= 车体半宽）+ 航向容差；固件三层规划不再使用声明区。
ROUTE_ST_ZONE_MM = 150.0
ROUTE_ST_ZONE_DEG = 1.0

# ARRIVED 等待无累计截止，STOP/BOOT/维护才使上下文失效。
SEQ_RESET_WAIT_S = 0.4          # 重置后等状态帧刷新再回读校验
SEQ_RESET_TOL_DEG = 1.0         # 重置后航向回读容差（超过即中止，不带坏基准跑）

# ── 避障规划（决策在桥内 planner.py，不在前端、不在 ESP32）──────────
# 门限常量只有一份事实源：app/planner.py（它不 import 本文件除 CORNER_R_MM 外的常量，
# 保证可离线单测）。这里只放桥编排层自己的参数；需要 planner 的常量用 planner.<NAME>
# 引用，不要在这里重复定义（两套门限会让"雷达过期"判定在桥内自相矛盾）。
PLAN_TICK_MS = 200              # 规划节流（与雷达批次同频）

# ── 桥内 0x0C 调试通路的拐角半径（与固件 κ 连续圆角**等效**的近似半径）──────────
# 固件连续路径 = 折线 + 内点 κ 连续圆角（两段回旋线，见 Chassis_Config.h 的
# PATH_KAPPA_DOT_TARGET）；90° 圆角实测口径：切点长 T=185.1mm、**最大内切深度
# inset=38.9mm**、κ_pk=0.0101（R≈99mm）。**固件侧没有"半径常量"这个概念**。
# 本常量只服务桥内 0x0C 调试通路的走廊复核（把腿折线按圆弧内切再采样做 CSO 相交测试），
# 按"最大内切深度与固件 90° 圆角相等"定标：inset = R·(sec45°−1) = R·0.41421
# ⇒ R = 38.9/0.41421 ≈ 93.9 → 取 94.0mm。两者的**最大在切深度**对齐（切点长不同：
# 圆弧 T=R=94mm，固件 T=185.1mm；偏差量级 1~2mm，见 planner.py §4.4b 的口径说明）。
# 旧值 200.0（inset≈82.8mm）会把**合法路径误判**：任务链网格车道中心距四角块 CSO 只
# 50mm，R=200 的圆弧切进 CSO ⇒ planner 返回 ARC_CORRIDOR_BLOCKED，web「真实运行」被拒。
# 短段：切点长 t=R·tan(θ/2)，段长 < 2t 时 planner.arc_polyline 退化为 sharp 折线复核
# （不放宽；固件对过紧几何会加大 λ 缩短 T，几何不可行时整腿回 ARRIVED(2)）。
# 赛时主通路 0x1A 的规划与复核全部在固件内部，不经过本常量。
CORNER_R_MM = 94.0

# ── 标定契约（与 firmware/esp32-chassis/src/chassis/Map.cpp 对齐，勿当普通参数改）──
# "重置标定"= 把小车当前朝向定义为指定场地朝向，是软件操作：
#   POST /calibrate {"x":mm,"y":mm,"heading_deg":180} → 0x06 带航向 → 就地重定义航向基准，
#   不需要复位 ESP32/断电（boot 只是零点的默认来源，不是唯一来源）。
# 只发 {x,y} 走位置专用分支：只锚位置，航向基准不变
# （因此不改变"当前朝向 = 哪个场地方向"的定义）。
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
# ⇒ /goto 误判"无应答"并中止整条路径（实机停在 (1198,2052)）。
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
# 语义：/goto 序列执行期间零重绘（只保留廉价的触控轮询），任务结束后自动恢复并补画一帧。
UI_PAUSE_WHILE_RUNNING = 1

# ── 界面布局（屏幕像素）─────────────────────────────────────
# 退出按钮固定在左上角；顶栏右侧才放标题，顶栏之下才是调试信息，
# 三块区域互不相交（按钮底边 < 顶栏底边 < 信息区顶边）。
BTN_X, BTN_Y, BTN_W, BTN_H = 6, 5, 88, 36
BTN_BORDER = 2
TOP_BAR_H = 47                  # 顶栏高度：按钮只占顶栏左侧
TITLE_X = BTN_X + BTN_W + 14    # 标题左边界 = 按钮右边界 + 14px
TITLE_Y = 12
LABEL_X = 12                    # 调试信息左边界（在顶栏之下）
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