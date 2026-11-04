# -*- coding: utf-8 -*-
"""HTTP API：浏览器调试台 / 脚本调用的入口（跑在独立线程里）。

接口（调用方口径以本表为准：index.html 与 script/*.py 按此发请求）：
  GET  /status                      → 位置/航向/标定/连接 + 桥自诊断
  GET  /ping                        → {"ok": true}
  GET  /                            → 接口清单
  GET  /screenshot                  → 让界面线程把当前帧落盘，返回路径（deploy.py 拉图用）
  POST /calibrate {x,y,heading_deg}      标定位置 + 重定义航向零点（软件操作，无需复位）
  POST /move      {tx,ty[,speed]}
  POST /turn      {heading_deg}
  POST /servo     {id, angle_deg}     → 0x21 舵机直控（0=转臂 1=雷达 2=物料盘 3=夹爪）
  POST /stop                        → 0x02 停机（清队列，不发 ARRIVED）
  POST /locate_start {ring_no}      → 0x20 MANIP_ACTION(6,ring_no) 的同路径生产入口，
                                      只额外登记触发时刻（T_loc 归零点）；计时证据看
                                      GET /status 的 locate/locate_log（固件 [T] 行）
  GET  /task_code                   → 当前已解析任务码（A/B/C/D 与两批物料去向）
  POST /task_code {task_code}       → 手动调试任务码：解析/校验/保存，不发运动帧（赛时扫码为准）
  POST /run       {zone:1|2}        → 【一键启动，唯一赛时入口】先到二维码站扫码，执行：
                                      planner.mission_steps(zone,task)=站点移动+原料/三环
                                      取放/回取/码垛；逐站 0x1B FALLBACK_GOTO_STATION + 等 ARRIVED，
                                      站内 `0x20/0x3A/0x3F`。桥不规划路径、不读计划、不生成
                                      plan_id、不发 0x07/0x08。
                                      mode 只接受 "fallback"（缺省即 fallback）；传 "race" 等其它值
                                      按参数非法 400 拒绝（0x1A 已废弃）。
                                      立即返回 started=true，进度轮询 GET /routine；
                                      参数错 400、已有序列在跑 409（均未发任何帧）。
  POST /goto      {zone, steps[]}   → 【调试执行】逐 step 标定序列：入口先重置【航向+odom】
                                      (带航向 0x06)，再按序原样执行 steps 里的 turn/move
                                      （0x07 MOVE_TO / 0x08 TURN_TO），每条等到位；
                                      任一步中止即返回未完成步骤。
                                      zone=1|2 必填（坐标见 params.ZONES），
                                      heading_deg 可选（默认 180=车头朝西，按实际摆放传）
  GET  /routine                     → 桥本机序列状态（fallback/round/...）：running/zone/step/
                                      total/step_label/done/error

桥内烧录 ESP32（烧录是高频操作，不再停桥/重启，见 app/flash.py）：
  POST /esp/firmware {bin}          → 上传固件（raw body，ESP32 镜像，原子落盘）
  POST /esp/flash  [{address,baud}] → 让出串口并烧录，立即返回（进度看 /esp/state）
  GET  /esp/state                   → 烧录状态 + 进度 + 输出尾部
  GET  /esp/log                     → 完整 esptool 输出
  POST /esp/abort                   → 中止本次烧录
  POST /arm_release {state}         → 0x37 维护态：1=臂两轴+四轮松轴、四路舵机失能；0=恢复

只有收到 ESP32 ACK 才回 ok:true；ACK=0 返回 403 —— 不允许"写串口成功就算成功"。
赛时执行面 = POST /run（桥任务序列 → 0x1B 逐站 + 站内 0x20/0x3A/0x3F，站间运动全在 ESP32）；
调试执行面 = POST /goto（逐 step：0x07/0x08）+ /move /turn 单动作调试接口。
"""

import json
import struct
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

from . import params, protocol, sequence
from . import routine as routine_mod

# 固件 manip_action_t（见 firmware/esp32-chassis/src/manip/arm/task/task.h，含 10 纯原料定位）：
#   6 = 车载取料 PICK_ONBOARD —— 一次扫描后**只消费第 1 个**已验证位姿，接着闭爪搬运放料。
#   8 = 三环批量定位 LOCATE_RINGS —— **纯定位，不取放**：固件侧走"位置纠正 + 三环"的
#       唯一入口（Chassis_Correct_RingsEntry：摆观测构型 → 0x16 → 环2/环3 实测 + 环1 递推），
#       交付 3 条已验证环位姿（三环批量定位取证的唯一入口）。
#       /locate_start 默认走它；显式 {"action":6,...} 仍可走原取放臂做 A/B 对照。
MANIP_ACTION_PICK_ONBOARD = 6
MANIP_ACTION_LOCATE_RINGS = 8

# 序列忙时仍放行的 POST（只读/急停）：其余会向固件发帧的 POST 一律 409 + rejected_by=concurrency，
# 且**不发任何帧**。原因：21:49 跑偏事故中，0x1B 阻塞动作未完成时并发下发 /align_station、
# 单站站点命令等；ACK 虽超时，但命令可能已入固件队列，在阻塞动作结束后被依次执行 ⇒ 车被带偏。
# 本保护只做「忙时拒绝」，不排队、不重试、不改固件语义（急停 /stop 永远放行）。
_SEQ_BUSY_EXEMPT_POST = ("/stop",)


def make_server(bridge, panel, flash=None, routine=None):
    # 场景序列执行器（站点精定位闭环验证）：桥本机跑预定义序列，一次触发、本地推进。
    # 屏幕面板（一键启动）与本模块共用同一个实例：面板按的一键启动就是这里的 POST /run，
    # 同一套 zone 校验、同一套并发拒绝，进度同样在 GET /routine 里可见。
    if routine is None:
        routine = routine_mod.Routine()
    class Handler(BaseHTTPRequestHandler):
        server_version = "ChassisBridge/2.0"

        def _esp_enabled(self):
            return flash is not None and flash.available()

        # ── 工具 ──────────────────────────────────────────
        def _cors(self):
            self.send_header("Access-Control-Allow-Origin", "*")
            self.send_header("Access-Control-Allow-Methods", "GET, POST, OPTIONS")
            self.send_header("Access-Control-Allow-Headers", "Content-Type")

        def _json(self, obj, code=200):
            body = json.dumps(obj).encode()
            self.send_response(code)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(body)))
            self._cors()
            self.end_headers()
            self.wfile.write(body)

        def _body(self):
            try:
                n = int(self.headers.get("Content-Length", 0))
                return json.loads(self.rfile.read(n) or b"{}")
            except Exception:
                return None

        def _raw_body(self):
            """读原始 body（固件上传是二进制，不能走 JSON 解析）。"""
            try:
                n = int(self.headers.get("Content-Length", 0))
            except Exception:
                return None
            if n <= 0 or n > params.FLASH_MAX_UPLOAD:
                return None
            data = self.rfile.read(n)
            return data if len(data) == n else None

        def _reply_cmd(self, name, written, acked, status, ok_body, reject_msg):
            """统一处理"写-ACK"三态，避免每个接口各写一遍。"""
            if status == "maintenance":
                self._json({"ok": False, "error": "串口维护中（正在桥内烧录 ESP32）",
                            "hint": "等 GET /esp/state 变 idle/done/failed 再发命令"}, 503)
            elif not written:
                self._json({"ok": False, "error": "串口未连接（ESP32 未接入或被占用）"}, 503)
            elif not acked:
                self._json({"ok": False, "error": "ESP32 无应答（超时）"}, 504)
            elif status == 1:
                body = {"ok": True}
                body.update(ok_body)
                self._json(body)
            else:
                self._json({"ok": False, "error": reject_msg,
                            "hint": "检查参数/当前状态；位姿基准用 POST /calibrate"}, 403)

        # ── 路由 ──────────────────────────────────────────
        def do_OPTIONS(self):
            self.send_response(204)
            self._cors()
            self.end_headers()

        def do_GET(self):
            bridge.count_http()
            if self.path.startswith("/status"):
                snap = bridge.snapshot()
                task = routine.task_code()
                snap["task_code"] = task.as_dict() if task else None
                snap["mission"] = routine.snapshot()
                self._json(snap)
            elif self.path.startswith("/qr_scan"):
                # 调试扫码：只启动底盘相机识别，不发运动帧；供二维码站/摆位联调。
                if routine.is_running() or sequence.is_active():
                    self._json({"ok": False, "rejected_by": "concurrency",
                                "error": "序列执行中，拒绝调试扫码"}, 409)
                    return
                from .qr_scan import QRScanStopped
                deadline = time.monotonic() + 20.0
                try:
                    task = bridge.scan_qr(
                        on_status=lambda t: bridge.log("[QR] %s" % t),
                        stop=lambda: time.monotonic() > deadline)
                except QRScanStopped:
                    self._json({"ok": False, "error": "20s 内没有读到合法二维码"}, 504)
                    return
                except Exception as exc:
                    self._json({"ok": False, "error": "二维码扫描失败：%s" % exc}, 503)
                    return
                self._json({"ok": True, "task_code": task.as_dict(),
                            "note": "仅调试扫码；赛时 /run 到二维码站自行扫码"})
            elif self.path.startswith("/task_code"):
                task = routine.task_code()
                self._json({"ok": True, "task_code": task.as_dict() if task else None})
            elif self.path.startswith("/ping"):
                self._json({"ok": True})
            elif self.path.startswith("/routine"):
                # 场景序列状态（只读）：running/step/total/done/error/observations。
                self._json({"ok": True, "routine": routine.snapshot()})
            elif self.path.startswith("/align_history"):
                # 站点精定位历史（只读）：每趟 0x3B 一条，含首次修正量 df0/dr0 = 该程走偏量。
                # 跨轮次误差辨识（腿间系统漂移/航向偏差）的样本源；有界 400 条，先进先出。
                hist = list(bridge.align_history)
                self._json({"ok": True, "count": len(hist),
                            "items": [{"age_s": time.time() - h["at"],
                                       "code": h.get("code"), "iters": h.get("iters"),
                                       "du_px": h.get("du_px"), "dv_px": h.get("dv_px"),
                                       "df0_mm": h.get("df0_mm"), "dr0_mm": h.get("dr0_mm"),
                                       "note": h.get("note")} for h in hist]})
            elif self.path.startswith("/rawlog"):
                # ESP32 串口文字日志（printf）：命令 ACK 了但底盘不动时看这里。
                # ?tail=N 只取最后 N 行（默认 200）：整环可达 2 万行/近 1MB，
                # 一次性取回会把 HTTP 线程占住好几秒（2026-10-29 实测 4~7s）。
                tail = 200
                try:
                    if "tail=" in self.path:
                        tail = max(1, min(5000, int(self.path.split("tail=", 1)[1].split("&", 1)[0])))
                except Exception:
                    tail = 200
                snap = bridge.snapshot(include_raw=True, raw_tail=tail)
                self._json({"ok": True, "bytes": snap["raw"]["bytes"],
                            "total_lines": snap["raw"]["total_lines"],
                            "lines": snap["raw"]["lines"]})
            elif self.path.startswith("/esp/state"):
                if not self._esp_enabled():
                    self._json({"error": "not found"}, 404)
                    return
                self._json({"ok": True, "esp": flash.snapshot()})
            elif self.path.startswith("/esp/log"):
                if not self._esp_enabled():
                    self._json({"error": "not found"}, 404)
                    return
                self._json({"ok": True, "lines": flash.full_log(),
                            "path": flash.snapshot()["log_path"]})
            elif self.path.startswith("/screenshot"):
                path = panel.request_shot() if panel else None
                if path:
                    self._json({"ok": True, "path": path})
                else:
                    self._json({"ok": False, "error": "无界面或截图失败"}, 503)
            elif self.path == "/" or self.path.startswith("/?"):
                self._json({"ok": True, "app": params.APP_NAME,
                            "version": params.APP_VERSION,
                            "endpoints": ["GET /status", "GET /ping", "GET /rawlog",
                                          "GET /align_history", "GET /routine", "GET /task_code",
                                          "GET /screenshot",
                                          "GET /esp/state", "GET /esp/log",
                                          "GET /qr_scan", "POST /run", "POST /task_code",
                                          "POST /goto", "POST /routine",
                                          "POST /fallback_station", "POST /calibrate",
                                          "POST /move", "POST /turn", "POST /stop",
                                          "POST /imu_calib", "POST /gyro_scale",
                                          "POST /align_station", "POST /turn_meas",
                                          "POST /servo",
                                          "POST /servo_us", "POST /arm_move_mm",
                                          "POST /arm_calibrate", "POST /arm_scan",
                                          "POST /arm_visual_center", "POST /arm_release",
                                          "POST /arm_limits", "POST /arm_pos",
                                          "POST /arm_cam", "POST /chain_map",
                                          "POST /manip", "POST /locate_start",
                                          "POST /esp/firmware", "POST /esp/flash",
                                          "POST /esp/abort"]})
            else:
                self._json({"error": "not found"}, 404)

        def do_POST(self):
            bridge.count_http()

            # ── 桥内烧录：上传固件（raw 二进制 body，不解析 JSON）──
            if self.path.startswith("/esp/firmware"):
                if not self._esp_enabled():
                    self._json({"error": "not found"}, 404)
                    return
                data = self._raw_body()
                if data is None:
                    self._json({"ok": False, "error": "body 为空或超过 %d 字节"
                                % params.FLASH_MAX_UPLOAD,
                                "hint": "POST 原始固件字节（Content-Type: application/octet-stream）"},
                               400)
                    return
                try:
                    info = flash.store_firmware(data)
                except Exception as exc:
                    self._json({"ok": False, "error": "%s" % exc}, 400)
                    return
                self._json({"ok": True, "firmware": info,
                            "note": "接下来 POST /esp/flash 开始烧录"})
                return

            if self.path.startswith("/esp/flash"):
                if not self._esp_enabled():
                    self._json({"error": "not found"}, 404)
                    return
                body = self._body()
                if body is None:
                    self._json({"error": "bad JSON body"}, 400)
                    return
                try:
                    address = body.get("address") or params.FLASH_ADDRESS
                    baud = int(body.get("baud") or params.FLASH_BAUD)
                except Exception:
                    self._json({"error": "bad address/baud"}, 400)
                    return
                started, why = flash.start(address=address, baud=baud)
                if not started:
                    self._json({"ok": False, "error": why}, 409)
                    return
                self._json({"ok": True, "started": True, "address": address, "baud": baud,
                            "note": "进度轮询 GET /esp/state；esp 复位会重枚举串口，桥自动重连"})
                return

            if self.path.startswith("/esp/abort"):
                if not self._esp_enabled():
                    self._json({"error": "not found"}, 404)
                    return
                done, why = flash.abort()
                self._json({"ok": bool(done), "error": why}, 200 if done else 409)
                return

            body = self._body()
            if body is None:
                self._json({"error": "bad JSON body"}, 400)
                return

            # ── 序列忙保护（Lead 2026-10-25 事故后裁决）────────────────────────
            # 序列/长动作执行期间，任何会向固件发帧的 POST 一律 409 + rejected_by=concurrency，
            # **不发帧、不排队**；只放行 /stop（急停，不调用 send 之外的路径）。
            # 目的：杜绝「0x1B 阻塞动作期间的命令在动作结束后被固件队列依次执行」的跑偏路径。
            # 忙的两种载体：sequence.SEQ_LOCK（/goto 调试通路，同步执行）与本机序列执行器
            # routine.Routine（/run 赛时一键 + /routine 调试序列，异步线程）。同一保护语义。
            if ((sequence.is_active() or routine.is_running())
                    and not any(self.path.startswith(p) for p in _SEQ_BUSY_EXEMPT_POST)):
                self._json({"ok": False, "rejected_by": "concurrency",
                            "error": "桥序列/长动作执行中：并发命令已拒绝（未发任何帧）；"
                                     "等 ARRIVED/序列结束后再下发"}, 409)
                return

            if self.path.startswith("/task_code"):
                # 手动调试入口（赛时由二维码站扫码，不依赖此接口）；
                # 只解析/保存，不发帧、不启动任务。
                try:
                    task = routine.set_task_code(str(body.get("task_code", "")))
                except Exception as exc:
                    self._json({"ok": False, "error": "任务码非法：%s" % exc}, 400)
                    return
                self._json({"ok": True, "task_code": task.as_dict()})
                return

            if self.path.startswith("/routine"):
                # POST /routine {"name":"seq1"}：启动一条桥本机序列（一次触发、本地执行）。
                # 状态用 GET /routine 查；观测来自协议帧（0x3B 站点精定位结果），不是文本日志。
                try:
                    name = str(body.get("name", "seq1"))
                    st = routine.start(bridge, name)
                except routine_mod.RoutineError as exc:
                    self._json({"ok": False, "error": str(exc)}, 409)
                    return
                self._json({"ok": True, "routine": st})
                return

            if self.path.startswith("/run"):
                # 赛时一键启动（唯一赛时执行入口）：body {"zone":1|2[,"mode":"fallback"]}。
                # 桥只做两件事：校验 zone/mode、确认没有并发序列；随后在本机线程里按
                # planner.mission_station_sequence(zone)（站点序列唯一来源）逐站发
                # 0x1B FALLBACK_GOTO_STATION 并等 ARRIVED。站间运动（固定走廊路网）全在 ESP32；
                # 桥**不规划路径、不读计划、不生成 plan_id、不发 0x07/0x08**。
                # 立即返回，进度轮询 GET /routine。
                try:
                    zone = int(body.get("zone"))
                except (TypeError, ValueError):
                    zone = None
                if zone not in params.ZONES:
                    self._json({"ok": False,
                                "error": 'bad body: {"zone":1|2}（启停区 1 或 2）'}, 400)
                    return
                # 站间运动只剩 0x1B：mode 缺省即 fallback；race（原 0x1A GOTO_STATION）已废弃，
                # 显式拒绝而不是静默降级——静默降级会让"以为在跑全图规划"的人看到车按保底走。
                mode = str(body.get("mode", "fallback"))
                if mode != "fallback":
                    self._json({"ok": False,
                                "error": 'bad body: {"mode":"fallback"}'
                                         '（race/0x1A 已废弃：站间运动只有 0x1B 保底固定走廊路网）'},
                               400)
                    return
                if routine.is_running():
                    self._json({"ok": False, "rejected_by": "concurrency",
                                "error": "已有序列在跑：%s（并发 /run 被拒，未下发任何命令）"
                                         % routine.snapshot().get("name")}, 409)
                    return
                try:
                    st = routine.start(bridge, "fallback", zone=zone)
                except routine_mod.TaskCodeError as exc:
                    self._json({"ok": False, "error": "任务码非法：%s" % exc}, 400)
                    return
                except routine_mod.RoutineError as exc:
                    self._json({"ok": False, "rejected_by": "concurrency",
                                "error": str(exc)}, 409)
                    return
                self._json({"ok": True, "started": True, "mode": "fallback", "zone": zone,
                            "routine": st,
                            "note": "赛时一键：逐站 0x1B（固件固定走廊路网→轴对齐 MOVE_TO/TURN_TO），"
                                    "站内 0x20/0x3A/0x3F；进度轮询 GET /routine，中止用 POST /stop"})
                return

            if self.path.split("?", 1)[0] == "/goto":
                # 调试执行（内核见 app/sequence.py；这是原 POST /run 的语义，行为不变）。
                # 只有逐 step 一条通路：turn/move 原样逐条下发（0x08 TURN_TO / 0x07 MOVE_TO），
                # 每条等一次 ARRIVED。连续路径（0x0C PATH_LEG）已随 0x1A 一并撤除。
                # 注意：这里必须精确匹配 /goto（不用 startswith），否则相邻的
                # /goto... 类路由会被当成 steps 请求吞掉。
                # 长序列会占用本请求（ThreadingHTTPServer，其它接口不受影响），
                # 调用方请给足超时；中途可用 POST /stop 打断（序列会因上下文失效而中止）。
                # reset=False（默认 True）：不重置、从当前已标定位姿续跑——逐段下发用
                # （分段下发时每段单独发，不能每段都把位姿拉回启停区中心）。
                reset = bool(body.get("reset", True))
                try:
                    zone = body["zone"] if reset else body.get("zone")
                    steps = body["steps"]
                except Exception:
                    self._json({"ok": False,
                                "error": 'bad body: {"zone":1|2,'
                                         '"steps":[{"turn":90},{"move":[tx,ty]}],'
                                         '"reset":true}'}, 400)
                    return
                try:
                    result = sequence.run_sequence(
                        bridge, zone, steps,
                        heading_deg=body.get("heading_deg"), speed=body.get("speed"),
                        reset=reset)
                except sequence.SeqError as exc:
                    # 状态类失败 → 409（"当前状态不允许这次下发"）：并发被拒、参数以外的
                    # 前置条件不满足；纯格式错 → 400。
                    msg = str(exc)
                    rejected_by = "concurrency" if "已有序列在执行中" in msg else None
                    code = 409 if rejected_by else 400
                    self._json({"ok": False, "error": msg, "rejected_by": rejected_by}, code)
                    return
                self._json(result, 200 if result.get("ok") else 409)
                return

            if self.path.startswith("/fallback_station"):
                # 单站 0x1B 调试入口：桥只发站点 ID（固定走廊路网在固件里）。
                try:
                    sid = int(body["station_id"])
                except Exception:
                    self._json({"ok": False,
                                "error": 'bad body: {"station_id":0..5}'}, 400)
                    return
                try:
                    result = sequence.run_fallback_goto_station(
                        bridge, sid, speed=body.get("speed"))
                except sequence.SeqError as exc:
                    msg = str(exc)
                    rejected_by = "concurrency" if "已有序列在执行中" in msg else None
                    self._json({"ok": False, "error": msg,
                                "rejected_by": rejected_by}, 409 if rejected_by else 400)
                    return
                self._json(result, 200 if result.get("ok") else 409)
                return

            if self.path.startswith("/calibrate"):
                try:
                    x, y = int(body["x"]), int(body["y"])
                except Exception:
                    self._json({"error": 'bad body: {"x": mm, "y": mm}'}, 400)
                    return
                heading_c = None
                if "heading_deg" in body:
                    try:
                        heading_c = int(round(float(body["heading_deg"]) * 100))
                    except Exception:
                        self._json({"error": "bad heading_deg"}, 400)
                        return
                payload = protocol.pack_calibrate(x, y, heading_c)
                written, acked, status = bridge.send("CALIBRATE(%d,%d)" % (x, y), payload)
                detail = {"calibrated": True}
                if heading_c is None:
                    # 2 参数形态不重定义"当前朝向=哪个场地方向"：搬车/ESP32 单独复位后
                    # 留着固定航向偏差，此时发 TURN_TO/MOVE_TO 会整体偏（实测翻车）。
                    detail["warning"] = (
                        "未带 heading_deg：只播位置，未重定义航向零点。"
                        "运动前必须 GET /status 确认 yaw ≈ 期望朝向（期望 %d° 就再发带 "
                        "heading_deg 的标定，或确认 boot 时车头已朝向该方向）"
                        % int(body.get("expect_deg", 180)))
                    bridge.log("标定未带 heading_deg：航向零点未重定义（运动前需自检 yaw）")
                else:
                    detail["heading_deg"] = heading_c / 100.0
                self._reply_cmd("calibrate", written, acked, status,
                                detail, "ESP32 拒绝标定（帧格式错误？）")
                return

            if self.path.startswith("/radar_duty"):
                # 0x13 雷达 M_CTR 占空比（现场找"单圈轮廓点够多"的工作点）。
                # 转速↔角分辨率此消彼长：采样率恒定 ~4050 点/s，100% → 12.3Hz/1.11°每点，
                # 0% → 7.4Hz/0.66°每点（实测曲线 x3_lidar/README §5）。只写 RAM。
                try:
                    pct = int(body.get("pct"))
                except (TypeError, ValueError):
                    self._json({"ok": False, "error": 'fps body: {"pct":0..100}'}, 400)
                    return
                if not 0 <= pct <= 100:
                    self._json({"ok": False, "error": "pct 需在 0..100"}, 400)
                    return
                written, acked, status = bridge.send(
                    "SET_RADAR_DUTY(%d%%)" % pct, protocol.pack_set_radar_duty(pct))
                self._reply_cmd("radar_duty", written, acked, status,
                                {"requested_pct": pct, "ram_only": True},
                                "ESP32 拒绝设置占空比（旧固件不支持 0x13）")
                return

            if self.path.startswith("/gyro_scale"):
                # 0x12 SET_GYRO_SCALE：运行时改陀螺标度（单值，页面微调用，不用烧录）。
                # 标度 = 物理转角 / 陀螺积分角；只写 RAM，复位回固件宏值。真值看
                # /status.gyro_scale（0x0B 回读），不信本地缓存；范围由固件判定。
                try:
                    scale = float(body["scale"])
                    payload = protocol.pack_gyro_scale(scale)
                except Exception as exc:
                    self._json({"ok": False,
                                "error": 'bad body: {"scale":0.9904}：%s' % exc}, 400)
                    return
                written, acked, status = bridge.send(
                    "SET_GYRO_SCALE(%.4f)" % scale, payload)
                self._reply_cmd("gyro_scale", written, acked, status,
                                {"requested": {"scale": scale},
                                 "applied": bridge.gyro_scale},
                                "ESP32 拒绝设置标度（旧固件不支持 0x12？）")
                return

            if self.path.startswith("/motor_pid"):
                # 0x42 CHASSIS_MOTOR_PID：ZDT 驱动内部速度环 PID（当前支持 op=1 读四轮）。
                try:
                    op = int(body.get("op", 1))
                    payload = protocol.pack_motor_pid(
                        op, int(body.get("addr", 0)), int(body.get("kp", 0)),
                        int(body.get("ki", 0)), int(body.get("kd", 0)))
                except Exception as exc:
                    self._json({"ok": False, "error": "bad body: %s" % exc}, 400)
                    return
                written, acked, status = bridge.send("CHASSIS_MOTOR_PID(op=%d)" % op, payload)
                self._reply_cmd("motor_pid", written, acked, status, {"op": op},
                                "ESP32 拒绝 PID 命令（op 非法/旧固件不支持 0x42？）")
                return

            if self.path.startswith("/servo_us"):
                # 0x2A SERVO_US：脉宽直控（舵机量程标定）。
                # ⚠ 立即生效、无斜坡；本接口用于探"刚动/刚停"的脉宽端点。
                # 标定前请确认该路机械安全（见 docs/机械臂模块设计.md §9.3 C09）。
                try:
                    sid = int(body["id"])
                    us = int(body["us"])
                    payload = protocol.pack_servo_us(sid, us)
                except Exception as exc:
                    self._json({"ok": False,
                                "error": 'bad body: {"id":0~3,"us":500~2500}：%s' % exc},
                               400)
                    return
                written, acked, status = bridge.send(
                    "SERVO_US(%d,%dus)" % (sid, us), payload)
                self._reply_cmd("servo_us", written, acked, status,
                                {"id": sid, "us": us},
                                "ESP32 拒绝脉宽命令（越界/旧固件不支持 0x2A？）")
                return

            if self.path.startswith("/arm_move_mm_pos"):
                # 0x3C ARM_MOVE_MM_POS：位置模式到臂系**绝对** mm（调试/标定用）。
                # 与 /arm_move_mm 的准入判据完全相同，差别只在逼近方式（本层每拍重算梯形
                # vs 电机内部规划器）；rpm=0 用固件默认。只受理绝对位置，避免两种模式
                # 各读一次实测位置当基准、把基准抖动混进对比。
                try:
                    axis = int(body["axis"])
                    mm = float(body["mm"])
                    rpm = int(body.get("rpm", 0))
                    payload = protocol.pack_arm_move_mm_pos(axis, mm, rpm)
                except Exception as exc:
                    self._json({"ok": False,
                                "error": 'bad body: {"axis":0|1,"mm":0..6553.5,"rpm":0..65535}：%s' % exc},
                               400)
                    return
                written, acked, status = bridge.send(
                    "ARM_MOVE_MM_POS(axis=%d,mm=%.2f,rpm=%d)" % (axis, mm, rpm), payload)
                self._reply_cmd("arm_move_mm_pos", written, acked, status,
                                {"axis": axis, "mm": mm, "rpm": rpm},
                                "ESP32 拒绝位置模式 mm 动作（越软限位/轴离线/在动/未校准）")
                return

            if self.path.startswith("/arm_move_mm"):
                # 0x26 ARM_MOVE_MM：臂唯一运动入口（dir 0=上升 1=降低 2=伸长 3=收回，mm）。
                # mm→计数、软限位、转速全在固件 arm 模块内；上位机不接触计数与方向符号。
                try:
                    dir_id = int(body["dir"])
                    mm = int(body["mm"])
                    payload = protocol.pack_arm_move_mm(dir_id, mm)
                except Exception as exc:
                    self._json({"ok": False,
                                "error": 'bad body: {"dir":0..3,"mm":0..65535}：%s' % exc}, 400)
                    return
                written, acked, status = bridge.send(
                    "ARM_MOVE_MM(dir=%d,mm=%d)" % (dir_id, mm), payload)
                self._reply_cmd("arm_move_mm", written, acked, status,
                                {"dir": dir_id, "mm": mm},
                                "ESP32 拒绝 mm 动作（前置判据不满足：越软限位/轴离线/在动/未校准）")
                return

            if self.path.startswith("/arm_calibrate"):
                # 0x25 ARM_CALIBRATE：完整校准（升降回零→转臂舵机回0→伸缩回零→双轴编码器归零）。
                # ⚠ 固件侧同步阻塞（最长 ~90s）：这里必须给足超时，否则桥先超时而动作还在跑。
                # 结果帧 0x30 → /status.arm_calib（hit/reason/zeroed）。
                written, acked, status = bridge.send(
                    "ARM_CALIBRATE", protocol.pack_arm_calibrate(),
                    timeout=params.ARM_CALIB_TIMEOUT_S)
                self._reply_cmd("arm_calibrate", written, acked, status,
                                bridge.arm_calib,
                                "ESP32 拒绝完整校准（前置判据不满足：轴离线/有轴在动/维护态）")
                return

            if self.path.startswith("/arm_scan"):
                # 0x38 ARM_SCAN：连续扫描（发现器）。只做“发现”，不做任何 u/v 收敛。
                # sub=0 启动 {psi_lo,psi_hi,step_deg,dir}；sub=1 中止；sub=2 读状态（0x39）。
                # 区间必须按**已实测安全区间**给；区间外固件不转（扫描设计 §四）。
                try:
                    sub = int(body.get("sub", 2))
                    if sub == 0:
                        lo = float(body["psi_lo"])
                        hi = float(body["psi_hi"])
                        step = float(body.get("step_deg", 10.0))
                        direction = int(body.get("dir", 1))
                        # 扫描只有"发现"一条路径（单向递增），不对中、不带半径/种子角：
                        # 每发现一个环就地付一次完整对中会让扫描耗时失控。带 "d"/"seed_psi"
                        # 的请求按结构性错误拒绝（对中另有 /arm_visual_center）。
                        if body.get("d") is not None or body.get("seed_psi") is not None:
                            self._json({"ok": False,
                                        "error": "扫描只接受 sub=0/1/2（发现器）：请用 sub=0 扫描，"
                                                 "再按需调用 /arm_visual_center 逐个定位"}, 400)
                            return
                        payload = protocol.pack_arm_scan(
                            0, round(lo * 100), round(hi * 100),
                            round(step * 10), direction)
                    else:
                        payload = protocol.pack_arm_scan(sub)
                except Exception as exc:
                    self._json({"ok": False,
                                "error": "bad body: {\"sub\":0,\"psi_lo\":145,\"psi_hi\":220,"
                                         "\"step_deg\":10,\"dir\":1} 或 {\"sub\":1|2}: %s" % exc}, 400)
                    return
                written, acked, status = bridge.send("ARM_SCAN(%d)" % sub, payload)
                if not written:
                    self._json({"ok": False, "error": "串口未连接"}, 503)
                elif not acked:
                    self._json({"ok": False, "error": "ESP32 无应答（超时）"}, 504)
                else:
                    self._json({"ok": True, "sub": sub,
                                "arm_scan": bridge.snapshot().get("arm_scan"),
                                "note": "0x39：state 0=IDLE 1=STEP 2=SETTLE 3=DONE 4=FAIL；"
                                        "扫描只发现，精确定位另走 /arm_visual_center"})
                return

            if self.path.startswith("/arm_visual_center"):
                # 0x2E ARM_VISUAL_CENTER：视觉伺服对中（抓取前置动作）。
                # ⚠ 非阻塞：sub=0 只把固件状态机拉起来，动作在 ESP32 里跑；
                #   进度/结果靠固件 0x31 回读（=> snapshot["arm_vis"]），
                #   桥**不参与任何控制计算**（公理 A3/A3.1）。
                #   中止一律用 sub=1（等价于停臂 + 相机回 STANDBY）。
                try:
                    sub = int(body.get("sub", 2))
                    psi_deg = body.get("psi_deg")
                    # d = 扫描发现该环时所在的伸出距离（编码器计数）。带了 d ⇒ sub=4，
                    # 对中就在那个半径就地起来；只带角 ⇒ sub=3（预置会把 d 拉回示教值）。
                    d_counts = body.get("d")
                    if psi_deg is not None and sub == 0:
                        sub = 4 if d_counts is not None else 3
                    cdeg = None if psi_deg is None else int(round(float(psi_deg) * 100.0))
                    payload = protocol.pack_arm_visual_center(sub, cdeg, d_counts)
                except Exception as exc:
                    self._json({"ok": False,
                                "error": 'bad body: {"sub":0|1|2}'
                                         '（0=启动 1=中止 2=读状态）'
                                         '或 {"sub":0,"psi_deg":137.19}（指定目标角启动）'
                                         '或 {"sub":0,"psi_deg":137.19,"d":11641}'
                                         '（指定目标角+伸出距离，d<=0 保持当前）：%s' % exc}, 400)
                    return
                written, acked, status = bridge.send("ARM_VISUAL_CENTER(%d)" % sub, payload)
                if not written:
                    self._json({"ok": False, "error": "串口未连接"}, 503)
                elif not acked:
                    self._json({"ok": False, "error": "ESP32 无应答（超时）"}, 504)
                else:
                    self._json({"ok": True, "sub": sub,
                                "arm_vis": bridge.snapshot().get("arm_vis"),
                                "note": "0x31：state/reason/n_rings/iters/u_err/v_err/"
                                        "w_px/ring_no；状态名为固件语义"})
                return

            if self.path.startswith("/chain_map"):
                # POST /chain_map {"ring_for_slot":[环1槽,环2槽,环3槽],"ring_order":[环1序,环2序,环3序]}
                # 语义：ring_for_slot[i]=环 i+1 使用的物料槽；ring_order=任务作业环序。
                # 两项均为 1..3 排列；全流程必须发 6B 原子包，3B 仅旧调试。
                try:
                    mapping = body["ring_for_slot"]
                    order = body.get("ring_order")
                    payload = protocol.pack_chain_map(mapping, order)
                except (KeyError, TypeError, ValueError) as exc:
                    self._json({"ok": False,
                                "error": "需要 ring_for_slot:[环1槽,环2槽,环3槽] 与可选 "
                                         "ring_order:[环1序,环2序,环3序]（各自1..3排列）：%s" % exc},
                               400)
                    return
                written, acked, status = bridge.send("CHAIN_MAP(%s|%s)" % (mapping, order), payload)
                self._reply_cmd("chain_map", written, acked, status,
                                {"ring_for_slot": mapping, "ring_order": order,
                                 "note": "0x3A：链式作业按映射+环序执行"},
                                "ESP32 拒绝环→槽映射（非法排列/旧固件）")
                return

            if self.path.startswith("/display_state"):
                # POST /display_state {"task_code":"156+123+516+231","area":3,"state_a":1,"state_b":0}
                # 0x41 任务码显示装置手动下发：**不动车**，只刷屏，用于台架验证/现场排障。
                # 赛时由 /run 在每步边界自动推送，不需要本接口。
                try:
                    text = body.get("task_code")
                    area = int(body.get("area", protocol.DISPLAY_AREA_UNSET))
                    sa = int(body.get("state_a", 0))
                    sb = int(body.get("state_b", 0))
                    payload = protocol.pack_display_state(task_code=text, area=area,
                                                          state_a=sa, state_b=sb)
                except (TypeError, ValueError) as exc:
                    self._json({"ok": False, "error": "参数非法：%s" % exc}, 400)
                    return
                written, acked, status = bridge.send(
                    "DISPLAY_STATE(%s A=%d B=%d)" % (protocol.GOTO_STATIONS.get(area, "?"), sa, sb),
                    payload)
                self._reply_cmd("display_state", written, acked, status,
                                {"task_code": text, "area": area, "state_a": sa, "state_b": sb},
                                "ESP32 拒绝显示状态帧（旧固件/长度不符）")
                return

            if self.path.startswith("/raw_palette"):
                # POST /raw_palette {"colors":[c1,c2,c3]}：0x3F 本批三种任务码颜色（各 1..6，互不相同）。
                # 只做调试/台架标定用：赛时由 /run 的 RAW_BATCH 在每批开头发同一条。
                # 相机拿到 palette 后按三色配对定色（单料时不再"第 j 颗=palette[j]"），
                # target_slot 回填的颜色 ID 才稳；不发光靠单帧 LAB 会来回抖。
                try:
                    colors = [int(c) for c in body["colors"]]
                    payload = protocol.pack_raw_palette(colors)
                except (KeyError, TypeError, ValueError) as exc:
                    self._json({"ok": False,
                                "error": "需要 colors:[c1,c2,c3]（各 1..6 且互不相同）：%s" % exc},
                               400)
                    return
                written, acked, status = bridge.send("RAW_PALETTE(%s)" % colors, payload)
                self._reply_cmd("raw_palette", written, acked, status,
                                {"colors": colors},
                                "ESP32 拒绝 palette（非法颜色/旧固件）")
                return

            if self.path.startswith("/locate_start"):
                # POST /locate_start {"ring_no":0..3[,"action":6|8]}：**生产三环定位的计时入口**。
                # 默认 action=8（LOCATE_RINGS：一次扫描交付最多 3 个互异位姿）——
                # 这是三环批量定位的生产入口；显式 {"action":6} 仍走原 PICK_ONBOARD
                # （一次扫描只消费第 1 个位姿、接着搬运放料），留作 A/B 对照臂，
                # 不静默改掉任何既有语义。
                # 只多记一笔触发时刻供 T_loc 归零（T_loc = 固件 [T] LOC_END − 本端点 t0）。
                # 不新增任何超时/重试/失败判据：结果仍由 0x29 事件 +
                # snapshot["action_result"] 表达，[T] 行见 snapshot["locate_log"]。
                try:
                    ring_no = int(body.get("ring_no", 0))
                    if not 0 <= ring_no <= 3:
                        raise ValueError("ring_no 需 0..3")
                    action = int(body.get("action", MANIP_ACTION_LOCATE_RINGS))
                    if action not in (MANIP_ACTION_PICK_ONBOARD, MANIP_ACTION_LOCATE_RINGS):
                        raise ValueError("action 只能是 6(PICK_ONBOARD) 或 8(LOCATE_RINGS)")
                    payload = protocol.pack_manip_action(action, ring_no)
                except Exception as exc:
                    self._json({"ok": False,
                                "error": 'bad body: {"ring_no":0..3,'
                                         '"action":6|8}'
                                         '（0=任一环 1..3=指定环）：%s' % exc}, 400)
                    return
                t0 = time.time()
                written, acked, status = bridge.send(
                    "MANIP_ACTION(%d,%d)" % (action, ring_no), payload)
                # 只有真正写进串口才登记会话：否则会留下一个永远等不到 [T] 的 t0。
                if written:
                    mono0 = time.monotonic()
                    with bridge._lock:
                        bridge.locate = {
                            "ring_no": ring_no, "action": action,
                            "cmd": "MANIP_ACTION(%d,%d)" % (action, ring_no),
                            "t0": t0, "mono0": mono0, "at": t0}
                        # 每次触发往时间线里插一条**宿主侧**标记（前缀 [TL] 与固件的
                        # [T] 区分），而不是清空。[T] 行只有固件 millis()（本地时基），
                        # 三环总耗时 = 末环 LOC_END − 首环触发，必须保留跨环时间线；
                        # 解析方按最后一条 [TL] 切窗口即可，历史证据也不丢。
                        # 标记里带上实际 action，便于核查"这一轮走的是 8 还是 6"。
                        bridge.locate_log.append({
                            "mono": mono0, "at": t0, "host": True,
                            "line": "[TL] LOCATE_START ring=%d action=%d cmd=%s" % (
                                ring_no, action, "MANIP_ACTION(%d,%d)" % (
                                    action, ring_no))})
                self._reply_cmd("locate_start", written, acked, status,
                                {"ring_no": ring_no, "action": action, "param": ring_no,
                                 "trigger": "MANIP_ACTION(%d,%d)" % (action, ring_no),
                                 "t0": t0,
                                 "note": "T_loc 数据看 GET /status 的 locate/locate_log（固件 [T] 行）"},
                                "ESP32 拒绝定位启动（未校准/离线/轴忙/构型非法）")
                return

            if self.path.startswith("/manip"):
                # 0x20 MANIP_ACTION [action][param]：取放原子动作。
                # ⚠ 结果**不是**这里的 ok：ok 只代表命令写进串口且固件给了 ACK。
                #   真正的完成/失败由固件 0x29 ACTION_RESULT 事件上报，
                #   轮询 GET /status 的 snapshot["action_result"] 取。
                #   固件侧整条时序/安全网本地闭环（设计 §二/§四），桥不参与计算。
                try:
                    action = int(body["action"])
                    param = int(body.get("param", 0))
                    payload = protocol.pack_manip_action(action, param)
                except Exception as exc:
                    self._json({"ok": False,
                                "error": 'bad body: {"action":1..10,"param":0..255}'
                                         '（1 车载盘取料 2 放环 3 码垛 4 收拢 5 回零'
                                         ' 6 车载取放 7 链式取放 8 三环定位 9 原料取料装车 10 原料纯定位）：%s' % exc}, 400)
                    return
                written, acked, status = bridge.send(
                    "MANIP_ACTION(%d,%d)" % (action, param), payload)
                self._reply_cmd("manip", written, acked, status,
                                {"action": action, "param": param},
                                "ESP32 拒绝（旧固件不支持 0x20？）")
                return

            if self.path.startswith("/arm_release"):
                # 0x37 ARM_RELEASE：维护态失能/恢复。用途是让人手直接搬动机构，
                # 故意不受运动前置判据限制（与 0x02 STOP 同级的出口）。
                try:
                    state = int(body.get("state", 1))
                    payload = protocol.pack_arm_release(state)
                except Exception as exc:
                    self._json({"ok": False,
                                "error": 'bad body: {"state":0|1}（1=失能 0=恢复）：%s' % exc},
                               400)
                    return
                written, acked, status = bridge.send(
                    "ARM_RELEASE(%d)" % state, payload)
                self._reply_cmd("arm_release", written, acked, status, {"state": state},
                                "ESP32 拒绝（旧固件不支持 0x37？）")
                return

            if self.path.startswith("/arm_limits"):
                # 0x2B ARM_LIMITS：台架实测软限位全旁路（RAM，ESP32 复位恢复默认）。
                # 用途：人工把机构开到机械极限做实测；恢复只需 {"bypass":0} 或让 ESP32 复位。
                # 默认 0=安全默认，必须显式 bypass=1 才旁路（危险方向不做默认值）。
                try:
                    bypass = int(body.get("bypass", 0))
                    payload = protocol.pack_arm_limits(bypass)
                except Exception as exc:
                    self._json({"ok": False,
                                "error": 'bad body: {"bypass":0|1}（1=解除软限位 0=恢复）：%s' % exc},
                               400)
                    return
                written, acked, status = bridge.send(
                    "ARM_LIMITS(%d)" % bypass, payload)
                self._reply_cmd("arm_limits", written, acked, status, {"bypass": bypass},
                                "ESP32 拒绝（旧固件不支持 0x2B？）")
                return

            if self.path.startswith("/arm_pos"):
                # 0x27 ARM_POS：只读遥测（标定必需——0x36 位置应答在事件层被静默）。
                # 查询后应答帧 0x28 由 reader 收录进 snapshot["arm_pos"]。
                try:
                    axis = int(body["axis"])
                    payload = protocol.pack_arm_pos(axis)
                except Exception as exc:
                    self._json({"ok": False,
                                "error": 'bad body: {"axis":0|1}（0=升降#5 1=伸缩#6）：%s' % exc},
                               400)
                    return
                written, acked, status = bridge.send("ARM_POS(%d)" % axis, payload)
                if not written:
                    self._json({"ok": False, "error": "串口未连接"}, 503)
                elif not acked:
                    self._json({"ok": False, "error": "ESP32 无应答（超时）"}, 504)
                else:
                    # ⚠ 必须按 axis 匹配后再返回：reader 先放行 ACK、后解析 0x28，
                    # 直接读快照会拿到上一次请求那条轴（实测交替 14 次错 5 次）。
                    ap = bridge.wait_arm_pos(axis)
                    self._json({"ok": True, "axis": axis,
                                "arm_pos": ap,
                                "axis_matched": bool(ap and ap.get("axis") == axis),
                                "note": "arm_pos 为固件 0x28 回读；flags: bit0 在线 bit1 运动中 bit2 故障"})
                return

            if self.path.startswith("/station_heading"):
                # 0x17 站点三环线航向订正：前置 0x20 MANIP_ACTION(8) 三环批量定位。
                # ACK 只代表命令已受理；完成看 0x09 ARRIVED(reason=1)，失败 reason=2。
                try:
                    hd = float(body["heading_deg"])
                    ref = body.get("ref_psi_deg")
                    payload = protocol.pack_station_heading(
                        int(round(hd * 100.0)),
                        None if ref is None else int(round(float(ref) * 100.0)))
                except Exception as exc:
                    self._json({"ok": False,
                                "error": 'bad body: {"heading_deg": 0..359.99}：%s' % exc}, 400)
                    return
                written, acked, status = bridge.send(
                    "STATION_HEADING(%.2f)" % hd, payload)
                self._reply_cmd("station_heading", written, acked, status,
                                {"heading_deg": hd,
                                 "note": "完成看 ARRIVED(reason=1)；失败 reason=2（环不足/量测不合格）"},
                                "ESP32 拒绝航向订正（旧固件/参数非法）")
                return

            if self.path.startswith("/turn_meas"):
                # 0x18 STATION_TURNMEAS：转向误差标定（只量测不动车、不改位姿）。
                #   op=0 建参考点集（一次实验只做一次）
                #   op=1 量测 → 0x3E（dpsi/dx/dy/rmse），样本进 /status.turn_history
                # 前置：0x20 action=8 三环定位已完成；实验期不得发 0x06（会重置 KF）。
                try:
                    op = int(body.get("op", 1))
                    payload = protocol.pack_station_turnmeas(op)
                except Exception as exc:
                    self._json({"ok": False,
                                "error": 'bad body: {"op":0|1}：%s' % exc}, 400)
                    return
                written, acked, status = bridge.send(
                    "STATION_TURNMEAS(op=%d)" % op, payload)
                self._reply_cmd("turn_meas", written, acked, status,
                                {"op": op,
                                 "note": "op=1 的结果看 /status.turnmeas 与 turn_history（0x3E）"},
                                "ESP32 拒绝转向误差量测（环不足/旧固件）")
                return

            if self.path.startswith("/arm_observe"):
                # 0x16 前置：把臂摆到标定观测位姿（J/参考像素只在该位姿成立）。
                # 单独入口，供验收工具/人工在 0x16 之前显式调用；幂等、从任意位姿进入都安全。
                try:
                    info = routine_mod.arm_observe(bridge)
                except Exception as exc:
                    self._json({"ok": False, "error": "arm_observe 失败: %s" % exc}, 500)
                    return
                self._json({"ok": True, "arm_observe": info})
                return

            if self.path.startswith("/align_station"):
                # 0x16 STATION_ALIGN：站点精定位闭环（到站后按环心像素微调底盘，验收 1cm）。
                # op=0 启动后固件阻塞执行，结果看 0x3B（snapshot["station_align"]）。
                # 参数立即生效、不持久化（复位回固件 chassis/Chassis_Config.h 默认值）。
                try:
                    op = int(body.get("op", 0))
                    if op == 1:
                        p = int(body["param"])
                        v = float(body["value"])
                        payload = protocol.pack_station_align(1, p, v)
                    else:
                        payload = protocol.pack_station_align(op)
                except Exception as exc:
                    self._json({"ok": False,
                                "error": 'bad body: {"op":0|2} 或 {"op":1,"param":0,"value":0.0}：%s' % exc}, 400)
                    return
                written, acked, status = bridge.send(
                    "STATION_ALIGN(op=%d)" % op, payload)
                self._reply_cmd("align_station", written, acked, status,
                                {"op": op},
                                "ESP32 拒绝（旧固件不支持 0x16？）")
                return

            if self.path.startswith("/arm_cam"):
                # 0x2F ARM_CAM_CTL：臂端相机链路控制。P1 只开 sub=0（抓帧模式），
                # 是 A5"按需接入"的对外开关：非动作窗口必须回 STANDBY。
                try:
                    mode = int(body["mode"])
                    payload = protocol.pack_arm_cam_ctl(0, mode)
                except Exception as exc:
                    self._json({"ok": False,
                                "error": 'bad body: {"mode":0|1|2}（0=STANDBY 1=PERIODIC 2=ON_DEMAND）：%s' % exc}, 400)
                    return
                written, acked, status = bridge.send(
                    "ARM_CAM_CTL(mode=%d)" % mode, payload)
                self._reply_cmd("arm_cam", written, acked, status,
                                {"mode": mode}, "ESP32 拒绝（旧固件不支持 0x2F？）")
                return

            if self.path.startswith("/servo"):
                # 0x21 舵机直控（操纵子系统 P1 调试通道）：逐路点名动作。
                # 首令跳变提醒：ESP32 上电后该路首条命令全速跳到目标，
                # 调试时首条命令先给中间位（90°）。
                try:
                    sid = int(body["id"])
                    ang = float(body["angle_deg"])
                    payload = protocol.pack_servo_set(sid, ang)  # 越界在此抛错
                except Exception as exc:
                    self._json({"ok": False,
                                "error": 'bad body: {"id":0~3,"angle_deg":0~180}：%s' % exc},
                               400)
                    return
                written, acked, status = bridge.send(
                    "SERVO_SET(%d,%.1f)" % (sid, ang), payload)
                self._reply_cmd("servo", written, acked, status,
                                {"id": sid, "angle_deg": ang},
                                "ESP32 拒绝舵机命令（旧固件不支持 0x21？）")
                return

            if self.path.startswith("/move"):
                try:
                    tx, ty = int(body["tx"]), int(body["ty"])
                    speed = int(body.get("speed", params.DEFAULT_SPEED_MM_S))
                    if not 0 < speed <= 65535:
                        raise ValueError("speed 越界")
                except Exception:
                    self._json({"error": 'bad body: {"tx": mm, "ty": mm, "speed": mm_s}'}, 400)
                    return
                payload = protocol.pack_move_to(tx, ty, speed)
                written, acked, status = bridge.send("MOVE_TO(%d,%d)@%d" % (tx, ty, speed), payload)
                self._reply_cmd("move", written, acked, status,
                                {"tx": tx, "ty": ty, "speed": speed},
                                "ESP32 拒绝移动（未标定？）")
                return

            if self.path.startswith("/turn"):
                try:
                    heading_deg = float(body["heading_deg"])
                except Exception:
                    self._json({"error": 'bad body: {"heading_deg": deg}'}, 400)
                    return
                heading_c = int(round(heading_deg * 100))
                payload = protocol.pack_turn_to(heading_c)
                written, acked, status = bridge.send("TURN_TO(%.2f°)" % heading_deg, payload)
                self._reply_cmd("turn", written, acked, status,
                                {"heading_deg": heading_deg},
                                "ESP32 拒绝转向（未标定？）")
                return

            if self.path.startswith("/imu_calib"):
                # 0x11 陀螺校准：ACK=1 只说明帧已发出，IMU 在不在线看 /rawlog 的
                # "[I] calib resp cmd=0x70 status=1 OK"。车必须完全静止！
                written, acked, status = bridge.send("IMU_GYRO_CALIB", protocol.pack_imu_calib())
                if not written:
                    self._json({"ok": False, "error": "串口未连接"}, 503)
                elif not acked:
                    self._json({"ok": False, "error": "ESP32 无应答（超时）"}, 504)
                else:
                    self._json({"ok": True,
                                "note": "命令已下发；IMU 是否在线请看 GET /rawlog 的 "
                                        "[I] calib resp cmd=0x70 status=1 OK"})
                return

            if self.path.startswith("/stop"):
                written, acked, status = bridge.send("STOP", protocol.pack_stop())
                if not written:
                    self._json({"ok": False, "error": "串口未连接"}, 503)
                elif not acked:
                    self._json({"ok": False, "error": "ESP32 无应答（超时）"}, 504)
                elif status == 1:
                    self._json({"ok": True})
                else:
                    self._json({"ok": False, "error": "STOP已处理取消，但停止帧未全部成功投递；物理停止未确认"}, 503)
                return

            self._json({"error": "not found"}, 404)

        # /status 是 5Hz 轮询接口，逐条打印会把串口日志刷爆。只记非常规请求与错误。
        def log_message(self, fmt, *args):
            msg = fmt % args
            if '"GET /status' in msg or '"GET /ping' in msg:
                return
            print("[http] %s" % msg, flush=True)

    srv = ThreadingHTTPServer((params.HTTP_BIND, params.HTTP_PORT), Handler)
    srv.daemon_threads = True
    return srv