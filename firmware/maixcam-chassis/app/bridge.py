# -*- coding: utf-8 -*-
"""桥核心：ESP32 串口链路 + 状态快照（HTTP 与屏幕界面共用的唯一真相）。

线程模型：
  串口线程（daemon）  发现/重连串口，解析上报帧，维护快照
  HTTP 线程           只读快照；命令一律经 send()（内部串行化）
  界面主线程          只读快照

并发约定：
  _lock      状态快照（RLock：log() 可能在持锁路径里被调用）
  _ser_lock  串口句柄读写
  _ack_lock  最近一条 ACK
  _cmd_lock  一次只允许一条命令在飞 —— 否则并发 /move + /turn 会互相抢 ACK，
             把别人的应答当成自己的结果

维护态（烧录）：hold_port() 关句柄并置 _maintenance，reader 停止抢读与重开；
release_port() 放开，reader 在下一秒自动重连（ESP 复位重枚举换号也能跟上）。
维护期的命令一律拒绝（503），不允许静默写失败。
"""

import glob
import threading
import time
from collections import deque

try:
    import serial
except ImportError:      # 桌面上没有 pyserial 也能起 HTTP（纯离线模式）
    serial = None

from . import params, protocol


class Bridge:
    def __init__(self):
        self._lock = threading.RLock()
        self._ser_lock = threading.Lock()
        self._ack_lock = threading.Lock()
        self._cmd_lock = threading.Lock()
        self._stop = threading.Event()
        self._ser = None
        self._maintenance = False      # 维护态：串口让给烧录，reader 停止抢读/重开
        self._sequence_epoch = 0        # STOP/BOOT/维护/退出使执行上下文失效
        self._port_closed = threading.Event()   # 句柄已真正关闭（烧录方可安全接管）
        self._port_closed.set()                 # 初始无串口 = 已释放
        self._ack = None
        self._rx_buf = b""              # 串口半帧残片（跨读取拼接；只有 reader 线程碰）
        self._crc_seen = 0              # 上次看到的 protocol 链路计数（完整性异常）
        self._crc_log_ts = 0.0          # 完整性日志降频（params.CRC_LOG_S）
        self._thread = None
        self.started_at = time.time()
        self.qr_task_code = None      # 二维码站最近一次合法任务码（屏幕显示用）
        self.status = {"x": 0, "y": 0, "heading_deg": 0.0,
                       "moving": False, "calibrated": False,
                       # 舵机是否已到确定位（0x05 flags bit2）：false ⇒ 雷达外参不成立
                       "radar_pose_ok": False}
        self.link = {"open": False, "port": None, "hint": None,
                     "baud": params.SERIAL_BAUD, "frames": 0, "last_frame_ts": 0.0,
                     "reopens": 0, "last_error": None, "maintenance": False,
                     "driver": (serial is not None)}
        self.boot = None
        self.gyro_scale = None   # 陀螺标度真值（固件 0x0B 回读，不是本地缓存）
        # 雷达障碍物（固件 0x2C/0x2D）：场地系换算与聚类都在 ESP32 做，
        # 桥只缓存"最近一批"结果；一条批次以 0x2D 统计帧收尾。
        #
        # ⚠ complete/batch_seq/truncated 三字段是**给避障用的**（2026-10-06 设计 §4.1）：
        # 0x2C 是多帧，每收到一条就刷新快照（显示要即时）；但"这一批是否收全"只有
        # 0x2D 到了才知道。避障若把半批次当全集，会把"还没上报的障碍"误判成
        # "障碍消失了" ⇒ 必须靠 complete 判定，complete=false 时**不得**据此移除障碍。
        self.radar = None
        self._radar_batch = []
        self._radar_batch_seq = 0      # 只在 0x2D 收尾时 +1（完整批次计数）
        self.arm_pos = None      # 臂轴回读（固件 0x28：位移 mm + 编码器计数）；None=尚未查询过
        self.arm_calib = None    # 完整校准结果（固件 0x30；/arm_calibrate 后即得）
        self.arm_vis = None      # 视觉伺服对中状态（固件 0x31；0x2E 启动后轮询即得）
        self.arm_scan = None     # 连续扫描状态（固件 0x39；0x38 启动/读状态即得）
        self.action_result = None  # 原子动作结果（固件 0x29；事件，非同步 ACK）
        self.station_align = None  # 站点精定位闭环结果（固件 0x3B；0x16 启动后即得）
        # 站点精定位历史（0x3B 逐条追加，有界）：跨轮次误差辨识/收敛判据的样本源。
        # 存在桥里而不是只留最后一帧：重复跑 N 趟时不用外部脚本一直轮询才攒得到样本。
        # ESP32 复位不清空——这是日志不是状态，复位不该丢已有样本（坐标基准另行 /status 看）。
        self.align_history = []
        self.ALIGN_HISTORY_MAX = 400
        self.attitude = None     # 姿态原始观测（固件 0x3D：IMU/轮速两条航向 + 角速率）
        self.shake = None        # 晃动统计（固件 0x44：IMU 加速度窗口 RMS/峰峰值）
        self.motor_pid = {}      # 四轮 ZDT 内部 PID（固件 0x45，按电机号聚合）
        self.turnmeas = None     # 三环点集误差（固件 0x3E；0x18 op=1 后即得）
        # 转向误差样本历史（0x3E 逐条追加，有界）：KF_* 离线标定的样本源。
        # 为什么存在桥里：一次实验 15 个样本、每个 ~60s，外部脚本轮询会漏；且
        # ESP 日志环只有 ~175s，样本的 IMU/轮速通道（[TE] 行）会滚丢。
        # 与 align_history 同口径：ESP32 复位不清空（是日志不是状态）。
        self.turn_history = []
        self.TURN_HISTORY_MAX = 400
        # 定位计时（POST /locate_start）。只记"谁在什么时候触发了生产定位入口"
        # 与桥收到的 [T] 固件日志（time.monotonic 基准），用于算 T_loc；
        # 桥不参与任何控制/判据，也不因此发第二条命令。
        self.locate = None       # 最近一次触发：{"ring_no","t0","mono0","cmd"}
        # 定位计时时间线：固件 [T] 行（getring）与每次触发的宿主标记 [TL]
        # 混排，都带桥本地到达/发生时刻（time.monotonic，抗校时跳变）。
        # 跨环保留（不清空）：三环总耗时 = 末条 LOC_END − 首条 [TL] LOCATE_START。
        self.locate_log = []
        self.arrived = None
        self.cmds = {"sent": 0, "acked": 0, "timeouts": 0, "rejected": 0,
                     "last": None, "last_ts": 0.0}
        self.http_requests = 0
        self.events = deque(maxlen=params.EVENT_KEEP)
        # ESP32 用同一个 USB CDC 打印文字日志，混在帧流里。以前被当噪声丢弃，
        # 结果是"命令 ACK=1 但底盘不动"时无处可查；现在收集起来给 /rawlog 与屏幕。
        self.raw_lines = deque(maxlen=params.RAWLOG_LINES)
        self.raw_bytes = 0
        self._raw_tail = b""    # 未成行的字节（按字节累积，见 _note_raw）

    # ── 生命周期 ──────────────────────────────────────────
    def start(self):
        self._thread = threading.Thread(target=self._reader, daemon=True)
        self._thread.start()
        self.log("桥启动：HTTP :%d，串口 %d baud" % (params.HTTP_PORT, params.SERIAL_BAUD))

    def sequence_epoch(self):
        with self._lock:
            return self._sequence_epoch

    def stop(self):
        with self._lock:
            self._sequence_epoch += 1
        self._stop.set()
        self._drop_serial()

    # ── 日志/事件 ─────────────────────────────────────────
    def clear_qr_task_code(self):
        """新一轮任务开始：清掉上一轮屏幕任务码，避免扫码前显示旧码。"""
        with self._lock:
            self.qr_task_code = None

    def scan_qr(self, on_status=None, stop=None):
        """二维码站调用：阻塞到底盘相机读到合法任务码或 STOP。

        相机/二维码解码只在桥本机进行；不触碰串口命令，也不改变执行上下文。
        """
        from .qr_scan import scan_task_code
        task = scan_task_code(on_status=on_status, stop=stop)
        with self._lock:
            self.qr_task_code = task.as_dict()
        return task

    def log(self, text):
        """写入内存事件环 + stdout（stdout 由 launcher 收进 last_run.log）。"""
        with self._lock:
            self.events.appendleft((time.time(), text))
        print("[bridge] %s" % text, flush=True)

    def count_http(self):
        with self._lock:
            self.http_requests += 1

    # ── 串口 ──────────────────────────────────────────────
    def find_port(self):
        for pattern in params.SERIAL_GLOBS:
            ports = sorted(glob.glob(pattern))
            if ports:
                return ports[0]
        return None

    def _try_open(self):
        if serial is None:
            return
        if self._maintenance:          # 维护期绝不重开（否则会抢走烧录要用的端口）
            return
        port = self.find_port()
        with self._lock:
            self.link["hint"] = port
        if port is None:
            return
        try:
            ser = serial.Serial(port, params.SERIAL_BAUD, timeout=0.1)
        except Exception as exc:
            with self._lock:
                self.link["last_error"] = repr(exc)
            return
        with self._ser_lock:
            self._ser = ser
        with self._lock:
            self.link["open"] = True
            self.link["port"] = port
            self.link["reopens"] += 1
            self.link["last_error"] = None
        self._port_closed.clear()
        self._rx_buf = b""    # 新设备会话：不跨重连拼接残片（防旧半帧吃新帧头）
        self.log("串口已连接 %s @%d" % (port, params.SERIAL_BAUD))

    def _close_ser(self):
        """关串口句柄（只碰 _ser_lock，绝不碰 _lock、绝不长时间阻塞）。

        锁序红线：_lock → _ser_lock 是允许的，_ser_lock → _lock 是死锁路径。
        reader 处理数据时要 _lock，所以任何"持 _ser_lock 再等 _lock"的写法
        都会把桥锁死（v2.1.0 首次实测就是这么卡住的）。
        """
        with self._ser_lock:
            ser, self._ser = self._ser, None
            self._port_closed.set()
        if ser is not None:
            try:
                ser.close()
            except Exception:
                pass

    def _drop_serial(self):
        """关串口并更新对外可见的链路状态（不含长阻塞，仍须在 _lock 之外调用）。"""
        self._close_ser()
        with self._lock:
            self.link["open"] = False
            self.link["port"] = None

    # ── 维护态（把串口让给烧录）──────────────────────────
    def hold_port(self):
        """让出串口：置维护态 + 关句柄（reader 不再抢读/重开）。

        返回 True 表示串口已交给调用方；False 表示当前没有可让出的串口
        （没接 ESP32 / 节点还没出现），调用方应据此报错而不是盲烧。
        锁纪律：_lock 内只置标志，关闭动作在锁外做 —— 否则与 reader 成环死锁。
        """
        with self._lock:
            if not self._maintenance and self._ser is None:
                return False
            self._sequence_epoch += 1
            self._maintenance = True
            self.link["maintenance"] = True
            self.link["open"] = False            # 句柄即将关闭：对外状态同步如实
            self.link["port"] = None
            self.link["last_frame_ts"] = 0.0     # 帧龄失效：connected 如实变 false
        with self._ack_lock:
            self._ack = None
        self._close_ser()
        self.log("串口已让出给烧录（维护态）")
        return True

    def release_port(self):
        """收回串口：解除维护态，reader 会在下一次循环自动重连。"""
        with self._lock:
            if not self._maintenance:
                return False
            self._maintenance = False
            self.link["maintenance"] = False
        self.log("串口维护态解除，等待重连")
        return True

    def wait_port_closed(self, timeout=3.0):
        """等句柄真正关闭（烧录方据此确认可以安全抢占串口）。"""
        return self._port_closed.wait(timeout)

    def _reader(self):
        buf = b""
        while not self._stop.is_set():
            with self._ser_lock:
                ser = self._ser
            if ser is None:
                if self._maintenance:
                    # 串口被让出去了：不扫描、不重开，等 release_port() 放开
                    self._stop.wait(params.SERIAL_RETRY_S)
                    continue
                if self.find_port() is None:
                    with self._lock:
                        self.link["hint"] = None
                self._try_open()
                self._stop.wait(params.SERIAL_RETRY_S)
                continue
            try:
                data = ser.read(4096)
            except Exception as exc:
                # 维护期是我们主动关的句柄，reader 这边的 read 报错属预期噪声，不刷事件
                if self._maintenance:
                    self._drop_serial()
                    self._stop.wait(params.SERIAL_RETRY_S)
                    continue
                with self._lock:
                    self.link["last_error"] = repr(exc)
                self.log("串口读失败，准备重连：%r" % (exc,))
                self._drop_serial()
                self._stop.wait(params.SERIAL_RETRY_S)
                continue
            with self._lock:
                maint = self._maintenance
            if maint:
                # 维护态：read 已返回，此处不持任何锁，安全关闭后交出串口
                self._drop_serial()
                continue
            if not data:
                continue
            self._consume(data)

    def _consume(self, data):
        """吃一段串口字节：ACK → _ack、上报帧 → 快照、其余字节 → rawlog。

        **唯一解析入口**：reader 线程与主机回归（tests/host/test_proto_cross.py 喂
        混合流）都走这里，回归不复制任何解析逻辑。

        为什么单趟（2026-10-28 实机回归）：旧写法先 extract_ack（到处找 AA 03 01 再
        删 5 字节）、再 split_reports_ex（按 15B/整段吞）——ACK 与文本行会互相踩：
        候选帧整段吞掉会把后面的文本行换行符、ACK、ARRIVED 一起吃，症状是只有
        10/50Hz 的 0x05/0x3D 活着。现在文本字节永不丢、帧永不互相吞。
        """
        self._rx_buf += data
        frames, acks, junk, self._rx_buf = protocol.split_stream_ex(self._rx_buf)
        if junk:
            self._note_raw(junk)
        if acks:
            with self._ack_lock:
                self._ack = acks[-1]     # 只留最新一条：send() 等的是"刚发出那条"
        self._note_link_integrity()
        for frame in frames:
            self._on_report(frame)
        return len(frames)

    def _note_link_integrity(self):
        """帧完整性告警（降频）：CRC 失败/非法 len/坏 ACK 只计数丢帧，5s 最多一行。

        为什么要留痕：错帧丢弃只保证"不把垃圾当数据"，但链路真的在丢字节这件事
        必须看得见（实测现象 = /status 出现 (2250,43533) 这类值）。逐帧打印会刷屏，
        所以按计数变化 + 时间门限降频。
        同一份计数也出现在 /status.serial.integrity，排障不用再猜"ACK 到底来没来"。
        """
        st = protocol.link_stats()
        errs = st["crc_err"] + st["bad_len"] + st["ack_crc_err"]
        if errs == self._crc_seen:
            return
        now = time.time()
        if now - self._crc_log_ts < params.CRC_LOG_S:
            return          # 计数留到下一个窗口一起报（_crc_seen 不推进）
        delta = errs - self._crc_seen
        self._crc_seen = errs
        self._crc_log_ts = now
        self.log("USB 帧完整性：丢弃 %d 帧（CRC %d / 非法 len %d / 坏 ACK %d，累计 %d；"
                 "已收 ACK %d 帧、文本 %d 字节）"
                 % (delta, st["crc_err"], st["bad_len"], st["ack_crc_err"], errs,
                    st["ack_frames"], st["rx_text_bytes"]))

    def _note_raw(self, data):
        """把帧流里的非帧字节当 ESP32 的文字日志收下来（按行切，环形保留）。

        ⚠ **按字节累积、整行再解码**：串口一次 read 常把多字节 UTF-8 汉字劈成两半，
        逐块 decode 会把行尾汉字变成替换符（实测症状：中文日志行残缺成 "（CRC 3\ufffd\ufffd\ufffd"）。
        """
        with self._lock:
            self.raw_bytes += len(data)
        pending = self._raw_tail + data
        lines = pending.split(b"\n")
        self._raw_tail = lines.pop()[-params.RAWLOG_TEXT_MAX:]
        if not lines:
            return
        now = time.time()
        decoded = [ln.decode("utf-8", errors="replace") for ln in lines]
        with self._lock:
            for line in decoded:
                line = line.rstrip("\r").rstrip()
                if not line:
                    continue
                self.raw_lines.append((now, line[:params.RAWLOG_LINE_MAX]))
                # 复位/崩溃现场必须落盘：raw_lines 是内存环，桥一重启/ESP 一复位就没了。
                # 只认强特征行，避免把正常 [M]/[K]/[AC] 日志刷进事件串流。
                if ("Guru Meditation" in line or "Backtrace:" in line
                        or line.startswith("rst:0x") or " abort() was called" in line
                        or "assert failed" in line or "Task watchdog got triggered" in line
                        or "Interrupt wdt" in line or "stack overflow" in line):
                    self.log("[esp] %s" % line[:params.RAWLOG_LINE_MAX])
                # 固件拒绝执行的现场（0x1B 走不通就打 "[F!]"）：必须同时上屏 + 落 stdout。
                # 只在 raw_lines 内存环里的话，桥一重启/一部署就没了（2026-11-03 实测踩过：
                # 扫码后"车不动"，重启取日志时 [F!] 已被冲掉，只能靠猜）。
                elif line.startswith("[F!") or line.startswith("[AV!"):
                    self.log("[esp] %s" % line[:params.RAWLOG_LINE_MAX])
                # [T] 是定位计时埋点（getring）：单独留一份带**单调钟**时间戳的
                # 副本。串口行只有固件 millis()（本地时基），跨机换算必须配桥的
                # 到达时刻；用 time.monotonic 记账不受系统校时影响。
                if line.startswith("[T]"):
                    self.locate_log.append({
                        "mono": time.monotonic(), "at": now,
                        "line": line[:params.RAWLOG_LINE_MAX]})
                    if len(self.locate_log) > params.LOCATE_LOG_KEEP:
                        del self.locate_log[:-params.LOCATE_LOG_KEEP]

    def _on_report(self, frame):
        r = protocol.parse_report(frame)
        now = time.time()
        with self._lock:
            self.link["frames"] += 1
            self.link["last_frame_ts"] = now
            if r["kind"] == "arm_calib":
                self.arm_calib = dict(r); self.arm_calib["at"] = now
            elif r["kind"] == "arm_vis":
                self.arm_vis = dict(r); self.arm_vis["at"] = now
            elif r["kind"] == "arm_scan":
                self.arm_scan = dict(r); self.arm_scan["at"] = now
            elif r["kind"] == "station_align":
                # 站点精定位闭环结果（0x3B）：code=0 才算进了精度带；
                # 其它 code 是如实上报的失败/边界，调用方按 note 判，不要当成功。
                # df0/dr0 = 首次修正量（车体系 mm）= 这一程走偏量，跨轮次样本就是它。
                self.station_align = dict(r); self.station_align["at"] = now
                self.align_history.append(dict(r, at=now))
                if len(self.align_history) > self.ALIGN_HISTORY_MAX:
                    del self.align_history[:len(self.align_history) - self.ALIGN_HISTORY_MAX]
            elif r["kind"] == "attitude":
                # 姿态原始观测（0x3D）：每条都留最新；这是"静止是否还在爬"这类
                # 零偏问题的唯一时间序列来源，桥只存不算。
                self.attitude = dict(r); self.attitude["at"] = now
            elif r["kind"] == "motor_pid":
                # 四轮 PID：两帧拼一台，按 idx 聚合（统一读取接口）。
                slot = self.motor_pid.setdefault(int(r["idx"]), {})
                if r.get("sub") == 0:
                    slot["kp"] = r["kp"]; slot["ki"] = r["ki"]
                else:
                    slot["kd"] = r["kd"]
                slot["at"] = now
            elif r["kind"] == "shake":
                # 晃动统计（0x44）：IMU 加速度口径，作为 ZDT PID 调参的反馈源。
                self.shake = dict(r); self.shake["at"] = now
            elif r["kind"] == "turnmeas":
                # 转向误差样本（0x3E）：dpsi/dx/dy/rmse（0x18 op=1 的刚体拟合结果）。
                # valid=False 照样入历史：那是固件如实上报的拟合失败，不能伪装成成功。
                self.turnmeas = dict(r); self.turnmeas["at"] = now
                self.turn_history.append(dict(r, at=now))
                if len(self.turn_history) > self.TURN_HISTORY_MAX:
                    del self.turn_history[:len(self.turn_history) - self.TURN_HISTORY_MAX]
            elif r["kind"] == "action_result":
                # 原子动作结果（0x29）：action=MANIP_ACTION 段，result 见固件
                # manip_result_t（0=OK 1=TIMEOUT 2=ARM_ERR 3=BAD_PARAM 4=INTERNAL）。
                # 这是事件不是同步 ACK —— /manip 回 ok 只代表命令写进去了。
                # 后两个字段 = 命题要的"抓取正确次数/放置正确次数"（固件 0x29 携带，旧固件没有 ⇒ 0）。
                self.action_result = {"action": r["action"], "result": r["result"],
                                      "grasp_ok": int(r.get("grasp_ok", 0)),
                                      "place_ok": int(r.get("place_ok", 0)),
                                      "at": now}
            elif r["kind"] == "arm_pos":
                # 臂轴回读（0x28）：位移 mm + 编码器计数 + 在线/运动/故障/已校准。
                self.arm_pos = {"axis": r["axis"], "present": r["present"],
                                "busy": r["busy"], "failed": r["failed"],
                                "calibrated": r["calibrated"],
                                "pos": r["pos"], "pos_mm": r["pos_mm"],
                                "at": now}
            elif r["kind"] == "status":
                self.status.update(x=r["x"], y=r["y"], heading_deg=r["yaw_deg"],
                                   moving=r["moving"], calibrated=r["calibrated"],
                                   radar_pose_ok=r.get("radar_pose_ok", False))
            elif r["kind"] == "gyro_scale":
                self.gyro_scale = {"scale": r["scale"], "at": now}
                self.log("陀螺标度（固件真值）scale=%.4f" % r["scale"])
            elif r["kind"] == "obstacle":
                # idx==0 起新的一批；同时立刻发布（显示要即时，不依赖统计帧到达）
                if r["idx"] == 0 or self.radar is None:
                    self._radar_batch = []
                if len(self._radar_batch) < 16:      # 一批最多 16 条（正常 ≤4）
                    self._radar_batch.append({
                        "idx": r["idx"], "x": r["x"], "y": r["y"],
                        "w": r["w"], "h": r["h"], "n": r["n"],
                        "dist": r["dist"], "confirmed": r["confirmed"]})
                # complete=False：本批还没收尾，避障不得据此判定"障碍消失"
                self.radar = {"obstacles": [dict(o) for o in self._radar_batch],
                              "stat": (self.radar or {}).get("stat"),
                              "complete": False,
                              "batch_seq": self._radar_batch_seq,
                              "obstacle_count": len(self._radar_batch),
                              "truncated": None,
                              "at": now}
            elif r["kind"] == "radar_stat":
                # 统计帧 = 一批的收尾：带上雷达位姿与点云/剔除计数
                self._radar_batch_seq += 1
                ncls = r["clusters"]
                # truncated：固件本圈簇数 > 实际上报条数（MAX_REPORT 截断 / 未达确认门槛）
                # ⇒ 画面之外可能还有障碍，避障必须按"未知"处理（设计 §4.3，B §2.1）
                truncated = bool(ncls > len(self._radar_batch))
                self.radar = {"obstacles": [dict(o) for o in self._radar_batch],
                              "stat": {"radar_x": r["radar_x"], "radar_y": r["radar_y"],
                                       "blind_mm": r["blind_mm"],
                                       "points": r["points"], "rejected": r["rejected"],
                                       "kept": r["kept"], "clusters": ncls,
                                       "calibrated": r["calibrated"]},
                              "complete": True,
                              "batch_seq": self._radar_batch_seq,
                              "obstacle_count": len(self._radar_batch),
                              "truncated": truncated,
                              "at": now}
                self._radar_batch = []
            elif r["kind"] == "boot":
                self._sequence_epoch += 1
                self.arrived = None
                self.boot = {"reason": r["reason"], "seq": r["seq"], "at": now}
                self.status["calibrated"] = False   # 复位后坐标系/标定全丢
                self.radar = None                   # 复位后雷达结果作废（外参依旧，但坐标基准没了）
                self.arm_pos = None                 # 复位后臂位置跟踪作废（电机坐标保持性见标定项 B08）
                self.arm_calib = None               # 复位后零点失效（X42S 无掉电记录）⇒ 校准结果作废
                self.arm_vis = None                 # 复位后状态机回 IDLE
                self.arm_scan = None                # 复位后扫描状态机回 IDLE
                self.action_result = None           # 复位后序列状态无意义
                self.station_align = None           # 复位后精定位状态机回 IDLE
                self.turnmeas = None                # 复位后点集参考已丢（RAM）⇒ 结果作废
                self.attitude = None                # 复位后 IMU 航向已归零：旧姿态无参照
                self.locate = None                  # 复位后定位计时会话作废
                self.locate_log = []
                self._radar_batch = []
                self._radar_batch_seq = 0
                self.gyro_scale = None   # 复位后标度回编译期宏值：等 0x0B 回读再显示
                self.log("ESP32 BOOT 事件 reason=%d seq=%d（需重新标定）"
                         % (r["reason"], r["seq"]))
            else:
                self.arrived = {"reason": r["reason"], "x": r["x"], "y": r["y"],
                                "yaw_deg": r["yaw_deg"], "at": now}
                self.log("到位事件 %s (%d,%d) %.2f°" % (
                    protocol.ARRIVED_REASON.get(r["reason"], "?"),
                    r["x"], r["y"], r["yaw_deg"]))

    # ── 命令 ──────────────────────────────────────────────
    def send(self, name, payload, timeout=None, expected_sequence_epoch=None):
        """写命令并等 ACK。返回 (written, acked, status)；status 1=执行 0=拒绝。"""
        timeout = params.CMD_TIMEOUT_S if timeout is None else timeout
        is_stop = len(payload) >= 2 and payload[1] == protocol.CMD_STOP
        if is_stop:
            with self._lock:
                self._sequence_epoch += 1
        with self._cmd_lock:
            with self._lock:
                if expected_sequence_epoch is not None and expected_sequence_epoch != self._sequence_epoch:
                    return False, False, "cancelled"
                send_epoch = self._sequence_epoch
                if self._maintenance:
                    self.cmds["last"] = "%s → 串口维护中（烧录）" % name
                    self.cmds["last_ts"] = time.time()
                    return False, False, "maintenance"
            write_error = None
            with self._ser_lock:
                ser = self._ser
                if ser is not None:
                    with self._ack_lock:
                        self._ack = None
                    try:
                        frame = protocol.wrap(payload)
                        if ser.write(frame) != len(frame):
                            raise IOError("short serial write")
                    except Exception as exc:
                        write_error = exc
            if ser is None:
                with self._lock:
                    self.cmds["last"] = "%s → 串口未连接" % name
                    self.cmds["last_ts"] = time.time()
                return False, False, None
            if write_error is not None:
                with self._lock:
                    self.link["last_error"] = repr(write_error)
                self.log("写串口失败：%r" % (write_error,))
                self._drop_serial()  # 锁外关闭，避免重取_ser_lock死锁
                return False, False, None
            with self._lock:
                self.cmds["sent"] += 1

            t0 = time.time()
            status = None
            while time.time() - t0 < timeout:
                if not is_stop and self.sequence_epoch() != send_epoch:
                    return True, False, "cancelled"
                with self._ack_lock:
                    status = self._ack
                if status is not None:
                    break
                time.sleep(0.02)

            with self._lock:
                self.cmds["last_ts"] = time.time()
                if status is None:
                    self.cmds["timeouts"] += 1
                    self.cmds["last"] = "%s → 无应答" % name
                    self.log("命令 %s 超时未获 ACK（%.1fs）" % (name, timeout))
                elif status == 1:
                    self.cmds["acked"] += 1
                    self.cmds["last"] = "%s → 已执行" % name
                else:
                    self.cmds["rejected"] += 1
                    self.cmds["last"] = "%s → 被拒绝" % name
                    self.log("命令 %s 被 ESP32 拒绝（ACK=0）" % name)
            return True, status is not None, status

    def link_open(self):
        """串口链路当前是否在线（断链检测用；不代表 ESP32 在线）。"""
        with self._lock:
            return bool(self.link.get("open"))

    def last_arrived(self):
        """最近一次 ARRIVED 事件的副本（标定序列用它判"是否出现新的到位"）。"""
        with self._lock:
            return dict(self.arrived) if self.arrived else None

    def query_arm_pos(self, axis, timeout=None):
        """请求单轴 0x28，并只返回本次请求之后收到的匹配轴状态。"""
        axis = int(axis)
        if axis not in (0, 1):
            raise ValueError("axis 只能是 0(升降) 或 1(伸缩)")
        if timeout is None:
            timeout = params.ARM_POS_MATCH_S

        since = time.time()
        written, acked, status = self.send(
            "ARM_POS(%d)" % axis, protocol.pack_arm_pos(axis))
        if (not written or status in ("maintenance", "cancelled")
                or (acked and status != 1)):
            return None

        deadline = time.time() + timeout
        while True:
            with self._lock:
                ap = dict(self.arm_pos) if self.arm_pos else None
            if (ap is not None and ap.get("axis") == axis
                    and float(ap.get("at", 0.0)) > since):
                return ap
            if time.time() >= deadline:
                return None
            time.sleep(0.005)

    def wait_arm_pos(self, axis, timeout=None):
        """等一条**与请求轴匹配**的 0x28 轴回读，返回该条或 None。

        为什么必须有（2026-10-14 实测）：_reader 里先 extract_ack 放行 send 的
        ACK 等待、**之后**才 split_reports_ex 把 0x28 入库；/arm_pos 一拿到 ACK
        就去读快照 ⇒ 读到的是**上一次请求那条轴**。实测交替请求 0/1 共 14 次，
        5 次返回错轴（连续 6 次都请求 1 也返回过 axis=0）。
        这里按 axis 匹配到才返回；超时返回最后一条（保留 axis 字段供调用方自判）。
        """
        if timeout is None:
            timeout = params.ARM_POS_MATCH_S
        deadline = time.time() + timeout
        last = None
        while True:
            with self._lock:
                ap = dict(self.arm_pos) if self.arm_pos else None
            if ap is not None:
                last = ap
                if ap.get("axis") == axis:
                    return ap
            if time.time() >= deadline:
                return last
            time.sleep(0.005)

    # ── 快照 ──────────────────────────────────────────────
    def snapshot(self, include_raw=False, raw_tail=None):
        """一次性读走当前状态（含派生字段：帧龄、connected、运行时长）。

        include_raw=False（默认）：只带 raw 的**计数与最后几行**——原来 /status 把整个
        1084 行日志环一次性 JSON 化，响应体约 980KB、往返 5~34s，直接把桥的 HTTP 线程占住，
        表现为"主机↔桥延迟巨大"以及后续请求 504（2026-10-29 实测）。
        需要完整日志时走 GET /rawlog?tail=N（include_raw=True + 截断）。
        """
        now = time.time()
        with self._lock:
            self.link["maintenance"] = self._maintenance   # 与真值同步（UI 靠它显示）
            snap = {k: v for k, v in self.status.items()}
            link = dict(self.link)
            cmds = dict(self.cmds)
            boot = dict(self.boot) if self.boot else None
            arrived = dict(self.arrived) if self.arrived else None
            gyro = dict(self.gyro_scale) if self.gyro_scale else None
            radar = None
            if self.radar:
                radar = {"obstacles": [dict(o) for o in self.radar["obstacles"]],
                         "stat": dict(self.radar["stat"]) if self.radar.get("stat") else None,
                         "age_s": now - self.radar["at"],
                         # 避障判据三字段（见 _on_report 注释）：complete=本批已收尾、
                         # batch_seq=完整批次序号、truncated=可能有未上报障碍
                         "complete": bool(self.radar.get("complete")),
                         "batch_seq": self.radar.get("batch_seq", 0),
                         "obstacle_count": self.radar.get("obstacle_count", 0),
                         "truncated": self.radar.get("truncated")}
            arm_pos = dict(self.arm_pos) if self.arm_pos else None
            arm_calib = dict(self.arm_calib) if self.arm_calib else None
            arm_vis = dict(self.arm_vis) if self.arm_vis else None
            action_result = dict(self.action_result) if self.action_result else None
            qr_task_code = dict(self.qr_task_code) if self.qr_task_code else None
            locate = dict(self.locate) if self.locate else None
            locate_log = [dict(v) for v in self.locate_log]
            if boot:
                boot["age_s"] = now - boot["at"]      # 复位闸门要用（C §4.2）
            events = [{"age_s": now - ts, "text": text} for ts, text in self.events]
            if include_raw:
                raw = [{"age_s": now - ts, "text": text} for ts, text in self.raw_lines]
                if raw_tail is not None and raw_tail > 0:
                    raw = raw[-raw_tail:]
            else:
                # 默认只给最后 5 行（够判断"ESP 还在说话吗"），完整日志走 /rawlog
                raw = [{"age_s": now - ts, "text": text} for ts, text in list(self.raw_lines)[-5:]]
            raw_bytes = self.raw_bytes
            # 尚未收到换行的文本尾巴（文本"还在来"的证据；字节 → 安全解码）
            raw_pending = self._raw_tail[-200:].decode("utf-8", errors="replace")
            integrity = protocol.link_stats()     # 帧/ACK/文本字节计数（只读排障用）
            requests = self.http_requests

        age = (now - link["last_frame_ts"]) if link["last_frame_ts"] else None
        link["frame_age_s"] = age
        snap["connected"] = bool(link["open"] and age is not None
                                 and age <= params.STATUS_TTL_S)
        # 链路计数（帧/ACK/文本字节）与链路状态一起给：排障时"ACK 到底来没来、
        # 文本有没有到"直接看这里，不用再猜（2026-10-28 实机回归的教训）。
        snap["serial"] = dict(link, integrity=integrity)
        snap["cmds"] = cmds
        snap["http"] = {"bind": params.HTTP_BIND, "port": params.HTTP_PORT,
                        "requests": requests}
        snap["boot"] = boot
        snap["last_arrived"] = arrived
        snap["gyro_scale"] = gyro
        snap["radar"] = radar
        snap["arm_pos"] = arm_pos      # 臂轴回读（/arm_pos 或 /status 即得）
        snap["arm_calib"] = arm_calib  # 完整校准结果（/arm_calibrate）
        snap["arm_vis"] = arm_vis      # 视觉伺服对中状态（/arm_visual_center）
        snap["arm_scan"] = dict(self.arm_scan) if self.arm_scan else None  # 连续扫描（/arm_scan）
        snap["action_result"] = action_result  # 原子动作结果（/manip 的结果走这里）
        snap["qr_task_code"] = qr_task_code    # 二维码站最近一次合法任务码
        snap["station_align"] = dict(self.station_align) if self.station_align else None
        snap["attitude"] = dict(self.attitude) if self.attitude else None
        snap["shake"] = dict(self.shake) if self.shake else None
        snap["motor_pid"] = {str(k): dict(v) for k, v in sorted(self.motor_pid.items())}
        snap["turnmeas"] = dict(self.turnmeas) if self.turnmeas else None
        snap["turn_history"] = list(self.turn_history)
        #   站点精定位闭环结果（/align_station；0x16 启动后由 0x3B 事件写入）
        # 定位计时口径（POST /locate_start 触发；[T] 行由固件 getring 打印）：
        #   locate.t0/mono0   = 桥触发那一刻（host 时基，命令写出前）
        #   locate_log[]      = [T] 行 + 桥本地到达的单调时刻（算 T_loc 用）
        # 纯只读统计：不含任何超时/次数/失败判据，也不参与控制。
        if locate:
            locate["age_s"] = now - locate["at"]
            locate["t_last_log_s"] = (locate_log[-1]["at"] - locate["at"]
                                      if locate_log else None)
        snap["locate"] = locate
        snap["locate_log"] = locate_log
        snap["events"] = events
        snap["raw"] = {"lines": raw, "bytes": raw_bytes, "pending": raw_pending,
                       "total_lines": len(self.raw_lines),
                       "truncated": not include_raw}
        snap["uptime_s"] = now - self.started_at
        return snap