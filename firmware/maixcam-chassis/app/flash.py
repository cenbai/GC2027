# -*- coding: utf-8 -*-
"""桥内烧录 ESP32：让出串口 → 跑 esptool → 收回串口。

为什么在桥里做：烧录是高频操作，ESPG32 的 USB 串口只有一个，谁持有谁说了算。
以前靠"停桥 → 外部 esptool → 重启 MaixCAM"换独占权，代价是断链、丢状态、
还得靠重启补救；现在由桥自己做这件事，烧完自动重连，链路不断。

线程模型（全部经 _lock 保护状态；esptool 线程是 daemon）：
  HTTP 线程      上传固件 / 发起烧录 / 读状态
  esptool 线程   hold 串口 → Popen esptool → 收输出 → 释放（reader 自动重连）
  串口 reader    维护期内不重开端口（见 bridge.py 的 maintenance 标志）

诚实原则：只有解析到 esptool 自己的 "Hash of data verified." 才算成功；
没有它一律 ok=false 并把尾部输出交出去，不做"写完了就算成功"的推断。
"""

import os
import re
import subprocess
import threading
import time

from . import params

# 剥掉 esptool 输出里的 ANSI 控制序列（进度条会刷一堆 \r 和颜色码）
_ANSI = re.compile(r"\x1b\[[0-9;]*[A-Za-z]")
_PROGRESS = re.compile(r"Writing at 0x[0-9a-f]+\s+\[\s*([0-9.]+)%\]")
_VERIFIED = "Hash of data verified."


class FlashManager:
    """ESP32 固件上传与烧录（含串口让出/收回）。"""

    def __init__(self, bridge):
        self._bridge = bridge
        self._lock = threading.RLock()
        self._proc = None
        self._thread = None
        self._state = {
            "phase": "idle",         # idle|holding|running|done|failed|aborted
            "ok": None,
            "error": None,
            "address": params.FLASH_ADDRESS,
            "baud": params.FLASH_BAUD,
            "progress": None,
            "started_at": None,
            "finished_at": None,
            "elapsed_s": None,
            "firmware": None,        # {"path","bytes","sha256","uploaded_at"}
            "port": None,
        }
        self._log = []
        self._log_path = ""

    # ── 静态信息 ──────────────────────────────────────────
    @staticmethod
    def available():
        return bool(params.FLASH_ENABLE)

    def log(self, text):
        """写一行到烧录日志（内存环形 + 落盘，便于烧完复盘）。"""
        with self._lock:
            self._log.append(text)
            if len(self._log) > params.FLASH_LOG_LINES:
                del self._log[:len(self._log) - params.FLASH_LOG_LINES]
            path = self._log_path or self._new_log_path()
            self._log_path = path
        try:
            with open(path, "a", encoding="utf-8") as fh:
                fh.write(text + "\n")
        except Exception:
            pass

    def _new_log_path(self):
        try:
            os.makedirs(params.FLASH_DIR, exist_ok=True)
        except Exception:
            pass
        return os.path.join(params.FLASH_DIR, params.FLASH_LOG)

    def _reset_log(self):
        with self._lock:
            self._log = []
            self._log_path = self._new_log_path()
        try:
            with open(self._log_path, "w", encoding="utf-8") as fh:
                fh.write("")
        except Exception:
            pass

    def bin_path(self):
        return os.path.join(params.FLASH_DIR, params.FLASH_BIN)

    # ── 固件上传 ──────────────────────────────────────────
    def store_firmware(self, data):
        """原子写入固件；校验 ESP32 镜像魔数，返回摘要。"""
        if not data:
            raise ValueError("空固件")
        if len(data) > params.FLASH_MAX_UPLOAD:
            raise ValueError("固件超过上限 %d 字节" % params.FLASH_MAX_UPLOAD)
        if data[0] != 0xE9:
            raise ValueError("不是 ESP32 镜像（首字节 0x%02X，应为 0xE9）" % data[0])
        import hashlib
        digest = hashlib.sha256(data).hexdigest()
        path = self.bin_path()
        os.makedirs(params.FLASH_DIR, exist_ok=True)
        tmp = path + ".part"
        with open(tmp, "wb") as fh:
            fh.write(data)
            fh.flush()
            os.fsync(fh.fileno())
        os.replace(tmp, path)
        with self._lock:
            self._state["firmware"] = {"path": path, "bytes": len(data),
                                       "sha256": digest, "uploaded_at": time.time()}
        self.log("[flash] 固件已接收 %d 字节 sha256=%s" % (len(data), digest[:16]))
        return {"bytes": len(data), "sha256": digest, "path": path}

    # ── 烧录 ──────────────────────────────────────────────
    def can_start(self):
        with self._lock:
            if self._thread is not None and self._thread.is_alive():
                return False, "烧录正在进行中"
            if self._state["phase"] in ("holding", "running"):
                return False, "烧录正在进行中"
        if self._state["firmware"] is None:
            return False, "未上传固件（先 POST /esp/firmware）"
        if not os.path.isfile(self.bin_path()):
            return False, "固件文件不存在（重新上传）"
        return True, None

    def start(self, address=None, baud=None):
        ok, why = self.can_start()
        if not ok:
            return False, why
        self._reset_log()
        with self._lock:
            self._state.update(phase="holding", ok=None, error=None,
                               address=address or params.FLASH_ADDRESS,
                               baud=int(baud or params.FLASH_BAUD),
                               progress=None, started_at=time.time(),
                               finished_at=None, elapsed_s=None, port=None)
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()
        return True, None

    def _set(self, **kw):
        with self._lock:
            self._state.update(kw)

    def _run(self):
        addr = self._state["address"]
        baud = self._state["baud"]
        binp = self.bin_path()
        # 1) 让出串口（reader 停止抢读，维护期不重开）
        if not self._bridge.hold_port():
            self._set(phase="failed", ok=False, error="串口让出失败（未连接？）",
                      finished_at=time.time())
            self.log("[flash] 失败：串口让出失败")
            return
        try:
            # 1b) 等 reader 真正关掉句柄（最多 3s），再让 esptool 去开端口
            if not self._bridge.wait_port_closed(timeout=3.0):
                self.log("[flash] 警告：串口句柄未在 3s 内确认关闭，仍继续（esptool 会自行打开）")
            # 2) 找端口并确认是 ESP32（复位后重枚举可能要等一会儿）
            port = self._wait_port(timeout=20.0)
            if port is None:
                raise RuntimeError("未发现 ESP32 串口（%s）" % params.FLASH_PORT_GLOB)
            self._set(port=port)
            self.log("[flash] 使用 %s @%d 烧录 %s → %s" % (port, baud, binp, addr))
            if not self._check_chip(port):
                raise RuntimeError("chip-id 未确认 ESP32-S3（端口被别的设备占了？）")
            # 3) 烧录
            self._set(phase="running")
            rc, out = self._run_esptool(
                ["--chip", params.FLASH_CHIP, "--port", port, "--baud", str(baud),
                 "write-flash", str(addr), binp])
            verified = _VERIFIED in out
            if rc != 0 or not verified:
                tail = "\n".join(out.strip().splitlines()[-6:])
                raise RuntimeError("esptool 退出码 %s，未见 'Hash of data verified'\n%s"
                                   % (rc, tail))
            self._set(phase="done", ok=True, error=None, progress=100.0,
                      finished_at=time.time())
            self.log("[flash] 成功：Hash of data verified，ESP 已由 esptool 复位")
        except Exception as exc:
            with self._lock:
                if self._state["phase"] == "aborted":
                    pass
                else:
                    self._state.update(phase="failed", ok=False, error=str(exc))
            self._set(finished_at=time.time())
            self.log("[flash] 失败：%s" % exc)
        finally:
            if self._state["started_at"]:
                self._set(elapsed_s=time.time() - self._state["started_at"])
            # 4) 收回串口：等 ESP 复位后重新枚举出现，再放 reader 回去重连
            #    （USB 重枚举期间抢着 open 会 EBUSY/ENOENT，等节点稳定更省事）
            self._wait_port(timeout=10.0)
            self._bridge.release_port()
            self.log("[flash] 串口已交回桥，等待自动重连")

    def _wait_port(self, timeout=15.0):
        import glob
        deadline = time.time() + timeout
        while time.time() < deadline:
            ports = sorted(glob.glob(params.FLASH_PORT_GLOB))
            if ports:
                return ports[0]
            time.sleep(0.3)
        return None

    def _check_chip(self, port):
        cmd = [params.FLASH_PY, "-m", params.FLASH_CMD, "--chip", params.FLASH_CHIP,
               "--port", port, "chip-id"]
        # 刚复位过的 ESP32 可能还没枚举完：等节点出现 + 短暂 settle 再连
        deadline = time.time() + 20.0
        while time.time() < deadline:
            if os.path.exists(port):
                break
            time.sleep(0.3)
        time.sleep(0.6)
        try:
            proc = subprocess.run(cmd, capture_output=True, text=True, timeout=60)
        except Exception as exc:
            self.log("[flash] chip-id 异常：%r" % (exc,))
            return False
        out = _ANSI.sub("", (proc.stdout or "") + (proc.stderr or ""))
        for line in out.strip().splitlines()[-6:]:
            self.log("[flash] " + line.rstrip())
        return "Connected to ESP32-S3" in out

    def _run_esptool(self, args):
        cmd = [params.FLASH_PY, "-m", params.FLASH_CMD] + args
        self.log("[flash] $ " + " ".join(cmd))
        with self._lock:
            self._proc = subprocess.Popen(cmd, stdout=subprocess.PIPE,
                                          stderr=subprocess.STDOUT, text=True,
                                          bufsize=1)
            proc = self._proc
        lines = []
        deadline = time.time() + params.FLASH_TIMEOUT_S
        try:
            for raw in proc.stdout:
                line = _ANSI.sub("", raw).rstrip()
                if not line:
                    continue
                lines.append(line)
                self.log("[esptool] " + line)
                m = _PROGRESS.search(line)
                if m:
                    self._set(progress=float(m.group(1)))
                if time.time() > deadline:
                    proc.kill()
                    raise RuntimeError("esptool 超时（%ds）" % params.FLASH_TIMEOUT_S)
            proc.wait(timeout=20)
        finally:
            with self._lock:
                self._proc = None
            try:
                if proc.poll() is None:
                    proc.kill()
            except Exception:
                pass
        return proc.returncode, "\n".join(lines)

    def abort(self):
        with self._lock:
            proc = self._proc
        if proc is None or proc.poll() is not None:
            return False, "当前没有正在运行的 esptool"
        try:
            proc.terminate()
        except Exception as exc:
            return False, repr(exc)
        with self._lock:
            self._state.update(phase="aborted", ok=False, error="人工中止")
        self.log("[flash] 收到中止请求，已向 esptool 发 SIGTERM")
        return True, None

    # ── 状态 ──────────────────────────────────────────────
    def snapshot(self):
        with self._lock:
            snap = {k: v for k, v in self._state.items()}
            tail = self._log[-params.FLASH_TAIL_LINES:]
            log_lines = len(self._log)
            log_path = self._log_path
        snap["log_tail"] = tail
        snap["log_lines"] = log_lines
        snap["log_path"] = log_path
        snap["firmware_path"] = self.bin_path()
        snap["bin_exists"] = os.path.isfile(self.bin_path())
        return snap

    def full_log(self):
        with self._lock:
            return list(self._log)
