"""WebSocket JPEG streaming.

Each WebSocket message contains one clean JPEG plus JSON metadata:

    [b"MXT1"][jpeg_len: uint32 big-endian][jpeg][utf-8 JSON]

本组件只做纯推流：相机读帧 -> JPEG 编码 -> WebSocket 推给 PC 端。
检测在 PC 端跑（图传链路延迟实测约 60ms），设备端不再加载 YOLO。
metadata 保留 boxes 字段但恒为空数组，协议格式不变。

JPEG encoding is on-demand; without clients no encoding happens.
"""

import asyncio
import json
import os
import struct
import subprocess
import threading
import time

from fw import Component


FRAME_MAGIC = b"MXT1"
FRAME_REQUEST = "MXT1:NEXT"
CLOCK_PING_PREFIX = "MXT1:PING:"
CLOCK_PONG_PREFIX = "MXT1:PONG:"
PULL_SUBPROTOCOL = "mxt1-pull"
PUSH_SUBPROTOCOL = "mxt1-push"
_FRAME_HEADER = struct.Struct(">4sI")


def _jpeg_bytes(jpeg):
    if isinstance(jpeg, bytes):
        data = jpeg
    elif isinstance(jpeg, (bytearray, memoryview)):
        data = bytes(jpeg)
    else:
        raise TypeError("jpeg must be bytes-like")
    if len(data) < 4 or not data.startswith(b"\xff\xd8") or not data.endswith(b"\xff\xd9"):
        raise ValueError("invalid JPEG markers")
    return data


def pack_frame(jpeg, metadata):
    """Pack one JPEG and its metadata into the MXT1 wire format."""
    jpeg = _jpeg_bytes(jpeg)
    if not isinstance(metadata, dict):
        raise TypeError("metadata must be a dict")
    meta = json.dumps(
        metadata, ensure_ascii=False, separators=(",", ":"), allow_nan=False
    ).encode("utf-8")
    return _FRAME_HEADER.pack(FRAME_MAGIC, len(jpeg)) + jpeg + meta


def unpack_frame(packet):
    """Desktop-test decoder for the production MXT1 packet format."""
    if not isinstance(packet, (bytes, bytearray, memoryview)):
        raise TypeError("packet must be bytes-like")
    packet = bytes(packet)
    if len(packet) < _FRAME_HEADER.size:
        raise ValueError("frame header is truncated")
    magic, jpeg_len = _FRAME_HEADER.unpack_from(packet)
    if magic != FRAME_MAGIC:
        raise ValueError("invalid frame magic")
    jpeg_end = _FRAME_HEADER.size + jpeg_len
    if jpeg_len < 4 or jpeg_end >= len(packet):
        raise ValueError("invalid JPEG length")
    jpeg = _jpeg_bytes(packet[_FRAME_HEADER.size:jpeg_end])
    try:
        metadata = json.loads(packet[jpeg_end:].decode("utf-8"))
    except (UnicodeDecodeError, json.JSONDecodeError) as exc:
        raise ValueError("invalid frame metadata") from exc
    if not isinstance(metadata, dict):
        raise ValueError("frame metadata must be an object")
    return jpeg, metadata


def is_frame_request(message):
    """Return whether a browser message grants credit for one fresh frame."""
    if isinstance(message, bytes):
        try:
            message = message.decode("ascii")
        except UnicodeDecodeError:
            return False
    return message == FRAME_REQUEST


def parse_clock_ping(message):
    """Return the validated ping id, or None for any other message."""
    if isinstance(message, bytes):
        try:
            message = message.decode("ascii")
        except UnicodeDecodeError:
            return None
    if not isinstance(message, str) or not message.startswith(CLOCK_PING_PREFIX):
        return None
    ping_id = message[len(CLOCK_PING_PREFIX):]
    if not ping_id or len(ping_id) > 32:
        return None
    if not all(char.isascii() and (char.isalnum() or char in "-_")
               for char in ping_id):
        return None
    return ping_id


def format_clock_pong(ping_id, server_receive_ms, server_send_ms):
    """Format one compact monotonic-clock synchronization response."""
    return "%s%s:%.3f:%.3f" % (
        CLOCK_PONG_PREFIX, ping_id,
        float(server_receive_ms), float(server_send_ms))


class CamWsStream(Component):
    """Own the camera, local display and WebSocket server (pure streaming)."""

    def __init__(self, width=640, height=480, port=8080,
                 jpeg_quality=70, show_display=True,
                 wifi_power_save=None,
                 defer_frame_packing=False,
                 server_start_timeout=5.0):
        self._w = int(width)
        self._h = int(height)
        self._port = int(port)
        self._jpeg_quality = int(jpeg_quality)
        self._show_display = bool(show_display)
        self._wifi_power_save = wifi_power_save
        self._defer_frame_packing = bool(defer_frame_packing)
        self._server_start_timeout = float(server_start_timeout)

        self._cam = None
        self._disp = None
        self._im = None
        self.BTN_X, self.BTN_Y, self.BTN_W, self.BTN_H = 5, 5, 70, 30
        self._touch_ts = None
        self._touch_was_pressed = False
        self._disp_w = self._disp_h = 0

        self._loop = None
        self._thread = None
        self._server = None
        self._frame_ready = None
        self._server_ready = threading.Event()
        self._server_stopping = threading.Event()
        self._server_error = None
        self._clients = set()
        self._clients_lock = threading.Lock()

        self._latest_frame = None
        self._pending_jpeg = None
        self._frame_seq = 0
        self._packed_cache_seq = 0
        self._packed_cache = None
        self._frame_lock = threading.Lock()

        self._frames_read = 0
        self._frames_published = 0
        self._read_ms = 0.0
        self._read_n = 0
        self._compress_ms = 0.0
        self._compress_n = 0
        self._step_ms = 0.0
        self._step_n = 0
        self._delivery_lock = threading.Lock()
        self._frames_delivered = 0
        self._frames_skipped = 0
        self._pull_wait_ms = 0.0
        self._pull_pack_ms = 0.0
        self._pull_send_ms = 0.0
        self._pull_ack_ms = 0.0
        self._pull_cycle_ms = 0.0
        self._pull_packet_bytes = 0
        self._pull_timing_n = 0
        self._last_log = 0.0

    def setup(self, bus):
        from maix import camera, image

        self._configure_wifi_power_save()
        self._im = image

        self._im = image
        self._cam = camera.Camera(self._w, self._h, image.Format.FMT_RGB888)
        if self._show_display:
            from maix import display, touchscreen
            self._disp = display.Display()
            self._disp_w = self._disp.width()
            self._disp_h = self._disp.height()
            try:
                self._touch_ts = touchscreen.TouchScreen()
            except Exception:
                self._touch_ts = None
        else:
            self._disp_w = self._disp_h = 0
            self._touch_ts = None
        self._touch_was_pressed = False

        self._server_ready.clear()
        self._server_stopping.clear()
        self._server_error = None
        self._frame_ready = None
        self._thread = threading.Thread(
            target=self._run_server, daemon=True, name="CamWsStreamServer")
        self._thread.start()
        if not self._server_ready.wait(self._server_start_timeout):
            self._stop_server()
            self._release_hardware()
            raise RuntimeError("WebSocket server start timed out")
        if self._server_error is not None:
            error = self._server_error
            self._stop_server()
            self._release_hardware()
            raise RuntimeError("WebSocket server failed: %r" % error)

        self._last_log = time.monotonic()
        print("[ws-stream] ready: ws://0.0.0.0:%d/" % self._port, flush=True)

    def _configure_wifi_power_save(self):
        if self._wifi_power_save is None:
            return
        state = "on" if self._wifi_power_save else "off"
        try:
            result = subprocess.run(
                ["iw", "dev", "wlan0", "set", "power_save", state],
                stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                timeout=3, check=False)
            if result.returncode != 0:
                print("[stream] WiFi power_save=%s failed rc=%d" % (
                    state, result.returncode), flush=True)
                return
            print("[stream] WiFi power_save=%s" % state, flush=True)
        except Exception as exc:
            print("[stream] WiFi power_save warning: %r" % exc, flush=True)

    def _run_server(self):
        self._loop = asyncio.new_event_loop()
        asyncio.set_event_loop(self._loop)
        self._frame_ready = asyncio.Event()
        try:
            self._loop.run_until_complete(self._serve())
            self._server_ready.set()
            self._loop.run_forever()
        except Exception as exc:
            self._server_error = exc
            self._server_ready.set()
            print("[ws-stream] server error: %r" % exc, flush=True)
        finally:
            self._server_ready.set()
            try:
                self._loop.close()
            except Exception:
                pass
            self._frame_ready = None

    async def _serve(self):
        import websockets

        self._server = await websockets.serve(
            self._handle_client, "0.0.0.0", self._port,
            ping_interval=20, ping_timeout=20, max_size=None,
            compression=None,
            subprotocols=[PULL_SUBPROTOCOL, PUSH_SUBPROTOCOL])

    async def _wait_for_fresh_frame(self, last_sent_seq):
        frame_ready = self._frame_ready
        if frame_ready is None:
            frame_ready = asyncio.Event()
            self._frame_ready = frame_ready
        while True:
            if self._server_stopping.is_set():
                raise ConnectionError("WebSocket server is stopping")
            frame, seq = self._get_frame()
            if frame is not None and seq != last_sent_seq:
                return frame, seq

            # Clear before the second sequence check so a publish racing with
            # the clear cannot be lost. The timeout is only a stop fallback;
            # normal frame delivery is event-driven.
            frame_ready.clear()
            frame, seq = self._get_frame()
            if frame is not None and seq != last_sent_seq:
                return frame, seq
            try:
                await asyncio.wait_for(frame_ready.wait(), timeout=0.05)
            except asyncio.TimeoutError:
                pass

    def _wake_frame_waiters(self):
        loop = self._loop
        frame_ready = self._frame_ready
        if loop is None or frame_ready is None or not loop.is_running():
            return
        try:
            loop.call_soon_threadsafe(frame_ready.set)
        except RuntimeError:
            pass

    async def _stream_pull(self, websocket, request):
        """Pull flow with pipelined frame delivery.

        The first message is the initial credit. After sending each frame we
        immediately re-enter _wait_for_fresh_frame instead of blocking on the
        next recv(): an incoming-reader task drains NEXT/PING messages
        concurrently and maintains a credit count, so the send loop never
        stalls waiting for an ACK round-trip. This keeps the device-side cycle
        at encode+send (~12ms) instead of encode+send+ack (~26ms).
        """
        # Consume the first credit that was already received by _handle_client.
        credits = 0
        incoming = asyncio.Queue()
        incoming.put_nowait(request)

        async def reader():
            try:
                async for message in websocket:
                    incoming.put_nowait(message)
            except Exception:
                pass
            finally:
                # Signal end-of-stream so the send loop can exit when it is
                # blocked waiting for a credit that will never arrive.
                incoming.put_nowait(None)

        reader_task = asyncio.ensure_future(reader())
        try:
            _, last_sent_seq = self._get_frame()
            while not self._server_stopping.is_set():
                # Drain pending messages: PING gets answered, NEXT adds credit.
                while not incoming.empty():
                    message = incoming.get_nowait()
                    if message is None:
                        return  # reader ended (client disconnected)
                    ping_id = parse_clock_ping(message)
                    if ping_id is not None:
                        receive_ms = time.monotonic() * 1e3
                        send_ms = time.monotonic() * 1e3
                        await websocket.send(format_clock_pong(
                            ping_id, receive_ms, send_ms))
                    elif is_frame_request(message):
                        credits += 1
                    else:
                        return  # unknown message ends the session

                if credits <= 0:
                    # No credit; wait for the reader to deliver one.
                    message = await incoming.get()
                    if message is None:
                        return  # reader ended (client disconnected)
                    ping_id = parse_clock_ping(message)
                    if ping_id is not None:
                        receive_ms = time.monotonic() * 1e3
                        send_ms = time.monotonic() * 1e3
                        await websocket.send(format_clock_pong(
                            ping_id, receive_ms, send_ms))
                        continue
                    elif is_frame_request(message):
                        credits += 1
                    else:
                        return

                credits -= 1
                previous_seq = last_sent_seq
                try:
                    frame, last_sent_seq = await self._wait_for_fresh_frame(
                        previous_seq)
                except ConnectionError:
                    break
                packet = self._packet_for_send(frame, last_sent_seq)
                await websocket.send(packet)
                self._record_delivery(previous_seq, last_sent_seq)
        finally:
            reader_task.cancel()

    async def _stream_legacy(self, websocket):
        # Cached/older viewers do not send frame credits. Keep them working,
        # although only the pull protocol can bound their TCP backlog.
        _, last_sent_seq = self._get_frame()
        while True:
            previous_seq = last_sent_seq
            frame, last_sent_seq = await self._wait_for_fresh_frame(previous_seq)
            packet = self._packet_for_send(frame, last_sent_seq)
            await websocket.send(packet)
            self._record_delivery(previous_seq, last_sent_seq)

    async def _stream_push(self, websocket):
        """Server-push flow: push every fresh frame immediately, no NEXT needed.

        Latest-wins via _wait_for_fresh_frame: frames produced while a previous
        send is still in flight are coalesced — the next iteration jumps to the
        newest seq, skipping stale frames. This bounds latency to encode+network
        without the pull round-trip, while still avoiding TCP backlog pile-up.
        PING clock-sync messages from the client are handled concurrently.
        """
        async def handle_incoming():
            try:
                async for message in websocket:
                    ping_id = parse_clock_ping(message)
                    if ping_id is not None:
                        receive_ms = time.monotonic() * 1e3
                        send_ms = time.monotonic() * 1e3
                        await websocket.send(format_clock_pong(
                            ping_id, receive_ms, send_ms))
            except Exception:
                pass

        incoming_task = asyncio.ensure_future(handle_incoming())
        try:
            _, last_sent_seq = self._get_frame()
            while not self._server_stopping.is_set():
                previous_seq = last_sent_seq
                try:
                    frame, last_sent_seq = await self._wait_for_fresh_frame(
                        previous_seq)
                except ConnectionError:
                    break
                packet = self._packet_for_send(frame, last_sent_seq)
                await websocket.send(packet)
                self._record_delivery(previous_seq, last_sent_seq)
        finally:
            incoming_task.cancel()

    async def _handle_client(self, websocket):
        with self._clients_lock:
            self._clients.add(websocket)
            count = len(self._clients)
        peer = websocket.remote_address
        print("[ws-stream] client connected: %s (clients=%d)" % (
            peer, count), flush=True)
        try:
            if websocket.subprotocol == PULL_SUBPROTOCOL:
                print("[ws-stream] client flow=pull: %s" % (peer,), flush=True)
                request = await websocket.recv()
                await self._stream_pull(websocket, request)
            elif websocket.subprotocol == PUSH_SUBPROTOCOL:
                print("[ws-stream] client flow=push: %s" % (peer,), flush=True)
                await self._stream_push(websocket)
            else:
                print("[ws-stream] client flow=legacy: %s" % (peer,), flush=True)
                await self._stream_legacy(websocket)
        except Exception:
            pass
        finally:
            with self._clients_lock:
                self._clients.discard(websocket)
                count = len(self._clients)
            print("[ws-stream] client disconnected: %s (clients=%d)" % (
                peer, count), flush=True)

    def _client_count(self):
        with self._clients_lock:
            return len(self._clients)

    def _record_delivery(self, previous_seq, sequence):
        skipped = max(0, int(sequence) - int(previous_seq) - 1)
        with self._delivery_lock:
            self._frames_delivered += 1
            self._frames_skipped += skipped

    def _record_pull_timing(self, wait_ms, pack_ms, send_ms, ack_ms,
                            cycle_ms, packet_bytes):
        with self._delivery_lock:
            self._pull_wait_ms += float(wait_ms)
            self._pull_pack_ms += float(pack_ms)
            self._pull_send_ms += float(send_ms)
            self._pull_ack_ms += float(ack_ms)
            self._pull_cycle_ms += float(cycle_ms)
            self._pull_packet_bytes += int(packet_bytes)
            self._pull_timing_n += 1

    def _take_delivery_stats(self):
        with self._delivery_lock:
            delivered = self._frames_delivered
            skipped = self._frames_skipped
            count = self._pull_timing_n
            wait_ms = self._pull_wait_ms / count if count else 0.0
            pack_ms = self._pull_pack_ms / count if count else 0.0
            send_ms = self._pull_send_ms / count if count else 0.0
            ack_ms = self._pull_ack_ms / count if count else 0.0
            cycle_ms = self._pull_cycle_ms / count if count else 0.0
            packet_kib = (
                self._pull_packet_bytes / count / 1024.0 if count else 0.0)
            self._frames_delivered = 0
            self._frames_skipped = 0
            self._pull_wait_ms = 0.0
            self._pull_pack_ms = 0.0
            self._pull_send_ms = 0.0
            self._pull_ack_ms = 0.0
            self._pull_cycle_ms = 0.0
            self._pull_packet_bytes = 0
            self._pull_timing_n = 0
        return (delivered, skipped, wait_ms, pack_ms, send_ms, ack_ms,
                cycle_ms, packet_kib)

    def step(self, bus):
        step_started = time.monotonic()
        read_started = step_started
        img = self._cam.read()
        capture_monotonic_ms = time.monotonic() * 1e3
        self._read_ms += capture_monotonic_ms - read_started * 1e3
        self._read_n += 1
        if img is None:
            return
        self._frames_read += 1

        if self._disp is not None:
            # 退出按钮（参考 Steel_ball：左上角红框 + 退出文字）
            img.draw_rect(self.BTN_X, self.BTN_Y, self.BTN_W, self.BTN_H,
                          self._im.COLOR_RED, 2)
            img.draw_string(self.BTN_X + 6, self.BTN_Y + 6, "退出",
                            self._im.COLOR_RED, scale=1.2)
            self._check_touch()
            try:
                self._disp.show(img)
            except Exception:
                pass

        if self._client_count():
            started = time.monotonic()
            try:
                jpeg = img.to_jpeg(self._jpeg_quality).to_bytes()
                self._queue_encoded_frame(jpeg, capture_monotonic_ms)
                self._frames_published += 1
                self._compress_ms += (time.monotonic() - started) * 1e3
                self._compress_n += 1
            except Exception as exc:
                print("[stream] JPEG/pack failed: %r" % exc, flush=True)
        else:
            # A future client's first frame must not be a stale JPEG
            # captured before that client connected.
            self._pending_jpeg = None

        now = time.monotonic()
        self._step_ms += (now - step_started) * 1e3
        self._step_n += 1
        if now - self._last_log >= 1.0:
            elapsed = max(now - self._last_log, 1e-6)
            clients = self._client_count()
            read_ms = self._read_ms / self._read_n if self._read_n else 0.0
            jpeg_ms = self._compress_ms / self._compress_n if self._compress_n else 0.0
            step_ms = self._step_ms / self._step_n if self._step_n else 0.0
            (delivered, skipped, wait_ms, pack_ms, send_ms, ack_ms,
             cycle_ms, packet_kib) = self._take_delivery_stats()
            print(
                "[stream] read=%.1ffps published=%.1ffps delivered=%.1ffps "
                "clients=%d skipped=%d wait=%.1fms pack=%.1fms send=%.1fms "
                "ack=%.1fms cycle=%.1fms wire=%.1fKiB "
                "read_ms=%.1fms to_jpeg=%.1fms step=%.1fms" % (
                    self._frames_read / elapsed,
                    self._frames_published / elapsed,
                    delivered / elapsed, clients, skipped, wait_ms,
                    pack_ms, send_ms, ack_ms, cycle_ms, packet_kib,
                    read_ms, jpeg_ms, step_ms),
                flush=True)
            self._last_log = now
            self._frames_read = 0
            self._frames_published = 0
            self._read_ms = 0.0
            self._read_n = 0
            self._compress_ms = 0.0
            self._compress_n = 0
            self._step_ms = 0.0
            self._step_n = 0

    def _check_touch(self):
        """检测触控释放，在退出按钮区域内则设退出标志（优雅关闭）。"""
        if self._touch_ts is None or self._disp_w == 0:
            return
        try:
            x, y, pressed = self._touch_ts.read()
            if pressed:
                self._touch_was_pressed = True
            elif self._touch_was_pressed:
                self._touch_was_pressed = False
                ix = int(x * self._w / self._disp_w)
                iy = int(y * self._h / self._disp_h)
                if (self.BTN_X <= ix <= self.BTN_X + self.BTN_W
                        and self.BTN_Y <= iy <= self.BTN_Y + self.BTN_H):
                    print("[stream] 退出按钮点击", flush=True)
                    from maix import app as maix_app
                    maix_app.set_exit_flag(True)
        except Exception:
            pass

    def _queue_encoded_frame(self, jpeg, capture_monotonic_ms=None):
        """Store current JPEG; publish immediately (no dual-buffer pairing)."""
        if capture_monotonic_ms is None:
            capture_monotonic_ms = time.monotonic() * 1e3
        self._publish_frame(jpeg, capture_monotonic_ms)

    def _publish_frame(self, jpeg, capture_monotonic_ms=None):
        if capture_monotonic_ms is None:
            capture_monotonic_ms = time.monotonic() * 1e3
        with self._frame_lock:
            sequence = self._frame_seq + 1
            metadata = {
                "version": 1,
                "sequence": sequence,
                "width": self._w,
                "height": self._h,
                "capture_monotonic_ms": round(
                    float(capture_monotonic_ms), 3),
                "boxes": [],   # 设备端纯推流，检测在 PC 端做
            }
            if self._defer_frame_packing:
                self._latest_frame = (jpeg, metadata)
            else:
                self._latest_frame = pack_frame(jpeg, metadata)
            self._frame_seq = sequence
        self._wake_frame_waiters()

    def _get_frame(self):
        with self._frame_lock:
            return self._latest_frame, self._frame_seq

    def _packet_for_send(self, frame, sequence):
        if isinstance(frame, bytes):
            return frame
        with self._frame_lock:
            if sequence == self._packed_cache_seq:
                return self._packed_cache
        jpeg, metadata = frame
        packet = pack_frame(jpeg, metadata)
        with self._frame_lock:
            self._packed_cache_seq = sequence
            self._packed_cache = packet
        return packet

    async def _close_server(self):
        if self._server is not None:
            self._server.close()
            await self._server.wait_closed()
            self._server = None

    def _stop_server(self):
        self._server_stopping.set()
        self._wake_frame_waiters()
        loop = self._loop
        if loop is not None and loop.is_running():
            try:
                future = asyncio.run_coroutine_threadsafe(
                    self._close_server(), loop)
                future.result(timeout=3)
            except Exception as exc:
                print("[ws-stream] close warning: %r" % exc, flush=True)
            try:
                loop.call_soon_threadsafe(loop.stop)
            except Exception:
                pass
        if self._thread is not None:
            self._thread.join(timeout=3)
            if self._thread.is_alive():
                print("[ws-stream] server thread did not exit", flush=True)

    def _release_hardware(self):
        self._pending_jpeg = None
        self._disp = None
        self._cam = None
        self._im = None

    def teardown(self, bus):
        self._stop_server()
        with self._clients_lock:
            self._clients.clear()
        self._release_hardware()
        print("[ws-stream] stopped", flush=True)
