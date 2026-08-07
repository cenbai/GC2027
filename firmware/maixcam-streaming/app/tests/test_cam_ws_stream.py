import asyncio
import struct
import sys
import types
import unittest
from unittest.mock import AsyncMock, patch

from app.cam_ws_stream import (
    CamWsStream,
    CLOCK_PING_PREFIX,
    CLOCK_PONG_PREFIX,
    FRAME_MAGIC,
    FRAME_REQUEST,
    PULL_SUBPROTOCOL,
    PUSH_SUBPROTOCOL,
    format_clock_pong,
    is_frame_request,
    pack_frame,
    parse_clock_ping,
    unpack_frame,
)


class _FakeWebSocket:
    def __init__(self, subprotocol=PULL_SUBPROTOCOL):
        self.subprotocol = subprotocol
        self.remote_address = ("browser", 1234)
        self.received = asyncio.Queue()
        self.sent = []
        self.sent_event = asyncio.Event()
        self._closed = False

    async def recv(self):
        return await self.received.get()

    async def send(self, packet):
        self.sent.append(packet)
        self.sent_event.set()

    def __aiter__(self):
        return self

    async def __anext__(self):
        if self._closed:
            raise StopAsyncIteration
        # Block until a message arrives or the stream is closed. The reader
        # task is cancelled by the stream when it finishes, so this never
        # hangs in practice.
        return await self.received.get()


class _EncodedImage:
    def __init__(self, payload):
        self._payload = payload

    def to_bytes(self):
        return self._payload


class _StepImage:
    def __init__(self, events, payload):
        self._events = events
        self._payload = payload

    def to_jpeg(self, quality):
        self._events.append(("encode", quality))
        return _EncodedImage(self._payload)


class _StepCamera:
    def __init__(self, events, image):
        self._events = events
        self._image = image

    def read(self):
        self._events.append("read")
        return self._image


class FrameProtocolTests(unittest.TestCase):
    def test_frame_request_token_is_strict_and_accepts_ascii_bytes(self):
        self.assertTrue(is_frame_request(FRAME_REQUEST))
        self.assertTrue(is_frame_request(FRAME_REQUEST.encode("ascii")))
        self.assertFalse(is_frame_request("NEXT"))
        self.assertFalse(is_frame_request(b"\xff"))

    def test_clock_ping_parser_is_strict_and_pong_is_compact(self):
        self.assertEqual(parse_clock_ping(CLOCK_PING_PREFIX + "42"), "42")
        self.assertEqual(parse_clock_ping(b"MXT1:PING:tab-7"), "tab-7")
        self.assertIsNone(parse_clock_ping("MXT1:PING:"))
        self.assertIsNone(parse_clock_ping("MXT1:PING:bad:id"))
        self.assertIsNone(parse_clock_ping("MXT1:PING:" + "x" * 33))
        self.assertIsNone(parse_clock_ping(b"MXT1:PING:\xff"))
        self.assertEqual(
            format_clock_pong("42", 1000.1254, 1000.5678),
            CLOCK_PONG_PREFIX + "42:1000.125:1000.568")

    def test_round_trip_preserves_jpeg_and_unicode_metadata(self):
        jpeg = b"\xff\xd8payload\xff\xd9"
        metadata = {
            "version": 1,
            "sequence": 7,
            "width": 640,
            "height": 480,
            "boxes": [],
        }

        packet = pack_frame(jpeg, metadata)

        self.assertEqual(packet[:4], FRAME_MAGIC)
        self.assertEqual(struct.unpack(">I", packet[4:8])[0], len(jpeg))
        self.assertEqual(unpack_frame(packet), (jpeg, metadata))

    def test_rejects_invalid_jpeg_and_metadata(self):
        with self.assertRaises(ValueError):
            pack_frame(b"not-jpeg", {})
        with self.assertRaises(TypeError):
            pack_frame(b"\xff\xd8x\xff\xd9", [])

    def test_rejects_truncated_or_corrupt_packets(self):
        jpeg = b"\xff\xd8x\xff\xd9"
        packet = pack_frame(jpeg, {})
        with self.assertRaises(ValueError):
            unpack_frame(packet[:7])
        with self.assertRaises(ValueError):
            unpack_frame(b"BAD!" + packet[4:])
        with self.assertRaises(ValueError):
            unpack_frame(packet[:-1] + b"!")


class PullFlowTests(unittest.IsolatedAsyncioTestCase):
    def _stream(self, **kwargs):
        kwargs.setdefault("width", 8)
        kwargs.setdefault("height", 6)
        return CamWsStream(**kwargs)

    async def test_websocket_compression_is_disabled_for_jpeg_packets(self):
        stream = self._stream()
        server = object()
        serve = AsyncMock(return_value=server)
        websockets = types.SimpleNamespace(serve=serve)

        with patch.dict(sys.modules, {"websockets": websockets}):
            await stream._serve()

        self.assertIs(stream._server, server)
        self.assertIsNone(serve.await_args.kwargs["compression"])

    async def test_one_credit_sends_one_frame_captured_after_credit(self):
        stream = self._stream()
        stream._loop = asyncio.get_running_loop()
        stream._frame_ready = asyncio.Event()
        stream._publish_frame(b"\xff\xd8stale\xff\xd9")
        websocket = _FakeWebSocket()

        task = asyncio.create_task(
            stream._stream_pull(websocket, FRAME_REQUEST))
        await asyncio.sleep(0.02)
        self.assertEqual(websocket.sent, [])

        fresh_one = b"\xff\xd8fresh-one\xff\xd9"
        stream._publish_frame(fresh_one)
        await asyncio.wait_for(websocket.sent_event.wait(), timeout=0.2)
        self.assertEqual(len(websocket.sent), 1)
        self.assertEqual(unpack_frame(websocket.sent[0])[0], fresh_one)

        websocket.sent_event.clear()
        stream._publish_frame(b"\xff\xd8skipped\xff\xd9")
        stream._publish_frame(b"\xff\xd8latest\xff\xd9")
        with self.assertRaises(asyncio.TimeoutError):
            await asyncio.wait_for(websocket.sent_event.wait(), timeout=0.03)

        websocket.received.put_nowait(FRAME_REQUEST)
        await asyncio.wait_for(websocket.sent_event.wait(), timeout=0.2)
        self.assertEqual(len(websocket.sent), 2)
        self.assertEqual(
            unpack_frame(websocket.sent[1])[0], b"\xff\xd8latest\xff\xd9")
        with stream._delivery_lock:
            self.assertEqual(stream._frames_delivered, 2)
            self.assertEqual(stream._frames_skipped, 1)

        websocket.received.put_nowait("STOP")
        await asyncio.wait_for(task, timeout=0.2)

    async def test_clock_ping_does_not_consume_frame_credit(self):
        stream = self._stream()
        stream._loop = asyncio.get_running_loop()
        stream._frame_ready = asyncio.Event()
        websocket = _FakeWebSocket()
        websocket.received.put_nowait(FRAME_REQUEST)

        task = asyncio.create_task(stream._stream_pull(
            websocket, CLOCK_PING_PREFIX + "7"))
        await asyncio.sleep(0)
        self.assertEqual(len(websocket.sent), 1)
        self.assertTrue(websocket.sent[0].startswith(CLOCK_PONG_PREFIX + "7:"))

        fresh = b"\xff\xd8after-ping\xff\xd9"
        stream._publish_frame(fresh, 123.0)
        for _ in range(20):
            if len(websocket.sent) >= 2:
                break
            await asyncio.sleep(0.01)
        self.assertEqual(len(websocket.sent), 2)
        self.assertEqual(unpack_frame(websocket.sent[1])[0], fresh)
        with stream._delivery_lock:
            self.assertEqual(stream._frames_delivered, 1)

        websocket.received.put_nowait("STOP")
        await asyncio.wait_for(task, timeout=0.2)

    async def test_queued_second_credit_pipelines_latest_fresh_frame(self):
        stream = self._stream()
        stream._loop = asyncio.get_running_loop()
        stream._frame_ready = asyncio.Event()
        websocket = _FakeWebSocket()
        websocket.received.put_nowait(FRAME_REQUEST)

        task = asyncio.create_task(
            stream._stream_pull(websocket, FRAME_REQUEST))
        await asyncio.sleep(0)
        first = b"\xff\xd8first\xff\xd9"
        stream._publish_frame(first)
        await asyncio.wait_for(websocket.sent_event.wait(), timeout=0.2)
        self.assertEqual(unpack_frame(websocket.sent[0])[0], first)

        websocket.sent_event.clear()
        stream._publish_frame(b"\xff\xd8superseded\xff\xd9")
        latest = b"\xff\xd8latest\xff\xd9"
        stream._publish_frame(latest)
        await asyncio.wait_for(websocket.sent_event.wait(), timeout=0.2)
        self.assertEqual(len(websocket.sent), 2)
        self.assertEqual(unpack_frame(websocket.sent[1])[0], latest)
        with stream._delivery_lock:
            self.assertEqual(stream._frames_delivered, 2)
            self.assertEqual(stream._frames_skipped, 1)

        websocket.received.put_nowait("STOP")
        await asyncio.wait_for(task, timeout=0.2)

    async def test_publish_wakes_event_driven_frame_waiter(self):
        stream = self._stream()
        stream._loop = asyncio.get_running_loop()
        stream._frame_ready = asyncio.Event()

        waiter = asyncio.create_task(stream._wait_for_fresh_frame(0))
        await asyncio.sleep(0)
        fresh = b"\xff\xd8event-wake\xff\xd9"
        stream._publish_frame(fresh)

        packet, sequence = await asyncio.wait_for(waiter, timeout=0.02)
        self.assertEqual(sequence, 1)
        self.assertEqual(unpack_frame(packet)[0], fresh)

    async def test_handler_selects_flow_from_negotiated_subprotocol(self):
        stream = self._stream()
        stream._stream_pull = AsyncMock()
        stream._stream_push = AsyncMock()
        stream._stream_legacy = AsyncMock()

        pull_client = _FakeWebSocket(PULL_SUBPROTOCOL)
        pull_client.received.put_nowait(FRAME_REQUEST)
        await stream._handle_client(pull_client)
        stream._stream_pull.assert_awaited_once_with(
            pull_client, FRAME_REQUEST)
        stream._stream_push.assert_not_awaited()
        stream._stream_legacy.assert_not_awaited()

        stream._stream_pull.reset_mock()
        push_client = _FakeWebSocket(PUSH_SUBPROTOCOL)
        await stream._handle_client(push_client)
        stream._stream_pull.assert_not_awaited()
        stream._stream_push.assert_awaited_once_with(push_client)
        stream._stream_legacy.assert_not_awaited()

        stream._stream_push.reset_mock()
        legacy_client = _FakeWebSocket(None)
        await stream._handle_client(legacy_client)
        stream._stream_pull.assert_not_awaited()
        stream._stream_push.assert_not_awaited()
        stream._stream_legacy.assert_awaited_once_with(legacy_client)

    async def test_waiting_client_exits_when_server_stops(self):
        stream = self._stream()
        websocket = _FakeWebSocket(PULL_SUBPROTOCOL)
        websocket.received.put_nowait(FRAME_REQUEST)

        task = asyncio.create_task(stream._handle_client(websocket))
        await asyncio.sleep(0.02)
        self.assertEqual(stream._client_count(), 1)
        stream._server_stopping.set()
        stream._wake_frame_waiters()

        await asyncio.wait_for(task, timeout=0.2)
        self.assertEqual(stream._client_count(), 0)
        self.assertEqual(websocket.sent, [])

    async def test_push_sends_frames_without_next_request(self):
        stream = self._stream()
        stream._loop = asyncio.get_running_loop()
        stream._frame_ready = asyncio.Event()
        websocket = _FakeWebSocket(PUSH_SUBPROTOCOL)

        task = asyncio.create_task(stream._stream_push(websocket))
        await asyncio.sleep(0)

        # No NEXT sent by client; server pushes fresh frames on its own.
        first = b"\xff\xd8push-first\xff\xd9"
        stream._publish_frame(first)
        await asyncio.wait_for(websocket.sent_event.wait(), timeout=0.2)
        self.assertEqual(unpack_frame(websocket.sent[0])[0], first)

        # Second frame pushed without any client credit.
        websocket.sent_event.clear()
        second = b"\xff\xd8push-second\xff\xd9"
        stream._publish_frame(second)
        await asyncio.wait_for(websocket.sent_event.wait(), timeout=0.2)
        self.assertEqual(len(websocket.sent), 2)
        self.assertEqual(unpack_frame(websocket.sent[1])[0], second)

        with stream._delivery_lock:
            self.assertEqual(stream._frames_delivered, 2)

        stream._server_stopping.set()
        stream._wake_frame_waiters()
        websocket._closed = True
        await asyncio.wait_for(task, timeout=0.3)

    async def test_push_handles_clock_ping_concurrently(self):
        stream = self._stream()
        stream._loop = asyncio.get_running_loop()
        stream._frame_ready = asyncio.Event()
        websocket = _FakeWebSocket(PUSH_SUBPROTOCOL)
        websocket.received.put_nowait(CLOCK_PING_PREFIX + "ping42")

        task = asyncio.create_task(stream._stream_push(websocket))
        await asyncio.sleep(0.05)

        # PING is answered with PONG even though no frame was requested.
        pong_found = any(
            isinstance(s, str) and s.startswith(CLOCK_PONG_PREFIX + "ping42:")
            for s in websocket.sent)
        self.assertTrue(pong_found)

        stream._server_stopping.set()
        stream._wake_frame_waiters()
        websocket._closed = True
        await asyncio.wait_for(task, timeout=0.3)

    async def test_push_coalesces_stale_frames_to_latest(self):
        stream = self._stream()
        stream._loop = asyncio.get_running_loop()
        stream._frame_ready = asyncio.Event()
        websocket = _FakeWebSocket(PUSH_SUBPROTOCOL)

        task = asyncio.create_task(stream._stream_push(websocket))
        await asyncio.sleep(0)

        # Publish three frames rapidly before the send loop catches up.
        stream._publish_frame(b"\xff\xd8stale-1\xff\xd9")
        stream._publish_frame(b"\xff\xd8stale-2\xff\xd9")
        latest = b"\xff\xd8latest\xff\xd9"
        stream._publish_frame(latest)
        await asyncio.wait_for(websocket.sent_event.wait(), timeout=0.2)

        # First send coalesces to the latest frame; stale frames skipped.
        self.assertEqual(unpack_frame(websocket.sent[0])[0], latest)
        with stream._delivery_lock:
            self.assertGreaterEqual(stream._frames_skipped, 2)

        stream._server_stopping.set()
        stream._wake_frame_waiters()
        websocket._closed = True
        await asyncio.wait_for(task, timeout=0.3)


class StreamingMetadataTests(unittest.TestCase):
    def test_pull_timing_stats_are_averaged_and_reset(self):
        stream = CamWsStream(width=8, height=6)
        stream._record_delivery(4, 6)
        stream._record_pull_timing(
            wait_ms=1.0, pack_ms=2.0, send_ms=3.0, ack_ms=4.0,
            cycle_ms=10.0, packet_bytes=10 * 1024)
        stream._record_pull_timing(
            wait_ms=3.0, pack_ms=4.0, send_ms=5.0, ack_ms=6.0,
            cycle_ms=18.0, packet_bytes=14 * 1024)

        self.assertEqual(
            stream._take_delivery_stats(),
            (1, 1, 2.0, 3.0, 4.0, 5.0, 14.0, 12.0))
        self.assertEqual(
            stream._take_delivery_stats(),
            (0, 0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0))

    def test_deferred_frame_is_packed_once_when_sent(self):
        stream = CamWsStream(
            width=8, height=6, defer_frame_packing=True)
        jpeg = b"\xff\xd8deferred\xff\xd9"

        with patch("app.cam_ws_stream.pack_frame", wraps=pack_frame) as pack:
            stream._publish_frame(jpeg)
            pack.assert_not_called()
            frame, sequence = stream._get_frame()
            first = stream._packet_for_send(frame, sequence)
            second = stream._packet_for_send(frame, sequence)

        self.assertIs(first, second)
        self.assertEqual(pack.call_count, 1)
        self.assertEqual(unpack_frame(first)[0], jpeg)

    def test_wifi_power_save_can_be_disabled_for_streaming(self):
        stream = CamWsStream(
            width=8, height=6, wifi_power_save=False)
        completed = type("Completed", (), {"returncode": 0})()

        with patch("app.cam_ws_stream.subprocess.run", return_value=completed) as run:
            stream._configure_wifi_power_save()

        run.assert_called_once_with(
            ["iw", "dev", "wlan0", "set", "power_save", "off"],
            stdout=__import__("subprocess").DEVNULL,
            stderr=__import__("subprocess").DEVNULL,
            timeout=3, check=False)

    def test_published_metadata_has_empty_boxes_and_capture_time(self):
        stream = CamWsStream(width=8, height=6)
        stream._publish_frame(b"\xff\xd8empty-boxes\xff\xd9", 123.25)

        packet, sequence = stream._get_frame()
        jpeg, metadata = unpack_frame(packet)
        self.assertEqual(sequence, 1)
        self.assertEqual(jpeg, b"\xff\xd8empty-boxes\xff\xd9")
        self.assertEqual(metadata["boxes"], [])
        self.assertEqual(metadata["capture_monotonic_ms"], 123.25)
        self.assertEqual(metadata["width"], 8)
        self.assertEqual(metadata["height"], 6)

    def test_step_encodes_only_when_client_connected(self):
        events = []
        jpeg = b"\xff\xd8current\xff\xd9"
        stream = CamWsStream(width=8, height=6, jpeg_quality=61)
        image = _StepImage(events, jpeg)
        stream._cam = _StepCamera(events, image)
        stream._client_count = lambda: 0
        stream._last_log = __import__("time").monotonic()

        stream.step(None)
        self.assertEqual(events, ["read"])
        self.assertIsNone(stream._latest_frame)

        stream._client_count = lambda: 1
        stream.step(None)
        self.assertEqual(events, ["read", "read", ("encode", 61)])
        packet, sequence = stream._get_frame()
        jpeg_out, metadata = unpack_frame(packet)
        self.assertEqual(sequence, 1)
        self.assertEqual(jpeg_out, jpeg)
        self.assertEqual(metadata["boxes"], [])
        self.assertIsInstance(metadata["capture_monotonic_ms"], float)


if __name__ == "__main__":
    unittest.main()
