"""MXT1 图传协议层：帧解包与时钟同步。

MaixCAM streaming app 的自定义 WebSocket 协议：
  - 帧格式: [b"MXT1"][jpeg_len uint32 BE][jpeg][utf-8 JSON metadata]
  - 拉流子协议 mxt1-pull，请求帧 MXT1:NEXT
  - 时钟同步 MXT1:PING:<id> / MXT1:PONG:<id>:<recv_ms>:<send_ms>
"""
import statistics
import struct
import time

FRAME_MAGIC = b"MXT1"
FRAME_REQUEST = "MXT1:NEXT"
CLOCK_PING_PREFIX = "MXT1:PING:"
CLOCK_PONG_PREFIX = "MXT1:PONG:"
PULL_SUBPROTOCOL = "mxt1-pull"
_HEADER = struct.Struct(">4sI")


def unpack_frame(packet):
    """解 MXT1 帧：返回 (jpeg_bytes, metadata_dict)。"""
    magic, jpeg_len = _HEADER.unpack_from(packet, 0)
    if magic != FRAME_MAGIC:
        raise ValueError("bad magic")
    jpeg_end = _HEADER.size + jpeg_len
    jpeg = packet[_HEADER.size:jpeg_end]
    import json
    metadata = json.loads(packet[jpeg_end:].decode("utf-8"))
    return jpeg, metadata


async def clock_sync(ws, rounds=20):
    """多轮 PING/PONG 估计设备时钟相对 PC 单调时钟的偏移（ms）。"""
    offsets, rtts = [], []
    for i in range(rounds):
        t0 = time.monotonic() * 1e3
        await ws.send(f"{CLOCK_PING_PREFIX}sync{i}")
        msg = await ws.recv()
        t1 = time.monotonic() * 1e3
        if not msg.startswith(CLOCK_PONG_PREFIX):
            continue
        parts = msg.split(":")
        if len(parts) != 5 or parts[1] != "PONG":
            continue
        ping_id, recv_ms, send_ms = parts[2], float(parts[3]), float(parts[4])
        rtts.append(t1 - t0)
        offsets.append((recv_ms + send_ms) / 2 - (t0 + t1) / 2)
    offset = statistics.median(offsets) if offsets else 0.0
    rtt = statistics.median(rtts) if rtts else 0.0
    return offset, rtt
