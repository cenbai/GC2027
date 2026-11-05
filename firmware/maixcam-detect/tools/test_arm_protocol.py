# -*- coding: utf-8 -*-
"""臂端相机 <-> ESP32 协议自检（主机侧，不需要任何设备）。

校验三件事（对应 docs/机械臂模块设计.md §7.1/§7.3）：
  1. CRC-8/ATM 实现与标准校验值一致（"123456789" -> 0xF4）；
  2. 相机侧 build_frame() 组出的帧能被**按 ESP32 arm_link.cpp 同逻辑写的解析器**解出；
  3. VISION_RESULT 的 20 字节项（w/h 为 u16）与位姿回显字段逐字段对齐。

用法：python3 tools/test_arm_protocol.py     （退出码 0 = 全通过）
"""

import os
import struct
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from app import arm_uart as A  # noqa: E402


def crc8_ref(data):
    """独立实现一份，避免"用被测函数验被测函数"。"""
    crc = 0
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = ((crc << 1) ^ 0x07) & 0xFF if (crc & 0x80) else ((crc << 1) & 0xFF)
    return crc


def esp_parse(buf):
    """与 firmware/esp32-chassis/src/link/arm_link.cpp 的 ST_HDR/ST_LEN/ST_DAT/ST_CRC 同逻辑。"""
    out, st, flen, fd = [], 0, 0, bytearray()
    for b in buf:
        if st == 0:
            if b == 0xAA:
                st = 1
        elif st == 1:
            if 1 <= b <= 127:
                flen, fd, st = b, bytearray(), 2
            else:
                st = 0
        elif st == 2:
            fd.append(b)
            if len(fd) >= flen:
                st = 3
        else:
            if crc8_ref(fd) == b:
                out.append(bytes(fd))
            st = 0
    return out


def main():
    ok = True

    v = A.crc8_atm(b"123456789")
    print("1) CRC-8/ATM 标准校验值: 0x%02X (期望 0xF4) -> %s" % (v, "PASS" if v == 0xF4 else "FAIL"))
    ok &= (v == 0xF4)

    items = [A.pack_item(156, 260, 133, 117, 92, 0, 2, A.IF_VALID | A.IF_RING_NO_CLS),
             A.pack_item(302, 258, 36, 125, 88, 0, 1, A.IF_VALID | A.IF_BOX_AT_EDGE)]
    body = A.pack_vision_result(items, pose_echo=(1234, 5678))
    frame = A.build_frame(A.MSG_VISION_RESULT, body)
    got = esp_parse(frame)
    print("2) 组帧 %d 字节 -> ESP32 解析器解出 %d 帧" % (len(frame), len(got)))
    if len(got) != 1:
        print("   FAIL: 帧数不对")
        return 1
    p = got[0]
    n, bf = p[13], p[14]
    item0 = p[15:15 + A.ITEM_LEN]                     # 头 13 + [n][flags] 2 = 15，每项 20B
    dx, dy, x, y, w, h, sc, slot, no, fl, cu, cv = struct.unpack(">hhhhHHBBBBhh", item0)
    pe_off = 15 + n * A.ITEM_LEN
    pe = struct.unpack(">HH", p[pe_off:pe_off + 4])
    print("3) type=0x%02X src=%d dst=%d n_items=%d body_flags=0x%02X" % (p[1], p[8], p[9], n, bf))
    print("   item0 cu=%d cv=%d w=%d h=%d score=%d ring_no=%d flags=0x%02X pose_echo=%s"
          % (cu, cv, w, h, sc, no, fl, pe))
    good = (p[1] == A.MSG_VISION_RESULT and p[8] == A.SRC_CAMERA and p[9] == A.SRC_ESP32
            and n == 2 and bf == 0x01 and (cu, cv, w, h, sc, no) == (156, 260, 133, 117, 92, 2)
            and pe == (1234, 5678))
    print("   字段对齐 -> %s" % ("PASS" if good else "FAIL"))
    ok &= good

    # 截断/错 CRC 必须被拒（"消灭静默接受错数据"）
    bad = bytearray(frame)
    bad[-1] ^= 0xFF
    rejected = (len(esp_parse(bytes(bad))) == 0)
    print("4) CRC 被改一位 -> %s" % ("PASS 被拒" if rejected else "FAIL 竟然通过"))
    ok &= rejected

    trunc = esp_parse(frame[:len(frame) - 3])
    ok &= (len(trunc) == 0)
    print("5) 截断帧 -> %s" % ("PASS 被拒" if not trunc else "FAIL"))

    print("---- %s ----" % ("全部通过" if ok else "存在失败"))
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
