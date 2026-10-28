#pragma once
// ── arm 主机回归公共驱动：复位 → 初始化 → 发命令（阻塞动作由固件自己推进）───
// 命令模型（重构后）：arm_cmd_handle() 对动作类命令是**阻塞**的——启动后回 ACK，
// 然后在等待循环里 vTaskDelay(1) 逐拍推进。因此主机侧只需把"控制拍"挂到
// host_on_tick（每个 vTaskDelay 必被调用），仿真即确定性前进：
//   控制拍 = ctrl_control_step()（器件巡检 + 轴闭环；真机上是 ctrl 的独立任务）。
// 假电机/假相机都读虚拟时钟自我积分/出帧，不需要额外的推进钩子。
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <vector>

#include "harness.h"
#include "arm_fakes.h"
#include "zdt_motor.h"
#include "link/link.h"
#include "manip/arm/arm.h"
#include "manip/arm/arm_cmd.h"
#include "manip/arm/ctrl/ctrl.h"

// 控制拍：挂到 host_on_tick。真机上这是 ctrl_init() 创建的独立任务；
// 主机回归没有 FreeRTOS 任务，就在每次 vTaskDelay 前手动跑一拍。
// 先派发假器件里到期的异步事件（等价于真机的 CAN RX 任务先于控制拍运行）。
inline void arm_host_control_step(void) {
    fake_devices_poll();
    ctrl_control_step();
}

// 初始化：复位假器件与虚拟时钟 → arm_cmd_init（arm_init + 0x29/0x30 回调注册）。
inline bool arm_host_boot(void) {
    host_reset_clock();
    fake_devices_reset();
    host_vtask_calls = 0;
    host_vtask_limit = -1;
    host_on_tick = arm_host_control_step;
    return arm_cmd_init();
}

// 推进 ms 毫秒：显式跑控制拍再推进虚拟时钟（非阻塞场景/速度闭环用）。
inline void arm_host_pump_ms(uint32_t ms) {
    for (uint32_t i = 0; i < ms; ++i) {
        arm_host_control_step();
        delay(1);
    }
}

// 一直推进直到 idle 或超时（is_idle 由调用方给，例如 !ctrl_axis_busy(0)）。
template <typename Fn>
inline bool arm_host_pump_until(Fn idle, uint32_t max_ms) {
    for (uint32_t t = 0; t < max_ms; ++t) {
        if (idle()) return true;
        arm_host_control_step();
        delay(1);
    }
    return idle();
}

// 发一条臂命令（协议入口）。动作类命令会阻塞到收尾（由固件等待循环驱动）。
inline bool arm_host_cmd(const uint8_t *payload, uint8_t len) {
    return arm_cmd_handle(payload, len);
}

// 填一帧命令 payload（FE + cmd + 参数），返回长度。
inline uint8_t arm_host_pack(uint8_t *out, uint8_t cmd, const void *args, uint8_t nargs) {
    out[0] = 0xFE;
    out[1] = cmd;
    if (args && nargs) memcpy(&out[2], args, nargs);
    return (uint8_t)(2 + nargs);
}

inline void arm_host_tx_reset(void) { Serial.tx.clear(); }

// 上报帧线上字节数：AA len FE cmd + 11B + crc8 = 16（帧内 len 字段 = LINK_REPORT_LEN = 14）。
static const int HOST_REPORT_BYTES = LINK_REPORT_LEN + 2;

// 串口字节流里找指定 cmd 的上报帧（要求长度/CRC 都对：错帧不算命中）。
inline bool arm_host_find_frame(uint8_t cmd, uint8_t out[HOST_REPORT_BYTES]) {
    const std::vector<uint8_t> &tx = Serial.tx;
    for (size_t off = 0; off + HOST_REPORT_BYTES <= tx.size(); ++off) {
        if (tx[off] == 0xAA && tx[off + 1] == LINK_REPORT_LEN &&
            tx[off + 2] == 0xFE && tx[off + 3] == cmd &&
            tx[off + HOST_REPORT_BYTES - 1] ==
                link_frame_crc8((uint8_t)LINK_REPORT_LEN, &tx[off + 2], LINK_REPORT_PAYLOAD)) {
            for (int i = 0; i < HOST_REPORT_BYTES; ++i) out[i] = tx[off + i];
            return true;
        }
    }
    return false;
}

// 取所有指定 cmd 的帧（按出现顺序；同样要求 CRC 通过）。
inline int arm_host_collect_frames(uint8_t cmd, uint8_t (*out)[HOST_REPORT_BYTES],
                                  int max_frames) {
    const std::vector<uint8_t> &tx = Serial.tx;
    int n = 0;
    for (size_t off = 0; off + HOST_REPORT_BYTES <= tx.size() && n < max_frames; ++off) {
        if (tx[off] == 0xAA && tx[off + 1] == LINK_REPORT_LEN &&
            tx[off + 2] == 0xFE && tx[off + 3] == cmd &&
            tx[off + HOST_REPORT_BYTES - 1] ==
                link_frame_crc8((uint8_t)LINK_REPORT_LEN, &tx[off + 2], LINK_REPORT_PAYLOAD)) {
            for (int i = 0; i < HOST_REPORT_BYTES; ++i) out[n][i] = tx[off + i];
            ++n;
        }
    }
    return n;
}

// ACK 状态（字节流里最后一个 CRC 通过的 ACK）：0xAA 0x03 0x01 [status] [crc8]。
inline int arm_host_last_ack(void) {
    const std::vector<uint8_t> &tx = Serial.tx;
    int status = -1;
    for (size_t off = 0; off + LINK_ACK_LEN + 2 <= tx.size(); ++off) {
        if (tx[off] == 0xAA && tx[off + 1] == LINK_ACK_LEN && tx[off + 2] == 0x01 &&
            tx[off + 4] == link_frame_crc8((uint8_t)LINK_ACK_LEN, &tx[off + 2], LINK_ACK_PAYLOAD)) {
            status = tx[off + 3];
        }
    }
    return status;
}

inline int32_t arm_host_i32(const uint8_t *p) {
    return (int32_t)(((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) |
                     ((uint32_t)p[2] << 8) | (uint32_t)p[3]);
}
inline int16_t arm_host_i16(const uint8_t *p) {
    return (int16_t)(((uint16_t)p[0] << 8) | (uint16_t)p[1]);
}
inline uint16_t arm_host_u16(const uint8_t *p) {
    return (uint16_t)(((uint16_t)p[0] << 8) | (uint16_t)p[1]);
}

// 发 0x25 完整校准（阻塞；成功回 0x30 + ACK=1）。
inline bool arm_host_calibrate(void) {
    arm_host_tx_reset();
    const uint8_t p[] = { 0xFE, 0x25 };
    arm_host_cmd(p, sizeof(p));
    return arm_host_last_ack() == 1;
}

// 断言宏与收尾。
#define TEST_CHECK(cond) do { if (!(cond)) { \
    std::fprintf(stderr, "FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond); ++g_fail; } } while (0)
#define TEST_CHECK_NEAR(a, b, tol) do { const double _a = (double)(a), _b = (double)(b), _t = (double)(tol); \
    if (!(fabs(_a - _b) <= _t)) { std::fprintf(stderr, \
        "FAIL %s:%d  |%s - %s| = |%.6f - %.6f| > %g\n", \
        __FILE__, __LINE__, #a, #b, _a, _b, _t); ++g_fail; } } while (0)

inline int arm_host_finish(const char *name, int fails) {
    if (fails) { std::fprintf(stderr, "FAIL %s (%d failed)\n", name, fails); return 1; }
    std::printf("PASS %s\n", name);
    return 0;
}