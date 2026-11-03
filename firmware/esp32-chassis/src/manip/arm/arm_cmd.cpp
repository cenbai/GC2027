// ── 机械臂/舵机命令处理（组合根的臂侧子树）─────────────────────────────
// 职责：0x20/0x21/0x23/0x24/0x25/0x26/0x27/0x2A/0x2B/0x2E/0x2F/0x37/0x38/0x3A/0x3C
//       的分发与 0x28/0x29/0x30/0x31/0x39 上报。
// 单位：协议边界 0.1mm / 0.01°；模块内一律 mm/度/ms。
// 依赖：arm.h（唯一门面）、link（帧）、devices/servo（脉宽标定通道）、mast（雷达收放）。
// 禁止：在本文件写控制律或安全判据；臂内部状态只经 arm.h 访问。
//
// 执行模型：命令任务串行执行一条命令，动作命令 = 阻塞函数。
// 协议要求在阻塞前先回 ACK（桥的 ACK 超时远短于动作时长），因此每条动作命令的
// 形态是：启动（返回值决定 ACK 0/1）→ 等待（阻塞到收尾）。中间不插入其它命令。

#include "arm_cmd.h"

#include <Arduino.h>
#include <math.h>
#include <string.h>

#include "chassis_config.h"      // 参数统一入口（config/manip.h 在此聚合）
#include "link/arm_cam.h"        // arm_cam_set_capture_mode
#include "link/link.h"           // link_ack / link_tx_usb / link_read_*
#include "manip/arm/arm.h"       // 臂域唯一门面
#include "manip/mast.h"          // mast_set
#include "devices/servo/servo.h" // servo_set_us

// ── 上报辅助（线上 16B：AA 0E FE <cmd> + 11B + CRC8，与桥 protocol.py 一致）──

// 0x28 轴回读应答：[axis][flags][pos_mm_x100_i32][pos_counts_i32][rsv]
// flags bit0=在线 bit1=闭环中 bit2=上一条动作异常收尾（动作结果位，不是锁存）
//       bit3=已校准
static void send_arm_pos(uint8_t ax) {
    int32_t pos = 0;
    int32_t mm100 = 0;
    uint8_t flags = 0;
    if (ax < ARM_AXIS_COUNT) {
        pos = arm_axis_counts(ax);
        const float mm = arm_axis_mm(ax);
        mm100 = (int32_t)(mm * 100.0f + (mm >= 0.0f ? 0.5f : -0.5f));
        flags = (uint8_t)((arm_axis_present(ax) ? 1 : 0) |
                          (arm_axis_busy(ax) ? 2 : 0) |
                          (arm_axis_failed(ax) ? 4 : 0) |
                          (arm_is_calibrated() ? 8 : 0));
    } else {
        // 轴 2 = 转臂舵机：无位置反馈，回**最后命令角**（0.01°）到 mm100 字段。
        const float deg = arm_rotate_command_deg();
        const bool valid_cmd = deg >= 0.0f;
        mm100 = valid_cmd ? (int32_t)(deg * 100.0f + 0.5f) : 0;
        flags = (uint8_t)((valid_cmd ? 1 : 0) |
                          (arm_rotate_busy() ? 2 : 0) |
                          (arm_is_calibrated() ? 8 : 0));
    }
    uint8_t out[13];
    out[0] = 0xFE; out[1] = 0x28;
    out[2] = ax;
    out[3] = flags;
    out[4] = (uint8_t)(mm100 >> 24); out[5] = (uint8_t)(mm100 >> 16);
    out[6] = (uint8_t)(mm100 >> 8);  out[7] = (uint8_t)mm100;
    out[8] = (uint8_t)(pos >> 24); out[9] = (uint8_t)(pos >> 16);
    out[10] = (uint8_t)(pos >> 8); out[11] = (uint8_t)pos;
    out[12] = 0;   // 保留
    link_tx_usb(out, sizeof out);
}

// 0x29 ACTION_RESULT：[action][result][grasp_ok_u16][place_ok_u16]
// 结果码见 task/task.h；STOP 冻结时不发。后 4 字节是命题要的**正确次数**（原来空着）：
// 抓取正确次数 / 放置正确次数，口径唯一来源 = getRaws/presence（判据在任务域）。
void arm_cmd_send_action_result(uint8_t action, uint8_t result) {
    uint8_t f[13] = {0xFE, 0x29, action, result, 0, 0, 0, 0, 0, 0, 0, 0, 0};
    uint16_t g_ok = 0, g_all = 0, p_ok = 0, p_all = 0;
    arm_grasp_counts(&g_ok, &g_all, &p_ok, &p_all);
    f[4] = (uint8_t)(g_ok >> 8);  f[5] = (uint8_t)(g_ok & 0xFF);
    f[6] = (uint8_t)(p_ok >> 8);  f[7] = (uint8_t)(p_ok & 0xFF);
    link_tx_usb(f, sizeof f);
}

// 0x30 校准结果：[flags][lift_reason][ext_reason][lift_pos_i32][ext_pos_i32]
// flags bit0=已执行 bit1=升降命中 bit2=舵机OK bit3=伸缩命中 bit4=双轴已归零。
// 两个触发点：0x25 手动校准、上电启动动作（arm_boot_service）的自动校准。
static void send_calib_report(bool executed, const arm_calib_result_t *res) {
    if (!res) return;
    uint8_t out[13];
    out[0] = 0xFE; out[1] = 0x30;
    out[2] = (uint8_t)((executed ? 1 : 0) |
                       (res->lift_hit ? 2 : 0) |
                       (res->rot_ok ? 4 : 0) |
                       (res->ext_hit ? 8 : 0) |
                       (res->zeroed == 0x03 ? 16 : 0));
    out[3] = res->lift_reason;
    out[4] = res->ext_reason;
    const int32_t lp = arm_axis_counts(0);
    const int32_t ep = arm_axis_counts(1);
    out[5] = (uint8_t)(lp >> 24); out[6] = (uint8_t)(lp >> 16);
    out[7] = (uint8_t)(lp >> 8);  out[8] = (uint8_t)lp;
    out[9] = (uint8_t)(ep >> 24); out[10] = (uint8_t)(ep >> 16);
    out[11] = (uint8_t)(ep >> 8); out[12] = (uint8_t)ep;
    link_tx_usb(out, sizeof out);
}

// 0x31 视觉对中状态应答：[state][reason][n_rings][iters][u_i16][v_i16][w_u16][ring_no]
static void send_align_status(void) {
    const align_status_t *v = arm_align_status();
    uint8_t out[13];
    out[0] = 0xFE; out[1] = 0x31;
    out[2] = v->state;  out[3] = v->reason;
    out[4] = v->n_rings; out[5] = v->iters;
    out[6] = (uint8_t)((uint16_t)v->u_err >> 8);
    out[7] = (uint8_t)((uint16_t)v->u_err & 0xFF);
    out[8] = (uint8_t)((uint16_t)v->v_err >> 8);
    out[9] = (uint8_t)((uint16_t)v->v_err & 0xFF);
    out[10] = (uint8_t)(v->w_px >> 8);
    out[11] = (uint8_t)(v->w_px & 0xFF);
    out[12] = v->ring_no;
    link_tx_usb(out, sizeof out);
}

// 0x39 扫描状态应答：[state][reason][psi_deg][steps][rings_seen][hints][rsv×4][elapsed_s]
static void send_scan_status(void) {
    const scan_status_t *v = arm_scan_status();
    uint8_t out[13];
    out[0] = 0xFE; out[1] = 0x39;
    out[2] = v->state; out[3] = v->reason;
    out[4] = (uint8_t)lroundf(v->psi_cmd);
    out[5] = v->steps; out[6] = v->rings_seen; out[7] = v->hints_pending;
    out[8] = 0; out[9] = 0; out[10] = 0; out[11] = 0;
    out[12] = (uint8_t)(v->elapsed_ms / 1000u);
    link_tx_usb(out, sizeof out);
}

// ── 生命周期 ────────────────────────────────────────────────────────
bool arm_cmd_init(void) {
    const bool ok = arm_init();
    arm_set_action_result_cb(arm_cmd_send_action_result);   // 0x29
    arm_set_calib_cb(send_calib_report);            // 0x30
    return ok;
}

// ── 命令分发（臂侧命令；payload[0]=0xFE、payload[1]=cmd 已在 main 校验）──
bool arm_cmd_handle(const uint8_t *d, uint8_t len) {
    switch (d[1]) {
    case 0x21: // SERVO_SET [id][angle_ddeg_i16] —— 舵机直控（0.1°，调试通道）
        if (len == 5 && d[2] < ARM_SERVO_COUNT) {
            const float deg = (float)link_read_i16(&d[3]) / 10.0f;
            link_ack(arm_servo_set_deg(d[2], deg) ? 1 : 0);
        } else link_ack(0);
        return true;

    case 0x20: // MANIP_ACTION [action][param] —— 原子动作（阻塞到收尾，结果走 0x29）
        if (len != 4) { link_ack(0); return true; }
        if (!arm_action_start(d[2], d[3])) {
            Serial.printf("[X] %s(param=%u) 启动被拒：动作/参数非法或臂忙\n",
                          arm_action_name(d[2]), (unsigned)d[3]);
            link_ack(0);
            return true;
        }
        link_ack(1);
        arm_action_wait();
        return true;

    case 0x23: // TRAY_SET [slot] —— 物料盘到槽位（1..3）
        if (len == 3) link_ack(arm_tray_select(d[2]) ? 1 : 0);
        else link_ack(0);
        return true;

    case 0x24: // MAST_SET [up|down] —— 雷达收放（0=放 1=收）
        if (len == 3) link_ack(mast_set(d[2] != 0) ? 1 : 0);
        else link_ack(0);
        return true;

    case 0x2A: // SERVO_US [id][us_u16] —— 脉宽直控（舵机量程标定专用）
        if (len == 5 && d[2] < ARM_SERVO_COUNT) {
            const uint16_t us = link_read_u16(&d[3]);
            link_ack(servo_set_us((servo_id_t)d[2], us) ? 1 : 0);
        } else link_ack(0);
        return true;

    case 0x2B: // ARM_LIMITS [state] —— 台架软限位全旁路（RAM，复位恢复默认）
        if (len == 3) link_ack(arm_set_soft_limit_bypass(d[2] != 0) ? 1 : 0);
        else link_ack(0);
        return true;

    case 0x26: // ARM_MOVE_MM [dir][mm_u16] —— 臂唯一运动入口（阻塞到位）
        if (len != 5) { link_ack(0); return true; }
        if (!arm_move_mm(d[2], link_read_u16(&d[3]))) { link_ack(0); return true; }
        link_ack(1);
        arm_wait_axes_idle();
        return true;

    // 0x3C ARM_MOVE_MM_POS [axis][mm_x10_u16][rpm_u16] —— 位置模式到绝对 mm
    //   payload = FE 3C axis mmH mmL rpmH rpmL ⇒ len = 7。
    case 0x3C:
        if (len != 7) { link_ack(0); return true; }
        if (!arm_move_mm_pos(d[2], (float)link_read_u16(&d[3]) * 0.1f,
                             link_read_u16(&d[5]))) {
            link_ack(0);
            return true;
        }
        link_ack(1);
        arm_wait_axes_idle();
        return true;

    case 0x3F: // ARM_RAW_PALETTE [c1][c2][c3] —— 本批原料三种任务码颜色
        // 条数按帧长派生（n = len − 2），不在固件里写死 3：palette 条数就是 action=12 的
        // 批次件数，也是相机三色配对的容量上限（ARM_RAW_PALETTE_MAX）。
        if (len >= 3 && (uint8_t)(len - 2u) <= ARM_RAW_PALETTE_MAX) {
            link_ack(arm_set_raw_palette(&d[2], (uint8_t)(len - 2u)) ? 1 : 0);
        } else link_ack(0);
        return true;

    case 0x3A: // CHAIN_MAP：3B 环→槽映射 / 6B 映射+任务环序（全流程用 6B 原子包）
        if (len == 5) {
            const uint8_t map[3] = { d[2], d[3], d[4] };
            link_ack(arm_chain_set_map(map) ? 1 : 0);
        } else if (len == 8) {
            const uint8_t map[3] = { d[2], d[3], d[4] };
            const uint8_t order[3] = { d[5], d[6], d[7] };
            link_ack(arm_chain_set_plan(map, order) ? 1 : 0);
        } else link_ack(0);
        return true;

    case 0x37: // ARM_RELEASE [state] —— 维护态失能/恢复（人工摆位）
        if (len == 3) link_ack(arm_set_released(d[2] != 0) ? 1 : 0);
        else link_ack(0);
        return true;

    case 0x27: // ARM_POS [axis] —— 只读回读（应答 0x28）
        if (len == 3 && d[2] <= 2) {
            send_arm_pos(d[2]);
            link_ack(1);
        } else link_ack(0);
        return true;

    case 0x25: // ARM_CALIBRATE —— 完整校准（同步阻塞，最长 ~90s）
        if (len == 2) {
            arm_calib_result_t res;
            const bool executed = arm_calibrate(&res);
            send_calib_report(executed, &res);
            link_ack(executed ? 1 : 0);
        } else link_ack(0);
        return true;

    case 0x2E: // ARM_VISUAL_CENTER [sub...] —— 视觉伺服对中（0x2E/0x31）
    {
        const uint8_t sub = (len >= 3) ? d[2] : 0xFF;
        if (sub == 0 && len == 3) {
            if (!arm_align_start(-1.0f, ARM_VIS_D_PRESET_COUNTS / ARM_EXTEND_COUNTS_PER_MM)) {
                link_ack(0);
                return true;
            }
            link_ack(1);
            arm_align_wait();
        } else if (sub == 3 && len == 5) {
            // 带参启动：psi_target_cdeg_i16（目标转臂命令角 0.01°）
            const int16_t cdeg = (int16_t)(((uint16_t)d[3] << 8) | (uint16_t)d[4]);
            if (!arm_align_start((float)cdeg / 100.0f,
                                 ARM_VIS_D_PRESET_COUNTS / ARM_EXTEND_COUNTS_PER_MM)) {
                link_ack(0);
                return true;
            }
            link_ack(1);
            arm_align_wait();
        } else if (sub == 4 && len == 9) {
            // 带参启动（含半径）：psi_target_cdeg_i16 + d_counts_i32（<=0 保持当前）
            const int16_t cdeg = (int16_t)(((uint16_t)d[3] << 8) | (uint16_t)d[4]);
            const int32_t dcounts = (int32_t)(((uint32_t)d[5] << 24) | ((uint32_t)d[6] << 16) |
                                              ((uint32_t)d[7] << 8) | (uint32_t)d[8]);
            if (!arm_align_start((float)cdeg / 100.0f,
                                 (float)dcounts / ARM_EXTEND_COUNTS_PER_MM)) {
                link_ack(0);
                return true;
            }
            link_ack(1);
            arm_align_wait();
        } else if (sub == 1) {
            arm_align_abort();
            link_ack(1);
        } else if (sub == 2) {
            send_align_status();
            link_ack(1);
        } else link_ack(0);
        return true;
    }

    case 0x38: // ARM_SCAN [sub...] —— 连续扫描（发现器，0x38/0x39）
    {
        const uint8_t sub = (len >= 3) ? d[2] : 0xFF;
        if (sub == 0 && len == 11) {
            const int16_t lo = (int16_t)(((uint16_t)d[3] << 8) | d[4]);
            const int16_t hi = (int16_t)(((uint16_t)d[5] << 8) | d[6]);
            const uint16_t st = (uint16_t)(((uint16_t)d[7] << 8) | d[8]);
            if (!arm_scan_run((float)lo / 100.0f, (float)hi / 100.0f,
                              (float)st / 10.0f)) {
                link_ack(0);
                return true;
            }
            link_ack(1);
            arm_scan_wait();
        } else if (sub == 3 && len == 16) {
            // "一趟走完（边扫边对中）"不存在：扫描只做发现，对中按需单独调用。
            Serial.println("[AS] sub=3 边扫边对中已删除：请用 sub=0 扫描 + 对准接口");
            link_ack(0);
        } else if (sub == 1) {
            arm_scan_stop();
            link_ack(1);
        } else if (sub == 2) {
            send_scan_status();
            link_ack(1);
        } else link_ack(0);
        return true;
    }

    case 0x2F: // ARM_CAM_CTL [sub][arg] —— 臂端相机抓帧模式（按需接入）
        if (len == 4 && d[2] == 0) {
            link_ack(arm_cam_set_capture_mode(d[3]) ? 1 : 0);
        } else link_ack(0);
        return true;

    default:
        return false;
    }
}