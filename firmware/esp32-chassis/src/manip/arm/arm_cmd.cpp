#include "arm_cmd.h"

#include <Arduino.h>
#include <math.h>
#include <string.h>

#include "config/manip.h"        // ARM_VIS_D_PRESET_COUNTS / ARM_EXTEND_COUNTS_PER_MM
#include "link/arm_cam.h"        // arm_cam_set_capture_mode
#include "link/link.h"           // link_ack / link_tx_usb / link_read_*
#include "manip/arm/arm.h"       // 臂域唯一门面
#include "manip/mast.h"          // mast_set
#include "devices/servo/servo.h" // servo_set_us

// ── 上报辅助（帧格式与桥 protocol.py 一致：15 字节定长，payload 13B）──

// 0x28 轴回读应答：[axis][flags][pos_mm_x100_i32][pos_counts_i32][rsv]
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

// 0x29 ACTION_RESULT：[action][result]（结果码见 arm/task/task.h）。
static void send_action_result(uint8_t action, uint8_t result) {
    uint8_t f[13] = {0xFE, 0x29, action, result, 0, 0, 0, 0, 0, 0, 0, 0, 0};
    link_tx_usb(f, sizeof f);
}

// 0x30 校准结果：[flags][lift_reason][ext_reason][lift_pos_i32][ext_pos_i32]
// flags bit0=已执行 bit1=升降命中 bit2=舵机OK bit3=伸缩命中 bit4=双轴已归零。
// 两个触发点：0x25 手动校准、以及 arm_tick 内的上电自动校准（经回调到这里）。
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
    const arm_scan_status_t *v = arm_scan_status();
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
    arm_set_action_result_cb(send_action_result);   // 0x29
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

    case 0x20: // MANIP_ACTION [action][param] —— 原子动作
        if (len == 4) {
            const bool ok = arm_action_start(d[2], d[3]);
            if (!ok) {
                Serial.printf("[X] %s(param=%u) 启动失败：动作/参数非法\n",
                              arm_action_name(d[2]), (unsigned)d[3]);
            }
            link_ack(ok ? 1 : 0);
        } else link_ack(0);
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

    case 0x26: // ARM_MOVE_MM [dir][mm_u16] —— 臂唯一运动入口
        if (len == 5) {
            const uint8_t dir = d[2];
            const uint16_t mm = link_read_u16(&d[3]);
            const bool ok = arm_move_mm(dir, mm);
            link_ack(ok ? 1 : 0);
        } else link_ack(0);
        return true;

    // 0x3C ARM_MOVE_MM_POS [axis][mm_x10_u16][rpm_u16] —— 位置模式到绝对 mm
    //   **阶段 0 A/B 测量专用，不是生产入口**：与 0x26 共用同一套安全判据
    //   （校准/离线/停止未确认/在动/软限位/ψ-guard/故障锁存/恢复网），
    //   差别只在逼近方式（电机内部梯形规划 vs 本层每拍重算 + 爬行段 + 保持拍）。
    //   payload = FE 3C axis mmH mmL rpmH rpmL ⇒ len = 7。
    case 0x3C:
        if (len == 7) {
            const uint8_t axis = d[2];
            const float mm = (float)link_read_u16(&d[3]) * 0.1f;
            const uint16_t rpm = link_read_u16(&d[5]);
            link_ack(arm_move_mm_pos(axis, mm, rpm) ? 1 : 0);
        } else link_ack(0);
        return true;

    // 0x3D ARM_FAULT_CLEAR [force] —— 清故障锁存（0x26/0x25 都解不开的那把锁）
    //   force=0：软类（瞬态 TX 失败/位置回读失联）直接清；硬类（堵转保护/过流过温/
    //            无进展/越软限位）只累计人工确认次数；force=1 才真清。
    //   清后该轴进入恢复网：只许朝向离开硬端的方向、首条 ≤2mm、限速 15mm/s，
    //   直到正常到位一次才恢复常规转速（device_recovery）。
    //   为什么需要它：0x26 的清除路径被 dev_check_base 自己挡住，唯一解锁方式曾是
    //   0x25 完整校准（软接触把两轴顶到硬端持续堵转）或复位，两者都有机械损伤风险。
    //   ⚠ 不校验 exec_manip_allowed()：清锁存不是运动命令，底盘动作忙时也必须能清；
    //     运动许可仍由 device 层逐条判据把关。
    //   ⚠ 命令字节用 0x3D：0x3B 已被底盘 0x16 站点精定位的**上报**帧占用。
    case 0x3D:
        if (len == 3) link_ack(arm_fault_clear(d[2] != 0) ? 1 : 0);
        else link_ack(0);
        return true;

    case 0x3A: // CHAIN_MAP [环1槽][环2槽][环3槽] —— 链式取放环→槽映射
        if (len == 5) {
            const uint8_t map[3] = { d[2], d[3], d[4] };
            link_ack(arm_chain_set_map(map) ? 1 : 0);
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

    case 0x25: // ARM_CALIBRATE —— 完整校准（同步阻塞，最长 ~90s，桥侧超时给足）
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
            const bool ok = !arm_action_busy() &&
                            arm_align_start(-1.0f, ARM_VIS_D_PRESET_COUNTS / ARM_EXTEND_COUNTS_PER_MM);
            link_ack(ok ? 1 : 0);
        } else if (sub == 3 && len == 5) {
            // 带参启动：psi_target_cdeg_i16（目标转臂命令角 0.01°）
            const int16_t cdeg = (int16_t)(((uint16_t)d[3] << 8) | (uint16_t)d[4]);
            const bool ok = !arm_action_busy() &&
                            arm_align_start((float)cdeg / 100.0f,
                                            ARM_VIS_D_PRESET_COUNTS / ARM_EXTEND_COUNTS_PER_MM);
            link_ack(ok ? 1 : 0);
        } else if (sub == 4 && len == 9) {
            // 带参启动（含半径）：psi_target_cdeg_i16 + d_counts_i32（<=0 保持当前）
            const int16_t cdeg = (int16_t)(((uint16_t)d[3] << 8) | (uint16_t)d[4]);
            const int32_t dcounts = (int32_t)(((uint32_t)d[5] << 24) | ((uint32_t)d[6] << 16) |
                                              ((uint32_t)d[7] << 8) | (uint32_t)d[8]);
            const bool ok = !arm_action_busy() &&
                            arm_align_start((float)cdeg / 100.0f,
                                            (float)dcounts / ARM_EXTEND_COUNTS_PER_MM);
            link_ack(ok ? 1 : 0);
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
            const bool ok = !arm_action_busy() &&
                            arm_scan_run((float)lo / 100.0f, (float)hi / 100.0f,
                                         (float)st / 10.0f);
            link_ack(ok ? 1 : 0);
        } else if (sub == 3 && len == 16) {
            // 旧"一趟走完（边扫边对中）"已删除：扫描只做发现，对中按需单独调用。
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

    case 0x2F: // ARM_CAM_CTL [sub][arg] —— 臂端相机抓帧模式（A5 按需接入）
        if (len == 4 && d[2] == 0 && !arm_is_busy()) {
            link_ack(arm_cam_set_capture_mode(d[3]) ? 1 : 0);
        } else link_ack(0);
        return true;

    default:
        return false;
    }
}
