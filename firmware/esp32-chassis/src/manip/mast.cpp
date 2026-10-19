// ── 雷达收放实现：单舵机 up/down ──────────────────────────────
// 设计全文见 docs/机械臂模块设计.md §5.8。

#include "mast.h"

#include <Arduino.h>

#include "chassis_config.h"      // MAST_UP_DEG / MAST_DOWN_DEG / MAST_BOOT_DEG
#include "devices/servo/servo.h"

static bool     s_up = false;      // 按最近一次命令（false=放=展开）
static bool     s_known = false;   // 状态是否"已确定"（= 已下过一条确定的收或放命令）
static uint32_t s_cmd_ms = 0;      // 最近一次命令时刻（用于等斜坡走完）

// 【2026-10-06 用户要求】上电必须把该舵机驱动到确定状态，禁止 duty=0 悬空：
// 舵机无型号手册、无位置反馈，悬空时雷达安装角任意 ⇒ 外参失效且可能产生假障碍
// （详见 config/manip.h 中 MAST_BOOT_DEG 的说明与实机 R7 记录）。
// 语义：调用成功即认为"已确定"（命令已下发；无位置反馈的客观限制照实说明，
// 不假装有闭环——所以 mast_state_known() 反映的是"已命令到确定位"，不是"实测到位"）。
bool mast_init(void) {
    if (!servo_set_deg(SERVO_MAST, MAST_BOOT_DEG)) return false;
    s_up = (MAST_BOOT_DEG == MAST_UP_DEG);
    s_known = true;
    s_cmd_ms = millis();
    return true;
}

bool mast_set(bool up) {
    if (!servo_set_deg(SERVO_MAST, up ? MAST_UP_DEG : MAST_DOWN_DEG)) return false;
    s_up = up;
    s_known = true;
    s_cmd_ms = millis();
    return true;
}

bool mast_is_up(void) {
    return s_up;
}

// 状态是否已确定（已命令到收或放的确定位；上电初始化后会置真）
bool mast_state_known(void) {
    return s_known;
}

// 是否仍在斜坡行进中（命令刚下发的一小段时间内为真）：这段时间雷达角度在变，
// 外参不成立 ⇒ 上层应等它稳定后再采信雷达。
bool mast_is_settling(void) {
    if (!s_known) return true;                       // 未确定 = 视为一直在变
    return (millis() - s_cmd_ms) < MAST_SETTLE_MS;
}
