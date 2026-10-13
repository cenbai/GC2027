// ── 臂回零/标定：只读遥测 + 软接触回零 + 完整校准 ─────────────────────
// 从 arm.cpp 按职责切出（纯移动，行为零变化）。设计全文见
// docs/机械臂模块设计.md §10（零点获取）与 docs/操纵子系统设计.md §五。

#include <Arduino.h>
#include <stdlib.h>

#include "manip/arm_internal.h"
#include "chassis_config.h"
#include "devices/servo/servo.h"

// ── 软接触回零的内部参数/结果（**不对外**：标定通道已收敛进 arm_calibrate）──
// 速度模式现已是臂端两轴的**唯一运动方式**（见下方「速度模式闭环」一节）。
// 判据＝电流为主（hit_ma>0；位置停滞只在 hit_ma=0 时回退使用），因为本机构顶到
// 端部是"打滑/跳齿"而非堵转——顶住后编码器仍推进，位置判据永远等不到。
// ⛔ 必须有行程硬上限 max_travel_counts：判据没命中时靠它停，不能只靠 timeout
//    （超时期间一直在磨）。实测与推导见 docs/机械臂模块设计.md §10.2。
typedef struct {
    uint16_t rpm;
    uint16_t poll_ms;
    int32_t  stall_eps_counts;
    uint8_t  stall_win;
    uint16_t hit_ma;
    int32_t  max_travel_counts;
    uint32_t timeout_ms;
    uint8_t  direction;          // 0=CW 1=CCW（朝零点端）；两轴零点端都是 dir=1
} arm_soft_home_cfg_t;

typedef struct {
    int32_t  last_pos;
    uint16_t last_ma;
    uint32_t elapsed_ms;
    uint8_t  hit;
    uint8_t  reason;
} arm_soft_home_result_t;

// ── 只读遥测（软接触回零/阈值标定用）────────────────────────────
// 主动请求 0x3A，然后等一小段让事件回来（缓存由 arm_handle_zdt_event 填）。
// 为什么要"请求+等"而不是直接用缓存：缓存可能是上一次运动的残留值，
// 标定时必须拿到"当前这一瞬"的数据。
static bool arm_read_telem(arm_axis_t axis, uint16_t *rpm_out, uint16_t *ma_out) {
    if (axis < 0 || axis >= ARM_AXIS_COUNT) return false;
    arm_axis_state_t *st = &s_ax[axis];
    if (!st->present) return false;

    st->telem_valid = false;
    if (!zdt_read_system_state(st->addr)) return false;
    // 等应答（典型 <10ms；给 60ms 裕量）。此处短阻塞可接受：标定/回零是低频动作。
    const uint32_t t0 = millis();
    while (!st->telem_valid && (millis() - t0) < 60) {
        delay(1);
    }
    if (rpm_out) *rpm_out = st->telem_rpm;
    if (ma_out)  *ma_out  = st->telem_ma;
    return st->telem_valid;
}

// ── 软接触回零 ─────────────────────────────────────────────────
// 【判据：电流为主（hit_ma>0）／位置停滞（hit_ma=0），2026-10-09 实测定案】
//   为什么不能以位置为主：本机构顶到端部是**跳齿/打滑**，编码器照转（实测顶住后仍
//   推进 5932 counts）⇒ 位置判据永远等不到停滞，只会超时磨齿条。
//   电流为主：顶住瞬值远高于行程电流（升降实测行程≤1076mA、顶住 2567~3177mA），
//   阈值 + 连续 stall_win 拍去抖（细节见 arm.h）；无电流遥测时回退位置停滞判据。
// 本函数是软接触回零的专用速度环（与 arm_servo_* 同属速度模式，各自独立）。
// ⛔ 红线（中止语义）：只停本轴，**绝不调全机急停/互锁/轮系**（用户 2026-10-08 定案）。
static bool arm_soft_home(arm_axis_t axis, const arm_soft_home_cfg_t *cfg,
                   arm_soft_home_result_t *out) {
    if (axis < 0 || axis >= ARM_AXIS_COUNT) return false;
    arm_axis_state_t *st = &s_ax[axis];

    if (out) { out->hit = 0; out->reason = 0; out->elapsed_ms = 0;
               out->last_pos = 0; out->last_ma = 0; }

    // 参数/状态校验（宁可拒绝，也不要带着错参数去撞机械限位）
    if (cfg == NULL) { if (out) out->reason = 3; return false; }
    // poll_ms 上限：本函数同步阻塞 ⇒ arm_tick 不再运行，循环里唯一的总线流量
    // 就是每次采样的位置回读，它同时充当心跳喂狗（chassis_config.h L1 注：
    // 读命令也算喂狗）。故 poll_ms 必须显著小于 ARM_HEARTBEAT_MS(2000)，
    // 否则轴会在途中被心跳保护判"无命令"而停机，回零永远等不到顶住。
    if (cfg->rpm == 0 || cfg->poll_ms == 0 || cfg->poll_ms > 1000 ||
        cfg->stall_win == 0 || cfg->stall_eps_counts < 0 || cfg->timeout_ms == 0 ||
        cfg->max_travel_counts < 0) {
        Serial.printf("[A!] %s 软接触参数非法（rpm/poll_ms(<=1000)/stall_win/timeout_ms 不得为 0）\n",
                      st->name);
        if (out) out->reason = 3;
        return false;
    }
    if (!st->present) { if (out) out->reason = 2; return false; }
    if (st->moving)   { if (out) out->reason = 5; return false; }

    Serial.printf("[A] %s 软接触回零开始：dir=%u rpm=%u 判据(%s) 超时%ums\n",
                  st->name, cfg->direction, cfg->rpm,
                  cfg->hit_ma ? "电流为主" : "位置停滞",
                  (unsigned)cfg->timeout_ms);

    const uint32_t t0 = millis();
    st->fail = false;
    s_soft_home_abort = false;
    const zdt_direction_t dir = cfg->direction ? ZDT_CCW : ZDT_CW;
    if (!zdt_set_speed(st->addr, dir, cfg->rpm, ARM_MOVE_ACCEL, false)) {
        Serial.printf("[A!] %s 软接触：速度命令 TX FAIL\n", st->name);
        if (out) out->reason = 4;
        return false;
    }

    // 起始位置必须【现读】再取，不能用缓存：st->pos 是最近一次 0x36 应答的结果，
    // 可能停在几拍之前（甚至上一条命令时的旧值）。用旧值当 pos_start 会让
    // max_travel_counts 的行程计算整体偏移 —— 实测 EXT 曾在只走了 282 counts 时
    // 就报 reason=7（超程），根因就是 pos_start 读到了几百 counts 之外的旧缓存。
    zdt_read_position(st->addr);
    delay(cfg->poll_ms);
    int32_t last_pos = st->pos;
    const int32_t pos_start = st->pos;
    uint8_t stall_cnt = 0;
    uint16_t ma_peak = 0;      // 运动期电流峰值（不含命中拍）：判据阈值余量的现场依据
    bool hit = false;
    uint8_t abort_reason = 0;
    for (;;) {
        const uint32_t el = millis() - t0;
        if (out) out->elapsed_ms = el;
        if (el >= cfg->timeout_ms) break;                    // 超时
        if (s_soft_home_abort) { abort_reason = 6; break; }  // 外部中止
        if (!st->present)      { abort_reason = 2; break; }  // 离线

        // 追加一次位置回读（周期回读是 200ms，这里按 poll_ms 更快）
        zdt_read_position(st->addr);
        delay(cfg->poll_ms);
        const int32_t pos = st->pos;
        int32_t d = pos - last_pos;
        if (d < 0) d = -d;
        last_pos = pos;

        // ⛔ 行程硬上限（防"跳齿当堵转"磨坏齿条，见 arm.h）：累计推进超过上限即停。
        // 用 |pos - pos_start| 而非 d 的累加，避免测量抖动被重复计入。
        if (cfg->max_travel_counts > 0) {
            int32_t travel = pos - pos_start;
            if (travel < 0) travel = -travel;
            if (travel > cfg->max_travel_counts) { abort_reason = 7; break; }
        }

        uint16_t ma = 0;
        bool telem_ok = true;
        if (cfg->hit_ma > 0) telem_ok = arm_read_telem(axis, NULL, &ma);
        if (out) { out->last_pos = pos; out->last_ma = ma; }

        // 判据选择（实测依据见 arm.h）：
        //   hit_ma > 0 → 电流为主：只认"电流持续超过阈值"，不看位置。
        //     为什么不能再看位置：本机构顶到上端后传动打滑/跳齿，编码器照转
        //     （实测顶死后仍推进 5932 counts）⇒ 位置判据永远等不到停滞，只会超时磨齿。
        //   hit_ma = 0 → 退回位置停滞判据（无电流遥测时的保守回退）。
        // 连续 stall_win 次才算命中 = 天然去抖（启动涌流/途中负载波动不会连续命中）。
        bool cond;
        if (cfg->hit_ma > 0) {
            // 遥测无效（读不到）时不认为命中：宁可超时失败，也不把"读不到"当"顶住"。
            cond = telem_ok && (ma > cfg->hit_ma);
        } else {
            cond = (d <= cfg->stall_eps_counts);
        }
        if (cond) {
            if (++stall_cnt >= cfg->stall_win) { hit = true; break; }
        } else {
            stall_cnt = 0;
            if (ma > ma_peak) ma_peak = ma;   // 未命中的电流＝运动负载，记峰值
        }
    }

    // 无论命中/超时/中止，先把本轴停住（绝不继续顶；也绝不动其它组件）
    zdt_stop(st->addr, false);
    if (out) out->hit = hit ? 1 : 0;

    if (!hit) {
        if (out && out->reason == 0) out->reason = abort_reason ? abort_reason : 1;
        Serial.printf("[A!] %s 软接触未命中（%lums，末次 pos=%ld mA=%u，全程峰值 %umA，reason=%u）——本轴已停\n",
                      st->name, (unsigned long)(millis() - t0),
                      out ? (long)out->last_pos : 0L, out ? out->last_ma : 0,
                      (unsigned)ma_peak, out ? out->reason : 0);
        // 返回语义＝"命令是否执行"：未命中（超程/超时/被中止）是**执行结果**，
        // 由 out->hit/reason 表达，不是"拒绝"。此前这里 return false，被链路报成
        // "固件拒绝"，把一次正常执行说成被拒（2026-10-09 修）。
        return true;
    }

    Serial.printf("[A] %s 软接触命中（%lums，pos=%ld mA=%u，全程峰值 %umA）→ 置零\n",
                  st->name, (unsigned long)(millis() - t0),
                  out ? (long)out->last_pos : 0L, out ? out->last_ma : 0,
                  (unsigned)ma_peak);

    // 顶住状态下把"当前位置"定义为 0：软件零点与机械真值在此对齐。
    // 复用 arm_home() —— 全模块只有这一处置零实现（见其注），避免两份置零逻辑漂移。
    if (!arm_home(axis)) {
        if (out) out->reason = 4;
        return false;
    }
    zdt_clear_fault(st->addr);   // 解除本轴堵转/过热/过流保护
    Serial.printf("[A] %s 软接触回零完成：pos=0\n", st->name);
    return true;
}


// ══ 对外接口（收敛后）═══════════════════════════════════════════════
// ① 完整校准（唯一校准入口）：升降回零 → 转臂舵机回 0 → 伸缩回零 → 两轴编码器归零。
//    完成后两轴停在各自零点，不回待机位。
bool arm_calibrate(arm_calib_result_t *out) {
    if (s_released) {
        Serial.println("[A!] 校准被拒：维护态失能中（先 arm_release(false)）");
        return false;
    }
    arm_calib_result_t res = {};
    const uint32_t t0 = millis();

    // 前提：两轴在线且空闲。离线/正忙一律不执行——半途停下会留下未知位姿。
    if (!arm_is_present() || arm_is_busy()) {
        Serial.printf("[A!] 完整校准未执行：%s\n",
                      arm_is_present() ? "有轴在运动" : "有轴离线");
        if (out) *out = res;
        return false;
    }

    // ① 升降：向上顶收拢端定位块 → 命中即就地置零
    arm_soft_home_cfg_t cfg = {
        .rpm = ARM_CAL_RPM,
        .poll_ms = ARM_CAL_POLL_MS,
        .stall_eps_counts = ARM_CAL_STALL_EPS_COUNTS,
        .stall_win = ARM_CAL_STALL_WIN,
        .hit_ma = ARM_CAL_HIT_MA_LIFT,
        .max_travel_counts = ARM_CAL_LIFT_MAX_TRAVEL,
        .timeout_ms = ARM_CAL_LIFT_TIMEOUT_MS,
        .direction = 1,                 // 两轴零点端都是 dir=1（计数减小）
    };
    arm_soft_home_result_t r = {};
    Serial.printf("[A] 完整校准 ①/④ 升降软接触回零（hit_ma=%u）\n",
                  (unsigned)ARM_CAL_HIT_MA_LIFT);
    if (!arm_soft_home(ARM_AXIS_LIFT, &cfg, &r)) {
        res.lift_reason = r.reason;
        res.elapsed_ms = millis() - t0;
        if (out) *out = res;
        return false;                   // 未执行
    }
    res.lift_hit = r.hit;
    res.lift_reason = r.reason;
    if (!r.hit) {                       // 升降高度是后续动作的前提：没顶到就不继续
        Serial.printf("[A!] 完整校准中止于第 ① 步（reason=%u）\n", (unsigned)r.reason);
        res.elapsed_ms = millis() - t0;
        if (out) *out = res;
        return true;
    }

    // ② 臂端转臂舵机回 ARM_CAL_ROT_DEG —— 必须【等它物理到位】再进第 ③ 步：
    //    舵机是位置舵机、命令即返回；不等就会和伸缩校准重叠，而臂端姿态变化会改
    //    伸缩的悬臂负载 ⇒ 直接污染伸缩的电流判据（2026-10-09 用户指出）。
    //    1=已到位；2=命令已发但等待超时（未确认，第③步照走但如实记账）。
    const bool rot_cmd = servo_set_deg(SERVO_ARM_ROTATE, ARM_CAL_ROT_DEG);
    uint32_t rot_wait_ms = 0;
    res.rot_ok = rot_cmd ? 1 : 0;
    if (rot_cmd) {
        const uint32_t t_rot = millis();
        while (servo_busy(SERVO_ARM_ROTATE) && (millis() - t_rot) < ARM_CAL_ROT_WAIT_MS) {
            delay(10);
        }
        rot_wait_ms = millis() - t_rot;
        if (rot_wait_ms >= ARM_CAL_ROT_WAIT_MS) res.rot_ok = 2;
    }
    Serial.printf("[A] 完整校准 ②/④ 转臂舵机回 %.1f° %s（等待 %lums）\n",
                  (double)ARM_CAL_ROT_DEG,
                  res.rot_ok == 1 ? "已到位" : (res.rot_ok == 2 ? "等待超时" : "失败"),
                  (unsigned long)rot_wait_ms);

    // ③ 伸缩：伸长顶硬限位 → 命中即就地置零
    cfg.hit_ma = ARM_CAL_HIT_MA_EXT;
    cfg.max_travel_counts = ARM_CAL_EXT_MAX_TRAVEL;
    cfg.timeout_ms = ARM_CAL_EXT_TIMEOUT_MS;
    Serial.printf("[A] 完整校准 ③/④ 伸缩软接触回零（hit_ma=%u）\n",
                  (unsigned)ARM_CAL_HIT_MA_EXT);
    if (arm_soft_home(ARM_AXIS_EXTEND, &cfg, &r)) {
        res.ext_hit = r.hit;
        res.ext_reason = r.reason;
    }

    // ④ 编码器归零：软接触命中时已就地置零，这里显式复核一次（幂等、不产生运动）
    if (res.lift_hit && arm_home(ARM_AXIS_LIFT))  res.zeroed |= 0x01;
    if (res.ext_hit  && arm_home(ARM_AXIS_EXTEND)) res.zeroed |= 0x02;

    s_calibrated = (res.lift_hit && res.ext_hit && res.zeroed == 0x03);
    res.elapsed_ms = millis() - t0;
    Serial.printf("[A] 完整校准%s：升降 hit=%u reason=%u / 舵机=%u / 伸缩 hit=%u reason=%u / zeroed=0x%X / %lums\n",
                  s_calibrated ? "完成" : "未完成", (unsigned)res.lift_hit,
                  (unsigned)res.lift_reason, (unsigned)res.rot_ok,
                  (unsigned)res.ext_hit, (unsigned)res.ext_reason,
                  (unsigned)res.zeroed, (unsigned long)res.elapsed_ms);
    if (out) *out = res;
    return true;
}

