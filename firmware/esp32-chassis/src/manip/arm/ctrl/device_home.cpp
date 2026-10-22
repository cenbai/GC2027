// ── device_home：校准（软接触回零 + 完整校准）────────────────────────────
// 职责：把两轴零位建立起来，是"位置可信"的唯一来源；零点是软限位/包络等判据的
//       参照系（校准之前 st->pos 只是编码器原始读数，没有物理意义）。
// 单位：行程用编码器计数（零点附近判据），电流用 mA，时间用 ms。
// 依赖：zdt_motor（速度/位置回读/0x3A 遥测）、servo（转臂回校准角）。
// 禁止：校准之外使用软件电流阈值（保护由电机自身承担）；本流程同步阻塞，
//       控制拍在校准期间跳过巡检/闭环（s_calibrating），两轴由本流程独占。

#include "manip/arm/ctrl/device_internal.h"

#include <Arduino.h>
#include "link/usb_tx.h"
#include <math.h>

#include "chassis_config.h"
#include "devices/servo/servo.h"

// ── 只读遥测（软接触回零/阈值标定用）────────────────────────────
// 主动请求 0x3A，然后等一小段让事件回来（缓存由 device_handle_zdt_event 填）。
// 为什么"请求+等"而不是直接用缓存：缓存可能是上一次运动的残留值，标定时必须拿到
// "当前这一瞬"的数据。短阻塞可接受：标定/回零是低频动作。
static bool arm_read_telem(arm_axis_t axis, uint16_t *rpm_out, uint16_t *ma_out) {
    if (axis < 0 || axis >= ARM_AXIS_COUNT) return false;
    arm_axis_state_t *st = &s_ax[axis];
    if (!st->present) return false;

    st->telem_valid = false;
    if (!zdt_read_system_state(st->addr)) return false;
    const uint32_t t0 = millis();
    while (!st->telem_valid && (millis() - t0) < ARM_TELEM_WAIT_MS) {
        // CAN 事件由 RX 任务直接派发（无事件环、无需泵），这里只让出 CPU。
        delay(1);
    }
    if (rpm_out) *rpm_out = st->telem_rpm;
    if (ma_out)  *ma_out  = st->telem_ma;
    return st->telem_valid;
}

// 阻塞 ms 等待回读：CAN 回调由 RX 任务在该等待期间照常派发（st->pos 不会冻结）。
static void wait_pump_rx(uint16_t ms) {
    const uint32_t t0 = millis();
    while ((millis() - t0) < ms) delay(1);
}

// ── 置零（不产生任何运动）──────────────────────────────────────
// 0x0A 0x6D = "把当前位置角度清零"（手册 5.2.3）。不能用 0x06 0x45（编码器线性化
// 校准：电机会正转一圈再反转一圈）——那是"会动的校准"，会撞机械端点。
static bool device_home_axis(arm_axis_t axis) {
    if (axis < 0 || axis >= ARM_AXIS_COUNT) return false;
    arm_axis_state_t *st = &s_ax[axis];
    if (!zdt_zero_current_position(st->addr)) {
        LOG.printf("[A!] %s 置零命令 TX FAIL\n", st->name);
        return false;
    }
    DEVICE_LOCK();
    st->pos = 0;
    st->target = 0;
    st->fail = false;            // 新零点：上一条动作的结果位不再代表当前状态
    s_srv[axis].active = false;
    s_srv[axis].cmd_rpm = 0;
    s_srv[axis].pos_tx = false;
    DEVICE_UNLOCK();
    LOG.printf("[A] %s 置零：当前位置 = 0（无运动）\n", st->name);
    return true;
}

// ── 软接触回零 ─────────────────────────────────────────────────
// 判据：电流为主（hit_ma>0）／位置停滞（hit_ma=0 时的回退）。
// 为什么不能以位置为主：本机构顶到端部是**跳齿/打滑**，编码器照转（实测顶住后仍
// 推进 5932 counts）⇒ 位置判据永远等不到停滞，只会超时磨齿条。
// 电流为主：顶住瞬值远高于行程电流（升降实测行程≤1076mA、顶住 2567~3177mA），
// 阈值 + 连续 stall_win 拍去抖。
// 红线（中止语义）：只停本轴，绝不调全机急停/互锁/轮系。
bool device_soft_home(arm_axis_t axis, uint16_t rpm, uint16_t poll_ms,
                      int32_t stall_eps_counts, uint8_t stall_win, uint16_t hit_ma,
                      int32_t max_travel_counts, uint32_t timeout_ms, uint8_t direction,
                      uint8_t *hit_out, uint8_t *reason_out, uint32_t *elapsed_out) {
    if (axis < 0 || axis >= ARM_AXIS_COUNT) return false;
    arm_axis_state_t *st = &s_ax[axis];
    if (hit_out) *hit_out = 0;
    if (reason_out) *reason_out = ARM_CAL_REASON_OK;
    if (elapsed_out) *elapsed_out = 0;

    // 参数/状态校验（宁可拒绝，也不要带着错参数去撞机械限位）
    // poll_ms 上限：本函数同步阻塞，循环里唯一的总线流量是每次采样的位置回读，
    // 它同时充当心跳喂狗；poll_ms 必须显著小于 ARM_HEARTBEAT_MS，否则轴会在途中
    // 被心跳保护判"无命令"而停机。
    if (rpm == 0 || poll_ms == 0 || poll_ms > ARM_CAL_POLL_MS_MAX || stall_win == 0 ||
        stall_eps_counts < 0 || timeout_ms == 0 || max_travel_counts < 0) {
        LOG.printf("[A!] %s 软接触参数非法（rpm/poll_ms(<=%u)/stall_win/timeout_ms 不得为 0）\n",
                   st->name, (unsigned)ARM_CAL_POLL_MS_MAX);
        if (reason_out) *reason_out = ARM_CAL_REASON_BAD_PARAM;
        return false;
    }
    if (!st->present) {
        if (reason_out) *reason_out = ARM_CAL_REASON_OFFLINE;
        return false;
    }
    bool busy;
    DEVICE_LOCK();
    busy = s_srv[axis].active;
    DEVICE_UNLOCK();
    if (busy) {
        if (reason_out) *reason_out = ARM_CAL_REASON_BUSY;
        return false;
    }

    LOG.printf("[A] %s 软接触回零开始：dir=%u rpm=%u 判据(%s) 超时%ums\n",
               st->name, (unsigned)direction, (unsigned)rpm,
               hit_ma ? "电流为主" : "位置停滞", (unsigned)timeout_ms);

    const uint32_t t0 = millis();
    s_soft_home_abort = false;
    const zdt_direction_t dir = direction ? ZDT_CCW : ZDT_CW;
    if (!zdt_set_speed(st->addr, dir, rpm, (uint8_t)ARM_MOVE_ACCEL, false)) {
        LOG.printf("[A!] %s 软接触：速度命令 TX FAIL\n", st->name);
        if (reason_out) *reason_out = ARM_CAL_REASON_TX_FAIL;
        return false;
    }

    // 起始位置必须【现读】再取，不能用缓存：st->pos 是最近一次 0x36 应答的结果，
    // 可能停在几拍之前；用旧值当 pos_start 会让 max_travel_counts 的行程计算整体偏移
    // （实测 EXT 曾在只走了 282 counts 时就报超程，根因就是读到了旧缓存）。
    zdt_read_position(st->addr);
    wait_pump_rx(poll_ms);   // 等 0x36 应答（期间持续派发，否则读的是旧缓存）
    int32_t last_pos = st->pos;
    const int32_t pos_start = st->pos;
    uint8_t stall_cnt = 0;
    uint16_t ma_peak = 0;      // 运动期电流峰值（不含命中拍）：判据阈值余量的现场依据
    bool hit = false;
    uint8_t abort_reason = ARM_CAL_REASON_OK;
    int32_t last_ma = 0;

    for (;;) {
        if (millis() - t0 >= timeout_ms) { abort_reason = ARM_CAL_REASON_TIMEOUT; break; }
        if (s_soft_home_abort) { abort_reason = ARM_CAL_REASON_ABORTED; break; }
        if (!st->present)      { abort_reason = ARM_CAL_REASON_OFFLINE; break; }

        zdt_read_position(st->addr);
        wait_pump_rx(poll_ms);   // 同上：等应答期间必须让出 CPU，pos 才是新值
        const int32_t pos = st->pos;
        int32_t d = pos - last_pos;
        if (d < 0) d = -d;
        last_pos = pos;

        // 行程硬上限（防"跳齿当堵转"磨坏齿条）：累计推进超过上限即停。
        // 用 |pos - pos_start| 而非 d 的累加，避免测量抖动被重复计入。
        if (max_travel_counts > 0) {
            int32_t travel = pos - pos_start;
            if (travel < 0) travel = -travel;
            if (travel > max_travel_counts) {
                abort_reason = ARM_CAL_REASON_OVERTRAVEL;
                break;
            }
        }

        uint16_t ma = 0;
        bool telem_ok = true;
        if (hit_ma > 0) telem_ok = arm_read_telem(axis, NULL, &ma);
        last_ma = ma;

        // 判据选择：
        //   hit_ma > 0 → 电流为主：只认"电流持续超过阈值"，不看位置；
        //   hit_ma = 0 → 退回位置停滞判据（无电流遥测时的保守回退）。
        // 连续 stall_win 次才算命中 = 天然去抖（启动涌流/途中负载波动不会连续命中）。
        bool cond;
        if (hit_ma > 0) {
            // 遥测无效（读不到）时不认为命中：宁可超时失败，也不把"读不到"当"顶住"。
            cond = telem_ok && (ma > hit_ma);
        } else {
            cond = (d <= stall_eps_counts);
        }
        if (cond) {
            if (++stall_cnt >= stall_win) { hit = true; break; }
        } else {
            stall_cnt = 0;
            if (ma > ma_peak) ma_peak = ma;   // 未命中的电流＝运动负载，记峰值
        }
    }

    // 无论命中/超时/中止，先把本轴停住（绝不继续顶；也绝不动其它组件）
    zdt_stop(st->addr, false);
    if (hit_out) *hit_out = hit ? 1 : 0;
    if (elapsed_out) *elapsed_out = millis() - t0;

    if (!hit) {
        if (reason_out && *reason_out == ARM_CAL_REASON_OK) *reason_out = abort_reason;
        LOG.printf("[A!] %s 软接触未命中（%lums，末次 pos=%ld mA=%ld，全程峰值 %umA，reason=%u）——本轴已停\n",
                   st->name, (unsigned long)(millis() - t0), (long)st->pos, (long)last_ma,
                   (unsigned)ma_peak, (unsigned)abort_reason);
        // 返回语义＝"命令是否执行"：未命中（超程/超时/被中止）是**执行结果**，
        // 由 hit/reason 表达，不是"拒绝"。
        return true;
    }

    LOG.printf("[A] %s 软接触命中（%lums，pos=%ld mA=%ld，全程峰值 %umA）→ 置零\n",
               st->name, (unsigned long)(millis() - t0), (long)st->pos, (long)last_ma,
               (unsigned)ma_peak);

    // 顶住状态下把"当前位置"定义为 0：软件零点与机械真值在此对齐。
    // 全模块只有 device_home_axis 一处置零实现，避免两份置零逻辑漂移。
    if (!device_home_axis(axis)) {
        if (reason_out) *reason_out = ARM_CAL_REASON_TX_FAIL;
        return false;
    }
    zdt_clear_fault(st->addr);   // 解除本轴堵转/过热/过流保护
    LOG.printf("[A] %s 软接触回零完成：pos=0\n", st->name);
    return true;
}

// 校准期间跳过控制拍巡检/闭环（内部标志，不是安全门）。
namespace {
struct CalibratingGuard {
    CalibratingGuard() { s_calibrating = true; }
    ~CalibratingGuard() { s_calibrating = false; }
};
}  // namespace

// ── 完整校准（唯一校准入口）─────────────────────────────────────
// 顺序：① 升降软接触回零 → ② 转臂舵机回校准角 → ③ 伸缩软接触回零 → ④ 两轴编码器归零。
// 完成后两轴停在各自零点，不回待机位。第 ① 步未命中即中止：升降高度是后续动作的前提。
bool device_calibrate(arm_calib_result_t *out) {
    if (s_released) {
        LOG.println("[A!] 校准被拒：维护态失能中（先恢复）");
        return false;
    }
    arm_calib_result_t res = {};
    const uint32_t t0 = millis();

    // 前提：两轴在线且空闲。离线/正忙一律不执行——半途停下会留下未知位姿。
    if (!device_is_present() || device_is_busy()) {
        LOG.printf("[A!] 完整校准未执行：%s\n",
                   device_is_present() ? "有轴在运动" : "有轴离线");
        if (out) *out = res;
        return false;
    }

    CalibratingGuard guard;   // 期间控制拍跳过巡检/闭环，本流程独占两轴

    // ① 升降：向上顶收拢端定位块 → 命中即就地置零
    uint8_t hit = 0, reason = ARM_CAL_REASON_OK;
    LOG.printf("[A] 完整校准 ①/④ 升降软接触回零（hit_ma=%u）\n",
               (unsigned)ARM_CAL_HIT_MA_LIFT);
    if (!device_soft_home(ARM_AXIS_LIFT, ARM_CAL_RPM, ARM_CAL_POLL_MS,
                          ARM_CAL_STALL_EPS_COUNTS, ARM_CAL_STALL_WIN,
                          ARM_CAL_HIT_MA_LIFT, ARM_CAL_LIFT_MAX_TRAVEL,
                          ARM_CAL_LIFT_TIMEOUT_MS, 1, &hit, &reason, NULL)) {
        res.lift_reason = reason;
        res.elapsed_ms = millis() - t0;
        if (out) *out = res;
        return false;                   // 未执行
    }
    res.lift_hit = hit;
    res.lift_reason = reason;
    if (!hit) {                         // 升降高度是后续动作的前提：没顶到就不继续
        LOG.printf("[A!] 完整校准中止于第 ① 步（reason=%u）\n", (unsigned)reason);
        res.elapsed_ms = millis() - t0;
        if (out) *out = res;
        return true;
    }
    // STOP 打断：软接触回零已按中止标志退出后，后续步骤也不再执行。
    if (s_soft_home_abort) {
        LOG.println("[A!] 完整校准被 STOP 中止（第 ① 步后）");
        res.elapsed_ms = millis() - t0;
        if (out) *out = res;
        return true;
    }

    // ② 转臂舵机回 ARM_CAL_ROT_DEG —— 必须【等它物理到位】再进第 ③ 步：
    //    舵机是位置舵机、命令即返回；不等就会和伸缩校准重叠，而臂端姿态变化会改
    //    伸缩的悬臂负载 ⇒ 直接污染伸缩的电流判据。
    //    1=已到位；2=命令已发但等待超时（未确认，第③步照走但如实记账）。
    const bool rot_cmd = servo_set_deg(SERVO_ARM_ROTATE, ARM_CAL_ROT_DEG);
    uint32_t rot_wait_ms = 0;
    res.rot_ok = rot_cmd ? 1 : 0;
    if (rot_cmd) {
        const uint32_t t_rot = millis();
        // 等物理到位；0x02 STOP 期间不再等（打断语义优先于"确认到位"）。
        while (servo_busy(SERVO_ARM_ROTATE) && !s_soft_home_abort &&
               (millis() - t_rot) < ARM_CAL_ROT_WAIT_MS) {
            delay(ARM_CAL_ROT_POLL_MS);   // CAN 事件由 RX 任务照常派发
        }
        rot_wait_ms = millis() - t_rot;
        if (!s_soft_home_abort && rot_wait_ms >= ARM_CAL_ROT_WAIT_MS) res.rot_ok = 2;
    }
    if (s_soft_home_abort) {
        LOG.println("[A!] 完整校准被 STOP 中止（第 ② 步后）");
        res.elapsed_ms = millis() - t0;
        if (out) *out = res;
        return true;
    }
    LOG.printf("[A] 完整校准 ②/④ 转臂舵机回 %.1f° %s（等待 %lums）\n",
               (double)ARM_CAL_ROT_DEG,
               res.rot_ok == 1 ? "已到位" : (res.rot_ok == 2 ? "等待超时" : "失败"),
               (unsigned long)rot_wait_ms);

    // ③ 伸缩：伸长顶硬限位 → 命中即就地置零
    LOG.printf("[A] 完整校准 ③/④ 伸缩软接触回零（hit_ma=%u）\n",
               (unsigned)ARM_CAL_HIT_MA_EXT);
    if (device_soft_home(ARM_AXIS_EXTEND, ARM_CAL_RPM, ARM_CAL_POLL_MS,
                         ARM_CAL_STALL_EPS_COUNTS, ARM_CAL_STALL_WIN,
                         ARM_CAL_HIT_MA_EXT, ARM_CAL_EXT_MAX_TRAVEL,
                         ARM_CAL_EXT_TIMEOUT_MS, 1, &hit, &reason, NULL)) {
        res.ext_hit = hit;
        res.ext_reason = reason;
    }

    // ④ 编码器归零：软接触命中时已就地置零，这里显式复核一次（幂等、不产生运动）
    if (res.lift_hit && device_home_axis(ARM_AXIS_LIFT))  res.zeroed |= 0x01;
    if (res.ext_hit  && device_home_axis(ARM_AXIS_EXTEND)) res.zeroed |= 0x02;

    s_calibrated = (res.lift_hit && res.ext_hit && res.zeroed == 0x03);
    res.elapsed_ms = millis() - t0;
    LOG.printf("[A] 完整校准%s：升降 hit=%u reason=%u / 舵机=%u / 伸缩 hit=%u reason=%u / zeroed=0x%X / %lums\n",
               s_calibrated ? "完成" : "未完成", (unsigned)res.lift_hit,
               (unsigned)res.lift_reason, (unsigned)res.rot_ok,
               (unsigned)res.ext_hit, (unsigned)res.ext_reason,
               (unsigned)res.zeroed, (unsigned long)res.elapsed_ms);
    if (out) *out = res;
    return true;
}
