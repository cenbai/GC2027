// ── 臂机构实现：ZDT #5 抬臂 + #6 伸缩，位置模式 ──────────────────
// 设计全文见 docs/操纵子系统设计.md §五。
//
// 事件流：CAN RX → zdt_handle_can_rx → app_zdt_event（main 注册）
//         → arm_handle_zdt_event（本模块，按地址 5/6 过滤）。
//
// 到位由速度闭环目标残差判定；累计耗时不判失败。
// 故障依据：反馈失联、非零驱动无编码器进展、软限位、
// 电机故障、离线或发送失败。故障锁存到fail，
// 下一次 arm_move 自动清除重试。

#include "arm.h"

#include <Arduino.h>
#include <stdlib.h>
#include <atomic>
#include "arm_feedback.h"

#include "chassis_config.h"   // config/manip.h 经统一入口引入
#include "devices/servo/servo.h"  // 完整校准第 ② 步：转臂舵机回 ARM_CAL_ROT_DEG
#include "mecanum.h"               // 维护态恢复：重新使能四轮（广播失能会一起关掉）
#include "manip/arm_scan.h"        // 连续扫描状态机：arm_tick 里推进（发现器，不碰对中）
#include "manip/arm_scan.h"        // 连续扫描状态机：arm_tick 里推进（发现器，不碰对中）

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

static bool s_calibrated = false;   // arm_calibrate() 成功后置位（本次上电可信）
// 维护态失能标志（0x37）：置位期间拒绝一切运动/校准命令，人工可自由搬动机构。
// 定义在文件前部：arm_calibrate 与 arm_rot_set_deg/arm_move_mm 三处都要读它。
static bool s_released = false;

// 校准完成回调（0x30 上报）：0x25 手动校准与上电自动校准**都要**上报，
// 否则上位机看不到臂的校准状态（桥 arm_calib 恒 None）。声明放文件头是因为
// arm_tick() 里的自动校准路径要用它，而 arm_calibrate() 定义在其后。
static arm_calib_cb_t s_calib_cb = NULL;
void arm_set_calib_cb(arm_calib_cb_t cb) { s_calib_cb = cb; }

typedef struct {
    zdt_addr_t  addr;
    const char *name;
    int32_t  min_pulses, max_pulses;
    int32_t  pos;          // 最近回读位置（脉冲；未知时按 0 计）
    int32_t  target;       // 最近一次命令目标
    bool     moving;
    bool     fail;         // 故障锁存
    bool     present;      // 在线（>ARM_OFFLINE_MS 无应答置 false，任何应答恢复）
    uint32_t last_resp_ms; // 最近一次该地址应答时刻（离线判据）
    uint32_t cmd_ms;       // 命令下发时刻（超时判据）
    // 遥测缓存（软接触回零判据用；由 arm_handle_zdt_event 更新，读侧同步取）
    volatile uint16_t telem_rpm;   // 实时转速绝对值（RPM）
    volatile uint16_t telem_ma;    // 相电流（mA）
    volatile bool     telem_valid; // 是否已收到过至少一次遥测
    volatile uint32_t telem_ms;    // 遥测时刻
} arm_axis_state_t;

// 软接触回零的"外部中止请求"标志：由 arm_calib_abort() 置位、校准循环消费。
// volatile：校准是同步阻塞循环，标志可能在中断/其它上下文被置位。
static volatile bool s_soft_home_abort = false;

static arm_axis_state_t s_ax[ARM_AXIS_COUNT] = {
    { ARM_ZDT_ADDR_LIFT,   "LIFT", ARM_LIFT_MIN_PULSES,   ARM_LIFT_MAX_PULSES,
      0, 0, false, false, true, 0, 0, 0, 0, false, 0 },
    { ARM_ZDT_ADDR_EXTEND, "EXT",  ARM_EXTEND_MIN_PULSES, ARM_EXTEND_MAX_PULSES,
      0, 0, false, false, true, 0, 0, 0, 0, false, 0 },
};

const char *arm_axis_name(arm_axis_t axis) {
    if (axis < 0 || axis >= ARM_AXIS_COUNT) return "?";
    return s_ax[axis].name;
}

static arm_axis_state_t *axis_of(zdt_addr_t addr) {
    for (int i = 0; i < ARM_AXIS_COUNT; i++) {
        if (s_ax[i].addr == addr) return &s_ax[i];
    }
    return NULL;
}

bool arm_init(void) {
    bool ok = true;
    // L1 心跳保护写入（存储，掉电保持）——位置模式到位后长时间无命令，
    // 轮式 500ms 心跳会误急停，故臂用 ARM_HEARTBEAT_MS(2000)（设计 §五）。
    // 写完后回读核对（结果经 [Z] HEARTBEAT 打印）。
    for (int i = 0; i < ARM_AXIS_COUNT; i++) {
        if (!zdt_set_heartbeat_timeout(s_ax[i].addr, ARM_HEARTBEAT_MS, true)) {
            Serial.printf("[A] %s A%u 心跳保护写入失败\n",
                          s_ax[i].name, (unsigned)s_ax[i].addr);
            ok = false;
        }
    }
    delay(50);
    for (int i = 0; i < ARM_AXIS_COUNT; i++) {
        zdt_read_position(s_ax[i].addr);
        zdt_read_motor_status(s_ax[i].addr);
        zdt_read_heartbeat_timeout(s_ax[i].addr);
    }
    return ok;
}

// ── 单位换算（2026-10-08 事故修复）─────────────────────────────
// 本模块对外一律用【编码器计数】（ZDT_EMM_COUNTS_PER_REV=65536/圈，即 0x36 读数单位），
// 与 config/manip.h 行程宏注释（"65536/转"）一致；下发 0xFD 位置命令时折算成
// 【命令脉冲】（ZDT_CMD_PULSE_PER_REV=3200/圈，手册 5.3.12）。两套单位差 20.48 倍：
// 曾导致 (a) 限位预判量纲错、(b) 行程宏被当命令脉冲直发（LIFT_PICK=-140000 本意
// −2.14 圈，直发会变成 −43.75 圈）。实测佐证见 docs/机械臂模块设计.md §9.5。
// ══ 速度模式闭环（臂端两轴唯一的运动方式）═══════════════════════════
// 2026-10-09 用户定案：臂端控制全换速度模式。位置模式的问题是"一条命令一个
// 有限目标、到位前不能再动"，对视觉闭环等于把控制周期锁死在秒级。
//
// ⚠ 本定案**取代** 2026-10-08 的"速度模式仅供软接触回零"红线。原红线的两条
//   理由都换成了正面的补偿手段，不是直接丢掉：
//     ① "速度模式无目标位置" ⇒ 目标位置由本层维护，每拍用 0x36 回读做闭环；
//     ② "不参与软限位预判"   ⇒ 软限位改成**每拍**判，越界立即停车。
//   另加四层兜底：位置回读失联 120ms 停车、长时间无进展停车、单条运动限时、
//   L1 心跳保护收到 500ms（固件卡死时的最外层）。限速 30mm/s 同时是心跳兜底的
//   最坏冲程上限（0.5s ⇒ 15mm）。

typedef struct {
    bool     active;
    int32_t  target;        // 目标位置（编码器计数）
    uint16_t rpm_max;       // 本条运动的限速（rpm，已含安全上限）
    uint32_t start_ms;
    uint32_t progress_ms;   // 最近一次"位置有进展"
    uint32_t pos_ms;        // 启动初值；反馈时钟使用原子s_feedback_ms
    int32_t  pos_ref;       // 进展判定基准
    int32_t  cmd_rpm;       // 最近下发的带符号转速
    bool     vel_mode;      // 连续速度模式（视觉闭环专用）：没有目标位置
    uint32_t cmd_vel_ms;    // 最近一次速度指令时刻（新鲜度看门狗）
    float    cmd_mm_s;      // 最近一次速度指令（mm/s，带符号）
    // 轨迹摘要（闭环结束打印，不用事后猜）
    int32_t  pos_start;
    int32_t  pos_lo;
    int32_t  pos_hi;
} arm_servo_t;

static arm_servo_t s_srv[ARM_AXIS_COUNT];
static std::atomic<uint32_t> s_feedback_ms[ARM_AXIS_COUNT];
static std::atomic<uint32_t> s_stop_ack[ARM_AXIS_COUNT];
static std::atomic<bool> s_motor_fault[ARM_AXIS_COUNT];
struct ArmStopPending {
    bool pending, enqueued;
    uint32_t ack_before, last_tx_ms, last_log_ms;
};
static ArmStopPending s_stop[ARM_AXIS_COUNT];
static bool send_pending_stop(int i) {
    ArmStopPending &stop=s_stop[i];
    const uint32_t now=millis();
    stop.last_tx_ms=now;
    const bool ok=zdt_stop(s_ax[i].addr,false);
    stop.enqueued=stop.enqueued || ok;
    // 首轮只发停止，不打印阻塞；诊断在后续补停拍限流输出。
    return ok;
}
static bool request_stop(int i) {
    ArmStopPending &stop=s_stop[i];
    if(!stop.pending) {
        stop.pending=true;stop.enqueued=false;
        stop.ack_before=s_stop_ack[i].load();stop.last_log_ms=0;
    }
    return send_pending_stop(i);
}
static void service_pending_stops(void) {
    for(int i=0;i<ARM_AXIS_COUNT;++i) {
        ArmStopPending &stop=s_stop[i];
        if(!stop.pending)continue;
        if(stop.enqueued && s_stop_ack[i].load()!=stop.ack_before) {
            stop.pending=false;
            Serial.printf("[A] %s 停止命令已ACK（非机械静止反馈）\n",s_ax[i].name);
        } else if(millis()-stop.last_tx_ms>=ARM_SERVO_TICK_MS) {
            send_pending_stop(i); // 幂等FE停止，ACK未确认持续补发。
        }
    }
    for(int i=0;i<ARM_AXIS_COUNT;++i) {
        ArmStopPending &stop=s_stop[i];
        if(stop.pending && (stop.last_log_ms==0 || millis()-stop.last_log_ms>=1000)) {
            stop.last_log_ms=millis();
            Serial.printf("[A!] %s 待停：停止ACK未确认，持续补发（TX入队=%d）\n",
                          s_ax[i].name,(int)stop.enqueued);
        }
    }
}

static int32_t servo_rpm_of(int32_t counts_per_s) {
    int32_t rpm = counts_per_s / 1092;          // 65536 counts/rev ÷ 60s
    if (rpm == 0) rpm = (counts_per_s >= 0) ? 1 : -1;
    return rpm;
}

static bool servo_send(arm_axis_state_t *st, int32_t signed_rpm) {
    const int i=(int)(st-s_ax);
    if(signed_rpm!=0 && s_stop[i].pending)return false;
    const uint16_t mag=(uint16_t)(signed_rpm<0 ? -signed_rpm : signed_rpm);
    const bool ok=zdt_set_speed(st->addr,(signed_rpm>=0)?ZDT_CW:ZDT_CCW,mag,ARM_SERVO_ACCEL,false);
    if(!ok && signed_rpm==0)request_stop(i);
    return ok;
}

static void servo_finish(int i, bool fault, const char *why) {
    arm_axis_state_t *st = &s_ax[i];
    arm_servo_t *sv = &s_srv[i];
    sv->active = false;
    sv->vel_mode = false;
    sv->cmd_rpm = 0;
    sv->cmd_mm_s = 0.0f;
    st->moving = false;
    if (fault) st->fail = true;
    if(fault) {
        request_stop(i);
        // 另一轴先停再打印，不等视觉下一拍或日志输出。
        for(int j=0;j<ARM_AXIS_COUNT;++j)if(j!=i && s_srv[j].active)arm_stop_axis((arm_axis_t)j);
    } else if(!servo_send(st,0)) {
        st->fail=true;
        for(int j=0;j<ARM_AXIS_COUNT;++j)if(j!=i && s_srv[j].active)arm_stop_axis((arm_axis_t)j);
    } // 零速TX失败转待停
    const long err = (long)(sv->target - st->pos);
    if (fault || st->fail) {
        Serial.printf("[A!] %s 速度闭环停车：%s（起点=%ld 终点=%ld 区间[%ld,%ld] "
                      "目标=%ld 残差=%ld %lums 反馈龄=%lums）\n",
                      st->name, fault ? why : "零速TX失败", (long)sv->pos_start, (long)st->pos,
                      (long)sv->pos_lo, (long)sv->pos_hi,
                      (long)sv->target, err,
                      (unsigned long)(millis() - sv->start_ms),
                      (unsigned long)arm_feedback_age_ms(millis(),s_feedback_ms[i].load()));
    } else {
        Serial.printf("[A] %s 到位 %ld（残差 %ld counts，%lums）\n",
                      st->name, (long)st->pos, err,
                      (unsigned long)(millis() - sv->start_ms));
    }
}

// 启动一条速度模式运动（mm 层的唯一落点）。软限位/离线/在动都在这里判。
static bool servo_begin(arm_axis_t axis, int32_t target, uint16_t rpm) {
    if (axis < 0 || axis >= ARM_AXIS_COUNT) return false;
    arm_axis_state_t *st = &s_ax[axis];
    arm_servo_t *sv = &s_srv[axis];
    // ⛔ 校准闸门（2026-10-10 补，用户指出的设计漏洞）
    // 为什么必须有：校准之前 st->pos 只是**编码器原始读数**（arm_calibrate 的
    // zdt_zero_current_position 还没执行），而 st->min/max_pulses 是**相对校准
    // 零点**定义的常量（升降 0=收拢端定位块、伸缩 0=伸长端硬限位）。拿无意义的
    // 读数去比这组限位 ⇒ 限位判据完全失效 ⇒ 臂可能被开过真实机械极限，
    // 顶死堵转=大电流（本日底盘相机因大电流失联三次，就是这个模式）。
    // 实测事故：复位后（arm_calib 为空）发 0x26 收缩 30mm **被接受并执行了**，
    // 仅因编码器原始读数恰好落在 [0, 268563] 内 —— 纯粹巧合。
    // 校准自身走 arm_soft_home()→zdt_set_speed（不经本函数），故不受影响。
    if (!s_calibrated) {
        Serial.printf("[A!] %s 运动拒绝：未校准（先 0x25），零点不可信\n", st->name);
        return false;
    }
    if (!st->present) {
        Serial.printf("[A!] %s 离线，运动命令拒绝\n", st->name);
        return false;
    }
    if(s_stop[axis].pending) {
        Serial.printf("[A!] %s 拒绝新运动：停止未确认\n",st->name);return false;
    }
    if (sv->active) {
        Serial.printf("[A!] %s 速度闭环进行中，新命令拒绝\n", st->name);
        return false;
    }
    // ⚠ 越限【拒绝】不钳位：钳位会让轴真的走到边界（见 docs/机械臂模块设计.md §9.4）
    if (target < st->min_pulses || target > st->max_pulses) {
        Serial.printf("[A!] %s 目标 %ld counts 越软限位[%ld,%ld]，拒绝\n",
                      st->name, (long)target,
                      (long)st->min_pulses, (long)st->max_pulses);
        return false;
    }
    // ⛔ ψ<100° 时夹爪在底盘上方：大行程下降必须先转臂（用户 2026-10-11 口径）。
    // 放在这里而不是调用方：这是机械几何约束，任何入口（0x26/点动/视觉）都绕不过去。
    if (axis == ARM_AXIS_LIFT && target > ARM_LIFT_PSI_GUARD_COUNTS) {
        const float psi = servo_get_deg(SERVO_ARM_ROTATE);
        if (psi < ARM_LIFT_PSI_GUARD_DEG) {
            Serial.printf("[A!] %s 下降拒绝：转臂当前 %.1f°<%.0f°，夹爪在底盘上方，"
                          "先转臂再下降（目标 %ld counts）\n",
                          st->name, (double)psi, (double)ARM_LIFT_PSI_GUARD_DEG, (long)target);
            return false;
        }
    }
    st->fail = false;             // 新命令清除故障锁存（允许重试）
    st->target = target;
    const int32_t err = target - st->pos;
    if (labs(err) <= ARM_SERVO_DEAD_COUNTS) {
        if(!servo_send(st,0)) {st->fail=true;return false;}
        return true;              // 已在死区内：不启动闭环
    }
    // 限速＝min(调用方 rpm, 安全上限)。安全上限按各轴 counts/mm 折算，
    // 保证两轴的实际线速度一致（两轴导程差 3 倍）。
    const float per_mm = (axis == ARM_AXIS_LIFT) ? ARM_LIFT_COUNTS_PER_MM
                                                 : ARM_EXTEND_COUNTS_PER_MM;
    const int32_t vmax = (int32_t)(ARM_SERVO_VMAX_MM_S * per_mm);
    uint16_t cap = (uint16_t)servo_rpm_of(vmax);
    if (cap == 0) cap = 1;
    sv->rpm_max = (rpm != 0 && rpm < cap) ? rpm : cap;
    sv->active = true;
    sv->target = target;
    sv->start_ms = sv->progress_ms = sv->pos_ms = millis();
    s_feedback_ms[axis].store(sv->pos_ms);
    sv->pos_ref = st->pos;
    sv->pos_start = sv->pos_lo = sv->pos_hi = st->pos;
    sv->cmd_rpm = 0;
    st->moving = true;
    Serial.printf("[A] %s 速度闭环 -> %ld counts（当前 %ld，限速 %u rpm）\n",
                  st->name, (long)target, (long)st->pos, (unsigned)sv->rpm_max);
    return true;
}

// ── 连续速度模式（视觉闭环专用）────────────────────────────────────
// 与 servo_begin 的区别：**没有目标位置**，速度由调用方按视觉误差每帧重算。
// 这正是"位置模式不好做闭环"要换掉的东西：闭环周期不再被"走完一段"锁住。
// 安全由四件事兜住，一件都不能省：
//   ① 命令新鲜度：调用方超过 TTL 没更新 ⇒ 自动停车（状态机卡死也不会一直冲）
//   ② 软限位每拍判 + 停止余量预判：逼近限位就强制 0
//   ③ 位置回读失联 ⇒ 停车
//   ④ 无进展（顶住/堵转）⇒ 停车
bool arm_servo_velocity(arm_axis_t axis, float mm_s) {
    if (axis < 0 || axis >= ARM_AXIS_COUNT) return false;
    arm_axis_state_t *st = &s_ax[axis];
    arm_servo_t *sv = &s_srv[axis];
    // 校准闸门：同 servo_begin。连续速度模式同样依赖可信零点做软限位每拍判。
    // 静默返回（本函数在视觉闭环里每拍调用，不能打印）。
    if (!s_calibrated) return false;
    if (!st->present || s_stop[axis].pending) return false;
    if (sv->active && !sv->vel_mode) return false;   // 有目标位置的运动在跑，别抢
    const float per_mm = (axis == ARM_AXIS_LIFT) ? ARM_LIFT_COUNTS_PER_MM
                                                 : ARM_EXTEND_COUNTS_PER_MM;
    if (mm_s > ARM_SERVO_VMAX_MM_S) mm_s = ARM_SERVO_VMAX_MM_S;
    if (mm_s < -ARM_SERVO_VMAX_MM_S) mm_s = -ARM_SERVO_VMAX_MM_S;

    const uint32_t now = millis();
    if (!sv->active) {
        sv->active = true;
        sv->vel_mode = true;
        sv->target = st->pos;
        sv->rpm_max = 0;
        sv->start_ms = sv->progress_ms = sv->pos_ms = now;
        s_feedback_ms[axis].store(now);
        sv->pos_ref = st->pos;
        sv->pos_start = sv->pos_lo = sv->pos_hi = st->pos;
        sv->cmd_rpm = 0;
        st->moving = true;
    }
    sv->cmd_mm_s = mm_s;
    sv->cmd_vel_ms = now;

    // ② 软限位：**方向感知**——只拦"继续往限位外走"，往回收永远放行。
    //    这条不能写成"越界就全拦"：轴撞在硬端上时全拦会让它永远出不来，
    //    上层状态机就死锁了（2026-10-09 实机：LIFT 停在 -276，RANGE 段卡死）。
    if (mm_s > 0.0f && st->pos >= st->max_pulses - ARM_SERVO_VEL_MARGIN_C2) {
        mm_s = 0.0f;
    } else if (mm_s < 0.0f && st->pos <= st->min_pulses + ARM_SERVO_VEL_MARGIN_C2) {
        mm_s = 0.0f;
    }
    const int32_t v = (int32_t)(mm_s * per_mm);
    const int32_t rpm = (v == 0) ? 0 : servo_rpm_of(v);
    if (rpm != sv->cmd_rpm) {
        if(!servo_send(st,rpm)) {
            servo_finish((int)axis,true,"速度命令TX失败");return false;
        }
        sv->cmd_rpm = rpm;
    }
    return true;
}

// 退出连续速度模式（停车）。视觉闭环收尾必须调，别指望 TTL 兜。
void arm_servo_release(arm_axis_t axis) {
    if (axis < 0 || axis >= ARM_AXIS_COUNT) return;
    arm_servo_t *sv = &s_srv[axis];
    if (!sv->vel_mode) return;
    sv->active = false;
    sv->vel_mode = false;
    sv->cmd_rpm = 0;
    sv->cmd_mm_s = 0.0f;
    s_ax[axis].moving = false;
    servo_send(&s_ax[axis], 0);
}

bool arm_servo_velocity_active(arm_axis_t axis) {
    if (axis < 0 || axis >= ARM_AXIS_COUNT) return false;
    return s_srv[axis].active && s_srv[axis].vel_mode;
}

static void servo_abort(int i) {
    if (!s_srv[i].active) return;
    servo_finish(i, false, "");
}

// 位置回读事件 → 闭环新鲜度（由 arm_handle_zdt_event 调用）
static void servo_note_pos(arm_axis_state_t *st) {
    const int i = (int)(st - s_ax);
    if (i >= 0 && i < ARM_AXIS_COUNT) s_feedback_ms[i].store(millis());
}

// 50Hz 闭环：位置回读 → 梯形限速 → 下发转速。由 arm_tick 调用。
void arm_servo_tick(void) {
    static uint32_t last_ms = 0;
    service_pending_stops();
    const uint32_t now = millis();
    if (now - last_ms < ARM_SERVO_TICK_MS) return;
    last_ms = now;

    for (int i = 0; i < ARM_AXIS_COUNT; i++) {
        arm_servo_t *sv = &s_srv[i];
        if (!sv->active) continue;
        arm_axis_state_t *st = &s_ax[i];

        if(s_motor_fault[i].exchange(false)) {
            servo_finish(i,true,"电机故障位");continue;
        }
        zdt_read_position(st->addr);       // 闭环反馈（只在运动期加频）
        if (st->pos < sv->pos_lo) sv->pos_lo = st->pos;
        if (st->pos > sv->pos_hi) sv->pos_hi = st->pos;

        // 公共兜底 ①：位置回读失联（两种模式都要）
        const uint32_t feedback_ms=s_feedback_ms[i].load();
        const uint32_t feedback_age=arm_feedback_age_ms(millis(),feedback_ms);
        if (feedback_age > ARM_SERVO_FB_TIMEOUT_MS) {
            servo_finish(i, true, "位置回读失联"); // 先发两轴停止，再诊断
            continue;
        }
        // 公共兜底 ②：软限位每拍判（带允许越界带，见 config/manip.h）
        if (st->pos < st->min_pulses - ARM_SERVO_LIMIT_SLACK_C2 ||
            st->pos > st->max_pulses + ARM_SERVO_LIMIT_SLACK_C2) {
            servo_finish(i, true, "越软限位");
            continue;
        }
        // 公共兜底 ③：无进展（顶住/堵转）。
        // ⚠ 只在**本拍确实给了非零速度**时判：连续速度模式下速度给 0 本来就不该
        //   有位移，拿"没动"当堵转是误报（2026-10-09 实机：正常工作的 EXT 被
        //   误判停车，报 [A!] 长时间无进展）。
        if (sv->cmd_rpm != 0) {
            if (labs(st->pos - sv->pos_ref) > ARM_SERVO_PROGRESS_C2) {
                sv->pos_ref = st->pos;
                sv->progress_ms = now;
            } else if (now - sv->progress_ms > ARM_SERVO_STALL_MS) {
                servo_finish(i, true, "长时间无进展（顶住/堵转？）");
                continue;
            }
        } else {
            sv->pos_ref = st->pos;      // 没给速度：把基准跟上，别攒出假停滞
            sv->progress_ms = now;
        }

        // ── 连续速度模式：速度由调用方给，本层只做保护 ──────────────
        // 连续速度由调用方控制；累计运行时间不作为故障依据。
        if (sv->vel_mode) {
            // 命令新鲜度：调用方停更 ⇒ 自动停车（不判故障：这是正常收尾/间隔，
            // 但绝不能一直冲）
            if (now - sv->cmd_vel_ms > ARM_SERVO_VEL_TTL_MS) {
                sv->active = false;
                sv->vel_mode = false;
                sv->cmd_rpm = 0;
                sv->cmd_mm_s = 0.0f;
                st->moving = false;
                servo_send(st, 0);
                continue;
            }
            // 逼近软限位：强制 0（调用方给的方向可能还在往外）
            if (sv->cmd_rpm != 0) {
                const bool outward =
                    (sv->cmd_rpm > 0)
                        ? (st->pos >= st->max_pulses - ARM_SERVO_VEL_MARGIN_C2)
                        : (st->pos <= st->min_pulses + ARM_SERVO_VEL_MARGIN_C2);
                if (outward) {
                    servo_send(st, 0);
                    sv->cmd_rpm = 0;
                    sv->cmd_mm_s = 0.0f;
                }
            }
            continue;
        }

        // ── 目标位置模式 ────────────────────────────────────────────
        const int32_t err = sv->target - st->pos;
        const int32_t aerr = labs(err);
        int32_t v = 0;
        if (aerr > ARM_SERVO_DEAD_COUNTS) {
            float remain = (float)(aerr - ARM_SERVO_DEAD_COUNTS -
                                   ARM_SERVO_STOP_MARGIN_C2);
            if (remain < 0.0f) remain = 0.0f;
            const int32_t v_dec =
                (int32_t)sqrtf(2.0f * ARM_SERVO_DECEL_C2 * remain);
            const int32_t v_cap = (int32_t)((float)sv->rpm_max * 1092.27f);
            v = (v_dec < v_cap) ? v_dec : v_cap;
            if (v < ARM_SERVO_VMIN_C2) v = ARM_SERVO_VMIN_C2;
            if (err < 0) v = -v;
        }
        if (v == 0) {
            servo_finish(i, false, "");    // 进死区：停车 + 报告到位
            continue;
        }
        const int32_t rpm = servo_rpm_of(v);
        if (rpm != sv->cmd_rpm) {
            if(!servo_send(st,rpm)) {
                servo_finish(i,true,"速度命令TX失败");continue;
            }
            sv->cmd_rpm = rpm;
        }
    }
}

bool arm_move(arm_axis_t axis, int32_t target_counts, uint16_t rpm) {
    return servo_begin(axis, target_counts, rpm);
}

// 相对点动：目标 = 回读位置 + delta_counts，交给速度闭环走。
// 参数 delta_counts 单位 = 【编码器计数】（65536/圈），与 st->pos、行程宏一致。
// 软限位/离线/在动一律由 servo_begin 判（越限拒绝，不钳位）。
static bool arm_jog(arm_axis_t axis, int32_t delta_counts, uint16_t rpm) {
    if (axis < 0 || axis >= ARM_AXIS_COUNT) return false;
    if (delta_counts == 0) return true;
    arm_axis_state_t *st = &s_ax[axis];
    const int32_t predicted = st->pos + delta_counts;
    if (predicted < st->min_pulses || predicted > st->max_pulses) {
        Serial.printf("[A!] %s 点动越限：pos=%ld delta=%ld -> %ld 不在[%ld,%ld]，拒绝\n",
                      st->name, (long)st->pos, (long)delta_counts, (long)predicted,
                      (long)st->min_pulses, (long)st->max_pulses);
        return false;
    }
    return servo_begin(axis, predicted, rpm);
}

bool arm_axis_present(arm_axis_t axis) {
    if (axis < 0 || axis >= ARM_AXIS_COUNT) return false;
    return s_ax[axis].present;
}

int32_t arm_get_target(arm_axis_t axis) {
    if (axis < 0 || axis >= ARM_AXIS_COUNT) return 0;
    return s_ax[axis].target;
}

// 置零：0x0A 0x6D = "把当前位置角度清零"，**不产生任何运动**（手册 5.2.3）。
// ⛔ 曾经误用 0x06 0x45（编码器线性化校准：电机会正转一圈再反转一圈）——
//    那是"会动的校准"，既会撞机械端点，又把"置零"这件本该干净的事污染成动作。
bool arm_home(arm_axis_t axis) {
    if (axis < 0 || axis >= ARM_AXIS_COUNT || s_stop[axis].pending) return false;
    arm_axis_state_t *st = &s_ax[axis];
    if (!zdt_zero_current_position(st->addr)) {
        Serial.printf("[A!] %s 置零命令 TX FAIL\n", st->name);
        return false;
    }
    st->pos = 0;
    st->target = 0;
    st->moving = false;
    st->fail = false;
    s_srv[axis].active = false;
    s_srv[axis].cmd_rpm = 0;
    Serial.printf("[A] %s 置零：当前位置 = 0（无运动）\n", st->name);
    return true;
}

bool arm_stop_axis(arm_axis_t axis) {
    if (axis < 0 || axis >= ARM_AXIS_COUNT) return false;
    arm_axis_state_t *st = &s_ax[axis];
    // 摘掉运动闭环，FE停止持续补发至ACK；未确认仍对外busy。
    s_srv[axis].active = false;
    s_srv[axis].cmd_rpm = 0;
    st->moving = false;
    s_srv[axis].vel_mode=false;
    s_srv[axis].cmd_mm_s=0;
    return request_stop((int)axis);
}

void arm_stop_all(void) {
    for (int i = 0; i < ARM_AXIS_COUNT; i++) arm_stop_axis((arm_axis_t)i);
}

bool arm_axis_busy(arm_axis_t axis) {
    if (axis < 0 || axis >= ARM_AXIS_COUNT) return false;
    return s_srv[axis].active || s_stop[axis].pending;
}

bool arm_axis_failed(arm_axis_t axis) {
    if (axis < 0 || axis >= ARM_AXIS_COUNT) return false;
    return s_ax[axis].fail;
}

bool arm_is_busy(void) {
    for (int i = 0; i < ARM_AXIS_COUNT; i++) {
        if (s_srv[i].active || s_stop[i].pending) return true;
    }
    return false;
}

bool arm_is_present(void) {
    for (int i = 0; i < ARM_AXIS_COUNT; i++) {
        if (!s_ax[i].present) return false;
    }
    return true;
}

int32_t arm_get_pos(arm_axis_t axis) {
    if (axis < 0 || axis >= ARM_AXIS_COUNT) return 0;
    return s_ax[axis].pos;
}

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

// （外部"校准中止"入口 0x2D 已随标定通道一并剔除：完整校准是单一动作，
//   运行中的兜底是行程硬上限 + 超时；s_soft_home_abort 保留给将来的非阻塞实现。）

void arm_handle_zdt_event(const zdt_event_t *event) {
    if (event == NULL) return;
    arm_axis_state_t *st = axis_of(event->addr);
    if (st == NULL) return;   // 非臂地址（轮 1-4 等）：忽略

    st->last_resp_ms = millis();
    st->present = true;

    const int index=(int)(st-s_ax);
    if(event->type==ZDT_EVENT_ACK && event->function==0xFE) {
        s_stop_ack[index].fetch_add(1);return;
    }
    switch (event->type) {
    case ZDT_EVENT_SYSTEM_STATE: {
        // 0x3A 系统状态：一次带回"实时转速 + 相电流"，正是软接触回零的判据量。
        // 放这里缓存而不是软接触时逐次同步读：事件驱动已是异步，同步等应答需要
        // 在 arm_soft_home 的循环里收事件，缓存让读侧零等待、也无额外总线负载。
        const zdt_emm_system_state_t *s = &event->value.system_state;
        st->telem_ma  = s->phase_ma;
        st->telem_rpm = (uint16_t)(s->actual_rpm < 0 ? -s->actual_rpm : s->actual_rpm);
        st->telem_ms  = millis();
        st->telem_valid = true;
        break;
    }
    case ZDT_EVENT_SIGNED_U16:
        // 0x35 实时转速（备用来源，绝对值）
        if (event->function == 0x35) {
            const int16_t v = event->value.i16;
            st->telem_rpm = (uint16_t)(v < 0 ? -v : v);
            st->telem_ms = millis();
            st->telem_valid = true;
        }
        break;
    case ZDT_EVENT_U16:
        // 0x33/0x34 相电流（备用来源）
        if (event->function == 0x33 || event->function == 0x34) {
            st->telem_ma = event->value.u16;
            st->telem_ms = millis();
            st->telem_valid = true;
        }
        break;
    case ZDT_EVENT_SIGNED_U32:
        // 位置回读（0x36）：更新位置跟踪
        if (event->function == 0x36) {
            const zdt_signed_u32_t v = event->value.signed_u32;
            st->pos = v.negative ? -(int32_t)v.magnitude : (int32_t)v.magnitude;
            servo_note_pos(st);          // 速度闭环的新鲜度基准
        }
        break;
    case ZDT_EVENT_REACHED:
        // 位置模式遗留：本工程从不配置周期上报，该事件不会来（见 arm_tick 旧注）。
        // 速度模式下到位由闭环自己判（进死区），这里不再改 moving，免得打架。
        break;
    case ZDT_EVENT_MOTOR_STATUS: {
        const uint8_t f = event->value.flags;
        if (st->moving && (f & 0x08 || f & 0x80)) {  // 堵转保护 / 过流过温
            s_motor_fault[index].store(true); // 主循环停轴，RX回调不阻塞发送/打印
        }
        break;
    }
    default:
        break;
    }
}

void arm_tick(void) {
    arm_vis_tick();    // 视觉伺服对中状态机（内部自带 50Hz 节流，非运行态立即返回）
    arm_scan_tick();   // 连续扫描状态机（发现器；内部同样自带节流，非运行态立即返回）
    arm_servo_tick();  // 臂两轴速度闭环（20ms；只在有轴运动时干活）
    static uint32_t last_poll_ms = 0;
    static uint32_t last_hb_ms = 0;
    const uint32_t now = millis();
    if (now - last_poll_ms < ARM_POLL_MS) return;
    last_poll_ms = now;

    for (int i = 0; i < ARM_AXIS_COUNT; i++) {
        arm_axis_state_t *st = &s_ax[i];

        // 停止未ACK前不发普通查询，避免挤占停止帧和喂心跳。
        if(s_stop[i].pending)continue;
        // 位置/状态回读：喂心跳（读命令也算喂狗，见 chassis_config.h L1 注）
        // + 位置跟踪 + 运动期故障标志监视。
        zdt_read_position(st->addr);
        zdt_read_motor_status(st->addr);

        // 离线判定（响应级）：>ARM_OFFLINE_MS 无任何应答即判离线。
        // 不能用 TX 成败——总线在、电机不在时 TX 照样成功。
        if (st->present && now - st->last_resp_ms > ARM_OFFLINE_MS) {
            st->present = false;
            Serial.printf("[A!] %s A%u 离线（>%ums 无应答）\n",
                          st->name, (unsigned)st->addr, (unsigned)ARM_OFFLINE_MS);
        }

        // 到位判定已整体下沉到 arm_servo_tick()（速度闭环自己判死区）。
        // 位置模式时代的两条判据（REACHED 事件 / 位置进窗口）都已作废：
        // 前者本工程从不配置周期上报、永远不来；后者要求"命令后等到位"，
        // 正是把闭环锁死在秒级的原因。
    }

    // 心跳保护时间周期回读：确认 L1 兜底一直在位（与轮 1-4 巡检互补，
    // 覆盖 §五"心跳写入与回读同步补齐"的红线）。
    if (now - last_hb_ms >= ARM_HB_READBACK_MS) {
        last_hb_ms = now;
        for (int i = 0; i < ARM_AXIS_COUNT; i++) {
            if(!s_stop[i].pending)zdt_read_heartbeat_timeout(s_ax[i].addr);
        }
    }

#if ARM_CAL_AUTO_EN
    // ── 上电自动完整校准（只尝试一次）──────────────────────────────
    // 零点只在 arm_calibrate() 里建立；X42S 无掉电记录 ⇒ 每次上电必须重标，
    // 否则 st->pos 是编码器原始读数，软限位（相对零点定义）判据失效。
    // 放在 arm 模块内是本分：机械臂器件的唯一对外入口就是这里（模块设计 §三）。
    // 只试一次：离线/忙时跳过，不反复重试（避免总线恢复后突然顶臂）。
    static bool s_auto_cal_tried = false;
    if (!s_auto_cal_tried && millis() >= ARM_CAL_AUTO_DELAY_MS) {
        s_auto_cal_tried = true;
        if (!s_calibrated) {
            if (!arm_is_present()) {
                Serial.println("[A!] 上电自动校准跳过：有轴离线（可用 0x25 手动重试）");
            } else if (arm_is_busy()) {
                Serial.println("[A!] 上电自动校准跳过：有轴在运动（可用 0x25 手动重试）");
            } else {
                Serial.println("[A] 上电自动完整校准开始（同步阻塞，最长 ~90s）");
                arm_calib_result_t ar = {};
                const bool executed = arm_calibrate(&ar);
                Serial.printf("[A] 上电自动完整校准结束：zeroed=0x%02X elapsed=%lums\n",
                              (unsigned)ar.zeroed, (unsigned long)ar.elapsed_ms);
                // 上报 0x30：自动校准同样要让上位机看到状态（否则桥 arm_calib 恒 None）
                if (s_calib_cb) s_calib_cb(executed, &ar);
            }
        }
    }
#endif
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

// 臂端转臂舵机唯一入口：未校准一律拒绝（见 arm.h）。校准本身走 arm_calibrate()
// 内部的 servo_set_deg 直通——那是"第一个信号=校准回0"的落点。
bool arm_rot_busy(void) { return servo_busy(SERVO_ARM_ROTATE); }
float arm_rot_command_deg(void) { return servo_get_deg(SERVO_ARM_ROTATE); }
float arm_rot_quantized_deg(float deg) { return servo_quantized_deg(SERVO_ARM_ROTATE,deg); }

// ── 维护态失能/恢复（人工摆位；2026-10-13 用户要求）──────────────────
// 失能用 CAN 广播（地址 0 = 所有节点）发 0xF3 0xAB 0x00：本车 5/6 两轴与四轮一起松轴。
// 为什么必须真失能：ZDT 使能状态下即使停转也锁轴，人工扳不动；且固件 500ms 心跳
// 会持续喂狗。失能期间任何 arm_move/舵机命令一律拒绝（否则给出"命令被接受但机构
// 被人手按住"的假象）。恢复时把四轮重新使能；臂两轴是否使能取决于用户是否接着
// 走 arm_calibrate()（校准自身会发现场并重建零点），故这里不擅自使能两轴。
bool arm_is_released(void) { return s_released; }

bool arm_release(bool released) {
    if (released) {
        arm_stop_all();
        const uint8_t off[] = { 0xAB, 0x00, 0x00 };   // CAN ID 0 = 广播
        const bool can_ok = zdt_send_command(0, 0xF3, off, sizeof(off));
        const bool sv_ok = servo_release(true);
        s_released = can_ok && sv_ok;
        Serial.printf("[A] 维护态失能：ZDT 广播松轴=%s，舵机松轴=%s（人工可自由摆位）\n",
                      can_ok ? "ok" : "FAIL", sv_ok ? "ok" : "FAIL");
        return s_released;
    }
    s_released = false;
    const bool wheels = mecanum_enable();              // 广播失能连带关了四轮，这里补回
    servo_release(false);
    Serial.printf("[A] 维护态恢复：四轮使能=%s；臂两轴仍需 arm_calibrate() 才可信\n",
                  wheels ? "ok" : "FAIL");
    return wheels;
}

bool arm_rot_set_deg(float deg) {
    if (s_released) {
        Serial.println("[A!] 转臂命令被拒：维护态失能中（先 arm_release(false) + arm_calibrate）");
        return false;
    }
    if (!s_calibrated) {
        Serial.println("[A!] 臂端舵机拒绝信号：未校准；第一个信号必须是 0x25 校准的回0");
        return false;
    }
    return servo_set_deg(SERVO_ARM_ROTATE, deg);
}

// ② 唯一运动入口：四个语义动作（单位 mm），底层换算 + 软限位 + 限速。
const char *arm_move_dir_name(arm_move_dir_t dir) {
    switch (dir) {
        case ARM_MOVE_UP:   return "上升";
        case ARM_MOVE_DOWN: return "降低";
        case ARM_MOVE_OUT:  return "伸长";
        case ARM_MOVE_IN:   return "收回";
        default:            return "?";
    }
}

bool arm_move_mm(arm_move_dir_t dir, uint16_t mm) {
    if (s_released) {
        Serial.println("[A!] 臂运动被拒：维护态失能中（先 arm_release(false) + arm_calibrate）");
        return false;
    }
    if (dir > ARM_MOVE_IN) return false;
    if (mm == 0) return true;                      // 空动作：不报错
    const arm_axis_t axis = (dir <= ARM_MOVE_DOWN) ? ARM_AXIS_LIFT : ARM_AXIS_EXTEND;
    const bool toward_zero = (dir == ARM_MOVE_UP || dir == ARM_MOVE_OUT);
    const float per_mm = (axis == ARM_AXIS_LIFT) ? ARM_LIFT_COUNTS_PER_MM
                                                 : ARM_EXTEND_COUNTS_PER_MM;
    const int32_t counts = (int32_t)((float)mm * per_mm + 0.5f);
    const int32_t delta = toward_zero ? -counts : counts;   // 计数增大＝离开零点
    Serial.printf("[A] %s %s %umm（%ld counts）\n", arm_axis_name(axis),
                  arm_move_dir_name(dir), (unsigned)mm, (long)counts);
    return arm_jog(axis, delta, ARM_MOVE_RPM);     // 内部做软限位预判（越限拒绝）
}

// ③ 只读
bool arm_is_calibrated(void) { return s_calibrated; }

float arm_get_pos_mm(arm_axis_t axis) {
    if (axis < 0 || axis >= ARM_AXIS_COUNT) return 0.0f;
    const float per_mm = (axis == ARM_AXIS_LIFT) ? ARM_LIFT_COUNTS_PER_MM
                                                 : ARM_EXTEND_COUNTS_PER_MM;
    return (float)arm_get_pos(axis) / per_mm;
}

