// ── arm：顶层实现（只做组合与转发，不拥有任何控制律）───────────────────
// 设计全文 docs/机械臂模块设计.md。
//
// 本文件是模块的组合根：持有 ctrl / getring / task 三个子系统，
// 把器件反馈、CAN 事件、协议调用按新分层串起来。
// 控制律在 getring（scan/align）与 task 内；运动下发与安全在 ctrl 内。

#include "manip/arm/arm.h"

#include <Arduino.h>
#include <math.h>
#include "link/usb_tx.h"
#include <string.h>

#include "chassis_config.h"
#include "manip/arm/ctrl/ctrl.h"
#include "manip/arm/getring/getring.h"
#include "manip/arm/getring/scan/scan.h"
#include "manip/arm/task/task.h"
#include "manip/arm/task/chain.h"      // 链式取放（环→槽映射入口）
#include "manip/arm/task/effector.h"   // 末端与物料盘（任务动作，归 task 层）

static bool s_inited = false;

// 校准完成回调（0x30 上报）：0x25 手动校准与上电自动校准都要上报，
// 否则上位机看不到臂的校准状态。声明放文件头是因为 arm_tick 的自动校准路径要用。
static arm_calib_cb_t s_calib_cb = NULL;
void arm_set_calib_cb(arm_calib_cb_t cb) { s_calib_cb = cb; }

// ── 生命周期 ────────────────────────────────────────────────────
bool arm_init(void) {
    // 器件层初始化失败（心跳写入 TX 失败，通常是臂电机没上总线）不阻塞启动：
    // 如实由返回值与日志暴露，上层可继续用底盘，只是臂运动都会被拒。
    s_inited = ctrl_init();

    arm_scan_init();
    align_init();
    getring_init();
    arm_task_init();
    return s_inited;
}

void arm_tick(void) {
    if (!s_inited) return;

#if ARM_CAL_AUTO_EN
    // ── 上电自动完整校准（只尝试一次）──────────────────────────────
    // 零点只在完整校准里建立；电机无掉电记录 ⇒ 每次上电必须重标，否则位置读数
    // 只是编码器原始值，软限位（相对零点定义）判据失效。
    // 只试一次：离线/忙时跳过，不反复重试（避免总线恢复后突然顶臂）。
    static bool s_auto_cal_tried = false;
    if (!s_auto_cal_tried && millis() >= ARM_CAL_AUTO_DELAY_MS) {
        s_auto_cal_tried = true;
        if (!ctrl_is_calibrated()) {
            if (!ctrl_is_present()) {
                LOG.println("[A!] 上电自动校准跳过：有轴离线（可手动重试）");
            } else if (ctrl_is_busy()) {
                LOG.println("[A!] 上电自动校准跳过：有轴在运动（可手动重试）");
            } else {
                LOG.println("[A] 上电自动完整校准开始（同步阻塞，最长 ~90s）");
                arm_calib_result_t ar = {};
                const bool executed = ctrl_calibrate(&ar);
                LOG.printf("[A] 上电自动完整校准结束：zeroed=0x%02X elapsed=%lums\n",
                              (unsigned)ar.zeroed, (unsigned long)ar.elapsed_ms);
                if (s_calib_cb) s_calib_cb(executed, &ar);
            }
        }
    }
#endif

    // 推进顺序：器件反馈/闭环 → 扫描 → 对准 → 定位协调 → 任务序列。
    // 每个 tick 自带节流、非运行态立即返回，重复调用无害。
    ctrl_tick();        // 器件巡检 + 20ms 闭环（含停止补发）
    arm_scan_tick();    // 扫描状态机（0x38 调试入口或 getring 启动）
    align_tick();       // 视觉对准状态机（0x2E 调试入口或 getring/task 启动）
    getring_tick();     // 定位协调（骨架）：发现 → 精对齐 → 交付位姿
    arm_task_tick();    // 取放任务序列
}

void arm_handle_zdt_event(const zdt_event_t *event) {
    ctrl_handle_zdt_event(event);
}

// ── 校准 ────────────────────────────────────────────────────────
bool arm_calibrate(arm_calib_result_t *out) {
    arm_calib_result_t local = {};
    arm_calib_result_t *result = out ? out : &local;
    *result = {};
    // 命令任务串行执行（底盘架构），臂校准与其他命令天然不并发；
    // 旧 nav_is_busy() 判据随 nav 模块删除一起撤掉（nav 模块已被 chassis/ 取代）。
    if (arm_is_busy()) return false;
    const bool ok = ctrl_calibrate(result);
    if (s_calib_cb) s_calib_cb(ok, result);
    return ok;
}

// ── 停止与汇总状态 ───────────────────────────────────────────────
bool arm_stop(void) { return ctrl_stop(); }

// busy 的口径要覆盖三条链：轴在动、定位流程在跑、取放序列在跑。
// 少算任何一条，exec 互锁就会放行一次并发动作。
bool arm_is_busy(void) {
    return ctrl_is_busy() || ctrl_rotate_busy() || arm_scan_busy() ||
           align_busy() || getring_busy() || arm_task_busy();
}

bool arm_is_faulted(void) { return ctrl_is_faulted(); }
bool arm_is_calibrated(void) { return ctrl_is_calibrated(); }

bool arm_get_status(arm_state_t *out) {
    if (!out) return false;
    return ctrl_get_arm_state(out);
}

// ── 找环定位（getring）───────────────────────────────────────────
bool arm_locate_start(const void *request) {
    return getring_start((const getring_request_t *)request);
}
void arm_locate_abort(void) { getring_abort(); }
bool arm_locate_busy(void) { return getring_busy(); }
bool arm_locate_take_result(arm_ring_pose_result_t *out) {
    return getring_take_result(out);
}

// 三环定位结果 → 臂系平面坐标（供底盘 0x17 航向订正读取）。
// 位姿来自 action=8 实际交付的三条已验证结果（环3→环2→环1），不读 getring 环表：
// 链式流程会给同一环重复入表，环表顺序不是交付顺序。
bool arm_locate_ring_get(uint8_t idx, float *x_mm, float *y_mm, uint8_t *ring_no) {
    arm_pose_t pose;
    if (!arm_task_locate_ring_get(idx, &pose, ring_no)) return false;
    const float rad = getring_ring_radius_mm(pose.retract_mm);
    const float psi = pose.rotate_cmd_deg * (float)M_PI / 180.0f;
    if (x_mm) *x_mm = rad * cosf(psi);
    if (y_mm) *y_mm = rad * sinf(psi);
    return true;
}
uint8_t arm_locate_ring_count(void) { return arm_task_locate_ring_count(); }

// ── 抓取/放置任务（task）─────────────────────────────────────────
bool arm_action_start(uint8_t action, uint8_t param) {
    return arm_task_start(action, param);
}
void arm_action_abort_freeze(void) { arm_task_abort_freeze(); }
bool arm_action_busy(void) { return arm_task_busy(); }

// 链式取放的环→槽映射（0x3A）：合法性（1..3 的排列）在 chain 内判，非法不改值。
bool arm_chain_set_map(const uint8_t map[3]) { return chain_set_map(map); }
bool arm_chain_get_map(uint8_t out[3])      { return chain_get_map(out); }
const char *arm_action_name(uint8_t action) { return arm_task_action_name(action); }
const char *arm_action_result_name(uint8_t result) { return arm_task_result_name(result); }
void arm_set_action_result_cb(arm_action_result_cb_t cb) { arm_task_set_result_cb(cb); }

// ── 视觉对准调试入口（0x2E/0x31）──────────────────────────────────
// 与 task 的视觉步共用同一状态机：这里只是把它暴露成协议可调用的形态。
bool arm_align_start(float psi_target_deg, float retract_mm) {
    align_request_t req;
    memset(&req, 0, sizeof(req));
    req.rotate_cmd_deg  = psi_target_deg;
    req.retract_mm      = retract_mm;
    req.accept_radius_mm = 0.0f;   // 调试入口不约束半径带（定位链内部才逐环给期望半径）
    req.track_id        = 0;
    return align_start(&req);
}
void arm_align_abort(void) { align_abort(); }
bool arm_align_active(void) { return align_busy(); }
const align_status_t *arm_align_status(void) {
    // 只读遥测出口：直接给出模块内快照，不复制字段、不参与控制计算。
    return align_get_status();
}
const char *arm_align_state_name(uint8_t state) { return align_state_name(state); }

// ── 连续扫描调试入口（0x38/0x39）──────────────────────────────────
// 扫描只发现、只给粗略方位；扫描过程中不启动精确对齐（与旧"一趟走完"的差别）。
bool arm_scan_run(float rotate_lo_deg, float rotate_hi_deg, float step_deg) {
    scan_config_t cfg;
    memset(&cfg, 0, sizeof(cfg));
    cfg.rotate_start_deg = rotate_lo_deg;
    cfg.rotate_end_deg   = rotate_hi_deg;
    cfg.step_deg         = step_deg;
    // 扫描期间的固定构型 = 初始入口姿态（实机示教：62.52mm / 65.64mm）。
    cfg.lower_mm   = ARM_SCAN_ENTRY_LIFT_COUNTS / ARM_LIFT_COUNTS_PER_MM;
    cfg.retract_mm = ARM_SCAN_ENTRY_RETRACT_COUNTS / ARM_EXTEND_COUNTS_PER_MM;
    return arm_scan_start(&cfg);
}
void arm_scan_stop(void) { arm_scan_abort(); }
const arm_scan_status_t *arm_scan_status(void) {
    static arm_scan_status_t st;   // 只读遥测快照（0x39 上报用）
    arm_scan_get_status(&st);
    return &st;
}

// ── 调试直控 ────────────────────────────────────────────────────
// 转臂（id 0）必须先过校准闸门与软件上限，再落到舵机驱动；
// 其余三路直接走通用舵机驱动。
bool arm_servo_set_deg(uint8_t id, float deg) {
    return ctrl_servo_set_deg(id, deg);
}

// dir: 0=上升 1=降低 2=伸长 3=收回；单位 mm（相对动作）。
bool arm_move_mm(uint8_t dir, uint16_t mm) {
    if (mm == 0) return true;                  // 空动作：不报错
    switch (dir) {
    case 0: return ctrl_raise_by_mm((float)mm);
    case 1: return ctrl_lower_by_mm((float)mm);
    case 2: return ctrl_extend_by_mm((float)mm);
    case 3: return ctrl_retract_by_mm((float)mm);
    default: return false;
    }
}

// 位置模式到绝对 mm（0x3C，阶段 0 A/B 测量）。
// 只接受"绝对位置的 mm"，不做相对换算：相对量会让两种模式各自读一次实测位置
// 当基准，测出来的差异会混入基准抖动，A/B 就不再是单变量。
bool arm_move_mm_pos(uint8_t axis, float mm, uint16_t rpm) {
    if (!isfinite(mm)) return false;
    if (axis == 0) return ctrl_lower_to_mm_pos(mm, rpm);
    if (axis == 1) return ctrl_retract_to_mm_pos(mm, rpm);
    return false;
}

bool arm_set_released(bool released) { return ctrl_set_released(released); }
bool arm_fault_clear(bool force)         { return ctrl_fault_clear(force); }
// 台架实测：软限位全旁路（RAM 开关；复位恢复默认）。
bool arm_set_soft_limit_bypass(bool on) { return ctrl_set_soft_limit_bypass(on); }
bool arm_soft_limit_bypassed(void)      { return ctrl_soft_limit_bypassed(); }
bool arm_tray_select(uint8_t slot) { return effector_tray_select(slot); }

// ── 只读回读 ────────────────────────────────────────────────────
int32_t arm_axis_counts(uint8_t axis)  { return ctrl_axis_counts(axis); }
float   arm_axis_mm(uint8_t axis)      { return ctrl_axis_mm(axis); }
bool    arm_axis_present(uint8_t axis) { return ctrl_axis_present(axis); }
bool    arm_axis_busy(uint8_t axis)    { return ctrl_axis_busy(axis); }
bool    arm_axis_failed(uint8_t axis)  { return ctrl_axis_failed(axis); }

// 转臂：命令角语义（该路无位置反馈），供 0x27 轴 2 回读；从未命令过返回 -1。
float arm_rotate_command_deg(void) { return ctrl_rotate_command_deg(); }
bool  arm_rotate_busy(void)        { return ctrl_rotate_busy(); }
