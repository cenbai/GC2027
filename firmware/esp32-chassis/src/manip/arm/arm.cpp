// ── arm：门面实现（组合与转发，不含任何控制律）─────────────────────────
// 职责：生命周期、上电启动动作、CAN 事件路由、阻塞动作驱动、状态汇总、停止分发。
// 单位：mm / 度 / ms。依赖：ctrl（唯一运动入口）/ getring（定位）/ task（取放编排）。
// 禁止：在本文件写控制律或安全判据；禁止绕开 ctrl 直接调 device/舵机/CAN。
//
// 动作模型：命令任务一次一条、串行执行。臂命令的"启动"只下发目标并立刻返回，
// "等待"在本文件里逐拍推进编排子系统直到收尾；0x02 STOP 由 USB RX 任务置中断标志，
// 等待循环下一拍即退出（≤2ms 量级，等价底盘阻塞动作的打断时效）。

#include "manip/arm/arm.h"

#include <Arduino.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <math.h>
#include <string.h>

#include "link/usb_tx.h"

#include "chassis_config.h"
#include "manip/arm/ctrl/ctrl.h"
#include "manip/arm/getring/getring.h"
#include "manip/arm/getring/scan/scan.h"
#include "manip/arm/task/task.h"
#include "manip/arm/getRaws/presence.h"
#include "manip/arm/getRaws/getRaws.h" // 本批三色 palette 的固件侧副本
#include "manip/arm/task/chain.h"      // 链式取放（环→槽映射入口）
#include "manip/arm/task/effector.h"   // 末端与物料盘（任务动作，归 task 层）

static bool s_inited = false;

// 校准完成回调（0x30 上报）：0x25 手动校准与上电自动校准都必须上报一次。
static arm_calib_cb_t s_calib_cb = NULL;
void arm_set_calib_cb(arm_calib_cb_t cb) { s_calib_cb = cb; }

// 停止中断标志：USB RX 任务收到 0x02 时置位，阻塞等待循环消费。
// **唯一存储落在 ctrl**（ctrl_request_stop/ctrl_stop_requested）——因为 task 的原料看色/
// 回退循环也要查它，而 task 不能反向依赖本门面（见 arm AGENTS 的依赖树）。这里只做转发，
// 不再保存第二份副本（同一语义两处存储 = 口径债，会让两侧看到不同的 STOP 状态）。
// 同时打断软接触回零（完整校准是最长的阻塞动作，90s 量级；它自己的轮询周期内退出）。
void arm_request_stop(void)       { ctrl_request_stop(); ctrl_request_abort(); }
bool arm_stop_requested(void)     { return ctrl_stop_requested(); }
void arm_clear_stop_request(void) { ctrl_clear_stop_request(); }

// ── 生命周期 ────────────────────────────────────────────────────────
bool arm_init(void) {
    // 器件层初始化失败（心跳保护时间写入 TX 失败，通常是臂电机没上总线）不阻塞启动：
    // 如实由返回值与日志暴露，上层可继续用底盘，只是臂运动都会被拒。
    s_inited = ctrl_init();
    scan_init();
    align_init();
    getring_init();
    task_init();
    return s_inited;
}

// 上电启动动作：只做一次完整校准（零点只在完整校准里建立；电机无掉电记录，
// 每次上电必须重标，否则位置读数只是编码器原始值，软限位判据失效）。
// 离线/忙时跳过且不重试：总线恢复后突然顶臂比"暂时没校准"更危险。
void arm_boot_service(void) {
    if (!s_inited) return;
#if ARM_CAL_AUTO_EN
    static bool s_tried = false;
    if (s_tried || millis() < ARM_CAL_AUTO_DELAY_MS) return;
    s_tried = true;
    if (ctrl_is_calibrated()) return;
    if (!ctrl_is_present()) {
        LOG.println("[A!] 上电自动校准跳过：有轴离线（可手动重试）");
        return;
    }
    if (ctrl_is_busy()) {
        LOG.println("[A!] 上电自动校准跳过：有轴在运动（可手动重试）");
        return;
    }
    LOG.println("[A] 上电自动完整校准开始（同步阻塞，最长 ~90s）");
    arm_calib_result_t ar = {};
    const bool executed = ctrl_calibrate(&ar);
    LOG.printf("[A] 上电自动完整校准结束：zeroed=0x%02X elapsed=%lums\n",
               (unsigned)ar.zeroed, (unsigned long)ar.elapsed_ms);
    if (s_calib_cb) s_calib_cb(executed, &ar);
#endif
}

void arm_handle_zdt_event(const zdt_event_t *event) {
    ctrl_handle_zdt_event(event);
}

// ── 阻塞动作驱动 ────────────────────────────────────────────────────
// 推进一拍编排子系统（扫描 / 对准 / 定位协调 / 取放序列）。
// 器件巡检与轴闭环不在这里：那是 ctrl 的独立控制拍。
static void arm_orchestration_step(void) {
    scan_tick();
    align_tick();
    getring_tick();
    task_tick();
}

// 让出 CPU 一拍（1 个 tick）。用 vTaskDelay 而不是 delay：语义就是"交还调度器"，
// 通信/控制/状态任务在此期间照常运行。
static void arm_yield_tick(void) { vTaskDelay(pdMS_TO_TICKS(1)); }

bool arm_is_busy(void) {
    return ctrl_is_busy() || ctrl_rotate_busy() || scan_busy() ||
           align_busy() || getring_busy() || task_busy();
}
bool arm_is_calibrated(void) { return ctrl_is_calibrated(); }

// ── 校准 ────────────────────────────────────────────────────────────
bool arm_calibrate(arm_calib_result_t *out) {
    arm_calib_result_t local = {};
    arm_calib_result_t *result = out ? out : &local;
    *result = {};
    // 命令任务串行执行，臂校准与其他命令天然不并发；这里只挡"真的在动"。
    if (arm_is_busy()) return false;
    const bool ok = ctrl_calibrate(result);
    if (s_calib_cb) s_calib_cb(ok, result);
    return ok;
}

// ── 停止 ────────────────────────────────────────────────────────────
bool arm_stop(void) {
    const bool ok = ctrl_stop();
    ctrl_clear_stop_request();   // 停止已执行：中断标志由本次停止消费掉（唯一存储见 ctrl）
    return ok;
}

// ── 本站三环位姿（getring 子系统）──────────────────────────────────
void arm_locate_abort(void) { getring_abort(); }
bool arm_locate_busy(void) { return getring_busy(); }

// 环位姿 → 臂系平面坐标：半径口径唯一在 getring（ring_geom.h），这里只做极坐标→直角。
static void ring_pose_xy(const getring_ring_t &r, float *x_mm, float *y_mm) {
    const float rad = getring_ring_radius_mm(r.pose.retract_mm);
    const float psi = r.pose.rotate_cmd_deg * (float)M_PI / 180.0f;
    if (x_mm) *x_mm = rad * cosf(psi);
    if (y_mm) *y_mm = rad * sinf(psi);
}

bool arm_station_ring_xy(uint8_t ring_no, float *x_mm, float *y_mm) {
    getring_ring_t r;
    if (!getring_ring_by_no(ring_no, &r)) return false;
    ring_pose_xy(r, x_mm, y_mm);
    return true;
}

// idx 顺序 = 环3、环2、环1（与三环点集口径一致；getring 内部按环号存，不依赖入表顺序）。
bool arm_locate_ring_get(uint8_t idx, float *x_mm, float *y_mm, uint8_t *ring_no) {
    getring_ring_t r;
    if (!getring_ring_get(idx, &r)) return false;
    if (ring_no) *ring_no = r.ring_no;
    ring_pose_xy(r, x_mm, y_mm);
    return true;
}
uint8_t arm_locate_ring_count(void) { return getring_ring_count(); }

// 环表实测位掩码（bit0=环1 / bit1=环2 / bit2=环3）：环1 实测失败时环表留递推值，本位不置。
bool arm_station_rings_diag(uint8_t *kind, uint8_t *step_ring, uint8_t *seen_ring) {
    getring_status_t st;
    if (!getring_get_status(&st)) return false;
    if (kind) *kind = st.diag_kind;
    if (step_ring) *step_ring = st.diag_step_ring;
    if (seen_ring) *seen_ring = st.diag_seen_ring;
    return st.diag_kind != 0u;
}

uint8_t arm_station_rings_verified_mask(void) {
    uint8_t mask = 0;
    for (uint8_t no = 1; no <= 3; ++no) {
        getring_ring_t r;
        if (getring_ring_by_no(no, &r) && r.verified) mask |= (uint8_t)(1u << (no - 1u));
    }
    return mask;
}

// 本站三环位姿建立：由 Chassis_Correct 的三环入口在 0x16 位置矫正之后调用一次。
// 入口 = **0x16 观测构型**（唯一来源 Chassis_Config.h 的 ALIGN_OBS_*）：本函数不接位姿
// 参数，环2 就地起对中、环3 由环2 实测 + 环心距推、环1 递推不测。
// 阻塞到收尾；任何真实失败如实返回 false（不回退成重复定位、不重试）。
bool arm_station_rings_establish(float line_ref_psi_deg, uint8_t allow_material, uint8_t material_only) {
    if (!ctrl_is_calibrated() || !ctrl_is_present()) {
        LOG.println("[A!] 三环位姿建立被拒：臂未校准/轴离线");
        return false;
    }
    // 观测位姿摆位后转臂可能还在按斜坡走（舵机无位置反馈）：等两轴都停稳再起测量，
    // 否则 align/scan 的构型准入会把"还在动"当成启动失败。
    while (ctrl_is_busy() || ctrl_rotate_busy()) {
        if (ctrl_stop_requested()) { ctrl_stop(); return false; }
        arm_yield_tick();
    }
    getring_station_request_t req;
    memset(&req, 0, sizeof(req));
    req.line_ref_psi_deg = line_ref_psi_deg;   // 环线参考方向（站点标定常量）
    req.allow_material = allow_material;       // 暂存区：允许物料框替代环检出
    req.material_only = material_only;         // 码垛批次：只认物料框（环框不参与）
    if (!getring_station_start(&req)) return false;
    while (getring_busy()) {
        if (ctrl_stop_requested()) { getring_abort(); return false; }
        arm_orchestration_step();
        arm_yield_tick();
    }
    getring_status_t gs = {};
    getring_get_status(&gs);
    if (gs.state != GETRING_DONE || getring_ring_count() != GETRING_RING_SLOTS) {
        LOG.printf("[A!] 三环位姿建立失败：state=%u reason=%u（环表 %u/3）\n",
                   (unsigned)gs.state, (unsigned)gs.reason, (unsigned)getring_ring_count());
        return false;
    }
    LOG.println("[A] 本站三环位姿就绪：环2/环3/环1 全实测（环1 测不到时退回递推）");
    return true;
}

// ── 抓取/放置任务（task）────────────────────────────────────────────
bool arm_action_start(uint8_t action, uint8_t param) {
    return task_start(action, param);
}
void arm_action_wait(void) {
    while (task_busy()) {
        // 冻结后再补一次 ctrl_stop：停止标志可能刚好落在"本步日志已打印、命令还没下发"的
        // 窗口里，那条命令会抢在停止处理之后再启动闭环（多轴协同步尤其明显：一次就下三轴）。
        // 这里停轴是幂等的，正常路径不会多动作，只兜这个竞态。
        if (ctrl_stop_requested()) { task_abort_freeze(); ctrl_stop(); return; }
        arm_orchestration_step();
        arm_yield_tick();
    }
}
void arm_action_abort_freeze(void) { task_abort_freeze(); }
bool arm_action_busy(void) { return task_busy(); }

// 链式取放的环→槽映射（0x3A）：合法性（1..3 的排列）在 chain 内判，非法不改值。
bool arm_chain_set_map(const uint8_t map[3]) { return chain_set_map(map); }
bool arm_chain_set_plan(const uint8_t map[3], const uint8_t order[3]) {
    return chain_set_plan(map, order);
}
bool arm_set_raw_palette(const uint8_t *colors, uint8_t n) {
    // 固件侧留一份（"一条指令抓完一批" action=12 的**批次规格**：件数 = palette 条数），
    // 同时转发给相机做三色配对；回执校验/丢失重发在 getRaws 的 palette_ensure 里。
    return arm_raws_set_palette(colors, n);
}
bool arm_chain_get_map(uint8_t out[3])      { return chain_get_map(out); }
const char *arm_action_name(uint8_t action) { return task_action_name(action); }
const char *arm_action_result_name(uint8_t result) { return task_result_name(result); }
void arm_set_action_result_cb(arm_action_result_cb_t cb) { task_set_result_cb(cb); }

// ── 视觉对准（0x2E / 0x31）──────────────────────────────────────────
// 与 task 的视觉步共用同一状态机；这里只是把状态机暴露成协议可调用的形态。
bool arm_align_start(float psi_target_deg, float retract_mm) {
    align_request_t req;
    memset(&req, 0, sizeof(req));
    req.rotate_cmd_deg   = psi_target_deg;
    req.retract_mm       = retract_mm;
    req.track_id         = 0;
    return align_start(&req);
}
void arm_align_wait(void) {
    while (align_busy()) {
        if (ctrl_stop_requested()) { align_abort(); return; }
        arm_orchestration_step();
        arm_yield_tick();
    }
}
void arm_align_abort(void) { align_abort(); }
bool arm_align_active(void) { return align_busy(); }
const align_status_t *arm_align_status(void) { return align_get_status(); }
const char *arm_align_state_name(uint8_t state) { return align_state_name(state); }

// ── 连续扫描（0x38 / 0x39）─────────────────────────────────────────
// 扫描只发现、只给粗略方位；扫描过程中不启动精确对齐。
bool arm_scan_run(float rotate_lo_deg, float rotate_hi_deg, float step_deg) {
    scan_config_t cfg;
    memset(&cfg, 0, sizeof(cfg));
    cfg.rotate_start_deg = rotate_lo_deg;
    cfg.rotate_end_deg   = rotate_hi_deg;
    cfg.step_deg         = step_deg;
    // 扫描期间的固定构型 = 初始入口姿态（实机示教值，见 config/manip.h）。
    cfg.lower_mm   = ARM_SCAN_ENTRY_LIFT_COUNTS / ARM_LIFT_COUNTS_PER_MM;
    cfg.retract_mm = ARM_SCAN_ENTRY_RETRACT_COUNTS / ARM_EXTEND_COUNTS_PER_MM;
    cfg.select_outer = 1u;   // 调试扫描沿用"环列外端"倾向（0x39 只做发现）
    return scan_begin(&cfg);
}
void arm_scan_wait(void) {
    while (scan_busy()) {
        if (ctrl_stop_requested()) { scan_abort(); return; }
        arm_orchestration_step();
        arm_yield_tick();
    }
}
void arm_scan_stop(void) { scan_abort(); }
const scan_status_t *arm_scan_status(void) {
    static scan_status_t st;       // 只读遥测快照（0x39 上报用）
    scan_get_status(&st);
    return &st;
}

// ── 调试直控 ────────────────────────────────────────────────────────
bool arm_servo_set_deg(uint8_t id, float deg) { return ctrl_servo_set_deg(id, deg); }

// dir: 0=上升 1=降低 2=伸长 3=收回；单位 mm（相对动作，基准取实测位置）。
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

// 位置模式到绝对 mm（0x3C）。只接受绝对位置：相对量会让两种模式各自读一次实测位置
// 当基准，测出来的差异会混入基准抖动，A/B 就不再是单变量。
bool arm_move_mm_pos(uint8_t axis, float mm, uint16_t rpm) {
    if (!isfinite(mm)) return false;
    if (axis == 0) return ctrl_lower_to_mm_pos(mm, rpm);
    if (axis == 1) return ctrl_retract_to_mm_pos(mm, rpm);
    return false;
}

void arm_wait_axes_idle(void) {
    while (ctrl_is_busy()) {
        if (ctrl_stop_requested()) { ctrl_stop(); return; }
        arm_yield_tick();
    }
}

bool arm_set_released(bool released) { return ctrl_set_released(released); }
bool arm_set_soft_limit_bypass(bool on) { return ctrl_set_soft_limit_bypass(on); }
bool arm_soft_limit_bypassed(void)      { return ctrl_soft_limit_bypassed(); }
bool arm_tray_select(uint8_t slot) { return effector_tray_select(slot); }

// ── 只读回读 ────────────────────────────────────────────────────────
int32_t arm_axis_counts(uint8_t axis)  { return ctrl_axis_counts(axis); }
float   arm_axis_mm(uint8_t axis)      { return ctrl_axis_mm(axis); }
bool    arm_axis_present(uint8_t axis) { return ctrl_axis_present(axis); }
bool    arm_axis_busy(uint8_t axis)    { return ctrl_axis_busy(axis); }
bool    arm_axis_failed(uint8_t axis)  { return ctrl_axis_failed(axis); }
float   arm_rotate_command_deg(void)   { return ctrl_rotate_command_deg(); }
bool    arm_rotate_busy(void)          { return ctrl_rotate_busy(); }

// ── 抓取/放置正确性计数（门面转发；判据在 getRaws/presence）─────────────
void arm_grasp_counts(uint16_t *grasp_ok, uint16_t *grasp_all,
                      uint16_t *place_ok, uint16_t *place_all) {
    if (grasp_ok)   *grasp_ok   = arm_presence_grasp_ok();
    if (grasp_all)  *grasp_all  = arm_presence_grasp_all();
    if (place_ok)   *place_ok   = arm_presence_place_ok();
    if (place_all)  *place_all  = arm_presence_place_all();
}

bool arm_grasp_counts_changed(uint16_t *gen) {
    return arm_presence_counts_changed(gen);
}