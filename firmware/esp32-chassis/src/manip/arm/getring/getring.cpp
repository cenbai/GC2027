// ── getring：定位协调的对外入口与状态 ---------------------------------
// 职责：定位流程的生命周期（init/start/next/abort/busy/status）、请求构造、
//       已验证位姿的交付与取走；模块内共享状态（环表/扫弧/预测）的定义处。
// 单位：对外只出现 mm / 度 / px / ms；像素/方位角→位姿只在 align 换算一次。
// 依赖：getring_internal.h、scan.h、align.h、link/arm_cam.h。
// 禁止：不做像素→位姿换算；不做安全判定；不设累计时间/次数放弃判据；状态不跨轮持久化。
#include "manip/arm/getring/getring.h"

#include <Arduino.h>
#include "link/usb_tx.h"
#include <string.h>

#include "chassis_config.h"
#include "link/arm_cam.h"
#include "manip/arm/ctrl/ctrl.h"
#include "manip/arm/getring/getring_internal.h"

getring_status_t s_gr;
getring_request_t s_gr_req;
arm_ring_hint_t  s_gr_hint;      // 本轮候选观测
// 本轮期望平面半径（mm；0 = 不约束）。与 s_gr_hint 平行：hint 只表达观测构型，
// 期望半径是**定位策略**，故留在本模块内，由 getring_start_align() 转交
// align_request_t.accept_radius_mm。必须逐环给：对中本身"无记忆"（只问画面里有没有
// 够大的环），而环2 在画面里比环3 更大 ⇒ 不给期望半径时三次对中会收敛到同一个环。
float            s_gr_hint_accept_r_mm;
// 半径验收不过（ALIGN_R_WRONG_TARGET）后的**按几何先验重新定位**：期望半径是固定
// 几何量，由它反算该环的标称伸缩读数，先把伸缩开环送到那儿再起一次对中——视觉只需
// 在当前视野里做小范围精修。只做一次：之后仍不对就如实上报观测类失败，交由上层
// （不新增重试次数门）。
bool             s_gr_relocate_pending;   // 有待执行的"送到标称半径"移动
bool             s_gr_relocate_tried;     // 本目标是否已经重新定位过一次
bool             s_gr_relocate_moving;    // 移动命令已下发、正在等轴到位
float            s_gr_relocate_d_mm;      // 要送到的伸缩读数（mm）
bool             s_gr_hint_valid;
bool             s_gr_active;
bool             s_gr_aligning;    // 当前是否已把候选交给 align
uint8_t          s_gr_delivered; // 已交付位姿数（诊断/上报用）
arm_ring_pose_result_t s_gr_pending;   // 已算出但尚未被取走的结果
bool             s_gr_pending_valid;
uint32_t         s_gr_t0;

// 环1 预测 → 移动 → 对中（链路最后一环，做完整验收）
float s_gr_pred_psi_deg, s_gr_pred_d_mm, s_gr_pred_z_mm, s_gr_pred_r_mm;   // r = 递推出的环1 期望半径
bool  s_gr_ring1_aligning;
arm_ring_pose_result_t s_gr_ring3_res, s_gr_ring2_res;   // 验收时显式配对（视觉环号可能误读）
// ── 链式交付模式（上层 task/chain 用）──────────────────────────────
// 语义：每定位出一环就交一个结果，交完暂停（GETRING_PAUSED）等上层取走；
//       上层做完该环取放后调 getring_next() 从这里继续下一环。
// 为什么逐环交付：定位结果要立刻用于取放；等三环都定位完再动臂会让定位与动作
// 串成两段，也看不出哪一环定位失败。
// step 用**定位顺序**（环3→环2→环1）而不是视觉环号：环号可能误读，几何链顺序
// 由流程自身决定，更可靠。
bool    s_gr_chain_mode;
uint8_t s_gr_chain_step;      // 0=下一个是环3 1=环2 2=环1 3=链已走完

// 已定位环表（本轮；不跨轮持久化）。表项在结果"通过最终确认"时写入。
getring_ring_t s_gr_rings[GETRING_RING_SLOTS];
uint8_t        s_gr_ring_n;

// 初始化：把所有模块内状态清到"空闲、无待交付结果"的确定初值。
// 只做一次（arm_init 调用）；返回 true 仅作诊断口径（本模块无外部依赖初始化）。
bool getring_init(void) {
    memset(&s_gr, 0, sizeof(s_gr));
    memset(&s_gr_req, 0, sizeof(s_gr_req));
    memset(&s_gr_hint, 0, sizeof(s_gr_hint));
    memset(&s_gr_sweep, 0, sizeof(s_gr_sweep));
    s_gr.state = GETRING_IDLE;
    s_gr_pred_r_mm = 0.0f;
    s_gr_active = false; s_gr_aligning = false;
    s_gr_hint_valid = false; s_gr_hint_accept_r_mm = 0.0f;
    s_gr_relocate_pending = false; s_gr_relocate_tried = false; s_gr_relocate_moving = false;
    s_gr_relocate_d_mm = 0.0f;
    s_gr_delivered = 0; s_gr_pending_valid = false;
    getring_ring_table_clear();
    return true;
}

// 伸缩读数 → 真实平面半径：换算本体在 ring_geom.h（getring/scan/align 共用一处）。
// 本函数只是给 arm 门面的出口，不得在此另抄一份公式（重复换算 = 第二套口径）。
float getring_ring_radius_mm(float retract_mm) { return ring_radius_mm(retract_mm); }
bool getring_make_pick_request(uint8_t ring_no, getring_request_t *out) {
    if (!out || ring_no > 3) return false;
    *out = {};
    out->requested_ring_no = ring_no;
    // 默认发现窗口 = 扫描初始入口姿态（实机示教值，见 config/manip.h）。
    // 上层需要别的窗口时自行填 scan 段。
    out->scan.rotate_start_deg = ARM_SCAN_ENTRY_PSI_DEG;
    // 0x38 参数位默认值：scan 只做入口姿态 + 一次开环粗定位，不扫掠，不消费这两个字段。
    out->scan.rotate_end_deg   = 220.0f;
    out->scan.step_deg         = 10.0f;
    out->scan.lower_mm   = ARM_SCAN_ENTRY_LIFT_COUNTS / ARM_LIFT_COUNTS_PER_MM;
    out->scan.retract_mm = ARM_SCAN_ENTRY_RETRACT_COUNTS / ARM_EXTEND_COUNTS_PER_MM;
    // 链式第一环总是环3 ⇒ 入口扫描就按环3 半径择优选框。
    // （链后续环用扫弧/预测起对中，不走本入口扫描，故这里固定填环3 即可。）
    out->scan.expected_r_mm = (ring_no == 3) ? ARM_RING3_EXPECT_R_MM : 0.0f;
    return true;
}

bool getring_start(const getring_request_t *r) {
    if (s_gr_active || s_gr_pending_valid || scan_busy() || align_busy() || !r) return false;
    if (r->requested_ring_no > 3) return false;
    s_gr_req = *r;
    s_gr_active = true;
    s_gr_aligning = false; s_gr_hint_valid = false;
    s_gr_delivered = 0; s_gr_pending_valid = false;
    memset(&s_gr_hint, 0, sizeof(s_gr_hint));
    memset(&s_gr_sweep, 0, sizeof(s_gr_sweep));
    s_gr_ring1_aligning = false;
    s_gr_R3_obs_mm = 0.0f;   // 新目标：半径锚点失效，等本轮重新定位出环3 再建立
    s_gr_pred_psi_deg = s_gr_pred_d_mm = s_gr_pred_z_mm = 0.0f;
    memset(&s_gr_ring3_res, 0, sizeof(s_gr_ring3_res));
    memset(&s_gr_ring2_res, 0, sizeof(s_gr_ring2_res));
    getring_ring_table_clear();
    s_gr.state = GETRING_SCANNING;
    s_gr.reason = 0;
    s_gr.hints_found = 0;
    s_gr.poses_verified = 0;
    s_gr_chain_mode = (r->chain_mode != 0);
    s_gr_chain_step = 0;
    s_gr_relocate_pending = false; s_gr_relocate_tried = false; s_gr_relocate_moving = false;
    s_gr_relocate_d_mm = 0.0f;
    s_gr_t0 = millis();
    s_gr.elapsed_ms = 0;
    if (s_gr_chain_mode) LOG.println("[GR] 链式模式：逐环交付（环3→环2→环1）");
    getring_scan_step();
    if (s_gr.state == GETRING_FAILED) { s_gr_active = false; return false; }
    return true;
}

// ── 链式模式：一环已交付并取走后，继续找下一环 ────────────────────
// 从**当前臂位姿**接着走（不回入口姿态）：上层取放结束后臂就停在该环的
// 精确位姿上，扫弧/预测直接从这里接 —— 这是轨迹连续性的落点。
//   环3 之后 ⇒ 沿环2 可能出现弧扫掠（sweep 已由环3 结果算好）
//   环2 之后 ⇒ P1 = 2P2 − P3 预测环1，移动到预测位后对中
//   环1 之后 ⇒ false（链走完）
bool getring_next(void) {
    if (s_gr_pending_valid) return false;             // 上一结果还没被取走
    if (s_gr_chain_step >= 3) {
        // 链走完：三环都已交付。这里返回 false 让上层收尾。
        s_gr.state = GETRING_DONE;
        s_gr_active = false;
        return false;
    }
    if (!getring_axes_ready()) { getring_fail(3); return false; }
    if (!getring_axes_idle()) return false;              // 轴在收尾：下拍再试（不是失败）

    s_gr_active = true;
    s_gr_t0 = millis();
    s_gr_aligning = false;
    s_gr_hint_valid = false;
    s_gr.reason = 0;
    // 新目标（下一环）⇒ 重新给一次几何先验机会。
    s_gr_relocate_pending = false; s_gr_relocate_tried = false; s_gr_relocate_moving = false;
    s_gr_relocate_d_mm = 0.0f;

    if (s_gr_chain_step == 1) {
        // 环3 已交付 ⇒ 扫弧找环2。环3 结果与弧参数在交付时已存进 s_gr_sweep。
        ring_arc_t arc[2] = { s_gr_sweep.arc[0], s_gr_sweep.arc[1] };
        arm_ring_pose_result_t r3 = s_gr_ring3_res;
        // ⚠ 扫弧必须在**视觉工作深度**上进行：扫弧站的伸缩/像素增益都是在该深度标定的。
        // 链式流程上一动作（放料后抬离）结束在更浅的位置，不回到工作深度就扫，
        // 框尺度与增益全错，扫到了也对不上。
        // 过渡档：回到工作深度后立即开始扫弧取帧，升降终端位姿不参与接触 ⇒ 短拍停稳即可。
        if (!ctrl_lower_to_mm((float)ARM_LIFT_GROUND_CONTACT_COUNTS /
                                  ARM_LIFT_COUNTS_PER_MM, ARM_SETTLE_TRANSIT)) {
            LOG.println("[GR!] 链式：扫弧前回到工作深度的命令被拒");
            getring_fail(3);
            return false;
        }
        LOG.printf("[GR] 链式：扫弧前回到工作深度 z=%.2fmm\n",
                      (double)((float)ARM_LIFT_GROUND_CONTACT_COUNTS / ARM_LIFT_COUNTS_PER_MM));
        if (!getring_sweep_begin(r3, arc)) {
            // 没有可用弧（环3 在可达边缘、半径推不出环2 的圆）：如实结束链，
            // 不静默跳过 —— 少一环就是少放一个物料，必须让上层知道。
            LOG.println("[GR!] 链式：无可用的环2 搜索弧，链无法继续");
            getring_fail(3);
            return false;
        }
        s_gr.state = GETRING_SWEEPING;
        // 标成"本站还在动"：上面刚下发了回到工作深度的升降命令，
        // getring_sweep_step 会等轴停稳后才取第一帧/下发第一站。
        // 否则会在升降还在下降时就用旧深度画面判环2（框尺度与增益全错）。
        s_gr_sweep.moving = true;
        LOG.println("[GR] 链式：环3 已交付 ⇒ 扫弧找环2");
        return true;
    }

    if (s_gr_chain_step == 2) {
        // 环2 已交付 ⇒ 预测环1 并移动到预测位（movement 由 tick 的 PRED_MOVE 接）。
        // 预测用**保存的环3/环2 结果**，不查环表（视觉环号会误读）。
        getring_predict_ring1_from(s_gr_ring3_res, s_gr_ring2_res);
        LOG.println("[GR] 链式：环2 已交付 ⇒ 预测环1 并移动到预测位");
        // ⚠ 只在**安全高度**上把半径与角度对到预测值，不在工作深度做径向移动：
        // 工作深度上末端贴环面，横着改半径会直接顶在环壁/地面上 ⇒ 瞬时堵转。
        // 顺序：抬到转臂安全高度 → 改半径 → 转臂 → 再下降（下降由 align 预置③
        // "工作深度"完成，它保留当前半径，正好接上这一步摆好的构型）。
        const float safe_z = (float)ARM_LIFT_TURNTABLE_SAFE_PULSES / ARM_LIFT_COUNTS_PER_MM;
        // 过渡档：到预测位后由对中接管（下一步是视觉观测），两轴终端位姿都不参与接触。
        const bool ok_l = ctrl_lower_to_mm(safe_z, ARM_SETTLE_TRANSIT);
        const bool ok_d = ctrl_retract_to_mm(s_gr_pred_d_mm, ARM_SETTLE_TRANSIT);
        const bool ok_p = ctrl_rotate_to_deg(s_gr_pred_psi_deg);
        if (!ok_l || !ok_d || !ok_p) {
            LOG.printf("[GR!] 链式：环1 预测位命令被拒（lift=%d ext=%d rot=%d）\n",
                          (int)ok_l, (int)ok_d, (int)ok_p);
            getring_fail(3);
            return false;
        }
        LOG.printf("[GR] 链式：在安全高度 z=%.1fmm 摆好环1 预测构型（d=%.2f ψ=%.2f），"
                      "随后由对中下降到工作深度\n",
                      (double)safe_z, (double)s_gr_pred_d_mm, (double)s_gr_pred_psi_deg);
        s_gr.state = GETRING_PRED_MOVE;
        return true;
    }

    getring_fail(3);
    return false;
}

void getring_abort(void) {
    scan_abort();
    align_abort();
    if (s_gr_sweep.running) getring_sweep_cam_off();
    s_gr_sweep.running = false;
    s_gr.state = GETRING_FAILED;
    s_gr.reason = 2;
    s_gr_active = false;
    s_gr_aligning = false;
    s_gr_pending_valid = false;
}

bool getring_busy(void) {
    return s_gr_active || scan_busy() || align_busy();
}

bool getring_get_status(getring_status_t *out) {
    getring_update_elapsed();
    if (out) *out = s_gr;
    return true;
}

// ── 单观测直接精对齐（"几何预测 → 精对齐"接入点）──────────────────────
// 与"发现"流程互斥：扫描/对齐在跑时拒绝，避免两条链同时驱动机械臂。
// 受理后结果同样走 s_gr_pending 队列，语义与发现流程一致（已验证位姿）。
bool getring_locate_hint(const arm_ring_hint_t *hint) {
    if (!hint) return false;
    if (s_gr_active || scan_busy() || align_busy()) return false;
    if (s_gr_pending_valid) return false;         // 上一结果还没被取走：不覆盖

    s_gr_hint = *hint;
    s_gr_hint_valid = true;
    s_gr_aligning = false;
    if (!getring_start_align(&s_gr_hint)) return false;

    memset(&s_gr_req, 0, sizeof(s_gr_req));
    s_gr_active = true;
    s_gr_aligning = true;
    s_gr_pending_valid = false;
    s_gr_delivered = 0;
    getring_ring_table_clear();
    s_gr.state = GETRING_ALIGNING;
    s_gr.reason = 0;
    s_gr.hints_found = 1;
    s_gr.poses_verified = 0;
    s_gr_t0 = millis();
    s_gr.elapsed_ms = 0;
    return true;
}

bool getring_locate_busy(void) {
    return s_gr_active && (s_gr.state == GETRING_ALIGNING || s_gr.state == GETRING_SWEEPING);
}

bool getring_result_available(void) {
    return s_gr_pending_valid;
}

uint8_t getring_ring_count(void) { return s_gr_ring_n; }

bool getring_ring_get(uint8_t idx, getring_ring_t *out) {
    if (idx >= s_gr_ring_n) return false;
    if (out) *out = s_gr_rings[idx];
    return true;
}

bool getring_take_result(arm_ring_pose_result_t *out) {
    if (!s_gr_pending_valid) return false;
    if (out) *out = s_gr_pending;
    s_gr_pending_valid = false;
    ++s_gr_delivered;   // 饱和由 uint8_t 自然回绕承担，只作遥测计数
    if (s_gr_chain_mode) {
        // 链式：取走一环不等于整轮结束，暂停等上层做完该环的取放再 getring_next()。
        // 这里**不能**置 s_gr_active=false 后就地 DONE：上层还要回来要下一环。
        s_gr.state = GETRING_PAUSED;
        s_gr_active = false;
        return true;
    }
    // 非链式：一次流程交付一个位姿，取走即结束。
    if (s_gr_active) { s_gr.state = GETRING_DONE; s_gr_active = false; }
    return true;
}

