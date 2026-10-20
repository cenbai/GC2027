// ── scan：入口姿态 + 一次开环移动（把画面中最大的框移到画面中心）────────
// 流程：到入口姿态 → 取一帧 → 选最大框 → 一次开环计算（伸缩+转动）→ 到位结束。
// 不扫掠、不迭代、不改升降。

#include "manip/arm/getring/scan/scan.h"

#include <Arduino.h>
#include "link/usb_tx.h"
#include <math.h>
#include <string.h>

#include "chassis_config.h"
#include "link/arm_cam.h"
#include "manip/arm/ctrl/ctrl.h"

// ── 开环增益（2026-10-17 入口姿态实机标定，side=148px 下）─────────────
// 旋转 +5° → u +37.5px；伸 20mm → v +27.5px（伸缩按收回读数计）。
// 像素增益与目标框尺度成反比 ⇒ 按 side/SCAN_K_SIDE_REF 线性缩放。
#define SCAN_K_SIDE_REF 148.0f
#define SCAN_K_PSI      7.70f    // px/°（实测均值：Δψ 9.35° → Δu 74px / 5° → 37.5px）
#define SCAN_K_D        1.58f    // px/mm（实测：Δd −57.17mm → Δv 90.5px）

// 入口姿态到位后先静置一小段再取帧：避免用到升降/伸缩收尾期间的旧帧
// （实测旧帧会让"最大框"偏小、Δd 算出超出伸缩行程的负目标 → 命令被拒 → 对中卡死）。
#define SCAN_FRAME_SETTLE_MS 200
typedef struct {
    uint8_t  state;
    uint8_t  reason;
    float    psi;          // 入口/目标转臂命令角
    uint8_t  phase;        // 0=等入口姿态到位 1=静置等新帧 2=取一帧计算 3=等本次移动到位
    uint32_t t0, last_tick, t_settle;
} ScanCtx;

static ScanCtx sc;
static arm_scan_status_t sc_pub;

static void publish(uint32_t now) {
    sc_pub.state = sc.state;
    sc_pub.reason = sc.reason;
    sc_pub.psi_cmd = sc.psi;
    sc_pub.psi_lo = sc.psi;
    sc_pub.psi_hi = sc.psi;
    sc_pub.step_deg = 0.0f;
    sc_pub.steps = 0;
    sc_pub.rings_seen = 0;
    sc_pub.hints_pending = 0;
    sc_pub.z_counts = ctrl_axis_counts(ARM_AXIS_LIFT);
    sc_pub.d_counts = ctrl_axis_counts(ARM_AXIS_EXTEND);
    sc_pub.elapsed_ms = now - sc.t0;
}

static void finish(arm_scan_reason_t reason, uint32_t now) {
    sc.reason = reason;
    sc.state = (reason == ARM_SCAN_R_OK) ? SCAN_DONE : SCAN_FAIL;
    arm_cam_set_capture_mode(ARM_CAP_STANDBY);
    publish(now);
    LOG.printf("[AS] %s reason=%u psi=%.1f z=%ld d=%ld t=%lums\n",
                  reason == ARM_SCAN_R_OK ? "DONE" : "STOP", reason, (double)sc.psi,
                  (long)ctrl_axis_counts(ARM_AXIS_LIFT),
                  (long)ctrl_axis_counts(ARM_AXIS_EXTEND),
                  (unsigned long)sc_pub.elapsed_ms);
}

bool arm_scan_init(void) {
    memset(&sc, 0, sizeof(sc));
    memset(&sc_pub, 0, sizeof(sc_pub));
    sc.state = SCAN_IDLE;
    return true;
}

bool arm_scan_start(const scan_config_t *cfg) {
    if (arm_scan_busy()) return false;
    if (!cfg || ctrl_is_busy() || ctrl_rotate_busy()) return false;

    const float psi = cfg->rotate_start_deg;
    arm_pose_t pose;
    pose.lower_mm = cfg->lower_mm;
    pose.retract_mm = cfg->retract_mm;
    pose.rotate_cmd_deg = psi;

    memset(&sc, 0, sizeof(sc));
    sc.psi = psi;
    sc.t0 = sc.last_tick = millis();
    if (!ctrl_pose_start(&pose)) {
        ctrl_stop();
        sc.state = SCAN_FAIL;
        sc.reason = ARM_SCAN_R_MOVE_FAIL;
        publish(millis());
        return false;
    }
    sc.state = SCAN_POSITION;
    sc.reason = 0;
    publish(sc.t0);
    LOG.printf("[AS] 入口姿态 → ψ=%.1f z=%.1f d=%.1f\n",
                  (double)psi, (double)cfg->lower_mm, (double)cfg->retract_mm);
    return true;
}

void arm_scan_abort(void) {
    if (!arm_scan_busy()) return;
    ctrl_stop();
    sc.reason = ARM_SCAN_R_ABORTED;
    sc.state = SCAN_FAIL;
    publish(millis());
}

bool arm_scan_busy(void) {
    return sc.state == SCAN_POSITION;
}

bool arm_scan_get_status(arm_scan_status_t *out) {
    if (out) *out = sc_pub;
    return true;
}

bool arm_scan_hint_available(void) { return false; }
bool arm_scan_pop_hint(arm_ring_hint_t *out) { (void)out; return false; }

// 选"画面中最大的框"：环类、未贴边/未裁切，按面积取最大。
static const arm_cam_item_t *pick_largest_box(const arm_cam_item_t *items, uint8_t n) {
    const arm_cam_item_t *best = NULL;
    uint32_t best_area = 0;
    for (uint8_t i = 0; i < n; ++i) {
        const arm_cam_item_t &it = items[i];
        if (!(it.flags & ARM_CAM_IF_VALID) || it.w_px == 0 || it.h_px == 0) continue;
        if (it.flags & ARM_CAM_IF_IS_BALL) continue;   // 物料不是环
        if (it.ring_no == 0) continue;                 // 只取已读出环号的环框
        const uint32_t area = (uint32_t)it.w_px * it.h_px;
        if (area > best_area) { best_area = area; best = &it; }
    }
    return best;
}

// 一次开环移动：把给定框中心移到画面中心；只算一次、只动伸缩+转臂。
static void move_box_to_center(const arm_cam_item_t &box) {

    const float side = (float)(box.w_px > box.h_px ? box.w_px : box.h_px);
    const float k_psi = SCAN_K_PSI * side / SCAN_K_SIDE_REF;   // px/°
    const float k_d = SCAN_K_D * side / SCAN_K_SIDE_REF;       // px/mm
    const float du = box.cu_px - (float)ARM_VIS_IMAGE_W_PX * 0.5f;
    const float dv = box.cv_px - (float)ARM_VIS_IMAGE_H_PX * 0.5f;
    const float dpsi = -du / k_psi;   // u>0 ⇒ 减角
    const float dd_mm = dv / k_d;     // v>0 ⇒ 加大收回读数

    arm_state_t st;
    if (!ctrl_get_arm_state(&st)) return;
    float tgt_psi = ctrl_rotate_command_deg() + dpsi;
    float tgt_d_mm = st.measured_pose.retract_mm + dd_mm;
    // 目标限幅到机构行程内：一次开环也必须是可执行命令（宁可少走，不能命令被拒后停在旧位）。
    const float psi_lo = 0.0f, psi_hi = ARM_ROT_SOFT_MAX_DEG;
    const float d_lo = (float)ARM_EXTEND_MIN_PULSES / ARM_EXTEND_COUNTS_PER_MM;
    const float d_hi = (float)ARM_EXTEND_MAX_PULSES / ARM_EXTEND_COUNTS_PER_MM;
    if (tgt_psi < psi_lo) tgt_psi = psi_lo;
    if (tgt_psi > psi_hi) tgt_psi = psi_hi;
    if (tgt_d_mm < d_lo) tgt_d_mm = d_lo;
    if (tgt_d_mm > d_hi) tgt_d_mm = d_hi;

    LOG.printf("[AS] 粗定位 框%ux%u cu=%.1f cv=%.1f → Δψ=%.2f° Δd=%.2fmm (ψ→%.1f d→%.1f)\n",
                  (unsigned)box.w_px, (unsigned)box.h_px, (double)box.cu_px,
                  (double)box.cv_px, (double)dpsi, (double)dd_mm,
                  (double)tgt_psi, (double)tgt_d_mm);
    ctrl_retract_to_mm(tgt_d_mm);
    ctrl_rotate_to_deg(tgt_psi);
    sc.psi = tgt_psi;
}

// 对外的"一次开环居中"：行为与扫描里的粗定位完全相同（同一组实测增益），
// 差别只在于入参由调用方给定、且不改扫描状态机。
void arm_scan_center_box(const arm_cam_item_t *box) {
    if (!box) return;
    move_box_to_center(*box);
}

void arm_scan_tick(void) {
    if (!arm_scan_busy()) return;
    const uint32_t now = millis();
    if (now - sc.last_tick < 20) return;
    sc.last_tick = now;

    const bool axes_busy = ctrl_axis_busy(ARM_AXIS_LIFT) ||
                           ctrl_axis_busy(ARM_AXIS_EXTEND) || ctrl_rotate_busy();
    if (sc.phase == 0) {
        if (axes_busy) { publish(now); return; }
        // 入口姿态到位 → 开相机、清队列，先静置一小段让收尾期间的旧帧走完
        arm_cam_set_capture_mode(ARM_CAP_PERIODIC);
        arm_cam_clear_queue();
        sc.t_settle = now;
        sc.phase = 1;
        publish(now);
        return;
    }
    if (sc.phase == 1) {
        if (now - sc.t_settle < SCAN_FRAME_SETTLE_MS) { publish(now); return; }
        sc.phase = 2;
        publish(now);
        return;
    }
    if (sc.phase == 2) {
        arm_cam_item_t items[ARM_CAM_MAX_ITEMS];
        uint8_t n = 0;
        uint32_t age = 0, fid = 0;
        if (arm_cam_pop(items, &n, &age, &fid)) {
            // 等到一帧里有有效框才做这一次计算；算完/发完即进入下阶段，
            // 不因命令被拒而重算重发（只算一次）。
            const arm_cam_item_t *box = pick_largest_box(items, n);
            if (box) {
                move_box_to_center(*box);
                sc.phase = 3;
            }
        }
        publish(now);
        return;
    }
    // phase 3：本次移动到位即结束
    if (axes_busy) { publish(now); return; }
    finish(ARM_SCAN_R_OK, now);
}
