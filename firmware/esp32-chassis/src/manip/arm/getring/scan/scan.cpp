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
#include "manip/arm/getring/ring_geom.h"   // 半径↔读数换算唯一口径（不在此另抄 R0/S/O）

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
    float    expected_r_mm;   // 选框要用的期望平面半径（<=0 = 不约束，按面积取最大）
    uint8_t  phase;        // 0=等入口姿态到位 1=静置等新帧 2=取一帧计算 3=等本次移动到位
    uint32_t t0, last_tick, t_settle;
} ScanCtx;

static ScanCtx sc;
static arm_scan_status_t sc_pub;
// 丢框日志节流（只读本模块）：签名变化或满 1s 才打一条，避免 30fps 刷屏。
static uint32_t sc_drop_sig;
static uint32_t sc_drop_ms;
static uint32_t sc_drop_all_ms;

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
    sc.expected_r_mm = cfg->expected_r_mm;   // <=0 = 不约束（旧行为）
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

// 框宽高比是否合格（与 align 侧 shape_ok() 同一判据、同一宏，不另立口径）。
// 裁切框最典型的露馅方式就是宽高比超标：贴着画面边被切掉一条，
// 剩下那条边变短 ⇒ 长/短比升高。实测裁切框 242x207=1.169、243x199=1.221 均 >1.15，
// 而完整环 148x148=1.000、240x212=1.132、226x224=1.080 均 <1.15。
static bool scan_shape_ok(uint16_t w, uint16_t h) {
    if (w == 0 || h == 0) return false;
    return (float)(w > h ? w : h) <= (float)(w < h ? w : h) * ARM_VIS_BOX_ASPECT_MAX;
}

// 该框是否可信地完整（未被画面裁切）。
// 为什么不能"凡带 ARM_CAM_IF_EDGE_MASK 就拒绝"：源端的 near-edge 预警是 8px 近边提示，
// 而正确对中的解天然贴边——参考点 cx=129.65 偏左，框宽 254 时左距只剩 2.15px。
// 实测 29 个被选中框里有 8 个"几何贴边"，其中 chain10/r4/r5 的 236x207、r7 的 240x216/243x213
// 全部落在**几何有效轮次**里：一按标志拒绝就会把正常轮次一并杀掉（align 侧 edge_sides() 已按同一理由
// 明确不做"贴边即拒"，此处保持一致）。
// 因此判据是"有没有被切掉一块"的证据，而不是"离边近不近"：
//   ① 形状不合格（宽高比超标）⇒ 一定被切过，拒绝；
//   ② 尺寸小于首选环下限（ARM_VIS_ACQUIRE_MIN_PX）⇒ 碎片残框，拒绝；
//   ③ 同侧两条边同时贴边（左右都贴或上下都贴）⇒ 自相矛盾，无法判向，拒绝。
static bool scan_box_trustworthy(const arm_cam_item_t &it) {
    if (!scan_shape_ok(it.w_px, it.h_px)) return false;
    if (it.w_px < ARM_VIS_ACQUIRE_MIN_PX || it.h_px < ARM_VIS_ACQUIRE_MIN_PX) return false;
    const uint8_t edge = it.flags & ARM_CAM_IF_EDGE_MASK;
    const uint8_t lr = ARM_CAM_IF_EDGE_LEFT | ARM_CAM_IF_EDGE_RIGHT;
    const uint8_t tb = ARM_CAM_IF_EDGE_TOP | ARM_CAM_IF_EDGE_BOTTOM;
    if ((edge & lr) == lr || (edge & tb) == tb) return false;
    return true;
}

// 选框：环类、可信完整；**给了期望半径就按半径接近度择优**，否则按面积取最大。
// ── 为什么需要期望半径（实测，2026-10-21）────────────────────────────
// 链式第1环=环3。scan 入口姿态 d=65.6 时画面里同时有两个 ~150px 的环框：
//   历次成功拾到：149x148 / 151x148 / 152x151（都在画面上半，cv≈96~120）
//   本次故障拾到：148x145 cv=198.5（画面下半）
//   面积 21904 / 22348 / 22952 vs 21895 —— 只差 0.3%，按面积择优等于抛硬币。
// 拾到上半的框 ⇒ Δd 为负 ⇒ d→40 一带 ⇒ 落在环3 半径，正确；
// 拾到下半的框 ⇒ Δd=+24.4 ⇒ d→90.3 ⇒ 落在环2 半径，径向走错方向。
// 半径能分开这两个框（环3 R≈237 vs 环2 R≈186，差 51mm），面积分不开。
// ── 红线 ────────────────────────────────────────────────────────────
// 这是**择优倾向**，不是闸门：没有一个框接近期望半径时，退回按面积取最大并继续。
// **绝不允许**在 scan 里写"带外不选/不选就走/拒绝"——上一轮正是这么把搜索锁成死锁的。
static const arm_cam_item_t *pick_largest_box(const arm_cam_item_t *items, uint8_t n,
                                              float expected_r_mm) {
    const arm_cam_item_t *best = NULL;
    uint32_t best_area = 0;
    const arm_cam_item_t *best_r = NULL;
    float best_r_err = 1e9f;
    const bool want_r = (expected_r_mm > 0.0f) && isfinite(expected_r_mm);
    // 当前伸缩读数：把"框的纵向残差"折算成半径要用它（与 align 侧同一口径）。
    const float d_now_mm = (float)ctrl_axis_counts(ARM_AXIS_EXTEND) / ARM_EXTEND_COUNTS_PER_MM;
    uint8_t dropped = 0;
    for (uint8_t i = 0; i < n; ++i) {
        const arm_cam_item_t &it = items[i];
        if (!(it.flags & ARM_CAM_IF_VALID) || it.w_px == 0 || it.h_px == 0) continue;
        if (it.flags & ARM_CAM_IF_IS_BALL) continue;   // 物料不是环
        if (it.ring_no == 0) continue;                 // 只取已读出环号的环框
        if (!scan_box_trustworthy(it)) {
            // 日志节流：整帧若只有不可信框，调用方会逐帧重试，逐帧打印会刷屏
            // （实测视觉 30fps ⇒ 30 条/秒）。只在"丢弃集合变化"或每 1s 报一次。
            ++dropped;
            const uint32_t sig = ((uint32_t)it.w_px << 24) ^ ((uint32_t)it.h_px << 16) ^
                                 ((uint32_t)it.ring_no << 8) ^ (uint32_t)it.flags;
            const uint32_t now = millis();
            if (sig != sc_drop_sig || now - sc_drop_ms > 1000U) {
                sc_drop_sig = sig; sc_drop_ms = now;
                LOG.printf("[AS] 丢框 %ux%u cu=%.1f cv=%.1f no=%u fl=0x%02X（形状/裁切不可信）\n",
                              (unsigned)it.w_px, (unsigned)it.h_px, (double)it.cu_px,
                              (double)it.cv_px, (unsigned)it.ring_no, (unsigned)it.flags);
            }
            continue;
        }
        const uint32_t area = (uint32_t)it.w_px * it.h_px;
        if (area > best_area) { best_area = area; best = &it; }
        if (want_r) {
            // 与画面中心同构的纵向残差（和 move_box_to_center 用同一个 dv 定义）。
            const float dv = it.cv_px - (float)ARM_VIS_IMAGE_H_PX * 0.5f;
            const float w_sel = (float)(it.w_px > it.h_px ? it.w_px : it.h_px);
            const float r_est = ring_radius_observed_mm(d_now_mm, dv, w_sel);
            if (r_est > 0.0f) {
                const float err = fabsf(r_est - expected_r_mm);
                if (err < best_r_err) { best_r_err = err; best_r = &it; }
            }
        }
    }
    // 「整帧无可信框」也节流：它不是本模块能自行解除的状态（调用方会一直等下一帧），
    // 逐帧打印同样会刷屏。每 1s 一条即可，靠 sc_drop_ms 与逐框日志共用同一节流窗。
    if (best == NULL && dropped > 0) {
        const uint32_t now = millis();
        if (now - sc_drop_all_ms > 1000U) {
            sc_drop_all_ms = now;
            LOG.printf("[AS] 本帧无可信环框（丢弃 %u 个），等下一帧\n", (unsigned)dropped);
        }
    }
    // 择优结果：能算出半径就用半径最接近期望的那个；算不出/没有候选 ⇒ 退回面积最大。
    if (want_r && best_r != NULL) {
        if (best_r != best) {
            LOG.printf("[AS] 半径择优 期望R=%.1f ⇒ 选 %ux%u cv=%.1f（面积最大是 %ux%u cv=%.1f）\n",
                          (double)expected_r_mm,
                          (unsigned)best_r->w_px, (unsigned)best_r->h_px, (double)best_r->cv_px,
                          best ? (unsigned)best->w_px : 0u, best ? (unsigned)best->h_px : 0u,
                          best ? (double)best->cv_px : 0.0);
        }
        return best_r;
    }
    return best;   // 含 want_r 但全部框算不出半径的情形：照旧按面积，不因此失败
}

// 一次开环移动：把给定框中心移到画面中心；只算一次、只动伸缩+转臂。
// **不做半径校验，无条件把框往中心移。** 这一条是实测定的，不是省事：
// scan 的职责是搜索/重定位——把"画面里最大的框"拉到中心，好让下一步看得更清。
// 校验（这个框到底是不是我要的那个环）属于 align，不属于 scan。
// 曾经在这里加过"目标半径落进环2 带就不许动"的闸门，实测把可恢复的搜索锁成死锁：
// GOOD 轮次的 scan 是两步走，第一步本来就朝环2 那个大框移动（r6 d→92.7/R=193.4、
// r7 d→92.3/R=193.8、rB d→90.9/R=195.0，全部 <205 会被拦），臂一停，环3 就永远
// 进不了视野，交给 align 时看到的仍是环2 ⇒ align 侧闸门正确地判失败，两道闸门合起来
// 把"先靠近再重看"这一正常动作锁死。**不要把校验搬回这里。**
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
    move_box_to_center(*box);   // 目标就是环2：只居中，不做校验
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
            const arm_cam_item_t *box = pick_largest_box(items, n, sc.expected_r_mm);
            if (box) {
                move_box_to_center(*box);   // 找环3：只居中，不做校验（校验归 align）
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
