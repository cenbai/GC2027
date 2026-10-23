// ── scan：扫描入口姿态 + 一次开环粗定位 ─────────────────────────────────
// 职责：到入口姿态 → 取一帧 → 选一个框 → 一次开环换算（伸缩 + 转臂）→ 到位结束。
//       不扫掠、不迭代、不改升降，不产出观测、不做视觉/半径判定。
// 单位：内部用 px、度、mm、ms；编码器计数只经 ctrl 接口读写，不进入控制律。
// 依赖：ctrl.h（唯一运动入口）、link/arm_cam.h（观测）、config/manip.h（参数）。
// 禁止：任何安全限制（离线/故障/校准门/行程限幅/包络/超时/次数门）与环号/半径校验
//       进入本文件 —— 它们分别归 ctrl/device 与 align。

#include "manip/arm/getring/scan/scan.h"

#include <Arduino.h>
#include "link/usb_tx.h"
#include <math.h>
#include <string.h>

#include "chassis_config.h"
#include "link/arm_cam.h"
#include "manip/arm/ctrl/ctrl.h"
#include "manip/arm/getring/ring_geom.h"   // 半径↔读数换算唯一口径（不在此另抄 R0/S/O）

// ── 开环增益（入口姿态实机标定，参考框边长 side=148px）─────────────────
// 旋转 +5° → u +37.5px；伸 20mm → v +27.5px（伸缩按收回读数计）。
// 像素增益与目标框尺度成反比 ⇒ 按 side/SCAN_K_SIDE_REF_PX 线性缩放。
#define SCAN_K_SIDE_REF_PX    148.0f
#define SCAN_K_PSI_PX_PER_DEG 7.70f   // px/°（实测：Δψ 9.35° → Δu 74px；5° → 37.5px）
#define SCAN_K_D_PX_PER_MM    1.58f   // px/mm（实测：Δd −57.17mm → Δv 90.5px）

// 入口姿态到位后先静置再取帧：升降/伸缩收尾期间画面仍在动，
// 此时取到的框尺度与框心都不可信（会算出超出伸缩行程的负目标，命令被拒后停在旧位）。
#define SCAN_FRAME_SETTLE_MS 200
// 状态机节流：20ms = 50Hz，与控制拍同量级；每拍只做一次状态推进。
#define SCAN_TICK_MS          20
// 丢框日志节流：框签名变化或满 1s 才打一条（视觉 30fps，逐帧打印会刷屏）。
#define SCAN_LOG_THROTTLE_MS 1000U

typedef struct {
    uint8_t  state;         // scan_state_t
    uint8_t  reason;        // scan_reason_t
    float    psi;           // 最近一次转臂命令角（度）
    float    expected_r_mm; // 选框期望平面半径（mm；<=0 = 不约束，按面积取最大）
    uint8_t  phase;         // 0=等入口姿态到位 1=静置等新帧 2=取一帧计算 3=等本次移动到位
    uint32_t t0, last_tick, t_settle;
} ScanCtx;

static ScanCtx sc;
static scan_status_t sc_pub;
static uint32_t sc_drop_sig;
static uint32_t sc_drop_ms;
static uint32_t sc_drop_all_ms;
static uint32_t sc_unnum_ms;   // 无环号退回日志节流（与 scan 丢框日志同窗）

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

static void finish(scan_reason_t reason, uint32_t now) {
    sc.reason = reason;
    sc.state = (reason == SCAN_R_OK) ? SCAN_DONE : SCAN_FAIL;
    arm_cam_set_capture_mode(ARM_CAP_STANDBY);
    publish(now);
    LOG.printf("[AS] %s reason=%u psi=%.1f z=%ld d=%ld t=%lums\n",
                  reason == SCAN_R_OK ? "DONE" : "STOP", reason, (double)sc.psi,
                  (long)ctrl_axis_counts(ARM_AXIS_LIFT),
                  (long)ctrl_axis_counts(ARM_AXIS_EXTEND),
                  (unsigned long)sc_pub.elapsed_ms);
}

bool scan_init(void) {
    memset(&sc, 0, sizeof(sc));
    memset(&sc_pub, 0, sizeof(sc_pub));
    sc.state = SCAN_IDLE;
    return true;
}

bool scan_begin(const scan_config_t *cfg) {
    if (scan_busy()) return false;
    if (!cfg || ctrl_is_busy() || ctrl_rotate_busy()) return false;

    const float psi_deg = cfg->rotate_start_deg;
    arm_pose_t pose;
    pose.lower_mm = cfg->lower_mm;
    pose.retract_mm = cfg->retract_mm;
    pose.rotate_cmd_deg = psi_deg;

    memset(&sc, 0, sizeof(sc));
    sc.psi = psi_deg;
    sc.expected_r_mm = cfg->expected_r_mm;   // <=0 = 不约束
    sc.t0 = sc.last_tick = millis();
    if (!ctrl_pose_start(&pose)) {
        ctrl_stop();
        sc.state = SCAN_FAIL;
        sc.reason = SCAN_R_MOVE_FAIL;
        publish(millis());
        return false;
    }
    sc.state = SCAN_POSITION;
    sc.reason = 0;
    publish(sc.t0);
    LOG.printf("[AS] 入口姿态 → ψ=%.1f z=%.1f d=%.1f\n",
                  (double)psi_deg, (double)cfg->lower_mm, (double)cfg->retract_mm);
    return true;
}

void scan_abort(void) {
    if (!scan_busy()) return;
    ctrl_stop();
    sc.reason = SCAN_R_ABORTED;
    sc.state = SCAN_FAIL;
    publish(millis());
}

bool scan_busy(void) {
    return sc.state == SCAN_POSITION;
}

bool scan_get_status(scan_status_t *out) {
    if (out) *out = sc_pub;
    return true;
}

bool scan_pop_hint(arm_ring_hint_t *out) { (void)out; return false; }

// 框宽高比是否合格（与 align 侧 shape_ok() 同一判据、同一宏，不另立口径）。
// 裁切框最典型的露馅方式就是宽高比超标：贴着画面边被切掉一条边，剩下那条边变短
// ⇒ 长短比升高；完整环接近 1.0。
static bool scan_shape_ok(uint16_t w, uint16_t h) {
    if (w == 0 || h == 0) return false;
    return (float)(w > h ? w : h) <= (float)(w < h ? w : h) * ARM_VIS_BOX_ASPECT_MAX;
}

// 该框是否可信地完整（未被画面裁切）。判据是"有没有被切掉一块"的证据，
// 而不是"离边近不近"：正确对中的解天然贴边（参考点 cx=129.65 偏左，框宽 254 时
// 左距只剩 2.15px），按"贴边即拒"会杀掉正常轮次（align 侧 edge_sides() 同理不按贴边拒）。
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

// 选框：环类、可信完整；**带环号的候选优先（优先是倾向，不是闸门）**：
// 先只在"已读出环号"的候选里按现有逻辑择优；整帧一个带环号的候选都没有时，
// 才退回"无环号"候选按同一套逻辑（半径接近度/面积）择优。
// 为什么允许无环号：相机端可关闭第二级环号分类以换帧率；此时所有框 ring_no 恒为 0，
//   若仍把环号当闸门，选框永远为空，而 scan 的取帧段没有失败门会无限等。
// 为什么安全：可信性判据（scan_box_trustworthy 的形状/裁切/最小尺寸）一个字没放宽，
//   环号只是"有没有读数"的元信息；有带环号候选时，选择结果与只认环号时完全一致。
// 为什么按半径：scan 入口姿态下画面里常同时有两个 ~150px 的环框，面积只差 0.3%
// （按面积择优等于抛硬币）；环3 与环2 的半径差约 50mm，能可靠分开。
// 红线：这是**择优倾向**，不是闸门——没有一个框接近期望半径时退回按面积取最大并继续；
//       scan 里写"带外不选/不选就走/拒绝"会让搜索失去恢复路径。
static const arm_cam_item_t *pick_largest_box(const arm_cam_item_t *items, uint8_t n,
                                              float expected_r_mm) {
    const bool want_r = (expected_r_mm > 0.0f) && isfinite(expected_r_mm);
    // 当前伸缩读数：把"框的纵向残差"折算成半径要用它（与 align 侧同一口径）。
    const float d_now_mm = (float)ctrl_axis_counts(ARM_AXIS_EXTEND) / ARM_EXTEND_COUNTS_PER_MM;
    uint8_t dropped = 0;   // 有环号但形状/裁切不可信的框（沿用原有逐框日志）

    // ── 第一优先：带环号的候选（这段与"只认环号"时逐字一致）──
    const arm_cam_item_t *best = NULL;
    uint32_t best_area = 0;
    const arm_cam_item_t *best_r = NULL;
    float best_r_err = 1e9f;
    bool have_numbered = false;
    for (uint8_t i = 0; i < n; ++i) {
        const arm_cam_item_t &it = items[i];
        if (!(it.flags & ARM_CAM_IF_VALID) || it.w_px == 0 || it.h_px == 0) continue;
        if (it.flags & ARM_CAM_IF_IS_BALL) continue;   // 物料不是环
        if (it.ring_no == 0) continue;                 // 无环号 ⇒ 留到退路里再考虑
        if (!scan_box_trustworthy(it)) {
            // 日志节流：整帧若只有不可信框，调用方会逐帧重试，逐帧打印会刷屏。
            ++dropped;
            const uint32_t sig = ((uint32_t)it.w_px << 24) ^ ((uint32_t)it.h_px << 16) ^
                                 ((uint32_t)it.ring_no << 8) ^ (uint32_t)it.flags;
            const uint32_t now = millis();
            if (sig != sc_drop_sig || now - sc_drop_ms > SCAN_LOG_THROTTLE_MS) {
                sc_drop_sig = sig; sc_drop_ms = now;
                LOG.printf("[AS] 丢框 %ux%u cu=%.1f cv=%.1f no=%u fl=0x%02X（形状/裁切不可信）\n",
                              (unsigned)it.w_px, (unsigned)it.h_px, (double)it.cu_px,
                              (double)it.cv_px, (unsigned)it.ring_no, (unsigned)it.flags);
            }
            continue;
        }
        have_numbered = true;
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

    // ── 退路：整帧没有带环号的候选 ⇒ 在无环号候选里按同一套逻辑择优 ──
#if SCAN_ACCEPT_UNNUMBERED
    if (!have_numbered) {
        uint8_t unnum = 0;
        for (uint8_t i = 0; i < n; ++i) {
            const arm_cam_item_t &it = items[i];
            if (!(it.flags & ARM_CAM_IF_VALID) || it.w_px == 0 || it.h_px == 0) continue;
            if (it.flags & ARM_CAM_IF_IS_BALL) continue;   // 物料不是环
            if (it.ring_no != 0) continue;
            if (!scan_box_trustworthy(it)) continue;   // 判据与有环号候选完全相同，不放宽
            ++unnum;
            const uint32_t area = (uint32_t)it.w_px * it.h_px;
            if (area > best_area) { best_area = area; best = &it; }
            if (want_r) {
                const float dv = it.cv_px - (float)ARM_VIS_IMAGE_H_PX * 0.5f;
                const float w_sel = (float)(it.w_px > it.h_px ? it.w_px : it.h_px);
                const float r_est = ring_radius_observed_mm(d_now_mm, dv, w_sel);
                if (r_est > 0.0f) {
                    const float err = fabsf(r_est - expected_r_mm);
                    if (err < best_r_err) { best_r_err = err; best_r = &it; }
                }
            }
        }
        // 退回无环号候选时限流打一行：现场据此判断是"相机没做环号分类"还是"真的没环"。
        if (unnum > 0) {
            const uint32_t now = millis();
            if (now - sc_unnum_ms > SCAN_LOG_THROTTLE_MS) {
                sc_unnum_ms = now;
                LOG.printf("[AS] 本帧无可读环号的环框（相机侧可能关掉了环号分类），按%s择优（候选 %u 个）\n",
                              (want_r && best_r != NULL) ? "半径" : "面积", (unsigned)unnum);
            }
        }
    }
#else
    (void)have_numbered;   // 关闭退路：只认带环号的候选（旧行为）
#endif
    // 「整帧无可信框」同样节流：它不是本模块能自行解除的状态（调用方等下一帧），
    // 逐帧打印会刷屏，每 1s 一条即可（与逐框日志共用同一节流窗）。
    if (best == NULL && dropped > 0) {
        const uint32_t now = millis();
        if (now - sc_drop_all_ms > SCAN_LOG_THROTTLE_MS) {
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

// 一次开环移动：把给定框中心移到画面中心；只算一次、只动伸缩 + 转臂。
// **不做半径校验，无条件把框往中心移**：scan 的职责是把"画面里最大的框"拉到中心，
// 好让下一步看得更清；"这个框是不是我要的那个环"由 align 判。在这里加否决会让
// 臂一停、目标环永远进不了视野，可恢复的搜索被锁死。
// 目标先夹到机构行程内：一次开环也必须是可执行命令（宁可少走，不能命令被拒后停在旧位）。
static void move_box_to_center(const arm_cam_item_t &box) {

    const float side = (float)(box.w_px > box.h_px ? box.w_px : box.h_px);
    const float k_psi = SCAN_K_PSI_PX_PER_DEG * side / SCAN_K_SIDE_REF_PX;   // px/°
    const float k_d = SCAN_K_D_PX_PER_MM * side / SCAN_K_SIDE_REF_PX;        // px/mm
    const float du = box.cu_px - (float)ARM_VIS_IMAGE_W_PX * 0.5f;
    const float dv = box.cv_px - (float)ARM_VIS_IMAGE_H_PX * 0.5f;
    const float dpsi = -du / k_psi;   // u>0 ⇒ 减角
    const float dd_mm = dv / k_d;     // v>0 ⇒ 加大收回读数

    arm_state_t st;
    if (!ctrl_get_arm_state(&st)) return;
    float tgt_psi = ctrl_rotate_command_deg() + dpsi;
    float tgt_d_mm = st.measured_pose.retract_mm + dd_mm;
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
    // 过渡档：下一步是视觉观测/结束，伸缩终端位姿不参与接触 ⇒ 短拍停稳即可。
    ctrl_retract_to_mm(tgt_d_mm, ARM_SETTLE_TRANSIT);
    ctrl_rotate_to_deg(tgt_psi);
    sc.psi = tgt_psi;
}

// 对外的"一次开环居中"：行为与扫描里的粗定位完全相同（同一组实测增益），
// 差别只在于入参由调用方给定、且不改扫描状态机。
void scan_center_box(const arm_cam_item_t *box) {
    if (!box) return;
    move_box_to_center(*box);
}

void scan_tick(void) {
    if (!scan_busy()) return;
    const uint32_t now = millis();
    if (now - sc.last_tick < SCAN_TICK_MS) return;
    sc.last_tick = now;

    const bool axes_busy = ctrl_axis_busy(ARM_AXIS_LIFT) ||
                           ctrl_axis_busy(ARM_AXIS_EXTEND) || ctrl_rotate_busy();
    if (sc.phase == 0) {
        if (axes_busy) { publish(now); return; }
        // 入口姿态到位 → 开相机、清队列，先静置一段让收尾期间的旧帧走完再取帧。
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
                move_box_to_center(*box);
                sc.phase = 3;
            }
        }
        publish(now);
        return;
    }
    // phase 3：本次移动到位即结束
    if (axes_busy) { publish(now); return; }
    finish(SCAN_R_OK, now);
}
