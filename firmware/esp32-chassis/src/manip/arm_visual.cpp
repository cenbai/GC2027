// ── 视觉伺服对中：三器件实时联动（抓取前置动作）─────────────────────
// 设计全文 docs/机械臂视觉伺服对中设计.md；对外声明见 manip/arm.h ④。
//
// 为什么是三条独立比例律而不是一个矩阵：
//   B01 实机实测（2026-10-09，ψ=180°、z=5.1mm、d=0）给出
//     ∂cu/∂ψ = +4.66 px/°      （转臂 ⇒ 画面水平移动；因为相机离转轴 ρ≈200mm）
//     ∂cv/∂d = −0.65 px/mm     （收回 ⇒ 画面内容上移）
//     ∂w/∂z  = +0.467 %/mm     （下降 ⇒ 目标变大）
//   三个交叉项都≈0 ⇒ 三轴近乎解耦 ⇒ 不需要求逆，也不需要迭代辨识。
//
// 误差定义（像素，目标 − 画面中心）：
//   u_err = cu − CX    水平：靠转臂 ψ 消除 ⇒ Δψ = −u_err / K_PSI
//   v_err = cv − CY    垂直：靠伸缩 d 消除 ⇒ Δd(收回) = +v_err / K_D
//   w_err = W目标 − w  测距：靠升降 z 消除 ⇒ Δz(下降) = w_err / (w·K_Z_PCT/100)
//
// 排他（画面内无其他圆环）：**只能用 z**。转臂只改视野指向、不改地面覆盖
// （实测它把目标整体平移，不会把别的环挤出画面）；下降才是收缩地面足迹的手段。
// 这也是为什么 z 同时是唯一的"尺度轴"和唯一的"排他轴"。

#include <Arduino.h>
#include <math.h>
#include <string.h>

#include "config/manip.h"
#include "link/arm_cam.h"
#include "manip/arm.h"

typedef struct {
    uint8_t  state;
    uint8_t  reason;
    uint8_t  preset_step;
    uint8_t  iters;
    uint8_t  hold;
    uint8_t  n_rings;
    uint8_t  ring_no;
    float    psi_deg;        // 软件积分的"理想角"（不代表已下发）
    float    psi_cmd_deg;    // 最近一次**真正下发**给舵机的角
    uint32_t psi_cmd_ms;     // 最近一次下发时刻
    uint16_t psi_cmds;       // 下发次数（诊断：与 tick 数比能看出量化效果）
    int16_t  u_err;
    int16_t  v_err;
    uint16_t w_px;
    uint16_t h_px;
    uint32_t t0;          // 本次运行起点
    uint32_t t_state;     // 进入当前状态的时刻
    uint32_t last_tick;
    uint32_t cmd_ms;      // 最近一次下发动作的时刻
    bool     saw_frame;   // 是否至少收到过一帧（区分 NO_FRAME / NO_RING）
} arm_vis_ctx_t;

static arm_vis_ctx_t s;
static arm_vis_status_t s_pub;

// ── 小工具 ────────────────────────────────────────────────────────
static float clampf(float v, float lo, float hi) {
    return v < lo ? lo : (v > hi ? hi : v);
}

static void psi_log_dump(const char *tag);   // 定义在下方（收尾打 1 行）

static void vis_fail(uint8_t reason) {
    s.state = ARM_VIS_FAIL;
    s.reason = reason;
    psi_log_dump("FAIL");
    arm_servo_release(ARM_AXIS_EXTEND);          // 连续速度模式必须显式退出
    arm_servo_release(ARM_AXIS_LIFT);
    // 出窗口就关**数据上行**（用户 2026-10-09 定案：ESP32 主动操控数据开关）。
    // ⚠ 模式 0 只停上行，相机侧照常取帧/检测/上屏 —— 所以这里切回去不会再黑屏
    //   （旧语义是"连帧都不取"，屏上停帧，看起来像 app 没启动）。
    arm_cam_set_capture_mode(ARM_CAP_STANDBY);
    Serial.printf("[AV] ψ 下发 %u 次\n", (unsigned)s.psi_cmds);
    Serial.printf("[AV!] 对中失败 reason=%u（iter=%u u=%d v=%d w=%u 环=%u t=%lums）\n",
                  (unsigned)reason, (unsigned)s.iters, (int)s.u_err, (int)s.v_err,
                  (unsigned)s.w_px, (unsigned)s.n_rings,
                  (unsigned long)(millis() - s.t0));
}

// ── ψ 精修序列记录（**有界**：只在收尾打 1 行，绝不逐帧打印）────────────
// 目的：分清"每次下发前的 u 是多少"，才能判断 10 条命令是**过冲**还是在
// **追一个本身在抖的信号**。逐帧 printf 会把 ESP32 打复位（见技术债 §12.12），
// 所以只记不印、收尾一次性输出。
#define ARM_VIS_PSI_LOG_N 16
static int16_t s_log_u[ARM_VIS_PSI_LOG_N];
static int16_t s_log_w[ARM_VIS_PSI_LOG_N];
static int16_t s_log_psi[ARM_VIS_PSI_LOG_N];   // 0.1° 为单位
static uint8_t s_log_n = 0;

static void psi_log_add(int u_px, int w_px, float psi_deg) {
    if (s_log_n >= ARM_VIS_PSI_LOG_N) return;
    s_log_u[s_log_n] = (int16_t)u_px;
    s_log_w[s_log_n] = (int16_t)w_px;
    s_log_psi[s_log_n] = (int16_t)lroundf(psi_deg * 10.0f);
    s_log_n++;
}

static void psi_log_dump(const char *tag) {
    if (s_log_n == 0) return;
    Serial.printf("[AV] ψ精修序列 %s n=%u\n", tag, (unsigned)s_log_n);
    Serial.print("[AV]   u :");
    for (uint8_t i = 0; i < s_log_n; i++) Serial.printf(" %d", (int)s_log_u[i]);
    Serial.print("\n[AV]   w :");
    for (uint8_t i = 0; i < s_log_n; i++) Serial.printf(" %u", (unsigned)s_log_w[i]);
    Serial.print("\n[AV]   ψ :");
    for (uint8_t i = 0; i < s_log_n; i++) Serial.printf(" %.1f", (double)s_log_psi[i] / 10.0);
    Serial.print("\n");
}

static void vis_done(void) {
    s.state = ARM_VIS_DONE;
    s.reason = ARM_VIS_R_OK;
    psi_log_dump("DONE");
    // 诊断：ψ 下发次数。量化前是"几乎每拍一次"（50Hz 微增量 ⇒ 舵机嗡+臂晃），
    // 量化后应降到几十次量级。
    Serial.printf("[AV] ψ 下发 %u 次（%.1f°→%.1f°）\n", (unsigned)s.psi_cmds,
                  (double)ARM_VIS_PSI_OUT_DEG, (double)s.psi_deg);
    arm_servo_release(ARM_AXIS_EXTEND);          // 到位即退出速度模式（速度 0 保持）
    arm_servo_release(ARM_AXIS_LIFT);
    arm_cam_set_capture_mode(ARM_CAP_STANDBY);   // 关数据上行（理由见 vis_fail）
    Serial.printf("[AV] 对中完成：u=%d v=%d w=%u 环=%u ring_no=%u iter=%u t=%lums\n",
                  (int)s.u_err, (int)s.v_err, (unsigned)s.w_px, (unsigned)s.n_rings,
                  (unsigned)s.ring_no, (unsigned)s.iters,
                  (unsigned long)(millis() - s.t0));
}

static bool motion_idle(void) {
    return !arm_axis_busy(ARM_AXIS_LIFT) && !arm_axis_busy(ARM_AXIS_EXTEND);
}

// 动作节拍闸：机构停稳 + 最短静默，才允许算下一步（防"命令叠命令"）
static bool ready_to_step(uint32_t now) {
    return motion_idle() && (now - s.cmd_ms) >= ARM_VIS_CMD_HOLD_MS;
}

// ── 取最近一帧，挑目标并算误差 ─────────────────────────────────────
// 【两级判据】① 已经锁定目标 → 按"离上一拍目标最近"跟踪（最近邻，门 ARM_VIS_TRACK_GATE_PX）；
//            ② 首次/跟丢 → 在有效环里取外接框面积最大者（最近代理；B08 尚未证单调）。
//
// ⚠ 为什么必须有 ①：原先每拍都按面积重挑，而 SELECT 段**没有任何东西把选择固定下来**
//   ⇒ 臂下降时远处的环长大、画面边缘被截断的环也参与竞争，目标每拍都可能换人。
//   实测（2026-10-09）目标在 w=120 与 w=17/47/66 之间乱跳、u 在 ±150px 之间甩，
//   一次对中的 ψ 下发次数从 1 条涨到 16 条、通过率从 5/5 掉到 2/5。
//   相机侧环号可能未分类（RING_NO_CLS），所以用空间最近邻而不是 ID。
static bool s_have_tgt = false;
static int16_t s_tgt_cu = 0, s_tgt_cv = 0;

static bool read_target(void) {
    arm_cam_item_t items[ARM_CAM_MAX_ITEMS];
    uint8_t n = 0;
    uint32_t age = 0;
    if (!arm_cam_latest(items, &n, &age)) return false;
    s.saw_frame = true;
    if (age > ARM_CAM_FRAME_TTL_MS) return false;

    uint8_t n_ring = 0;
    for (uint8_t i = 0; i < n; ++i) {
        const arm_cam_item_t *it = &items[i];
        if (!(it->flags & ARM_CAM_IF_VALID)) continue;
        if (it->flags & ARM_CAM_IF_IS_BALL) continue;
        if (it->score_pct < ARM_VIS_MIN_SCORE) continue;
        ++n_ring;
    }
    s.n_rings = n_ring;

    int best = -1;
    // ① 跟踪：离上一拍目标最近，且在门内
    if (s_have_tgt) {
        const int32_t gate2 = (int32_t)(ARM_VIS_TRACK_GATE_PX * ARM_VIS_TRACK_GATE_PX);
        int32_t bestd = gate2;
        for (uint8_t i = 0; i < n; ++i) {
            const arm_cam_item_t *it = &items[i];
            if (!(it->flags & ARM_CAM_IF_VALID)) continue;
            if (it->flags & ARM_CAM_IF_IS_BALL) continue;
            if (it->score_pct < ARM_VIS_MIN_SCORE) continue;
            const int32_t dx = (int32_t)it->cu_px - (int32_t)s_tgt_cu;
            const int32_t dy = (int32_t)it->cv_px - (int32_t)s_tgt_cv;
            const int32_t d2 = dx * dx + dy * dy;
            if (d2 < bestd) { bestd = d2; best = (int)i; }
        }
    }
    // ② 首帧/跟丢：按最大面积重挑。此处**排除贴边被截断的框**——截断框的中心
    //    有系统偏差，拿它当目标会让闭环去追一个假误差。
    if (best < 0) {
        uint32_t best_area = 0;
        for (uint8_t i = 0; i < n; ++i) {
            const arm_cam_item_t *it = &items[i];
            if (!(it->flags & ARM_CAM_IF_VALID)) continue;
            if (it->flags & ARM_CAM_IF_IS_BALL) continue;
            if (it->flags & ARM_CAM_IF_BOX_AT_EDGE) continue;
            if (it->score_pct < ARM_VIS_MIN_SCORE) continue;
            const uint32_t area = (uint32_t)it->w_px * (uint32_t)it->h_px;
            if (best < 0 || area > best_area) { best = (int)i; best_area = area; }
        }
    }
    if (best < 0) return false;

    const arm_cam_item_t *t = &items[best];
    s_tgt_cu = t->cu_px;
    s_tgt_cv = t->cv_px;
    s_have_tgt = true;
    s.u_err = (int16_t)(t->cu_px - (int16_t)ARM_VIS_CX_PX);
    s.v_err = (int16_t)(t->cv_px - (int16_t)ARM_VIS_CY_PX);
    s.w_px = t->w_px;
    s.h_px = t->h_px;
    s.ring_no = t->ring_no;
    return true;
}

// ── 三个轴的执行原语 ──────────────────────────────────────────────
// 转臂是位置舵机（只能给目标角），所以"速度"要靠每拍积分成角度增量；
// 升降/伸缩走 arm_servo_velocity()，直接给 mm/s——这才是真正的连续闭环。
// ψ 的唯一下发口：**一条命令转到位，然后等它走完**。
// ⚠ 绝不做"速度积分 + 每拍下发"：舵机内部自带斜坡，在斜坡中途改目标 = 打断重启
//   = 一次抖动，反复改就叠成持续晃动（2026-10-09 用户实测：单条 180° 平滑，
//   拆成 1.5° 小步反而剧烈晃）。位置舵机的正确用法就是"给目标 + 等到达"。
// 发完一条命令后，必须**看到画面真的响应**（u 变化 ≥ RESP_PX）或超时才放行下一条。
// ⚠ 不能只靠 arm_rot_busy()：它按 SERVO_SPEED_DPS 推算，而那个值不含舵机内部斜坡。
//   实测 +4.2° 命令后 150ms 内 u 完全没动 —— 此时 busy 早就报"到位"，于是又发一条，
//   两条叠加冲过头（u 从 −22 一路到 +11），然后往回找 ⇒ 这就是下发次数虚高的来源。
static bool     s_psi_armed = false;
static int16_t  s_psi_u0 = 0;
static uint32_t s_psi_t0 = 0;

static bool psi_ready(uint32_t now) {
    if (arm_rot_busy()) return false;                       // 还在走：不许改目标
    if (s_psi_armed) {
        int du = (int)s.u_err - (int)s_psi_u0;
        if (du < 0) du = -du;
        if (du < ARM_VIS_PSI_RESP_PX &&
            now - s_psi_t0 < ARM_VIS_PSI_RESP_TIMEOUT_MS) {
            return false;              // 画面还没动 ⇒ 斜坡还没走完，绝不改目标
        }
        s_psi_armed = false;
        s.psi_cmd_ms = now;            // 确认动了；稳定窗从此刻重新计
        return false;
    }
    if (now - s.psi_cmd_ms < ARM_VIS_PSI_SETTLE_MS) return false;  // 稳定窗口
    return true;
}

static void step_psi(float du_deg) {
    if (du_deg == 0.0f) return;
    const float want = clampf(s.psi_deg + du_deg, ARM_ROT_MIN_DEG, ARM_ROT_MAX_DEG);
    if (want == s.psi_deg) return;
    if (!arm_rot_set_deg(want)) return;
    s.psi_deg = want;
    s.psi_cmd_deg = want;
    s.psi_cmd_ms = millis();
    s.psi_cmds++;
    s_psi_armed = true;                // 进入"等画面响应"状态
    s_psi_u0 = (int16_t)s.u_err;
    s_psi_t0 = millis();
}

// 连续速度律：把像素误差直接映射成速度，每帧（≈25~40Hz）重算一次。
// band_v 是**停带**（速度给 0 的阈值），不是验收带——见 config/manip.h 注释。
static bool psi_trim(float band_u, uint32_t now);   // 定义在下方

// ψ 与伸缩一起驱动：ψ 走 psi_trim（小角度闭环），伸缩走连续速度律。
// ⚠ ψ 不能挪到后面单独做：水平对中同时决定"哪些环在画面内"（对准目标=把别的环转
//   出画面），与排他判断**耦合**。实测把它挪到 d/z 收敛之后：三次对中全部 TIMEOUT，
//   且都一路降到 w=216（目标 150）——相机歪着做排他，判断本身失真。
static void drive_axes(float band_u, float band_v) {
    psi_trim(band_u, millis());
    const float v = (float)s.v_err;
    // 垂直 → 伸缩：∂cv/∂d<0 ⇒ 目标偏下(v>0) 就收回(正速度)
    const float vd = (fabsf(v) > band_v)
                         ? clampf(v * ARM_VIS_V_D_PER_PX,
                                  -ARM_VIS_V_D_MAX, ARM_VIS_V_D_MAX)
                         : 0.0f;
    arm_servo_velocity(ARM_AXIS_EXTEND, vd);
}

// ψ 小角度精修：**全流程唯一允许舵机闭环的地方**（2026-10-09 用户定案）。
// 【为什么按幅度分工，而不是一套机制走到底】舵机的"斜坡"特性决定两种工况相反：
//   · 大幅度定位（预置 0→180°）：**一条命令一步到位**，让舵机内部的斜坡完整走完。
//     实测单条 180° 平滑；把它拆成小步反而剧烈晃（旧代码的错误做法）。
//   · 小角度精修（对准后的水平残差，几度量级）：允许闭环，但仍是
//     "一条命令 → 等 arm_rot_busy() 落 + 稳定窗 → 再量再发"，绝不在斜坡中途改目标。
//   把这两者混成一套"速度积分 + 每拍下发"，就是在斜坡中途反复改目标 ⇒ 抖动累加。
// 【为什么只在 SETTLE 调用】到这里 升降(RANGE) 与 伸缩(FINE) 都已收敛，机构是静的。
//   d/z 还在动时闭环，等于控制对象本身在动，闭环只会把扰动放大。
// 【幅度上限】ARM_VIS_PSI_STEP_MAX_DEG 必须远小于 30°：超过 30° 的移动一律走
//   "一步到位"，禁止拆斜坡（实测那是纯自找晃动）。
// 返回 true = 本次真的下发了一条命令。
// 增益按画面尺度缩放：∂cu/∂ψ ∝ w。实测 w=179 时 5.45px/°，标定点(w=148) 4.66px/°，
// 比值 1.17 vs 尺度比值 1.21 —— 吻合。用固定 4.66 在大尺度下就是增益偏低/偏高。
static float k_psi_now(void) {
    const float w = (float)s.w_px;
    if (w < 32.0f) return ARM_VIS_K_PSI;
    return ARM_VIS_K_PSI * w / ARM_VIS_CAL_W_PX;
}

// 返回 true = 本次真的下发了一条命令。
// 【阻尼为什么必须有】"一次算清整步"(du=-u/K) 是无阻尼死拍控制：只要真实增益与模型
// 不符、或反馈帧陈旧/目标被截断，就会等幅自激。实测 2026-10-09：SETTLE 段连发 12 条，
// 角度在 179.4~198.0 之间来回摆（±9°、每 0.2s 一次），u 始终不收敛。
static bool psi_trim(float band_u, uint32_t now) {
    const float u = (float)s.u_err;
    if (fabsf(u) <= band_u) return false;
    if (!psi_ready(now)) return false;
    const float k = k_psi_now();
    float du = clampf(-u / k * ARM_VIS_PSI_TRIM_DAMP,
                      -ARM_VIS_PSI_STEP_MAX_DEG, ARM_VIS_PSI_STEP_MAX_DEG);
    psi_log_add((int)s.u_err, (int)s.w_px, s.psi_deg + du);
    // ⚠ 最小步进必须**大于机械回差**：阻尼后的亚回差小步（如 0.77°）推不动机构，
    //   u 不变 ⇒ 下一拍再发同一条 ⇒ 在停带边缘来回找，看着就是抖动。
    if (fabsf(du) < ARM_VIS_PSI_MIN_STEP_DEG) {
        du = (du >= 0.0f) ? ARM_VIS_PSI_MIN_STEP_DEG : -ARM_VIS_PSI_MIN_STEP_DEG;
    }
    step_psi(du);
    return true;
}

// 两轴一起停（把伸缩从连续速度模式摘出来；升降由调用方按需给 0）
static void stop_extend(void) { arm_servo_velocity(ARM_AXIS_EXTEND, 0.0f); }

static void stop_all_axes(void) {
    arm_servo_release(ARM_AXIS_EXTEND);
    arm_servo_release(ARM_AXIS_LIFT);
}

// 升降还能不能继续下降（软限位余量）——排他段用它判"降不动了"
static bool lift_can_descend(void) {
    return (ARM_LIFT_MAX_PULSES - arm_get_pos(ARM_AXIS_LIFT)) > ARM_SERVO_VEL_MARGIN_C2;
}

static uint16_t quant(float mm) {
    if (mm < 1.0f) return 1;
    return (uint16_t)(mm + 0.5f);
}

// ── 状态机 ────────────────────────────────────────────────────────
static void enter(uint8_t st) {
    s.state = st;
    s.t_state = millis();
    s.hold = 0;
}

static void do_preset(uint32_t now) {
    switch (s.preset_step) {
        case 0:
            // ① 转臂转至外侧观测角（相机按需接入已在 start() 打开）
            s.psi_deg = ARM_VIS_PSI_OUT_DEG;
            if (!arm_rot_set_deg(s.psi_deg)) { vis_fail(ARM_VIS_R_MOVE_FAIL); return; }
            s.psi_cmd_deg = s.psi_deg;   // 已下发，别让量化逻辑再补发一次
            s.psi_cmd_ms = millis();
            Serial.printf("[AV] 预置① 转臂→%.1f°\n", (double)s.psi_deg);
            s.cmd_ms = now;
            s.preset_step = 1;
            return;
        case 1:
            if (!ready_to_step(now)) return;
            // ② 伸缩预置到行程中点：零点贴在伸长端硬限位，取中才有 ±62.5mm 双向行程。
            if (!arm_move(ARM_AXIS_EXTEND, ARM_VIS_D_MID_COUNTS, ARM_MOVE_RPM)) {
                vis_fail(ARM_VIS_R_MOVE_FAIL);
                return;
            }
            Serial.printf("[AV] 预置② 伸缩→行程中点 %d counts\n",
                          (int)ARM_VIS_D_MID_COUNTS);
            s.cmd_ms = now;
            s.preset_step = 2;
            return;
        case 2: {
            if (!ready_to_step(now)) return;
            // ③ 升降回采集起始高度（0＝最高：视场最大，先看见再排他）
            // ⚠ 用**绝对计数**目标，不要用 arm_move_mm：mm 是整数，四舍五入
            //   会冲过软限位被拒（实测 58.52mm 舍成 59mm ⇒ 目标 -799 越下限，
            //   第 2 次运行预置直接 MOVE_FAIL）。
            const int32_t z_target =
                (int32_t)(ARM_VIS_Z_START_MM * ARM_LIFT_COUNTS_PER_MM + 0.5f);
            const int32_t zdiff = arm_get_pos(ARM_AXIS_LIFT) - z_target;
            if (zdiff > ARM_SERVO_DEAD_COUNTS &&
                !arm_move(ARM_AXIS_LIFT, z_target, ARM_MOVE_RPM)) {
                vis_fail(ARM_VIS_R_MOVE_FAIL);
                return;
            }
            if (zdiff > ARM_SERVO_DEAD_COUNTS) {
                Serial.printf("[AV] 预置③ 升降上升 %ld counts → %ld\n",
                              (long)zdiff, (long)z_target);
                s.cmd_ms = now;
            }
            s.preset_step = 3;
            return;
        }
        default:
            if (!ready_to_step(now)) return;
            Serial.println("[AV] 预置完成，开始采集");
            enter(ARM_VIS_ACQUIRE);
            return;
    }
}

static void do_acquire(uint32_t now) {
    if (read_target() && s.n_rings >= 1) { enter(ARM_VIS_SELECT); return; }
    if (now - s.t_state < ARM_VIS_ACQ_MS) return;
    vis_fail(s.saw_frame ? ARM_VIS_R_NO_RING : ARM_VIS_R_NO_FRAME);
}

static void do_select(void) {
    Serial.printf("[AV] 选中目标 ring_no=%u 框=%ux%u 面积代理 画面内环=%u\n",
                  (unsigned)s.ring_no, (unsigned)s.w_px, (unsigned)s.h_px,
                  (unsigned)s.n_rings);
    enter(ARM_VIS_COARSE);
}

static void do_coarse(uint32_t now) {
    (void)now;
    if (!read_target()) {
        if (millis() - s.t_state > ARM_VIS_ACQ_MS) vis_fail(ARM_VIS_R_NO_RING);
        return;
    }
    if (fabsf((float)s.u_err) <= ARM_VIS_COARSE_PX &&
        fabsf((float)s.v_err) <= ARM_VIS_COARSE_PX) {
        stop_extend();
        enter(ARM_VIS_FINE);
        return;
    }
    drive_axes(ARM_VIS_COARSE_PX, ARM_VIS_COARSE_PX);
}

static void do_fine(uint32_t now) {
    (void)now;
    if (!read_target()) {
        if (millis() - s.t_state > ARM_VIS_ACQ_MS) vis_fail(ARM_VIS_R_NO_RING);
        return;
    }
    if (fabsf((float)s.u_err) <= ARM_VIS_V_STOP_U_PX &&
        fabsf((float)s.v_err) <= ARM_VIS_V_STOP_V_PX) {
        stop_extend();                 // 进停带：立刻给 0，不再给速度
        if (++s.hold >= ARM_VIS_N_HOLD) enter(ARM_VIS_RANGE);
        return;
    }
    s.hold = 0;
    drive_axes(ARM_VIS_V_STOP_U_PX, ARM_VIS_V_STOP_V_PX);
}

static void do_range(uint32_t now) {
    (void)now;
    if (!read_target()) {
        if (millis() - s.t_state > ARM_VIS_ACQ_MS) vis_fail(ARM_VIS_R_NO_RING);
        return;
    }
    const float w = (float)s.w_px;
    if (fabsf(w - ARM_VIS_TARGET_W_PX) <= ARM_VIS_RANGE_STOP_PX) {
        arm_servo_velocity(ARM_AXIS_LIFT, 0.0f);
        enter(ARM_VIS_EXCLUSIVE);
        return;
    }
    // z 只调尺度、不改 u/v（三轴解耦），但下降过程中目标可能漂 ⇒
    // 偏出粗定位带就先回粗定位，别在错的位置上把框调到工作距离。
    if (fabsf((float)s.u_err) > ARM_VIS_COARSE_PX ||
        fabsf((float)s.v_err) > ARM_VIS_COARSE_PX) {
        arm_servo_velocity(ARM_AXIS_LIFT, 0.0f);
        enter(ARM_VIS_COARSE);
        return;
    }
    const float dz = clampf((ARM_VIS_TARGET_W_PX - w) * ARM_VIS_V_Z_PER_PX,
                            -ARM_VIS_V_Z_MAX, ARM_VIS_V_Z_MAX);
    if (dz > 0.0f && !lift_can_descend()) {
        arm_servo_velocity(ARM_AXIS_LIFT, 0.0f);
        vis_fail(s.n_rings > ARM_VIS_EXCL_MIN_RINGS ? ARM_VIS_R_MULTI_RING
                                                    : ARM_VIS_R_MOVE_FAIL);
        return;
    }
    arm_servo_velocity(ARM_AXIS_LIFT, dz);   // 下降为正
    drive_axes(ARM_VIS_COARSE_PX, ARM_VIS_COARSE_PX);   // 尺度段的定心漂移一起修
}

static void do_exclusive(uint32_t now) {
    (void)now;
    read_target();   // 只为刷新 s.n_rings（无目标时也要知道画面里有几个环）
    if (s.n_rings <= ARM_VIS_EXCL_MIN_RINGS) {
        arm_servo_velocity(ARM_AXIS_LIFT, 0.0f);
        enter(ARM_VIS_SETTLE);
        return;
    }
    if (!lift_can_descend()) {
        arm_servo_velocity(ARM_AXIS_LIFT, 0.0f);
        vis_fail(ARM_VIS_R_MULTI_RING);
        return;
    }
    arm_servo_velocity(ARM_AXIS_LIFT, ARM_VIS_V_Z_EXCL_MM_S);
}

static void do_settle(uint32_t now) {
    if (now - s.t_state < ARM_VIS_SETTLE_MS) return;
    if (!read_target()) { vis_fail(ARM_VIS_R_NO_RING); return; }
    if (s.n_rings > ARM_VIS_EXCL_MIN_RINGS) { enter(ARM_VIS_EXCLUSIVE); return; }
    if (fabsf((float)s.u_err) > ARM_VIS_DZ_PX ||
        fabsf((float)s.v_err) > ARM_VIS_DZ_PX) {
        if (++s.iters > ARM_VIS_MAX_ITERS) { vis_fail(ARM_VIS_R_TIMEOUT); return; }
        enter(ARM_VIS_FINE);   // 测距/排他过程中偏了，回精定位
        return;
    }
    vis_done();
}

// ── 对外 ──────────────────────────────────────────────────────────
bool arm_vis_start(void) {
    if (s.state != ARM_VIS_IDLE && s.state != ARM_VIS_DONE && s.state != ARM_VIS_FAIL) {
        Serial.println("[AV!] 启动被拒：已在运行");
        return false;
    }
    if (!arm_is_calibrated()) {
        Serial.println("[AV!] 启动被拒：未校准（先 0x25）");
        return false;
    }
    if (!arm_is_present()) {
        Serial.println("[AV!] 启动被拒：臂电机离线");
        return false;
    }
    if (arm_is_busy()) {
        Serial.println("[AV!] 启动被拒：轴忙");
        return false;
    }
    arm_servo_release(ARM_AXIS_EXTEND);   // 清掉可能残留的连续速度模式
    arm_servo_release(ARM_AXIS_LIFT);
    memset(&s, 0, sizeof(s));
    s.state = ARM_VIS_PRESET;
    s.preset_step = 0;
    s_log_n = 0;
    s_psi_armed = false;
    s_have_tgt = false;      // 新一次对中重新选目标（跟踪状态必须清）

    s.psi_deg = ARM_CAL_ROT_DEG;   // 校准序第二步已把转臂舵机停在 0°
    s.psi_cmd_deg = s.psi_deg;
    s.psi_cmd_ms = 0;
    s.t0 = millis();
    s.t_state = s.t0;
    s.cmd_ms = s.t0;
    // 进窗口：开数据上行（用户 2026-10-09 定案：ESP32 主动操控数据开关）。
    // 相机侧本来就一直在检测，这一发只是让它开始发 VISION_RESULT。
    arm_cam_set_capture_mode(ARM_CAP_PERIODIC);
    Serial.printf("[AV] 启动对中：ψ=%.1f° d=%d z=%.1fmm 目标宽=%.0fpx\n",
                  (double)ARM_VIS_PSI_OUT_DEG, (int)arm_get_pos(ARM_AXIS_EXTEND),
                  (double)arm_get_pos_mm(ARM_AXIS_LIFT), (double)ARM_VIS_TARGET_W_PX);
    return true;
}

void arm_vis_abort(void) {
    if (s.state == ARM_VIS_IDLE || s.state == ARM_VIS_DONE || s.state == ARM_VIS_FAIL) return;
    arm_servo_release(ARM_AXIS_EXTEND);
    arm_servo_release(ARM_AXIS_LIFT);
    arm_stop_all();
    vis_fail(ARM_VIS_R_ABORTED);
}

bool arm_vis_active(void) {
    return !(s.state == ARM_VIS_IDLE || s.state == ARM_VIS_DONE || s.state == ARM_VIS_FAIL);
}

void arm_vis_tick(void) {
    if (!arm_vis_active()) return;
    const uint32_t now = millis();
    if (now - s.t0 > ARM_VIS_TOTAL_MS) { vis_fail(ARM_VIS_R_TIMEOUT); return; }
    if (now - s.last_tick < ARM_VIS_TICK_MS) return;
    s.last_tick = now;

    switch (s.state) {
        case ARM_VIS_PRESET:    do_preset(now); break;
        case ARM_VIS_ACQUIRE:   do_acquire(now); break;
        case ARM_VIS_SELECT:    do_select(); break;
        case ARM_VIS_COARSE:    do_coarse(now); break;
        case ARM_VIS_FINE:      do_fine(now); break;
        case ARM_VIS_RANGE:     do_range(now); break;
        case ARM_VIS_EXCLUSIVE: do_exclusive(now); break;
        case ARM_VIS_SETTLE:    do_settle(now); break;
        default: break;
    }

    // 只读快照
    s_pub.state = s.state;
    s_pub.reason = s.reason;
    s_pub.n_rings = s.n_rings;
    s_pub.iters = s.iters;
    s_pub.hold = s.hold;
    s_pub.psi_deg = (uint8_t)(s.psi_deg + 0.5f);
    s_pub.u_err = s.u_err;
    s_pub.v_err = s.v_err;
    s_pub.w_px = s.w_px;
    s_pub.h_px = s.h_px;
    s_pub.ring_no = s.ring_no;
    s_pub.d_counts = arm_get_pos(ARM_AXIS_EXTEND);
    s_pub.z_counts = arm_get_pos(ARM_AXIS_LIFT);
    s_pub.elapsed_ms = now - s.t0;
}

const arm_vis_status_t *arm_vis_status(void) { return &s_pub; }

const char *arm_vis_state_name(uint8_t st) {
    switch (st) {
        case ARM_VIS_IDLE:      return "IDLE";
        case ARM_VIS_PRESET:    return "PRESET";
        case ARM_VIS_ACQUIRE:   return "ACQUIRE";
        case ARM_VIS_SELECT:    return "SELECT";
        case ARM_VIS_COARSE:    return "COARSE";
        case ARM_VIS_FINE:      return "FINE";
        case ARM_VIS_RANGE:     return "RANGE";
        case ARM_VIS_EXCLUSIVE: return "EXCL";
        case ARM_VIS_SETTLE:    return "SETTLE";
        case ARM_VIS_DONE:      return "DONE";
        case ARM_VIS_FAIL:      return "FAIL";
        default:                return "?";
    }
}
