// Chassis_Correct.cpp — 站点事务：到站量测（位置 + 本站三环位姿）与离站纠正（航向）
//
// 职责与契约见 Chassis_Correct.h。实现要点：
//   1) 到站：观测位姿 → 0x16 位置闭环 → 本站三环位姿一次建立（arm 门面）→ 记录"待离站纠正"；
//   2) 离站：环2/环3 两点定线 → 航向真值 → 落航向基准 → TurnTo 站点航向 → 落站点标称；
//   3) 为什么分两段：环位姿必须"同一车体姿态内测、同一车体姿态内用"（放料/回取都在转向
//      之前完成）；航向纠正的物理转身排在这些动作之后 —— 转向会改变臂系里环的方位，
//      转向前的环位姿在转向后不再成立。这不是"缓存"，是"本次停靠内有效"的边界。
//   4) 没真值的站点（has_ring=0）两段都直接返回 true：没有可纠的东西；
//   5) 任何一步真实失败就如实返回 false（调用方发 ARRIVED(2)），不伪造到位、不重试。
// 单位：mm / 度 / ms。禁止：选路/速度决策、协议帧收发、重试/配额/稳定窗/失败分级。

#include "Chassis_Correct.h"

#include "app/breadcrumb.h"

#include <Arduino.h>
#include <math.h>
#include <string.h>

#include "Chassis_Config.h"
#include "Chassis_Stations.h"
#include "Map.h"
#include "config/manip.h"        // ARM_RING_PITCH_MM（三环环心距）/ 安全深度 / 单轴速度
#include "est/Station_Heading.h"
#include "manip/arm/arm.h"

// 站点航向测量状态：参考线角 = 标定常量，开机装入；RAM，复位回常量。
static station_heading_t s_station_heading;

// 离站纠正待办：到站事务收尾置位（记站号），离站（下一段 0x1B 入口）消费一次。
// 为什么站号单独存：Map 的站号 latch 只服务 0x16 重锚，会被运动/标定清掉。
static bool    s_depart_pending = false;
static uint8_t s_depart_sid = 0;

void Chassis_Correct_Init(void) {
    Station_Heading_Init(&s_station_heading);   // 装 STATION_HEADING_REF_PSI_DEG 常量
    s_depart_pending = false;
    s_depart_sid = 0;
}

// 三环点集（0x17/0x18 调试与标定链路）：idx 0..2 = 环3/环2/环1，环1 是递推点。
uint8_t Chassis_Correct_RingPoints(float *px, float *py) {
    uint8_t n = 0;
    for (uint8_t i = 0; i < 3; ++i) {
        float x = 0.0f, y = 0.0f;
        if (arm_locate_ring_get(i, &x, &y, NULL)) {
            px[n] = x;
            py[n] = y;
            ++n;
        }
    }
    return n;
}

void Chassis_Correct_SetHeadingRef(float ref_psi_deg) {
    Station_Heading_SetRef(&s_station_heading, ref_psi_deg);
}

// ── 两点定线量测核（0x17 命令与离站纠正共用）──────────────────────────
// 输入：环2、环3 的臂系平面坐标（mm）。输出：绝对航向误差 e 与真值 h_true。
// 质量判据只有一条：环心距必须接近 150mm —— 那是"认对环"的物理判据（相邻环心距），
// 不是事后结果门：判据不过就如实不做量测，不进入任何迭代/重试。
static bool correct_measure_heading_xy(float x2, float y2, float x3, float y3,
                                       float target_deg, float *e_deg, float *h_true_deg,
                                       float *psi_deg, float *pitch_mm) {
    if (!e_deg || !h_true_deg) return false;
    const float xs[2] = { x2, x3 };
    const float ys[2] = { y2, y3 };
    float psi = 0.0f, pitch = 0.0f;
    if (!Station_Heading_Line2(xs, ys, &psi, &pitch)) {
        Serial.println("[ST!] 环线退化（不量测）");
        return false;
    }
    if (fabsf(pitch - ARM_RING_PITCH_MM) > STATION_HEADING_PITCH_TOL_MM) {
        Serial.printf("[ST!] 环心距不合格 %.1fmm（期望 %.1f±%.0f，认错环/摆位异常；不量测）\n",
                      (double)pitch, (double)ARM_RING_PITCH_MM,
                      (double)STATION_HEADING_PITCH_TOL_MM);
        return false;
    }
    *e_deg = Station_Heading_Error(&s_station_heading, psi);
    *h_true_deg = Chassis_Wrap180(target_deg + *e_deg);
    if (psi_deg) *psi_deg = psi;
    if (pitch_mm) *pitch_mm = pitch;
    Serial.printf("[ST] psi=%.2f ref=%.2f pitch=%.1f e=%.2f h_true=%.2f target=%.2f\n",
                  (double)psi, (double)s_station_heading.ref_psi_deg, (double)pitch,
                  (double)*e_deg, (double)*h_true_deg, (double)target_deg);
    return true;
}

// ── 0x17（命令路径）的量测：读本站环表的环2/环3 ──────────────────────
// 协议前置不变：本站三环位姿已建立（到站事务内完成，或 action=8 调试建立）。
bool Chassis_Correct_MeasureHeading(float target_deg, float *e_deg, float *h_true_deg,
                                    float *psi_deg, float *pitch_mm) {
    float x2 = 0.0f, y2 = 0.0f, x3 = 0.0f, y3 = 0.0f;
    if (!arm_station_ring_xy(2u, &x2, &y2) || !arm_station_ring_xy(3u, &x3, &y3)) {
        Serial.println("[ST!] 本站环表缺环2/环3（不量测）");
        return false;
    }
    return correct_measure_heading_xy(x2, y2, x3, y3, target_deg, e_deg, h_true_deg,
                                      psi_deg, pitch_mm);
}

// ── 0x16 op0 的核：像素伺服 + 成功后位置重播种 ─────────────────────────
// 成功语义 = **像素伺服进带**（code==0）。位置重锚只是"有站点真值时的额外收尾"：
// 没有站点 latch（台架/调试入口）时无处可锚，但那不改变"0x16 已收敛"这个事实。
bool Chassis_Correct_AlignStation(chassis_align_result_t *res) {
    if (!res) return false;
    // 暂存区(5)：上一批物料会盖住环 ⇒ 该站的像素伺服允许拿物料框当对齐目标；其余站严格认环。
    Chassis_AlignAllowMaterial(Map_StationTarget() == (int)ROUTE_ST_TEMP);
    Chassis_AlignRing(res);
    Chassis_AlignAllowMaterial(false);
    if (res->code != 0) {
        // 精定位失败不重锚；同时清站号，避免后续误用该站目标。
        Map_ClearStationTarget();
        Serial.printf("[M!] 精定位未成功 code=%u，不重锚（站号已清）\n", (unsigned)res->code);
        return false;
    }
    const int meas_sid = Map_StationTarget();
    if (meas_sid < 0) {
        Serial.println("[M] 精定位进带（无站点站号：只纠位置，不重锚）");
        return true;
    }
    route_station_t meas_st;
    if (!Chassis_Station_Get((uint8_t)meas_sid, &meas_st)) {
        Serial.printf("[M!] 站号 %d 无效（站点表查不到），不重锚\n", meas_sid);
        return false;
    }
    Map_Calibrate(meas_st.x_mm, meas_st.y_mm);
    Serial.printf("[M] 站点重锚 sid=%d z=(%.1f,%.1f)\n",
                  meas_sid, (double)meas_st.x_mm, (double)meas_st.y_mm);
    return true;
}

// ── 摆 0x16 标定观测位姿 ─────────────────────────────────────────────
// 顺序 = 桥侧验证过的四步：先抬到安全高度 → 伸缩 → 转臂 → 最后降到观测深度。
// 为什么不能直接下发绝对位姿：LOCATE/取放结束时臂可能停在环工作深度，包络判据只在
// lower>72mm 生效，带着工作深度直接伸缩会被机构/包络卡死（实机 2026-10-22）。
// 为什么用**相对移动 0x26 + 回读算增量**而不是位置模式 0x3C：位置模式有"停住未到目标"
// 的已知缺陷（见 arm 模块 AGENTS 的 FIXME「运动帧不周期重发」），一旦停下不到目标就置
// s_ax[].fail，而 getring 对中一开始就检查该位、直接判 ALIGN_R_MOVE_FAIL ⇒ 整个三环定位
// 报废（2026-10-29 实机：sid=5 事务失败，升降停在 103940counts≈62.8mm、目标 100mm）。
// 桥侧 _arm_goto 用的正是相对移动这条路，多年实机验证过。
// 只用 arm.h 的公开入口（arm_axis_mm / arm_move_mm / arm_servo_set_deg / arm_axis_failed）。
static bool correct_arm_observe(void) {
    const float cur_low = arm_axis_mm(0);
    const float cur_ret = arm_axis_mm(1);
    // ① 先抬到安全高度：绝不带着工作深度去伸缩/转臂（safe = min(当前, 目标, 45mm)）
    const float safe_low = fminf(fminf(cur_low, ALIGN_OBS_LOWER_MM), ARM_LIFT_TURNTABLE_SAFE_MM);
    if (cur_low > safe_low + 1.0f) {
        if (!arm_move_mm(0, (uint16_t)lroundf(cur_low - safe_low))) return false;      // 0=上升
        arm_wait_axes_idle();
    }
    // ② 在安全高度上伸缩（retract 读数越大 = 越回缩）
    if (ALIGN_OBS_RETRACT_MM > cur_ret + 1.0f) {
        if (!arm_move_mm(3, (uint16_t)lroundf(ALIGN_OBS_RETRACT_MM - cur_ret))) {
            return false;                                                              // 3=收回
        }
        arm_wait_axes_idle();
    } else if (ALIGN_OBS_RETRACT_MM < cur_ret - 1.0f) {
        if (!arm_move_mm(2, (uint16_t)lroundf(cur_ret - ALIGN_OBS_RETRACT_MM))) {
            return false;                                                              // 2=伸长
        }
        arm_wait_axes_idle();
    }
    // ③ 转臂（无位置反馈）：等舵机自己的 busy 估算走完，**不用固定 sleep**。
    // 固定 500ms 是桥脚本时代的写法（桥侧 _arm_goto 的 time.sleep(0.5)）：在固件里既不准
    // （小角度白等、大角度不够）又违反"不设固定时间门"的口径——判据只有一条：转臂命令
    // 自己宣布收尾（与 chain 步表的 step_done 同一口径）。
    if (!arm_servo_set_deg(0, ALIGN_OBS_PSI_DEG)) return false;
    while (arm_rotate_busy()) {
        if (arm_stop_requested()) return false;   // 0x02 STOP：如实中止本段事务
        vTaskDelay(pdMS_TO_TICKS(5));
    }
    // ④ 最后降到观测深度（按抬升后的实际回读算）
    const float now_low = arm_axis_mm(0);
    if (ALIGN_OBS_LOWER_MM > now_low + 1.0f) {
        if (!arm_move_mm(1, (uint16_t)lroundf(ALIGN_OBS_LOWER_MM - now_low))) return false;  // 1=降低
        arm_wait_axes_idle();
    } else if (ALIGN_OBS_LOWER_MM < now_low - 1.0f) {
        if (!arm_move_mm(0, (uint16_t)lroundf(now_low - ALIGN_OBS_LOWER_MM))) return false;  // 0=上升
        arm_wait_axes_idle();
    }
    // 到位如实判：arm_axis_failed 是 arm 的公开"本步动作结果位"（每条动作开始时清零）。
    // 这里若异常就如实返回 false —— 否则后面的对齐会把它当成 MOVE_FAIL、连真值都取不到。
    if (arm_axis_failed(0) || arm_axis_failed(1)) {
        Serial.printf("[A!] 观测位姿未到位：lift=%d ext=%d 现值 low=%.1f ret=%.1f\n",
                      (int)arm_axis_failed(0), (int)arm_axis_failed(1),
                      (double)arm_axis_mm(0), (double)arm_axis_mm(1));
        return false;
    }
    return true;
}

// ── 站内环线补偿（用户 2026-11-06 裁决）────────────────────────────────
// 三环同形、相邻只 150mm，而 0x16 的像素伺服只认"画面里最大的环框"，没有绝对环号信息：
// 车沿环线偏移够大时它会锁到环1/环3，随后按 150mm 递推的 环2→环3→环1 整体错一格，
// 环列末端那一环始终测不到（环表留递推值 = 实测位不置）。
// 补偿 = 依据**环表实测位**判定缺的是环1 端还是环3 端，沿环线朝那一端平移一个环心距
// （ARM_RING_PITCH_MM = 150mm），再重做 0x16 + 三环。方向口径：环1 = 车尾方向
// （站点航向 +180°）、环3 = 车头方向（站点航向）—— 暂存区环线沿 y ⇒ 环1 北 / 环3 南；
// 粗加工区沿 x ⇒ 环1 西 / 环3 东（用户 2026-11-06 确认）。
// 这不是"重试配额"：判定依据全部来自实测位，平移不转身（站上不得原地转的红线不破），
// 且**只补偿一次**——补完仍缺同一端说明不是单环偏移问题，如实失败、不伪造环表。
static bool correct_rings_shift_once(uint8_t sid, uint8_t flags, chassis_align_result_t *align_out) {
    const uint8_t mask = arm_station_rings_verified_mask();
    if (mask == 0x07u) return true;
    route_station_t st;
    if (!Chassis_Station_Get(sid, &st)) {
        Serial.printf("[C!] 环线补偿 sid=%u：站点表查不到，无法判方向\n", (unsigned)sid);
        return false;
    }
    // 判定"该朝哪一端移动"。**只看槽位**（哪一位置无稳定环检出），不看视觉环号：
    //   环1 位无检出 ⇒ 朝环1 端（暂存北 / 粗加工西）；环3 位无检出 ⇒ 朝环3 端（南 / 东）；
    //   环2 位无检出 ⇒ 没有可判的方向（那一格是中间），如实失败、不乱动。
    // 兜底（诊断缺失时）：环表实测位缺环1/环3 也给出同一方向。
    uint8_t kind = 0u, step_ring = 0u, seen_ring = 0u;
    (void)arm_station_rings_diag(&kind, &step_ring, &seen_ring);
    const float pitch = (float)ARM_RING_PITCH_MM;
    float delta_mm = 0.0f;      // 正 = 朝环3 端（= 站点航向方向）；负 = 朝环1 端
    uint8_t why = 0u;
    if (kind == 1u && step_ring == 1u) {
        delta_mm = -pitch; why = 1u;                                 // 环1 位无检出
    } else if (kind == 1u && step_ring == 3u) {
        delta_mm = pitch;  why = 1u;                                 // 环3 位无检出
    } else if ((mask & 0x06u) == 0x06u && !(mask & 0x01u)) {
        delta_mm = -pitch; why = 2u;                                 // 兜底：缺环1 端
    } else if ((mask & 0x03u) == 0x03u && !(mask & 0x04u)) {
        delta_mm = pitch;  why = 2u;                                 // 兜底：缺环3 端
    } else {
        Serial.printf("[C!] 环线补偿 sid=%u：诊断 kind=%u step=%u / mask=%u 判不出方向，不补偿\n",
                      (unsigned)sid, (unsigned)kind, (unsigned)step_ring, (unsigned)mask);
        return false;
    }
    const float dir_deg = st.heading_deg + ((delta_mm < 0.0f) ? 180.0f : 0.0f);
    const float step_mm = fabsf(delta_mm);
    const float rad = dir_deg * (float)M_PI / 180.0f;
    float cx = 0.0f, cy = 0.0f, ch = 0.0f;
    Map_Pose(&cx, &cy, &ch);
    const float tx = cx + step_mm * cosf(rad);
    const float ty = cy + step_mm * sinf(rad);
    Serial.printf("[C] tx sid=%u 环线补偿：why=%u kind=%u step=%u mask=%u ⇒ 沿 %.0f° 平移 %.0fmm (%.0f,%.0f)→(%.0f,%.0f)\n",
                  (unsigned)sid, (unsigned)why, (unsigned)kind, (unsigned)step_ring,
                  (unsigned)mask, (double)dir_deg, (double)step_mm,
                  (double)cx, (double)cy, (double)tx, (double)ty);
    if (!Chassis_MoveTo((int32_t)lroundf(tx), (int32_t)lroundf(ty), (uint16_t)PATH_SPEED_DEFAULT_MM_S)) {
        Serial.printf("[C!] 环线补偿 sid=%u：平移被中止\n", (unsigned)sid);
        return false;
    }
    Map_Calibrate(tx, ty);                    // 位置重锚（只锚位置，航向基准不动）
    // 重做：摆观测位姿 → 0x16（站号 latch 已被上一次 0x16 清掉，重新记一次）→ 三环
    Map_NoteStationTarget(sid);
    if (!correct_arm_observe()) return false;
    if (align_out) { memset(align_out, 0, sizeof(*align_out)); align_out->code = 1; }
    if (!Chassis_Correct_AlignStation(align_out)) return false;
    const uint8_t allow_material = (sid == (uint8_t)ROUTE_ST_TEMP) ? 1u : 0u;
    if (!arm_station_rings_establish(s_station_heading.ref_psi_deg, allow_material,
                                    (flags & 0x01u) ? 1u : 0u)) {
        return false;
    }
    const uint8_t again = arm_station_rings_verified_mask();
    Serial.printf("[C] tx sid=%u 环线补偿后 mask=%u\n", (unsigned)sid, (unsigned)again);
    return again == 0x07u;
}

// ── 位置纠正 + 本站三环位姿：三环的**唯一入口** ─────────────────────────
// 三环测的是环在**臂系**里的位姿 ⇒ 必须先在 0x16 把车对到站点位，否则整份环位姿都带
// 底盘残差。因此"摆观测构型 → 0x16 → 三环"是不可分割的一段：三环没有位姿入口参数，
// 也没有替代入口（示教位姿 / 累计平均）。0x1B 到站段与 0x20 action=8 走同一份实现。
// 顺序（不得改序）：观测位姿 → 0x16 位置闭环 → 三环位姿一次建立。sid=0xFF 表示无站点。
static bool correct_align_and_rings(uint8_t sid, uint8_t flags, chassis_align_result_t *align_out) {
    if (align_out) { memset(align_out, 0, sizeof(*align_out)); align_out->code = 1; }
    // 事务进度打点（只读）：每一步进来打一行，卡在哪一步一眼可见。
    Bc_Note("TX  ", 0);   // 面包屑：事务步骤
    Serial.printf("[C] tx sid=%u step=observe @%lums\n",
                  (unsigned)sid, (unsigned long)millis());
    // ① 摆到 0x16 标定观测位姿（J/参考像素只在该位姿成立；漏了会"测不到环"）
    if (!correct_arm_observe()) {
        Serial.println("[A!] 三环入口：观测位姿摆位被拒");
        return false;
    }
    // ② 0x16 像素伺服（位置纠偏）+ 有站点 latch 时按站点标称重播种位置/odom
    Bc_Note("TX  ", 1);   // 面包屑：事务步骤
    Serial.printf("[C] tx sid=%u step=align16 @%lums\n", (unsigned)sid, (unsigned long)millis());
    chassis_align_result_t res;
    const bool in_band = Chassis_Correct_AlignStation(&res);
    if (align_out) *align_out = res;            // 成功/失败都交出去：桥侧要看到真实的 0x3B
    if (!in_band) {
        Serial.printf("[M!] 三环入口：精定位未进带 code=%u\n", (unsigned)res.code);
        return false;                          // AlignStation 内部已清站号
    }
    // ③ 本站三环位姿：环2 就地精定位（入口 = 0x16 观测构型）→ 环3 精定位（入口 = 环2 实测
    //    + 环心距 + 环线参考角）→ 环1 实测（递推种子 + scan + align）→ 三环共线等距自检/纠偏。结果写 getring 环表。
    Bc_Note("TX  ", 2);   // 面包屑：事务步骤
    Serial.printf("[C] tx sid=%u step=rings @%lums\n", (unsigned)sid, (unsigned long)millis());
    // 暂存区(5) 第二批时上一批物料会盖住环 ⇒ 允许用物料框替代环检出；其余站严格认环。
    const uint8_t allow_material = (sid == (uint8_t)ROUTE_ST_TEMP) ? 1u : 0u;
    // bit0 = 只认物料框（暂存区码垛批次）：环框一律不参与选框。
    const uint8_t material_only = (flags & 0x01u) ? 1u : 0u;
    if (material_only) {
        Serial.printf("[C] tx sid=%u 环位姿只认物料框（0x1B flags=0x%02X）\n",
                      (unsigned)sid, (unsigned)flags);
    }
    const bool established = arm_station_rings_establish(s_station_heading.ref_psi_deg, allow_material, material_only);
    if (sid == 0xFFu) return established;   // 调试入口：没有站点位姿 ⇒ 判不出补偿方向，保持原语义
    // ③' 环线补偿：建立失败、或建立起来但三环没全实测（锁错环/末端那一环无检出）⇒ 按诊断补一格再重做。
    if (!established || arm_station_rings_verified_mask() != 0x07u) {
        if (!correct_rings_shift_once(sid, flags, align_out)) {
            Serial.println("[A!] 三环入口：环线补偿后三环仍不齐");
            return false;
        }
    }
    return true;
}

// 0x20 action=8（三环位姿建立）的入口：与到站段的 ①②③ 同一份实现，但**不是到站**
// （不写站点 latch、不记"待离站纠正"）。0x16 会推动车 ⇒ 本次停靠的待离站纠正作废。
bool Chassis_Correct_RingsEntry(chassis_align_result_t *align_out) {
    if (!arm_is_calibrated()) {
        Serial.println("[A!] 三环入口：臂未校准，无法取真值");
        Map_ClearStationTarget();
        return false;
    }
    Chassis_Correct_CancelDepart();
    const uint32_t t0 = millis();
    if (!correct_align_and_rings(0xFFu, 0u, align_out)) return false;
    Serial.printf("[C] 三环入口 done(total=%lums)\n", (unsigned long)(millis() - t0));
    return true;
}

// ── 到站（0x1B 调用）：位置重锚 + 本站三环位姿 ──────────────────────────
// 顺序（**不得改序**）：观测位姿 → 0x16 位置闭环 → 三环位姿一次建立 → 记录待离站纠正。
// 为什么三环位姿在 0x16 之后：0x16 把车拉到站点精确位置，环位姿必须来自同一次停靠的
// 车体位姿；而且三环入口构型就是 0x16 的观测构型 ⇒ 环2 精定位的粗修最小。
bool Chassis_Correct_StationArrive(uint8_t station_id, uint8_t flags, chassis_align_result_t *align_out) {
    if (align_out) { memset(align_out, 0, sizeof(*align_out)); align_out->code = 0xFF; }
    route_station_t st;
    if (!Chassis_Station_Get(station_id, &st)) return false;
    // 站号 latch：0x16 靠它查该站标称位姿（无真值的站也记，供调试命令使用）。
    Map_NoteStationTarget(station_id);
    s_depart_pending = false;                   // 新到站：上一站未纠正的航向不再处理
    if (!st.has_ring) return true;              // 没有真值：没有可纠的东西，只管走
    if (!arm_is_calibrated()) {
        Serial.println("[A!] 站点事务：臂未校准，无法取真值");
        Map_ClearStationTarget();
        return false;
    }
    const uint32_t tx_t0 = millis();
    if (!correct_align_and_rings(station_id, flags, align_out)) {
        Map_ClearStationTarget();
        return false;
    }
    // ④ 记录"离站前要纠航向"：物理转身排在本站放料/回取之后（见头文件顺序说明）。
    s_depart_pending = true;
    s_depart_sid = station_id;
    Serial.printf("[C] tx sid=%u done(total=%lums) 待离站纠航向\n",
                  (unsigned)station_id, (unsigned long)(millis() - tx_t0));
    return true;
}

// ── 离站纠正：环2/环3 两点定线 → 航向真值 → 落基准 → 转身 → 落站点标称 ────
// 由 0x1B 入口调用（桥只发站号，不发坐标、不发锚定步骤）。没有待纠正的站点时
// 直接返回 true（普通站位/调试移动后的第一段都走这条）。
// 只纠一次：失败如实返回 false（调用方按失败中止本序列），不重试、不留待办。
void Chassis_Correct_CancelDepart(void) { s_depart_pending = false; }

bool Chassis_Correct_StationDepart(void) {
    if (!s_depart_pending) return true;
    const uint8_t sid = s_depart_sid;
    s_depart_pending = false;
    route_station_t st;
    if (!Chassis_Station_Get(sid, &st)) return false;
    float e_deg = 0.0f, h_true = 0.0f;
    if (!Chassis_Correct_MeasureHeading(st.heading_deg, &e_deg, &h_true, NULL, NULL)) {
        Serial.printf("[ST!] 离站纠正 sid=%u：航向量测不可用\n", (unsigned)sid);
        return false;
    }
    float x = 0.0f, y = 0.0f, h = 0.0f;
    Map_Pose(&x, &y, &h);
    Map_CalibrateHeading(x, y, h_true);                    // 先落航向基准（量测真值）
    if (!Chassis_TurnTo(st.heading_deg)) {
        Serial.printf("[C!] 离站纠正 sid=%u：转身被中止\n", (unsigned)sid);
        return false;
    }
    Map_CalibrateHeading(st.x_mm, st.y_mm, st.heading_deg); // 收尾：位置+航向落到站点标称
    Serial.printf("[C] 离站纠正 sid=%u e=%.2f° → (%.1f,%.1f,%.1f)\n",
                  (unsigned)sid, (double)e_deg,
                  (double)st.x_mm, (double)st.y_mm, (double)st.heading_deg);
    return true;
}