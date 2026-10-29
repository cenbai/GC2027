// Chassis_Correct.cpp — 到站纠偏（锚定）：位置偏移 + 航向偏移都纠回正确值
//
// 职责与契约见 Chassis_Correct.h。实现要点：
//   1) 只做顺序编排：观测位姿 → 0x16 → 0x20 → 0x17 → 0x06 → 0x08 → 收尾落基准；
//   2) 每一步都调既有已验证入口（Chassis_AlignRing / Station_Heading_* / arm 公开门面），
//      本文件不含几何、控制律或视觉换算；
//   3) 没真值的站点（has_ring=0）直接返回 true：没有可纠的东西；
//   4) 任何一步真实失败就如实返回 false（调用方发 ARRIVED(2)），不伪造到位、不重试。
// 单位：mm / 度 / ms。禁止：选路/速度决策、协议帧收发、重试/配额/稳定窗/失败分级。

#include "Chassis_Correct.h"

#include "app/breadcrumb.h"

#include <Arduino.h>
#include <math.h>
#include <string.h>

#include "Chassis_Config.h"
#include "Chassis_Route.h"
#include "Map.h"
#include "config/manip.h"        // ARM_RING_PITCH_MM（三环环心距）/ 安全深度 / 单轴速度
#include "est/Station_Heading.h"
#include "manip/arm/arm.h"

// 站点三环航向测量状态：参考线角 = 标定常量，开机装入；RAM，复位回常量。
static station_heading_t s_station_heading;

// 0x20 协议动作码（唯一来源 = 协议表：action 8 = LOCATE_RINGS 三环批量定位）。
// 本模块只引**协议值**，不引 arm 内部枚举（arm 模块 AGENTS：不得触碰内部头）。
#define ARM_ACT_LOCATE_RINGS 8u

void Chassis_Correct_Init(void) {
    Station_Heading_Init(&s_station_heading);   // 装 STATION_HEADING_REF_PSI_DEG 常量
}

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

// ── 0x17 的量测核 ────────────────────────────────────────────────────
bool Chassis_Correct_MeasureHeading(float target_deg, float *e_deg, float *h_true_deg,
                                    float *psi_deg, float *p32_mm, float *p21_mm,
                                    float *coll_mm) {
    if (!e_deg || !h_true_deg) return false;
    float px[3], py[3];
    const uint8_t n = Chassis_Correct_RingPoints(px, py);
    if (n < 3) {
        Serial.printf("[ST!] 三环定位不足：%u/3（不量测）\n", (unsigned)n);
        return false;
    }
    float psi = 0.0f, p32 = 0.0f, p21 = 0.0f, coll = 0.0f;
    if (!Station_Heading_Line(px, py, &psi, &p32, &p21, &coll)) {
        Serial.println("[ST!] 三环线退化（不量测）");
        return false;
    }
    if (fabsf(p32 - ARM_RING_PITCH_MM) > STATION_HEADING_PITCH_TOL_MM ||
        fabsf(p21 - ARM_RING_PITCH_MM) > STATION_HEADING_PITCH_TOL_MM ||
        coll > STATION_HEADING_COLLINEAR_TOL_MM) {
        Serial.printf("[ST!] 三环量测不合格 p32=%.1f p21=%.1f coll=%.1f（不量测）\n",
                      (double)p32, (double)p21, (double)coll);
        return false;
    }
    *e_deg = Station_Heading_Error(&s_station_heading, psi);
    *h_true_deg = Chassis_Wrap180(target_deg + *e_deg);
    if (psi_deg) *psi_deg = psi;
    if (p32_mm) *p32_mm = p32;
    if (p21_mm) *p21_mm = p21;
    if (coll_mm) *coll_mm = coll;
    Serial.printf("[ST] psi=%.2f ref=%.2f e=%.2f h_true=%.2f target=%.2f\n",
                  (double)psi, (double)s_station_heading.ref_psi_deg,
                  (double)*e_deg, (double)*h_true_deg, (double)target_deg);
    return true;
}

// ── 0x16 op0 的核：像素伺服 + 成功后位置重播种 ─────────────────────────
bool Chassis_Correct_AlignStation(chassis_align_result_t *res) {
    if (!res) return false;
    Chassis_AlignRing(res);
    const int meas_sid = Map_StationTarget();
    if (res->code == 0 && meas_sid >= 0) {
        route_station_t meas_st;
        if (Chassis_Route_Station((uint8_t)meas_sid, &meas_st)) {
            Map_Calibrate(meas_st.x_mm, meas_st.y_mm);
            Serial.printf("[M] 站点重锚 sid=%d z=(%.1f,%.1f)\n",
                          meas_sid, (double)meas_st.x_mm, (double)meas_st.y_mm);
            return true;
        }
        Serial.printf("[M!] 站号 %d 无效（站点表查不到），不重锚\n", meas_sid);
        return false;
    }
    if (res->code != 0) {
        // 精定位失败不重锚；同时清站号，避免后续误用该站目标。
        Map_ClearStationTarget();
        Serial.printf("[M!] 精定位未成功 code=%u，不重锚（站号已清）\n", (unsigned)res->code);
    }
    return false;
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
    // ③ 转臂（无位置反馈：与桥侧同一口径等机械响应）
    if (!arm_servo_set_deg(0, ALIGN_OBS_PSI_DEG)) return false;
    vTaskDelay(pdMS_TO_TICKS(500));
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
    // 这里若异常就如实返回 false —— 否则后面的 0x20 对中会把它当成 MOVE_FAIL、连真值都取不到。
    if (arm_axis_failed(0) || arm_axis_failed(1)) {
        Serial.printf("[A!] 观测位姿未到位：lift=%d ext=%d 现值 low=%.1f ret=%.1f\n",
                      (int)arm_axis_failed(0), (int)arm_axis_failed(1),
                      (double)arm_axis_mm(0), (double)arm_axis_mm(1));
        return false;
    }
    return true;
}

// ── 到站统一入口 ─────────────────────────────────────────────────────
bool Chassis_Correct_StationArrive(uint8_t station_id) {
    route_station_t st;
    if (!Chassis_Route_Station(station_id, &st)) return false;
    // 站号 latch：0x16 靠它查该站标称位姿（无真值的站也记，供调试命令使用）。
    Map_NoteStationTarget(station_id);
    if (!st.has_ring) return true;              // 没有真值：没有可纠的东西，只管走
    if (!arm_is_calibrated()) {
        Serial.println("[A!] 站点事务：臂未校准，无法取真值");
        Map_ClearStationTarget();
        return false;
    }
    // 事务进度打点（只读）：每一步进来打一行，卡在哪一步一眼可见（2026-10-29 实机卡死取证）
    const uint32_t tx_t0 = millis();
    Bc_Note("TX  ", 0);   // 面包屑：事务步骤
    Serial.printf("[C] tx sid=%u step=observe @%lums\n",
                  (unsigned)station_id, (unsigned long)millis());
    // ① 摆到 0x16 标定观测位姿（J/参考像素只在该位姿成立；漏了会"测不到环"）
    if (!correct_arm_observe()) {
        Serial.println("[A!] 站点事务：观测位姿摆位被拒");
        Map_ClearStationTarget();
        return false;
    }
    // ② 0x16 像素伺服（位置纠偏）+ 成功后按站点标称重播种位置/odom
    Bc_Note("TX  ", 1);   // 面包屑：事务步骤
    Serial.printf("[C] tx sid=%u step=align16 @%lums\n", (unsigned)station_id, (unsigned long)millis());
    chassis_align_result_t res;
    if (!Chassis_Correct_AlignStation(&res)) {
        Serial.printf("[M!] 站点事务：精定位未进带 code=%u\n", (unsigned)res.code);
        return false;                          // AlignStation 内部已清站号
    }
    // ③ 三环批量定位（航向真值来源）
    Bc_Note("TX  ", 2);   // 面包屑：事务步骤
    Serial.printf("[C] tx sid=%u step=locate20 @%lums\n", (unsigned)station_id, (unsigned long)millis());
    if (!arm_action_start(ARM_ACT_LOCATE_RINGS, 0)) {
        Serial.println("[A!] 站点事务：三环定位启动被拒");
        Map_ClearStationTarget();
        return false;
    }
    arm_action_wait();
    // ④ 量航向 → 声明基准（唯一写点之一）→ 物理转到站点航向
    Bc_Note("TX  ", 3);   // 面包屑：事务步骤
    Serial.printf("[C] tx sid=%u step=heading17 @%lums\n", (unsigned)station_id, (unsigned long)millis());
    float e_deg = 0.0f, h_true = 0.0f;
    if (!Chassis_Correct_MeasureHeading(st.heading_deg, &e_deg, &h_true,
                                        NULL, NULL, NULL, NULL)) {
        Map_ClearStationTarget();
        return false;
    }
    float x = 0.0f, y = 0.0f, h = 0.0f;
    Map_Pose(&x, &y, &h);
    Map_CalibrateHeading(x, y, h_true);
    if (!Chassis_TurnTo(st.heading_deg)) {
        Map_ClearStationTarget();
        return false;
    }
    // ⑤ 收尾：把基准落到站点标称（位置+航向一起，等价原 0x06 三参数那一步）
    Map_CalibrateHeading(st.x_mm, st.y_mm, st.heading_deg);
    Serial.printf("[C] tx sid=%u done total=%lums\n",
                  (unsigned)station_id, (unsigned long)(millis() - tx_t0));
    Serial.printf("[M] 站点事务完成 sid=%u e=%.2f° z=(%.1f,%.1f,%.1f)\n",
                  (unsigned)station_id, (double)e_deg,
                  (double)st.x_mm, (double)st.y_mm, (double)st.heading_deg);
    return true;
}
