// Chassis_Avoid_Radar.cpp — Avoid 的雷达适配层（模块内唯一消费 radar_obst 的文件）
//
// 职责：把 radar_obst 的点表取成 avoid_obst_t[] **可信快照**，再交给无依赖的纯逻辑核。
// 为什么这里要承担"可信度"这一层（对照桥侧 app/planner.py 的验证过的做法）：
//   1) 静态块回波去重（planner.py _dedupe_static_block_obstacles）：四角块是实体、不可绕行，
//      静态几何已按车体半宽参与判据；雷达扫到块面会把反射点当障碍上报，若再按 CSO 二次外扩，
//      会把块旁本可通行的走廊封掉（2026-10-25 桥侧现场 60s 内 4 个 plan_id；2026-10-29 主机实测
//      一个块回波就让 7->3 变成 7 节点大绕行）。判据：点落在块矩形外扩 25mm 反射带内 ⇒ 只可能是块面反射。
//   2) 只增不减并集（planner.py K6 裁决）：障碍赛时不变，**空批次不得让已发现的障碍消失**。
//      2026-10-29 实机保底 8/8 跑完却没绕行，原因就是规划那一刻发布表是空的 ⇒ 被当成"无障碍"。
//   3) 场外投影（planner.py _filter_obstacles）：质心投影回场地内，贴边结构不丢信息。
// 禁止：在本文件写几何/选路/判据（那些归 Chassis_Avoid.cpp 与 PointPassable）；
//      **不改 Avoid 的输出**（节点序列/通道格式与数值都不许因本层而变）。
// 除本文件外，任何模块不得 include radar_obst.h 或调用 radar_obst_count/get。
#include "Chassis_Avoid_Radar.h"

#include <math.h>
#include <stddef.h>   // NULL

#include "radar_obst.h"

#define AVOID_RADAR_UNION_N     AVOID_RADAR_MAX_OBS   // 只增不减并集容量
#define AVOID_RADAR_DEDUPE_MM   25.0f                 // 块面反射带（与 planner.py R_SIGMA 同口径）

// 静态四角块（与 Chassis_Avoid.cpp 的 AV_BLK 同几何；去重只认固件已建模的静态几何，避免口径分叉）
typedef struct { float x0, y0, x1, y1; } av_radar_rect_t;
static const av_radar_rect_t s_block[4] = {
    {550.0f, 550.0f, 1000.0f, 1000.0f},
    {1400.0f, 550.0f, 1850.0f, 1000.0f},
    {550.0f, 1400.0f, 1000.0f, 1850.0f},
    {1400.0f, 1400.0f, 1850.0f, 1850.0f},
};

static avoid_obst_t s_union[AVOID_RADAR_UNION_N];   // 只增不减的规划集
static uint8_t      s_n = 0;
static uint8_t      s_last_batch = 0;              // 最近一次雷达发布表的点数（诊断用）

// 点是否落在某个四角块的外扩反射带内
static bool on_block_reflection(float x, float y) {
    for (int i = 0; i < 4; ++i) {
        const av_radar_rect_t *b = &s_block[i];
        if (x >= b->x0 - AVOID_RADAR_DEDUPE_MM && x <= b->x1 + AVOID_RADAR_DEDUPE_MM &&
            y >= b->y0 - AVOID_RADAR_DEDUPE_MM && y <= b->y1 + AVOID_RADAR_DEDUPE_MM) {
            return true;
        }
    }
    return false;
}

// 场地内投影（0..2400）
static float clip_field(float v) {
    if (v < 0.0f) return 0.0f;
    if (v > 2400.0f) return 2400.0f;
    return v;
}

void Chassis_Avoid_RadarCapture(void) {
    const uint8_t total = radar_obst_count();
    s_last_batch = total;
    // 只增不减：新点并入并集，已有的点永不因"这批没扫到"而被删（K6）
    for (uint8_t i = 0; i < total && s_n < AVOID_RADAR_UNION_N; ++i) {
        int32_t fx = 0, fy = 0;
        if (!radar_obst_get(i, &fx, &fy, NULL, NULL, NULL, NULL)) continue;
        const float x = clip_field((float)fx);
        const float y = clip_field((float)fy);
        if (on_block_reflection(x, y)) continue;       // 块面反射：静态几何已计过，不重复计
        bool dup = false;
        for (uint8_t k = 0; k < s_n; ++k) {             // 同一障碍不重复入集（150mm 身份门限）
            const float dx = s_union[k].x_mm - x;
            const float dy = s_union[k].y_mm - y;
            if (dx * dx + dy * dy <= 150.0f * 150.0f) { dup = true; break; }
        }
        if (dup) continue;
        s_union[s_n].x_mm = x;
        s_union[s_n].y_mm = y;
        ++s_n;
    }
}

uint8_t Chassis_Avoid_RadarCount(void) { return s_n; }

uint8_t Chassis_Avoid_RadarBatchCount(void) { return s_last_batch; }

void Chassis_Avoid_RadarClear(void) { s_n = 0; s_last_batch = 0; }

bool Chassis_Avoid_RadarRebuildFromBatch(void) {
    if (radar_obst_count() == 0) return false;   // 发布表空：没有可复议的画面
    Chassis_Avoid_RadarClear();
    Chassis_Avoid_RadarCapture();
    return s_n > 0;
}

bool Chassis_Avoid_BuildChannelRadar(float sx_mm, float sy_mm, float gx_mm, float gy_mm,
                                     avoid_channel_t *out) {
    return Chassis_Avoid_BuildChannel(sx_mm, sy_mm, gx_mm, gy_mm, s_union, s_n, out);
}

bool Chassis_Avoid_PlanRouteRadar(uint8_t start_node, uint8_t goal_node, avoid_route_t *out) {
    return Chassis_Avoid_PlanRoute(start_node, goal_node, s_union, s_n, out);
}
