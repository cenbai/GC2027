// ══ core0 规划流水线：Avoid（可通行通道）→ Route（通道内具体路径）→ Path（最终优化）══
// 为什么单独一个任务、且钉在 core0：
//   · core1 是实时运动域（2ms 控制拍、10ms 四轮刷新、CAN、臂控制拍）。规划 = 通道 BFS +
//     若干次 C2 编译/逐拍扫掠复核 —— 放在 core1 上会把 2ms 控制拍推后（规范 §四）。
//   · 所以规划整体挪到 core0（后台域，与雷达解析同级），core1 只做"投递 + 等结果"。
// 三层流水线（用户 2026-10-28 批准的 C 变体）：
//   ① Avoid：雷达点 + 固定静态块 → 可通行区域/通道（骨架 + 半宽），只回答"哪些空间可通行"；
//   ② Route：可通行通道 + 目标站点 → 唯一一套折线腿 wp/end_h/speed（90° 通道模板、
//      180° 站端 pivot；只沿通道，不选路）；
//   ③ Path ：折线腿 → C2 编译/时间参数化/速度·航向窗口/tail/真实逐拍扫掠最终优化与复核。
// 握手协议：单生产者（命令任务）/单消费者（本任务）
//   · 命令任务：填请求槽 → req_seq++ → 忙等 done_seq == req_seq → 拷结果 → 返回。
//   · 本任务：见 req_seq != done_seq ⇒ 拷请求 → 规划 → 填结果槽 → done_seq = 该 req_seq。
//   序号单调递增，天然丢弃"过期请求"，不需要队列、不需要清槽。
// **无超时判据、无重试**（规范 §一.2 禁令）：规划是有限次搜索，必然返回；失败由返回值
// 如实上报（调用方回 ARRIVED(2)）。这里没有看门狗、没有"等太久就放弃"。
#include <Arduino.h>

#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include <math.h>
#include <string.h>

#include "Chassis_Avoid.h"
#include "Chassis_Route.h"
#include "Chassis_Config.h"   // MOVE_SETTLE_MS / PATH_SPEED_DEFAULT_MM_S

#define ROUTE_TASK_CORE      0      // core0 = 后台域（core1 是实时运动域）
#define ROUTE_TASK_PRIO      2      // 与雷达/状态帧同级：耐抖动、不与运动域抢核
#define ROUTE_TASK_STACK     8192   // 规划用栈：请求/结果槽是静态；局部 plan/rp ≈2.6KB

// 请求/应答槽（单生产者/单消费者，靠序号握手，不加锁语义上的"互斥"）
static uint8_t        s_req_station;
static float          s_req_sx, s_req_sy, s_req_sh;
static avoid_obst_t   s_req_obs[16];
static uint8_t        s_req_n_obs;
static uint16_t       s_req_speed;

static chassis_path_plan_t s_plan_res;       // 结果槽
static bool           s_plan_res_ok;

static volatile uint32_t s_req_seq = 0;
static volatile uint32_t s_done_seq = 0;
static bool s_task_started = false;

static portMUX_TYPE s_route_mux = portMUX_INITIALIZER_UNLOCKED;

// ── 流水线：Avoid → Route → Path ─────────────────────────────────────────
// 返回 false = 不可行（out->reason 给原因，调用方回 ARRIVED(2)）；不做任何重试/兜底。
static bool route_task_plan(uint8_t station_id, float sx_mm, float sy_mm, float sh_deg,
                            const avoid_obst_t *obs, uint8_t n_obs,
                            uint16_t speed_mm_s, chassis_path_plan_t *out) {
    memset(out, 0, sizeof(*out));
    out->reason = 1;
    route_station_t st;
    if (!Chassis_Route_Station(station_id, &st)) return false;
    if (!isfinite(sx_mm) || !isfinite(sy_mm) || !isfinite(sh_deg)) return false;
    if (!obs) n_obs = 0;
    if (n_obs > 16) n_obs = 16;

    // 已在站内（Route 判据）：没有腿可执行；到站航向由 main 用既有 TurnTo 补齐。
    if (hypotf(sx_mm - st.x_mm, sy_mm - st.y_mm) <= ROUTE_STATION_OK_MM) {
        out->feasible = true;
        out->reason = 0;
        out->n_leg = 0;
        return true;
    }

    // ① Avoid：当前位姿 → 目标站点 的可通行通道（骨架 + 半宽，不含转向判断）
    avoid_channel_t ch;
    memset(&ch, 0, sizeof(ch));
    if (!Chassis_Avoid_BuildChannel(sx_mm, sy_mm, st.x_mm, st.y_mm, obs, n_obs, &ch)) {
        out->reason = 6;   // NO_PATH：无连通可通行路径
        return false;
    }

    // ② Route：通道内唯一一套折线腿（按"当前位姿最近站点"选预计算模板对）
    uint8_t from_st = 0;
    if (!Chassis_Route_NearestStation(sx_mm, sy_mm, &from_st)) {
        out->reason = 6;
        return false;
    }
    route_path_t rp;
    memset(&rp, 0, sizeof(rp));
    if (!Chassis_Route_Build(from_st, station_id, sx_mm, sy_mm, sh_deg,
                             &ch, obs, n_obs, speed_mm_s, &rp) || !rp.feasible) {
        out->reason = (rp.reason == 1) ? 1 : ((rp.reason == 2) ? 2 : 6);
        return false;
    }

    // ③ Path：逐腿最终优化（C2/速度·航向窗口/tail/真实逐拍 OBB 扫掠：外廊边 25mm、
    //    十字侧边 0 + 雷达 75mm）。腿起点按计划链式推进：首腿 = 当前位姿；后续腿 = 前腿末点。
    //    这条腿路是唯一的路，Path 任一条腿失败 ⇒ 如实失败；已编译成功的腿保留作诊断。
    chassis_path_obst_t pobs[16];
    for (uint8_t i = 0; i < n_obs; ++i) {
        pobs[i].x_mm = obs[i].x_mm;
        pobs[i].y_mm = obs[i].y_mm;
    }
    Chassis_Path_PlanReset(out);
    double lx = (double)sx_mm, ly = (double)sy_mm, lh = (double)sh_deg;
    for (uint8_t L = 0; L < rp.n_leg; ++L) {
        const route_leg_t *rl = &rp.leg[L];
        chassis_path_leg_t pl;
        memset(&pl, 0, sizeof(pl));
        if (!Chassis_Path_CompileLeg(&pl, rl->wp, rl->n_wp,
                                     (float)lx, (float)ly, (float)lh,
                                     rl->end_h_deg, rl->speed_mm_s, pobs, n_obs)) {
            memset(out, 0, sizeof(*out));
            out->reason = pl.reason ? pl.reason : 4;   // Path 如实给原因
            out->n_leg = L;                            // 已确认可行的腿数（诊断）
            return false;
        }
        Chassis_Path_PlanAddLeg(out, &pl);             // 腿列表 + 计划级诊断（Path 口径）
        lx = (double)rl->wp[rl->n_wp - 1].x_mm;
        ly = (double)rl->wp[rl->n_wp - 1].y_mm;
        lh = (double)pl.h_end_deg;
    }
    out->feasible = true;
    out->reason = 0;
    return true;
}

// ── 规划任务体 ────────────────────────────────────────────────────────────
static void route_task(void *) {
    for (;;) {
        if (s_req_seq != s_done_seq) {
            // 拷请求（这段时间命令任务在忙等，不会改请求槽）
            uint8_t sid;
            float sx, sy, sh;
            avoid_obst_t obs[16];
            uint8_t n_obs;
            uint16_t spd;
            const uint32_t seq = s_req_seq;
            taskENTER_CRITICAL(&s_route_mux);
            sid = s_req_station;
            sx = s_req_sx;
            sy = s_req_sy;
            sh = s_req_sh;
            n_obs = s_req_n_obs;
            memcpy(obs, s_req_obs, sizeof(avoid_obst_t) * (size_t)n_obs);
            spd = s_req_speed;
            taskEXIT_CRITICAL(&s_route_mux);

            chassis_path_plan_t plan;
            const bool ok = route_task_plan(sid, sx, sy, sh, obs, n_obs, spd, &plan);

            taskENTER_CRITICAL(&s_route_mux);
            s_plan_res = plan;
            s_plan_res_ok = ok;
            s_done_seq = seq;               // 应答：done 追上 req（单写者 ⇒ 无需再校验）
            taskEXIT_CRITICAL(&s_route_mux);
        }
        vTaskDelay(1);                      // 1 tick 轮询：规划按请求触发，不占 CPU 常驻
    }
}

bool Chassis_RouteTask_Start(void) {
    if (s_task_started) return true;
    s_req_seq = 0;
    s_done_seq = 0;
    memset(&s_plan_res, 0, sizeof(s_plan_res));
    s_plan_res_ok = false;
    // 钉 core0：规划是耐抖动后台计算，不能占 core1 的实时域（规范 §四）
    if (xTaskCreatePinnedToCore(route_task, "route", ROUTE_TASK_STACK, NULL,
                                ROUTE_TASK_PRIO, NULL, ROUTE_TASK_CORE) != pdPASS) {
        return false;
    }
    s_task_started = true;
    return true;
}

bool Chassis_RouteTask_Plan(uint8_t station_id, float sx_mm, float sy_mm, float sh_deg,
                            const avoid_obst_t *obs, uint8_t n_obs,
                            uint16_t speed_mm_s, chassis_path_plan_t *out) {
    if (!out) return false;
    if (!s_task_started) {
        // 任务没起来 = 初始化顺序错了（setup 里 Chassis_RouteTask_Start 必须在命令链路前）。
        // 如实返回失败，不在调用线程里偷偷算（那会占 core1 实时域，掩盖初始化缺陷）。
        memset(out, 0, sizeof(*out));
        out->reason = 1;
        return false;
    }
    if (n_obs > 16) n_obs = 16;
    if (!obs) n_obs = 0;

    // 填请求槽 → 递增序号（发布点）。命令任务是唯一生产者，所以不需要 CAS。
    taskENTER_CRITICAL(&s_route_mux);
    s_req_station = station_id;
    s_req_sx = sx_mm;
    s_req_sy = sy_mm;
    s_req_sh = sh_deg;
    s_req_n_obs = n_obs;
    if (n_obs) memcpy(s_req_obs, obs, sizeof(avoid_obst_t) * (size_t)n_obs);
    s_req_speed = speed_mm_s;
    ++s_req_seq;
    const uint32_t want = s_req_seq;
    taskEXIT_CRITICAL(&s_route_mux);

    // 忙等应答：规划是有限次搜索必然返回，所以这里没有超时判据（规范 §一.2）。
    while (s_done_seq != want) {
        vTaskDelay(1);
    }
    taskENTER_CRITICAL(&s_route_mux);
    *out = s_plan_res;
    const bool ok = s_plan_res_ok;
    taskEXIT_CRITICAL(&s_route_mux);
    return ok;
}
