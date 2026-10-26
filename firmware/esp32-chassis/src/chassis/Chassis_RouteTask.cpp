// ══ core0 规划任务：命令任务（core1）投递请求 → 本任务后台算腿序列 → 命令任务取结果 ══
// 为什么单独一个任务、且钉在 core0：
//   · core1 是实时运动域（2ms 控制拍、10ms 四轮刷新、CAN、臂控制拍）。规划是有限次
//     Dijkstra + 若干次扫掠复核，单次可达数毫秒到数十毫秒 —— 放在 core1 上会把 2ms
//     控制拍推后，直接损失控制精度（规范 §四）。
//   · 所以规划整体挪到 core0（后台域，与雷达解析同级），core1 只做"投递 + 等结果"。
// 握手协议：单生产者（命令任务）/单消费者（本任务）
//   · 命令任务：填请求槽 → req_seq++ → 忙等 done_seq == req_seq → 拷结果 → 返回。
//   · 本任务：见 req_seq != done_seq ⇒ 拷请求 → 规划 → 填结果槽 → done_seq = 该 req_seq。
//   序号单调递增，天然丢弃"过期请求"，不需要队列、不需要清槽。
// **无超时判据、无重试**（规范 §一.2 禁令）：规划是有限次搜索，必然返回；失败由
// Chassis_Route_Plan 的布尔结果如实上报（调用方回 ARRIVED(2)）。这里没有看门狗、
// 没有"等太久就放弃"——那正是禁项。
// 序号用 32 位 volatile + 极端区保护：单写者模型下 volatile 已足够，但为跨核可见性
// 仍然用 portMUX 保护槽体（请求/结果结构体含数组，非原子）。
#include <Arduino.h>

#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include <string.h>

#include "Chassis_Route.h"
#include "Chassis_Config.h"   // ROUTE_MEASURE_ROAD_OUTER（测量专线开关）

#define ROUTE_TASK_CORE      0      // core0 = 后台域（core1 是实时运动域）
#define ROUTE_TASK_PRIO      2      // 与雷达/状态帧同级：耐抖动、不与运动域抢核
#define ROUTE_TASK_STACK     8192   // 规划用栈：两个 route_plan_t（~1.5KB）+ 局部折线/图数组

// 请求/应答槽（单生产者/单消费者，靠序号握手，不加锁语义上的"互斥"）
static uint8_t        s_req_station;
static float          s_req_sx, s_req_sy, s_req_sh;
static route_obst_t   s_req_obs[16];
static uint8_t        s_req_n_obs;
static uint16_t       s_req_speed;
static float          s_req_gdx, s_req_gdy;   // 目标点补偿（有向腿学习；0,0 = 名义）
static uint8_t        s_req_road;            // 路线（AUTO/OUTER；测量专线用）

static route_plan_t   s_route_res;           // 结果槽
static bool           s_route_res_ok;

static volatile uint32_t s_req_seq = 0;
static volatile uint32_t s_done_seq = 0;
static bool s_task_started = false;

static portMUX_TYPE s_route_mux = portMUX_INITIALIZER_UNLOCKED;

// ── 规划任务体 ────────────────────────────────────────────────────────────
static void route_task(void *) {
    for (;;) {
        if (s_req_seq != s_done_seq) {
            // 拷请求（这段时间命令任务在忙等，不会改请求槽）
            uint8_t sid;
            float sx, sy, sh;
            route_obst_t obs[16];
            uint8_t n_obs;
            uint16_t spd;
            float gdx, gdy;
            uint8_t road;
            const uint32_t seq = s_req_seq;
            taskENTER_CRITICAL(&s_route_mux);
            sid = s_req_station;
            sx = s_req_sx;
            sy = s_req_sy;
            sh = s_req_sh;
            n_obs = s_req_n_obs;
            memcpy(obs, s_req_obs, sizeof(route_obst_t) * (size_t)n_obs);
            spd = s_req_speed;
            gdx = s_req_gdx;
            gdy = s_req_gdy;
            road = s_req_road;
            taskEXIT_CRITICAL(&s_route_mux);

            route_plan_t plan;
            // 目标点补偿是显式入参（纯函数契约，无静态状态）⇒ 在哪个线程算都一样。
            const bool ok = Chassis_Route_PlanEx(sid, sx, sy, sh, obs, n_obs, spd,
                                                 gdx, gdy, road, &plan);

            taskENTER_CRITICAL(&s_route_mux);
            s_route_res = plan;
            s_route_res_ok = ok;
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
    memset(&s_route_res, 0, sizeof(s_route_res));
    s_route_res_ok = false;
    // 钉 core0：规划是耐抖动后台计算，不能占 core1 的实时域（规范 §四）
    if (xTaskCreatePinnedToCore(route_task, "route", ROUTE_TASK_STACK, NULL,
                                ROUTE_TASK_PRIO, NULL, ROUTE_TASK_CORE) != pdPASS) {
        return false;
    }
    s_task_started = true;
    return true;
}

bool Chassis_RouteTask_PlanEx(uint8_t station_id, float sx_mm, float sy_mm, float sh_deg,
                              const route_obst_t *obs, uint8_t n_obs,
                              uint16_t speed_mm_s, float goal_dx_mm, float goal_dy_mm,
                              route_plan_t *out) {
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
    if (!isfinite(goal_dx_mm)) goal_dx_mm = 0.0f;
    if (!isfinite(goal_dy_mm)) goal_dy_mm = 0.0f;

    // 填请求槽 → 递增序号（发布点）。命令任务是唯一生产者，所以不需要 CAS。
    taskENTER_CRITICAL(&s_route_mux);
    s_req_station = station_id;
    s_req_sx = sx_mm;
    s_req_sy = sy_mm;
    s_req_sh = sh_deg;
    s_req_n_obs = n_obs;
    if (n_obs) memcpy(s_req_obs, obs, sizeof(route_obst_t) * (size_t)n_obs);
    s_req_speed = speed_mm_s;
    s_req_gdx = goal_dx_mm;
    s_req_gdy = goal_dy_mm;
    // 测量专线开关：编译期常量（不新增协议帧）。0 = 赛时自由选路（默认）。
    s_req_road = (uint8_t)(ROUTE_MEASURE_ROAD_OUTER ? ROUTE_ROAD_OUTER : ROUTE_ROAD_AUTO);
    ++s_req_seq;
    const uint32_t want = s_req_seq;
    taskEXIT_CRITICAL(&s_route_mux);

    // 忙等应答：规划是有限次搜索必然返回，所以这里没有超时判据（规范 §一.2）。
    while (s_done_seq != want) {
        vTaskDelay(1);
    }
    taskENTER_CRITICAL(&s_route_mux);
    *out = s_route_res;
    const bool ok = s_route_res_ok;
    taskEXIT_CRITICAL(&s_route_mux);
    return ok;
}

// 兼容入口：无目标补偿（名义目标）。学习表为空时行为与原调用完全一致。
bool Chassis_RouteTask_Plan(uint8_t station_id, float sx_mm, float sy_mm, float sh_deg,
                            const route_obst_t *obs, uint8_t n_obs,
                            uint16_t speed_mm_s, route_plan_t *out) {
    return Chassis_RouteTask_PlanEx(station_id, sx_mm, sy_mm, sh_deg, obs, n_obs,
                                    speed_mm_s, 0.0f, 0.0f, out);
}