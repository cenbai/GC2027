#ifndef CHASSIS_CHASSIS_ROUTE_H
#define CHASSIS_CHASSIS_ROUTE_H

#include <stdbool.h>
#include <stdint.h>

#include "Chassis_Avoid.h"   // 可通行通道/障碍口径唯一来源
#include "Chassis_Path.h"    // chassis_wp_t / 最终计划类型

// ══ 通道内具体路径（场地级，纯逻辑，可主机测试）══
// 职责：给定 Avoid 输出的**可通行通道（几何+半宽）**与目标站点，在通道内给出**唯一一套**
//   具体折线腿（wp/end_h/speed），供 Path 做 C2/时间参数化/窗口/tail/真实扫掠最终优化。
// 实现口径（用户 2026-10-28 批准的 C 变体）：
//   · 90° 段：使用**预计算通道模板**（通道内可通行解，1 腿/段）；
//   · 180° 段（原料区<->粗加工）：严格单路"站端 pivot + 直行"（2 腿：站端 320mm 转向段
//     end_h=到站航向 + 直行段 end_h=NAN），路径 = x=1200 直线，不做外带绕行；
//   · 模板必须逐点/逐段通过 Chassis_Avoid_PointPassable（通道内、不穿障碍），否则等价回退到
//     通道骨架折线（仍只沿通道，不选路）；全部不可行如实返回 false（不重试/不兜底）。
// 禁止：节点图/节点索引、雷达封点/断路/BFS 选路（Avoid 的职责）、C2/窗口/tail/扫掠复核（Path）。
// 纯逻辑：无堆、无 STL、无动态内存、无状态机。
// 坐标/单位：场地系 x 右正、y 下正，原点左上，场地 2400×2400mm；mm / deg。

// ── 站点 ID（唯一来源；桥 app/params.py 的 STATION_POS_MM / STATION_ARRIVAL_HEADING_DEG 同值）──
typedef enum {
    ROUTE_ST_DOCK1 = 0,   // 启停区1 (2250,150)  航向 180
    ROUTE_ST_DOCK2 = 1,   // 启停区2 (2250,2250) 航向 180
    ROUTE_ST_QR    = 2,   // 二维码  (2200,1200) 航向 90（朝南；用户事实 2026-10-25）
    ROUTE_ST_RAW   = 3,   // 原料区  (1200,180)  航向 180
    ROUTE_ST_ROUGH = 4,   // 粗加工  (1200,2050) 航向 0（用户事实 2026-10-26）
    ROUTE_ST_TEMP  = 5,   // 暂存区  (350,1200)  航向 90（用户事实 2026-10-26）
    ROUTE_ST_COUNT
} route_station_id_t;

#define ROUTE_MAX_LEG        CHASSIS_PATH_MAX_LEG    // 一次 GOTO_STATION 的最大腿数（与 Path 同）
#define ROUTE_FIELD_MM       2400.0f                 // 场地边长（mm）
#define ROUTE_STATION_OK_MM  40.0f                   // 起点距目标站点的"已在站内"判据（省掉空腿）
#define ROUTE_TPL_MAX_WP     CHASSIS_PATH_MAX_WP

typedef struct { float x_mm, y_mm, heading_deg; } route_station_t;

// 折线腿契约（Route 的唯一输出；Path 消费）
typedef struct {
    uint8_t      n_wp;                            // 2..CHASSIS_PATH_MAX_WP
    chassis_wp_t wp[CHASSIS_PATH_MAX_WP];         // 场地系点位（不含起点；末点 = 到站位置）
    float        end_h_deg;                       // 到站航向；NAN = 本腿不做航向变化（中间腿）
    uint16_t     speed_mm_s;                      // 该腿速度上限（0 = 默认）
} route_leg_t;

typedef struct {
    bool        feasible;
    uint8_t     reason;      // 0=OK 1=BAD_INPUT 2=TOO_MANY_LEG 3=NO_CHANNEL 4=TEMPLATE_BLOCKED
    uint8_t     n_leg;
    route_leg_t leg[ROUTE_MAX_LEG];
    float       total_len_mm;   // 折线总长（含起点->首点）
} route_path_t;

// 站点表查询（越界返回 false）。
bool Chassis_Route_Station(uint8_t station_id, route_station_t *out);

// 距 (x_mm,y_mm) 最近的站点 ID（6 站点等距取小 ID；确定性；无需状态）。
bool Chassis_Route_NearestStation(float x_mm, float y_mm, uint8_t *station_id);

// 通道内具体路径：
//   from_station_id：当前位姿最近的站点（决定预计算模板对）；
//   to_station_id  ：目标站点（到站坐标/航向）；
//   channel        ：Avoid 输出的可通行通道（含 reason==AVOID_OK 才有效）；
//   obs/n_obs      ：雷达点障碍（逐点/逐段通道校验；不在这里做选路）。
// 返回 false = 不可行（out->reason 给原因）。不编 C2、不算窗口——那是 Path 的职责。
bool Chassis_Route_Build(uint8_t from_station_id, uint8_t to_station_id,
                         float sx_mm, float sy_mm, float sh_deg,
                         const avoid_channel_t *channel,
                         const avoid_obst_t *obs, uint8_t n_obs,
                         uint16_t speed_mm_s, route_path_t *out);

// ══ 规划任务（core0）：Avoid（可通行通道）→ Route（通道内具体路径）→ Path（最终优化）══
// 命令任务（core1）投递请求 → core0 规划任务后台算 → 命令任务取结果。
// 只做投递/取结果，不做运动、不碰串口；等待方忙询 + vTaskDelay(1)，**无超时判据**
// （规划是有限次搜索，必然返回；失败由返回值如实上报，调用方回 ARRIVED(2)）。
// 单生产者/单消费者握手：req_seq 递增 → 任务处理 → done_seq 追上。
bool Chassis_RouteTask_Start(void);
bool Chassis_RouteTask_Plan(uint8_t station_id, float sx_mm, float sy_mm, float sh_deg,
                            const avoid_obst_t *obs, uint8_t n_obs,
                            uint16_t speed_mm_s, chassis_path_plan_t *out);

#endif // CHASSIS_CHASSIS_ROUTE_H
