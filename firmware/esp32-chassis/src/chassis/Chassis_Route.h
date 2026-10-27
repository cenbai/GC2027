#ifndef CHASSIS_CHASSIS_ROUTE_H
#define CHASSIS_CHASSIS_ROUTE_H

#include <stdbool.h>
#include <stdint.h>

#include "Chassis_Avoid.h"   // 可通行通道/障碍口径唯一来源
#include "Chassis_Path.h"    // chassis_wp_t / 最终计划类型

// ══ 站间具体路径（路来源 = Avoid 通道 + 站对模板；腿级可执行性在本层生成）══
// 三层架构（用户 2026-10-28 定案）：Avoid（哪些空间可通行）→ **Route（本模块：唯一一套折线腿，
//   含腿级可执行性：转向窗口 w0/w1、末段 tail、到站跟踪限速 speed_eff、G1/轮加速度/真实扫掠
//   裁定、相邻腿合并）** → Path（逐腿最终编译/扫掠复核；不重新猜窗口）。
// 路来源（C 变体，2026-10-28 批准）：90° 站对 = 预计算通道模板；180°（原料<->粗加工）=
//   站端 pivot（站端转向段 + x=1200 直行）。转向点只允许落在该折线的「45° 包络安全且不在
//   中央十字通行区」的连续弧长窗口内（rt_find_windows 口径），不做候选选路、不跨障碍。
// 禁止：节点图/5×5、T/S 双空间 cell 图/Dijkstra、候选选路；运行时安全网/重试/超时。
// 纯逻辑：无堆、无 STL、无动态内存、无状态机；不可行如实返回 false（reason）。
// 坐标/单位：场地系 x 右（正东）、y 下（正南），原点左上，场地 2400×2400mm；mm / deg。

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
#define ROUTE_CAR_HALF_MM    150.0f                  // 车体半宽（外接正方形口径）
#define ROUTE_OBST_R_MM      75.0f                   // 点障碍膨胀余量（R_OBJ25+R_SIGMA25+R_SAFE25）
#define ROUTE_STATION_OK_MM  40.0f                   // 起点距站点的"已在站内"判据（省掉空腿）
#define ROUTE_ST_SOFT_MM     20.0f                   // 站点标称点雷达软余量容差（超出即不可达）
#define ROUTE_ST_ZONE_MM     150.0f                  // 站点声明区半宽（= 车体半宽）
#define ROUTE_ST_ZONE_DEG    1.0f                    // 站点声明区航向容差
#define ROUTE_WIN_S_MIN_MM   2.0f                    // 旋转窗口 45° 包络余量下限（G8 生产要求）

typedef struct { float x_mm, y_mm, heading_deg; } route_station_t;
typedef avoid_obst_t route_obst_t;                                 // 场地系点障碍（雷达；与 Avoid 同布局）
typedef struct { float x0_mm, y0_mm, x1_mm, y1_mm; } route_zone_t; // 站点声明区（±ZONE 方形）

// 折线腿契约（Route 的唯一输出）：腿级可执行性字段必须随腿下发，执行端/RouteTask 直接使用，
// Path 不再重新猜窗口（否则到站航向/宽区转向窗口会丢）。
typedef struct {
    uint8_t      n_wp;                            // 2..CHASSIS_PATH_MAX_WP（不产出 1 点腿）
    chassis_wp_t wp[CHASSIS_PATH_MAX_WP];         // 场地系点位（不含起点；末点 = 到站位置）
    float        end_h_deg;                       // 到站航向；NAN = 本腿不做航向变化（中间腿）
    uint16_t     speed_mm_s;                      // 实际生效腿速 speed_eff（到站跟踪约束可能下调）
    float        w0;                              // 转向窗口起点（占该腿弧长比例）
    float        w1;                              // 转向窗口终点（占该腿弧长比例）
    float        tail_mm;                         // 末段直线入位长度（该段内航向恒定）
    float        dur_s;                           // 该腿编译时长（BuildToW，含 window/tail）
    float        len_mm;                          // 折线长度
    float        wheel_acc_ratio;                 // 轮加速度需求/上限（<=1 = 不触发逆解限幅）
    float        rot_w_pk_dps;                    // 旋转 ω 峰值（有符号；0 = 无旋转）
    float        win_s_min_mm;                    // 旋转窗口 45° 包络最小余量（G8）
    float        win_len_mm;                      // 旋转窗口弧长
    float        min_margin_mm;                   // 本腿真实扫掠最小余量（判据口径，>=0 合规）
    float        min_static_margin_mm;            // 静态块物理最小间距（诊断）
} route_leg_t;

typedef struct {
    bool        feasible;
    uint8_t     reason;      // 0=OK 1=NO_ROUTE 2=BAD_START 3=BAD_STATION 4=GEOMETRY
                             // 5=NO_CHANNEL 6=NO_ROT_SPACE
    uint8_t     n_leg;
    route_leg_t leg[ROUTE_MAX_LEG];
    float       est_s;       // 逐腿编译时长 + 每腿停车收尾（MOVE_SETTLE_MS）
    float       est_len_mm;  // 折线总长
    float       min_margin_mm;  // 各腿真实扫掠最小余量
    // ── 起点偏移/可行化诊断（只读；供任务层/台架判断是否需视觉量测 + 0x06 重锚）──
    uint8_t     start_zone_sid;   // 最近站点 ID（0xFF = 无关联）
    uint8_t     start_in_zone;    // 1 = 以该站点声明区接受（容差内的真实起始状态）
    float       start_dx_mm;
    float       start_dy_mm;
    float       start_dh_deg;
    float       start_legalize_mm;   // 规划起点 P 相对实际起点的位移（mm，0 = 起点本身严格可行）
    float       start_plan_x_mm;
    float       start_plan_y_mm;
} route_plan_t;

// 站点表 / 站点声明区查询（越界返回 false）。
bool Chassis_Route_Station(uint8_t station_id, route_station_t *out);
bool Chassis_Route_StationZone(uint8_t station_id, route_zone_t *out);

// 距 (x_mm,y_mm) 最近的站点 ID（确定性；用于"当前位姿所在站"推断模板对）。
bool Chassis_Route_NearestStation(float x_mm, float y_mm, uint8_t *station_id);

// 通道内具体路径（唯一一套折线腿，含腿级可执行性）。
//   from_station_id：当前位姿最近站点（模板对左端）；to_station_id：目标站点。
//   channel：Avoid 输出的可通行通道（骨架+半宽）；用于模板被雷达挡住时回退到通道骨架，
//            以及模板点的可通行校验（不在这里做选路）。
//   (sx,sy,sh)：当前位姿；speed_mm_s：腿速上限（0 = PATH_SPEED_DEFAULT_MM_S）。
// 返回 false = 不可行（out->reason）；不编 C2/不重试/不兜底。
bool Chassis_Route_Plan(uint8_t from_station_id, uint8_t to_station_id,
                        float sx_mm, float sy_mm, float sh_deg,
                        const avoid_channel_t *channel,
                        const route_obst_t *obs, uint8_t n_obs,
                        uint16_t speed_mm_s, route_plan_t *out);

// ══ 规划任务（core0）：Avoid（可通行通道）→ Route（腿级可执行路径）→ Path（逐腿编译/复核）══
// 命令任务（core1）投递请求 → core0 规划任务后台算 → 命令任务取结果。
// 只做投递/取结果，不做运动、不碰串口；等待方忙询 + vTaskDelay(1)，**无超时判据**
// （规划是有限次搜索，必然返回；失败由返回值如实上报，调用方回 ARRIVED(2)）。
bool Chassis_RouteTask_Start(void);
bool Chassis_RouteTask_Plan(uint8_t station_id, float sx_mm, float sy_mm, float sh_deg,
                            const avoid_obst_t *obs, uint8_t n_obs,
                            uint16_t speed_mm_s, chassis_path_plan_t *out);

#endif // CHASSIS_CHASSIS_ROUTE_H
