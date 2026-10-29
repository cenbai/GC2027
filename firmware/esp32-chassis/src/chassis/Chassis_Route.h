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
//
// ── 腿集择优（F1，2026-10-28 批准）────────────────────────────────────────
// **"腿集择优"是同一唯一折线的两种合法切分之间按 Path 编译时长择优，不是候选选路**：
//   · 比较对象只有两个：① 整条单腿（仅到站航向差 <179.5° 才试；180° 固定走模板 pivot）；
//     ②/③ 模板内点/探针窗切分腿集。**同一条折线**，两种切法，不生成不同路径、
//     不做评分/绕行/BFS/候选框架，Route 仍然只产出一条折线（腿数/每腿点位是唯一输出）。
//   · 判据 = Path 最终裁定：候选腿集必须逐腿通过 Chassis_Path_CompileLegToW 且
//     真实扫掠余量 ≥ −RT_EPS_MM，失败者直接弃；通过的按 Path 编译总时长取优，
//     容差 RT_MERGE_TOL_S（时长相近时保留先到的少停走方案，避免边界处频繁翻转）。
//   · 不变：速度、窗口 w0/w1、tail、几何折线、静态块/十字区判据、Path 的最终裁定权
//     全部照旧——本层只决定"这条折线切成几条腿/在哪切"。
// 坐标/单位：场地系 x 右（正东）、y 下（正南），原点左上，场地 2400×2400mm；mm / deg。

// ── 站点 ID（唯一来源；桥 app/params.py 的 STATION_POS_MM / STATION_ARRIVAL_HEADING_DEG 同值）──
typedef enum {
    ROUTE_ST_DOCK1 = 0,   // 启停区1 (2250,150)  航向 180
    ROUTE_ST_DOCK2 = 1,   // 启停区2 (2250,2250) 航向 180
    ROUTE_ST_QR    = 2,   // 二维码  (2050,1200) 航向 90（朝南；用户事实 2026-10-28）
    ROUTE_ST_RAW   = 3,   // 原料区  (1200,350)  航向 180（用户事实 2026-10-28）
    ROUTE_ST_ROUGH = 4,   // 粗加工  (1200,2050) 航向 0（用户事实 2026-10-26）
    ROUTE_ST_TEMP  = 5,   // 暂存区  (350,1200)  航向 90（用户事实 2026-10-26）
    ROUTE_ST_COUNT
} route_station_id_t;

#define ROUTE_MAX_LEG        CHASSIS_PATH_MAX_LEG    // 一次 GOTO_STATION 的最大腿数（与 Path 同）
#define ROUTE_FIELD_MM       2400.0f                 // 场地边长（mm）
#define ROUTE_CAR_HALF_MM    150.0f                  // 车体半宽（外接正方形口径）
#define ROUTE_STATION_OK_MM  40.0f                   // 起点距站点的"已在站内"判据（省掉空腿）
#define ROUTE_ST_SOFT_MM     20.0f                   // 起点可行化容差：标称点不可行时的最大挪位（mm）
#define ROUTE_ST_ZONE_MM     150.0f                  // 站点声明区半宽（= 车体半宽）
#define ROUTE_ST_ZONE_DEG    1.0f                    // 站点声明区航向容差
#define ROUTE_WIN_S_MIN_MM   2.0f                    // 旋转窗口 45° 包络余量下限（G8 生产要求）

// 站点表条目。has_ring = 该站有环真值（能锚定：像素纠位置 + 三环纠航向）；
// 没有真值的站点到站后不做任何"纠偏"——没有真值就没有可纠的东西（用户 2026-10-29 裁决）。
typedef struct {
    float   x_mm, y_mm, heading_deg;
    uint8_t has_ring;
} route_station_t;
typedef struct { float x0_mm, y0_mm, x1_mm, y1_mm; } route_zone_t; // 站点声明区（±ZONE 方形）

// 折线腿契约（Route 的唯一输出）：腿级可执行性字段必须随腿下发，执行端/RouteTask 直接使用，
// Path 不再重新猜窗口（否则到站航向/宽区转向窗口会丢）。
typedef struct {
    uint8_t      n_wp;                            // 2..CHASSIS_PATH_MAX_WP（不产出 1 点腿）；
                                                  // pure_turn = 1 时为 0（无位移腿，wp 无意义）
    chassis_wp_t wp[CHASSIS_PATH_MAX_WP];         // 场地系点位（不含起点；末点 = 到站位置）
    float        end_h_deg;                       // 到站航向；NAN = 本腿不做航向变化（中间腿）
    // ── 纯转向腿（站端原地转；2026-10-28 用户裁决：显式标志，不许执行端按点位距离猜）──
    // pure_turn = 1 ⇒ 本腿**只转不走**：RouteTask 不为它编译位移腿、main 直接调 Chassis_TurnTo(end_h_deg)，
    //   位姿不动（|Δp| = 0）。为什么用标志：规划端本来就知道这是原地转；执行端靠"腿首点与实测起点
    //   的距离 < 阈值"去猜，会被 1mm 级到站残差判错（实机 step6 该腿 rc=2 就是这条）。
    // turn_dur_s = 该腿的解析旋转时长（Chassis_Path_RotDurDegAt(dh, PATH_ROT_W_TURN_TARGET_DPS) 同口径），
    //   供腿集择优（F1）与 [R] 诊断；不走 Path 编译。
    uint8_t      pure_turn;
    float        turn_dur_s;
    // golden = 1 ⇒ 本腿来自 RT_GOLDEN（实测钉死参数表）：w0/w1/tail/speed 是**定值**，不是运行期
    //   搜索/反解的结果；执行端与普通腿一致（Path 编译 + RunPathTo），只是 Route 不再为它选窗/定速，
    //   也不参与 F1 腿集择优，且不参与"窗口中心对转角"的质量判据（窗口是实测值，不是几何最优）。
    uint8_t      golden;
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
//   channel：Avoid 输出的可通行通道（骨架+半宽）；模板点不可通行时回退到通道骨架
//            （不在这里做选路）。**雷达点只由 Avoid 消费**：本层不接收 obs 形参。
//   (sx,sy,sh)：当前位姿；speed_mm_s：腿速上限（0 = PATH_SPEED_DEFAULT_MM_S）。
// 返回 false = 不可行（out->reason）；不编 C2/不重试/不兜底。
bool Chassis_Route_Plan(uint8_t from_station_id, uint8_t to_station_id,
                        float sx_mm, float sy_mm, float sh_deg,
                        const avoid_channel_t *channel,
                        uint16_t speed_mm_s, route_plan_t *out);

// 规划任务（core0 流水线 Avoid→Route→Path）的入口在 Chassis_RouteTask.h：
// 那里是雷达点的**唯一**入口（只喂 Avoid）；本头文件不含任何 obs 形参。

#endif // CHASSIS_CHASSIS_ROUTE_H
