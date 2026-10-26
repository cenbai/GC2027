#ifndef CHASSIS_CHASSIS_ROUTE_H
#define CHASSIS_CHASSIS_ROUTE_H

#include <stdbool.h>
#include <stdint.h>

#include "Chassis_Path.h"

// ══ 场地级路径生成：站点 ID + 当前位姿 + 障碍 → 腿序列（纯逻辑，可主机测试）══
// 用户定案（2026-10-24）：**轨迹生成在 ESP32 内部（core0 规划任务）**，不交给 MaixCAM。
// 桥只下发"去哪个站"（0x1A GOTO_STATION 的 station_id），本模块负责：
//   站点表 → T/S 双空间连续规划 → 单腿优先（每腿 ≤ CHASSIS_PATH_MAX_WP 点）
//   → 交给 Chassis_Path 编译成 C2 连续路径（折线 + 内点 κ 连续圆角）+ 解耦梯形航向
//     的时间参数化计划。
// 纯逻辑：只读入参（位姿/障碍由调用方给），不发命令、不读反馈、无状态机、无判据。
//
// 腿结构（2026-10-25 单腿化）：
//   · **每个站间移动优先编译成 1 条腿**（一条连续路径，腿内不停车）：点位 = 起点 → 走廊转折
//     → 进近直线 → 站点；转向窗口 w0/w1（**占该腿弧长的比例**）取 S 空间内时长装得下 Δψ 的
//     最长连续区间，由 Chassis_Path_BuildToW 编译 + 真实 At() 逐拍扫掠复核后采用。
//   · 1 条腿做不到（窗口不够/扫掠越界/点位 >14）才拆多腿，腿数即停走次数，如实反映在 n_leg。
//   · **不产出 n_wp==1 的腿**：main.cpp 把 1 点腿当 MoveTo 执行，会丢掉到站航向。
//   · 到站航向精确 = 站点表 heading；末段为进近直线（窗口在到站前收尾，扫掠复核保证摆正）。
//
// 口径（唯一来源；改一处必须同批改 docs/底盘固件架构与编码规范.md §十二）：
//   · 静态硬障碍 = 4 个四角块 450×450（用户裁决：暂存/粗加工地面标线不是实体障碍，
//     原料转盘与二维码板不在场内）；雷达点障碍按"点 + ROUTE_OBST_R_MM"叠加。
//   · 车心禁止区 CSO = 障碍外扩 ROUTE_CAR_HALF_MM + ROUTE_OBST_R_MM（尖角/Chebyshev 口径）。
//   · **T 空间** = 平移可行集（车体 150 包络）：cardinal 姿态下 300×300 正方形旋转 90° 与自身
//     重合 ⇒ 平移可行性与航向无关，可只用位置表示。
//   · **S 空间** = 转向可行集（45° 包络 212.132）：比 T 窄；p∈S ⇒ 任意航向余量 ≥0，
//     所以转向段整体限制在 S 内即安全（这是"转向安排到宽区"的几何依据）。
//   · 自由集边界只可能落在障碍投影的**临界线**上 ⇒ 临界线围成的矩形 cell 图保持连通性，
//     用它做最短路是完备的（不是采样近似）。
//   · **到站航向由规划器给定**：旋转腿在 S 内的宽区完成（边走边转，无原地转），
//     腿末航向 = 到站航向；站点落在雷达软余量（ROUTE_ST_SOFT_MM）内时，末点退到最近 T 内点，
//     由 main.cpp 既有"TurnTo + MoveTo"尾巴收尾。
// 禁止：运行时安全网、重试、超时判据、按位姿复核到位；规划失败如实返回 false。

// ── 站点 ID（唯一来源；桥 app/params.py 的 STATION_POS_MM / STATION_ARRIVAL_HEADING_DEG 必须同值）──
typedef enum {
    ROUTE_ST_DOCK1 = 0,   // 启停区1 (2250,150)  航向 180
    ROUTE_ST_DOCK2 = 1,   // 启停区2 (2250,2250) 航向 180
    ROUTE_ST_QR    = 2,   // 二维码  (2200,1200) 航向 90（朝南；用户事实 2026-10-25）
    ROUTE_ST_RAW   = 3,   // 原料区  (1200,180)  航向 180
    ROUTE_ST_ROUGH = 4,   // 粗加工  (1200,2050) 航向 0（用户事实 2026-10-26）
    ROUTE_ST_TEMP  = 5,   // 暂存区  (350,1200)  航向 90（用户事实 2026-10-26）
    ROUTE_ST_COUNT
} route_station_id_t;

#define ROUTE_MAX_LEG 8              // 一次 GOTO_STATION 的最大腿数

// ── 场地/车体口径（与桥 planner.py 同值）──
#define ROUTE_FIELD_MM      2400.0f
#define ROUTE_CAR_HALF_MM   150.0f   // 车体半宽（外接正方形口径，与桥 HX/HY 同）
#define ROUTE_OBST_R_MM     75.0f    // 点障碍膨胀余量（R_OBJ 25 + R_SIGMA 25 + R_SAFE 25）
#define ROUTE_STATION_OK_MM 40.0f    // 起点距站点的"已在站内"判据（只用于省掉空腿）
#define ROUTE_ST_SOFT_MM    20.0f    // 站点落在雷达软余量内的容差：超出即判不可达（与独立真值 20mm 栅格同量级）
// 旋转窗口 S 空间余量下限（Lead 2026-10-26 / path-geom 孪生实测）：窗口内 45° 包络余量必须
// ≥该值，否则换窗/换腿。标称链最紧 +0.52mm（回启停区2）；实机 Map 漂移/雷达点会继续吃掉余量。
#define ROUTE_WIN_S_MIN_MM  2.0f

typedef struct { float x_mm, y_mm, heading_deg; } route_station_t;
typedef struct { float x_mm, y_mm; } route_obst_t;   // 场地系点障碍（雷达）
// 站点声明区（起点接受模型）：停靠点 ± ROUTE_ST_ZONE_MM（= 车体半宽）的轴对齐方形。
// 为什么把它作为接口暴露：起点接受/诊断是**声明区**层面的几何，测试与台架要能独立复核
// "区外是否严格"，不能只靠路线层内部常量。依据见 temp/design/STATION_OFFSET_PLAN.md。
typedef struct { float x0_mm, y0_mm, x1_mm, y1_mm; } route_zone_t;

typedef struct {
    uint8_t      n_wp;                            // 2..CHASSIS_PATH_MAX_WP（不产出 1 点腿）
    chassis_wp_t wp[CHASSIS_PATH_MAX_WP];         // 场地系点位（不含起点）
    uint16_t     speed_mm_s;                      // 该腿速度上限（0 = 默认）
    // 到站航向与转向窗口必须随腿一起下发：执行端 Chassis_RunPath 会**重新编译**计划，
    // 若不把这些量带过去，规划时的到站航向与"在宽区转"的窗口都会丢（实测到站航向差 90°）。
    // end_h_deg = NAN 表示"不指定，腿末航向 = 末段方向"。
    float        end_h_deg;
    float        w0;                              // 转向窗口起点（占该腿**弧长**比例，合同 §3.1）
    float        w1;                              // 转向窗口终点（占该腿**弧长**比例）
    float        tail_mm;                         // 末段直线入位长度（该段内航向恒定）
    // 轮加速度预算诊断（path 层保证 ≤1；route 透传给 host 回归/台架；0 = 该腿无旋转）
    float        wheel_acc_ratio;
    // 旋转 ω 峰值诊断（°/s，有符号；0 = 无旋转）。到站腿要求 |ω_pk| ≤ PATH_ROT_W_TRACK_MAX_DPS。
    float        rot_w_pk_dps;
    // 旋转窗口的 45° 包络最小余量（mm；G8 口径，0 = 无旋转）。验收/台架按当次 plan 核 G8 用。
    float        win_s_min_mm;
    // 旋转窗口弧长（mm；0 = 无旋转）。对应 w0/w1 之间的实际弧长。
    float        win_len_mm;
} route_leg_t;

typedef struct {
    bool        feasible;
    uint8_t     reason;      // 0=OK 1=NO_ROUTE 2=BAD_START 3=BAD_STATION 4=GEOMETRY
                             // 5=DOCK_BLOCKED（保留未用）6=NO_ROT_SPACE（T 连通但连通域内无 S 点）
    uint8_t     n_leg;
    route_leg_t leg[ROUTE_MAX_LEG];
    float       est_s;       // 逐腿 Chassis_Path_Build 求和的时间估计（mm/s 口径下）
    float       est_len_mm;  // 折线总长
    float       min_margin_mm;  // 折线（含圆弧采样）对静态/雷达障碍的最小扫掠余量，负 = 侵入
    // ── 起点偏移诊断（只读输出；供任务层/台架判断是否需要视觉量测 + 0x06 重锚）──
    // 真实到站位姿 = 站点标称 + 执行残差（台架实测 23~120mm / ≤0.46°）。规划器按"站点声明区"
    // 接受容差内的起始状态（区内不算障碍余量、区外严格），绝不写 Map、绝不改位姿基准。
    uint8_t     start_zone_sid;   // 最近站点 ID（0..5）；无站点关联 = 0xFF
    uint8_t     start_in_zone;    // 1 = 以该站点声明区接受（容差内的真实起始状态）
    float       start_dx_mm;      // 起点相对该站点标称的偏移（场地系，估算值；无站点时 = 0）
    float       start_dy_mm;
    float       start_dh_deg;     // 航向偏移（Wrap180，deg）
    // 起点可行化位移（mm，0 = 起点本身严格可行）：真实起点在该航向不可行时，规划起点被移到
    // 最近可行点 P（≤ 站点声明区容差 / 自由起点软余量），本字段 = |P − 实际起点|。
    // 执行端仍从 Map 实际位姿出发（首腿首段略有偏移，属起态残差，偏差 ≤ 本字段）；
    // **扫掠复核从 P 起严格**——P 是这条计划被验证的起点。
    float       start_legalize_mm;
    float       start_plan_x_mm;  // 规划起点 P（可行化后；= 实际起点时与入参相同）
    float       start_plan_y_mm;
    // ── 目标点补偿（有向腿学习）的应用结果 ──
    // 1 = 补偿确实落到目标上（或本次未带补偿）；0 = 软钳把目标挪动 > tolerance ⇒ 补偿实际
    // 未生效，调用方应回退名义目标重规划（只换规划输入，不重试运动）。
    uint8_t     goal_offset_applied;
    float       goal_offset_shift_mm;   // 软钳实际挪动量（诊断；0 = 未挪动）
} route_plan_t;

// ── 路线选择（测量专线）──────────────────────────────────────────────────
// AUTO  = 赛时选路（默认；与既有行为逐字相同：自由枚举候选、按代价选最优）
// OUTER = 测量专线：4↔5 强制走同一条西侧外廊折线，使往返几何恒定、0x16 残差可比。
//         这条折线**仍经完整扫掠/可行性复核**：被真障碍堵住就如实返回不可行，
//         绝不静默改道、绝不无视障碍。
// 做成显式参数而不是全局开关：赛时路径一字不动，测量走独立的一条路，互不影响。
typedef enum {
    ROUTE_ROAD_AUTO = 0,
    ROUTE_ROAD_OUTER = 1
} route_road_t;

// 站点表查询（越界返回 false）。
bool    Chassis_Route_Station(uint8_t station_id, route_station_t *out);
// 站点声明区查询（越界返回 false）：停靠点 ± ROUTE_ST_ZONE_MM 的轴对齐方形（场地系 mm）。
bool    Chassis_Route_StationZone(uint8_t station_id, route_zone_t *out);
// 生成"当前位姿 → 目标站点"的腿序列。speed_mm_s=0 用 PATH_SPEED_DEFAULT_MM_S。
// 返回 false = 不可行（out->reason 给原因）；不许兜底重试。
bool Chassis_Route_Plan(uint8_t station_id, float sx_mm, float sy_mm, float sh_deg,
                        const route_obst_t *obs, uint8_t n_obs,
                        uint16_t speed_mm_s, route_plan_t *out);

// 同上，另带**目标点补偿**（场地系 mm；有向腿学习给）。显式入参 ⇒ 仍是纯函数。
bool Chassis_Route_PlanWithOffset(uint8_t station_id, float sx_mm, float sy_mm, float sh_deg,
                                  const route_obst_t *obs, uint8_t n_obs,
                                  uint16_t speed_mm_s, float goal_dx_mm, float goal_dy_mm,
                                  route_plan_t *out);

// 同上，另指定**路线**（测量专线）。road=AUTO 与 Chassis_Route_PlanWithOffset 等价；
// road=OUTER 时 4↔5 走固定外廊折线（仍经完整扫掠复核，不可行如实返回 false）。
bool Chassis_Route_PlanEx(uint8_t station_id, float sx_mm, float sy_mm, float sh_deg,
                          const route_obst_t *obs, uint8_t n_obs, uint16_t speed_mm_s,
                          float goal_dx_mm, float goal_dy_mm, uint8_t road,
                          route_plan_t *out);

// 目标点补偿（场地系 mm）是**显式入参**，不经静态状态：Chassis_Route_Plan 保持纯函数契约
// （同样入参 ⇒ 同样输出，与调用顺序/历史无关）。0,0 = 名义目标（原行为）。
// 只位移"这次要去哪儿"：站点表/声明区/起点接受模型一律不动；加偏移后几何与扫掠复核照常
// 重跑 ⇒ 补偿不可能把车规划进不可行走区域。不可行或未生效（见 goal_offset_applied）
// 由调用方回退名义目标（main.cpp 0x1A）。

// ══ 规划任务（core0）══
// 命令任务（core1）投递请求 → 本任务在后台核生成腿序列 → 命令任务取结果。
// 只做投递/取结果，不做运动、不碰串口；等待方忙询 + vTaskDelay(1)，**无超时判据**
// （规划是有限次 BFS，必然返回；失败由 Chassis_Route_Plan 的布尔结果如实上报）。
// 单生产者/单消费者握手：req_seq 递增 → 任务处理 → done_seq 追上。
bool Chassis_RouteTask_Start(void);
bool Chassis_RouteTask_Plan(uint8_t station_id, float sx_mm, float sy_mm, float sh_deg,
                            const route_obst_t *obs, uint8_t n_obs,
                            uint16_t speed_mm_s, route_plan_t *out);
// 同上，另带**目标点补偿**（场地系 mm；有向腿迭代学习给）。补偿交给规划线程设置
// （Chassis_Route 的 per-plan 状态只在规划线程写），任务串行 ⇒ 设置后立即规划安全。
bool Chassis_RouteTask_PlanEx(uint8_t station_id, float sx_mm, float sy_mm, float sh_deg,
                              const route_obst_t *obs, uint8_t n_obs,
                              uint16_t speed_mm_s, float goal_dx_mm, float goal_dy_mm,
                              route_plan_t *out);


#endif // CHASSIS_CHASSIS_ROUTE_H
