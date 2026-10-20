#ifndef MAP_H
#define MAP_H

#include <stdbool.h>
#include <stdint.h>

#include "mecanum.h"  // mecanum_odom_t（map_heading_deg 形参）

#ifdef __cplusplus
extern "C" {
#endif

// ── 地图定位层（场地坐标系：x 右、y 下，原点=场地左上角 (0,0)，2400×2400）─
// 依赖 mecanum 的里程计数据（mecanum_get_odom）与运动执行（mecanum_nav_speed）。
// 职责：里程计 → 场地系换算、位置标定、目标点移动换算、周期状态帧。

// 标定：地图系 (map_x, map_y) = 小车当前位置（不触发移动）。
// 之后所有换算以该点为基准，消除里程计累积误差。
void map_calibrate(int32_t map_x, int32_t map_y);
// 带航向标定：额外锚定场地系航向 heading_c（0.01°），供 web 标定带 heading_deg 用。
void map_calibrate_heading(int32_t map_x, int32_t map_y, int32_t heading_c);

// 移动到地图系目标点 (tx, ty)：换算成车体系相对位移后走位置模式。
bool map_move_to(int32_t tx, int32_t ty, uint16_t speed_mm_s);

// 转向到地图系绝对航向 target_c（单位 0.01°）。目标取整到四态
// （0/90/180/270°，见 docs/06 §4.2 四点量化），转到位后把航向基准
// 锚定为该角度并重置 IMU 基准，吸收本轮转向残差。返回值只代表命令已提交。
bool map_turn_to(int32_t target_c);

// ── 到位上报（ARRIVED，docs/06 §三）─────────────────────────
// 到位上报由 NAV 状态机驱动（map_nav_tick）：位置/航向误差进死区 +
// NAV_ARRIVE_SETTLE_MS 静止确认后经回调上报。
// reason：0=平移到位，1=转向到位，2=真实反馈/边界/发送安全故障。
// 零位移命令（已在目标点/目标角）由 main 调用 map_nav_report 立即确认。
// 解除到位跟踪（STOP 中断移动时调用，不触发上报；同时清空命令队列）。
void map_nav_disarm(void);
// 立即上报 ARRIVED(reason)：零位移命令（已在目标点/目标角）无需动作，
// 直接确认到位，避免宿主干等看门狗。
void map_nav_report(uint8_t reason);

// ARRIVED 上报回调（main 注册，负责把帧发到 USB 与 UART1）。
// yaw_c 单位 0.01°。
typedef void (*map_arrived_cb_t)(uint8_t reason, int32_t x, int32_t y, int16_t yaw_c);
void map_set_arrived_cb(map_arrived_cb_t cb);

// 查询当前地图坐标与航向（heading 单位 0.01°，场地系 y 下视觉角）。
void map_get(int32_t *mx, int32_t *my, int16_t *heading_c);

// 场地系车头朝向角（度，y 下系视觉角）：基准角 − yaw_rel。
// 供 nav 控制环计算航向误差（map 层的内部换算函数，导出给 nav 模块）。
float map_heading_deg(const mecanum_odom_t *o);

// ── 雷达外参换算（雷达原始点 → 场地系）─────────────────────
// 外参（雷达在车体的安装位置 + 原始 0° 相对车头的偏角）在 config/lidar.h；
// 本层是唯一的"雷达→场地系"换算处（红线：位置/场地系只归 map.cpp）。
// 未标定（calib_done=false）返回 false、不改写出参。
//
// 雷达在场地系的安装位置（mm）。
bool map_radar_origin(int32_t *fx, int32_t *fy);
// 雷达原始点（ang_cdeg 0.01°、dist_mm mm）→ 场地系坐标（mm）。
bool map_radar_to_field(int32_t ang_cdeg, int32_t dist_mm, int32_t *fx, int32_t *fy);

// ── 雷达位姿快照（双核：单写者 core1 → core0 雷达聚类任务读）──────────
// 为什么要有快照：core0 的聚类任务不能直接读 core1 的 map/mecanum 状态（跨核
// 无同步读）。core1 每圈把"车/雷达位姿 + 标定状态"一次性发布成不可变快照，
// core0 用 seqlock 读一致快照后自己换算——场地系换算仍只有 map.cpp 一处实现。
typedef struct {
    int32_t cx, cy;      // 车中心场地坐标（mm）
    int32_t ox, oy;      // 雷达安装点场地坐标（mm）
    int32_t h_cdeg;      // 车头场地视觉角（0.01°，与 map_heading_deg 同口径，不归一化）
    uint8_t calib_done;  // 0/1：未标定时消费端把点全部剔除（与 map_radar_to_field 语义一致）
} map_radar_pose_t;

// core1：发布一帧快照（内部 10ms 节流）。map_tick 每圈调用；单次约几 µs
//（推断，未单独实测：2 组 sinf/cosf + odom 读取 + 结构复制）。
void map_publish_radar_pose(void);
// 任一核：读最近一次一致快照。seqlock 有界重试（不阻塞）：读不到返回 false，
// 调用方下拍再试（正常情况下主循环每 10ms 发布一次，不会失败）。
bool map_get_radar_pose(map_radar_pose_t *out);
// 用快照把雷达原始点换算到场地系（纯函数，不读任何全局状态）；未标定返回 false。
bool map_radar_to_field_at(const map_radar_pose_t *pose, int32_t ang_cdeg, int32_t dist_mm,
                           int32_t *fx, int32_t *fy);

// 主循环周期入口：按 ODOM_PERIOD_MS 发送状态帧到 USB CDC
// （0xAA 0x0D 0xFE 0x05 [map_x_i32][map_y_i32][yaw_i16 0.01°][flags]）。
void map_tick(void);

#ifdef __cplusplus
}
#endif

#endif // MAP_H
