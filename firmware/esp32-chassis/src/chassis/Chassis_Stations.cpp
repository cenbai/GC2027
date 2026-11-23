// Chassis_Stations.cpp — 站点表（站号 → 标称站位姿 + 环真值标志）
//
// 契约见 Chassis_Stations.h。本文件只有一张常量表与一次越界判定：
// 不做插值、不做就近推断、不持有运行状态——站点是任务层的输入，不是可推算的估计量。
#include "Chassis_Stations.h"

// 站点表（唯一来源；桥 app/params.py 的 STATION_POS_MM / STATION_ARRIVAL_HEADING_DEG 必须同值同序）
static const route_station_t ST[ROUTE_ST_COUNT] = {
    {2250.0f,  150.0f, 180.0f, 0, 0, 0,    0.0f,    0.0f},   // 0 启停区1
    {2250.0f, 2250.0f, 180.0f, 0, 0, 0,    0.0f,    0.0f},   // 1 启停区2
    {2050.0f, 1200.0f,  90.0f, 0, 0, 0,    0.0f,    0.0f},   // 2 二维码（朝南；车心到站位）
    // 3 原料区：到站位姿不变（1200,350），到站后再沿同 x 走 -y 50mm 到工作位（1200,300）
    //   —— 转盘在站内侧，车心到工作位才够得着（用户 2026-11-06 口径：250 太贴近转盘，改 300）；
    //   站点标称位姿保持原值，供规划/上报使用。站上禁止原地转（到站转向提前到最后一个节点）。
    {1200.0f,  350.0f, 180.0f, 0, 1, 1, 1225.0f,  300.0f},
    {1200.0f, 2050.0f,   0.0f, 1, 0, 0,    0.0f,    0.0f},   // 4 粗加工（有三环真值）
    { 350.0f, 1200.0f,  90.0f, 1, 0, 1,    0.0f,    0.0f},   // 5 暂存区（有三环真值；站上禁止原地转）
};

bool Chassis_Station_Get(uint8_t station_id, route_station_t *out) {
    if (!out || station_id >= (uint8_t)ROUTE_ST_COUNT) return false;
    *out = ST[station_id];
    return true;
}