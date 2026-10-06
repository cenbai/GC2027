#ifndef CONFIG_LIDAR_H
#define CONFIG_LIDAR_H

// ═══════════════════════════════════════════════════════════
// 雷达（YDLIDAR X3）外参：雷达在【车体】上的安装位姿。
//
// 车体系惯例（与 mecanum/map 一致，见 docs/跑图方案.md §2.2）：
//   +X = 车头前方，+Y = 车体左侧，原点 = 里程计参考点（= 整车俯视轮廓中心）。
// 单位 mm；角度 0.01°。驱动层配置（UART/引脚/PWM/转速）在
// devices/x3_lidar/x3_lidar.h，不在本文件；这里是"坐标层"外参，供 map.cpp 用。
//
// 【2026-10-06 实测推导】用户量取口径：以整车俯视左下角为原点、x 向右、
// y 向上（车头在图上方；用户标注原图 temp/lidar_calib/lidar_mount_annot.jpg，
// 白纸黑字写着 225/325，不必再用像素反推），展开后的雷达位于
// (225, 325) mm；整车俯视轮廓 300×300（中心即里程计参考点，左下角 = 中心
// −(150,150)）：
//   车体系 X = 325 − 150 = +175  （车头前方 175mm，即已伸出轮廓前缘 25mm）
//   车体系 Y = 150 − 225 =  −75  （车体右侧 75mm；+Y 是左侧，故为负）
// 现场照片复核（temp/lidar_calib/field_z2.jpg）：车头朝西、雷达在车头一侧且
// 略偏车体右侧，与上式一致（照片量测 ±15mm）。轮廓若换实测值，两式同步改。
// ⚠ 本组外参只对"雷达展开"状态有效（0x24 MAST_SET 放出）；收拢后雷达不在该位。
// ═══════════════════════════════════════════════════════════
#ifndef RADAR_MOUNT_X_MM
#define RADAR_MOUNT_X_MM   175
#endif
#ifndef RADAR_MOUNT_Y_MM
#define RADAR_MOUNT_Y_MM   (-75)
#endif

// 雷达原始角 0° 方向相对【车头】的偏角（0.01°，俯视顺时针为正）。
// ⚠ 关系式是 γ = 车头视觉角 + β0 − 原始角：【减】号（X3 原始角增 = 俯视逆时针，
// 与场地系视觉角相反，2026-10-06 两靶点定案，推导见 map.cpp 换算段注释）。
// 标定式：β0 = 目标方位角γ − 车头视觉角 + 实测原始角。
// ⚠ 单靶点定不出符号（换符号可重解 β0 拟合任一单靶），必须两靶点互验
// （判据脚本：temp/lidar_calib/radar_calib_check.py）。
//
// 【2026-10-06 两靶点实测定案】车在启停区2、车头西 180°、雷达场地 (2075,2175)：
//   靶1 = 450×450 块"左下角" (1850,1850)：γ=235.30°、实测 raw=124.78°
//         → β0 = 235.30 − 180 + 124.78 = 180.08°
//   靶2 = 用户移到的 (1445,1800)      ：γ=210.76°、实测 raw=149.25°（[RD] 实读）
//         → β0 = 210.76 − 180 + 149.25 = 180.01°
//   两解相差 0.07° ⇒ 取 180.05°（这是"减号约定"下的定案值）。
//   注：靶2 的 raw 一度用过 152.81°（那是从出错网页的显示坐标反推的，不可信）；
//   改用 [RD] 直读的 149.25° 后两靶解自洽到 0.07°，比任何单靶都硬。
//   同日先按"加号"标出的 290.30° 是**错解**：符号反了，实测第二个靶点才暴露
//   （详见 map.cpp 换算段；教训：单靶点标定对"方向约定"是退化的）。
// 旁证：自身回波 raw 265°~385° 按本式换到车体系 = β0−raw → 157°~277°，
// 正好是车体所在的**正后方**扇区 ✓。
// 注意两靶分别距雷达 395mm / 733mm，靶位 ±50mm 即 ±3~4°；要更准宜用更远靶或
// 多靶最小二乘（同一 β0 同时拟合多点）。
#ifndef RADAR_ZERO_CW_CDEG
#define RADAR_ZERO_CW_CDEG 18005
#endif

// ── 标定判读行（bring-up 临时，默认关：-DRADAR_MAP_DIAG_EN=1 打开）──────
// 打开后每 RADAR_MAP_DIAG_PERIOD_MS 打一行 [RD]：车位置/航向、雷达在场地系的
// 安装位置、以及"离标定靶最近的那个回波点"的原始角/距离/换算后场地坐标/残差。
// 用于把雷达原始角与已知场地坐标的靶点对上，直接读出 RADAR_ZERO_CW_CDEG。
// 默认关：符合"底盘固件不许打印风暴"红线（见 AGENTS.md 构建节）。
#ifndef RADAR_MAP_DIAG_EN
#define RADAR_MAP_DIAG_EN 0
#endif
#ifndef RADAR_MAP_DIAG_PERIOD_MS
#define RADAR_MAP_DIAG_PERIOD_MS 2000
#endif
// 判读靶 = 当前摆在场地上的障碍物（2026-10-06 第二轮：用户移到 (1445,1800) 附近）。
// 换靶位时同步改这两个值 + 下面的距离窗（靶距离）。
#ifndef RADAR_DIAG_TARGET_X_MM
#define RADAR_DIAG_TARGET_X_MM 1445
#endif
#ifndef RADAR_DIAG_TARGET_Y_MM
#define RADAR_DIAG_TARGET_Y_MM 1800
#endif
// 判读用距离窗（[RD] 的 far 段）：实测雷达自身回波在 raw 265°~385° 且 ≤450mm，
// 会把"离靶最近的点"永远抢走，故下界 450；上界按当前靶距离（733mm）留裕度。
// （bring-up 临时参数）
#ifndef RADAR_DIAG_MIN_MM
#define RADAR_DIAG_MIN_MM 450
#endif
#ifndef RADAR_DIAG_MAX_MM
#define RADAR_DIAG_MAX_MM 1200
#endif

#endif // CONFIG_LIDAR_H
