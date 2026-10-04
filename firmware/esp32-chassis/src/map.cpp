#include "map.h"
#include "mecanum.h"
#include "nav/nav.h"
#include "chassis_config.h"

#include <Arduino.h>
#include <math.h>

// 启动默认标定延时：IMU 航向基准在 frame_cnt>50（≈2s）锁存，
// 延时取 3s 保证标定发生在 IMU 稳定之后（见 map_tick 自动标定）。
#define DEFAULT_CALIB_DELAY_MS 3000

// ── 标定基准 ───────────────────────────────────────────────
// 里程计为起始朝向车体系（+X=车头方向、+Y=车体左侧，见 mecanum.h），
// 场地系为 x 右 y 下、原点=场地左上角 (0,0)。
// 换算：旋转 MAP_HEADING_DEG + 平移标定偏移（**不翻转 y**——odom 的
// +Y 是车体左侧，不是全局"y 上"；旋转矩阵已处理方向，实机验证过
// 再翻转 y 会把"车体左移"镜像成"右移"，表现为地图显示方向与实际相反）。
// 角度符号约定待实机验证（与航向保持相同：方向反了取反）。
static float   calib_map_x = 0.0f, calib_map_y = 0.0f;   // 标定位置（场地系）
static float   calib_odom_x = 0.0f, calib_odom_y = 0.0f; // 标定时刻里程计（车体系）
static bool    calib_done = false;

// 场地系航向基准角（度）：启动值为 MAP_HEADING_DEG，TURN_TO 到位后
// 锚定为量化目标角（docs/06 §4.2）。只有航向上报用此基准。
static float   heading_origin_deg = MAP_HEADING_DEG;

// 世界系→场地系旋转角（度）：初始 = MAP_HEADING_DEG（上电车头假设），
// 带航向标定（map_calibrate_heading）时锚定为车实际物理朝向并同步重置
// odom 世界系旋转基准——清除搬运/旋转污染（实测：搬车后 odom 飞 7.9m、
// 车头偏 37°，标定只修位置修不了旋转是根源）。
static float   world_heading_deg = MAP_HEADING_DEG;

// 本文件是坐标/标定层：场地系换算、标定、周期状态帧。
// 运动执行（NAV 速度闭环状态机）在 nav/ 模块，经下方包装函数委托。

void map_calibrate(int32_t map_x, int32_t map_y) {
    mecanum_odom_t o;
    mecanum_get_odom(&o);
    calib_map_x = (float)map_x;
    calib_map_y = (float)map_y;
    calib_odom_x = (float)o.x;
    calib_odom_y = (float)o.y;   // 车体系，不翻转（见文件头注释）
    calib_done = true;
    // 标定位置时同步重置航向基准（此时 IMU 已稳定），
    // 避免启动初期锁存的漂移基准持续污染 yaw_rel。
    mecanum_reset_yaw_reference();
}

// 带航向标定：位置同 map_calibrate，另将场地系航向基准锚定为
// heading_c（0.01°）——web /calibrate 带 heading_deg 时使用。
// 【关键】同时重置 odom 世界系旋转基准（world_yaw0）并把世界系→场地系
// 旋转角锚定为 heading_c：清除此前搬运/手动旋转对 yaw_abs 的污染。
// 实测教训：仅 map_calibrate（不带航向）修不了旋转基准，搬车后
// odom 坐标飞 7.9m、轨迹弧线、回不到原位（2026-08-16）。
void map_calibrate_heading(int32_t map_x, int32_t map_y, int32_t heading_c) {
    map_calibrate(map_x, map_y);
    heading_origin_deg = (float)heading_c / 100.0f;
    world_heading_deg = (float)heading_c / 100.0f;
    mecanum_reset_world_yaw_reference();   // 世界系 +X = 当前车头
}

// 里程计（世界系：+X=启动车头、+Y=启动车体左，odom_integrate 已用
// 绝对陀螺仪角把车体系增量旋转到世界系）→ 场地系：
// R(world_heading_deg)·(ox, oy) + 标定偏移——【常量旋转】。
// 场地系为 x 右 y 下。世界系 +X=车头（场地角 h）、+Y=车体左=(sin h,-cos h)：
// 场地坐标 = Δox·(cos h,sin h) + Δoy·(sin h,-cos h)：
//   mx = Δox*cos h + Δoy*sin h
//   my = Δox*sin h - Δoy*cos h
// 验证（MAP_HEADING_DEG=180，车头朝西）：+X→(-1,0) 西、+Y→(0,+1) 南 ✓；
//      车头朝北 270°：+X→(0,-1) 北 ✓（旧版 sin 项符号错，90/270 时显示与物理差 180°）
// 此旋转只依赖启动朝向常量，TURN_TO 锚定/标定不改变它（世界系语义自洽）。
// 未标定时直接输出世界系坐标（参考系未定，仅调试用）。
static void odom_to_map(const mecanum_odom_t *o, float *mx, float *my) {
    // 旋转角用 world_heading_deg（启动=MAP_HEADING_DEG，带航向标定后=实际物理朝向）
    const float h = world_heading_deg * (float)M_PI / 180.0f;
    const float oxf = (float)o->x, oyf = (float)o->y;
    const float c = cosf(h), s = sinf(h);
    if (!calib_done) {
        *mx = oxf;
        *my = oyf;
        return;
    }
    const float dx = oxf - calib_odom_x;
    const float dy = oyf - calib_odom_y;
    *mx = calib_map_x + dx * c + dy * s;
    *my = calib_map_y + dx * s - dy * c;
}

// 场地系车头朝向角（度，y 下系视觉角）：基准角 - yaw_rel。
float map_heading_deg(const mecanum_odom_t *o) {
    return heading_origin_deg - o->yaw_rel_rad * 180.0f / (float)M_PI;
}

void map_get(int32_t *mx, int32_t *my, int16_t *heading_c) {
    mecanum_odom_t o;
    mecanum_get_odom(&o);
    float fx, fy;
    odom_to_map(&o, &fx, &fy);
    if (mx) *mx = (int32_t)lroundf(fx);
    if (my) *my = (int32_t)lroundf(fy);
    if (heading_c) {
        // 归一化到 ±180°：真实航向可能落在 359.x°（去锚定后显示真实值），
        // ×100 = 35960 超 int16 上限(32767) 溢出变负数（实测显示 -295.76，
        // 实际是 359.6°）。归一化后 ×100 ∈ ±18000，永不溢出。
        float hd = map_heading_deg(&o);
        while (hd > 180.0f) hd -= 360.0f;
        while (hd <= -180.0f) hd += 360.0f;
        *heading_c = (int16_t)lroundf(hd * 100.0f);
    }
}

// ── 运动命令：包装层，委托给 nav 模块的 NAV 速度闭环状态机 ─────
// 未标定拒绝安全网在此层（2026-10-04 全拆后恢复：复位后坐标基准丢失，
// 执行会按错误坐标系跑飞——实测复位后 calib=False 车往反方向全速跑 1m+
// 撞墙。上电 3s 自动标定后本门即常开，正常调试无感）。
// 运动语义细节（排队、看门狗、停滞检测、到位复核）见 nav/nav.cpp。

bool map_move_to(int32_t tx, int32_t ty, uint16_t speed_mm_s) {
    if (!calib_done) return false;   // 上位机必须先 CALIBRATE 重新建立坐标系
    return nav_move_to(tx, ty, speed_mm_s);
}

bool map_turn_to(int32_t target_c) {
    if (!calib_done) return false;   // 未标定禁止转向（同 map_move_to）
    return nav_turn_to(target_c);
}

void map_set_arrived_cb(map_arrived_cb_t cb) { nav_set_arrived_cb(cb); }

void map_nav_disarm(void) { nav_disarm(); }

void map_nav_report(uint8_t reason) { nav_report(reason); }

// 周期状态帧：0xAA 0x0D 0xFE 0x05 [map_x_i32][map_y_i32][yaw_i16 0.01°][flags]
void map_tick(void) {
    const uint32_t now = millis();

    // 到位状态机（NAV 控制环 + ARRIVED 上报）必须每圈都进来：它自己按
    // NAV_CTRL_PERIOD_MS(50ms=20Hz) 节流。【2026-09-27 修复】此前它被下面的
    // 状态帧门控 ODOM_PERIOD_MS(100ms) 一起挡住 → 控制环实际只有 10Hz，
    // NAV_CTRL_PERIOD_MS 形同虚设（实测 [TN] ctrl=10/s）。
    nav_tick();

    static uint32_t last_ms = 0;
    if (now - last_ms < ODOM_PERIOD_MS) return;
    last_ms = now;

    // ── 启动默认标定（MAP_DEFAULT_CALIB_EN=1 时）──────────────
    // 上电后未标定且已过 IMU 稳定延时（航向基准 frame_cnt>50 ≈2s 锁存），
    // 自动把当前点标定为默认位置（启停区1 中心），配合 MAP_HEADING_DEG
    // 默认发车朝向，无需上位机先发 CALIBRATE。外部标定优先：执行后
    // calib_done=true 不再触发；若外部先标定到别处，本分支也不会覆盖。
    if (MAP_DEFAULT_CALIB_EN && !calib_done && now >= DEFAULT_CALIB_DELAY_MS) {
        Serial.printf("[M] Auto-calibrate to default start point (%d, %d)\n",
                      (int)MAP_DEFAULT_CALIB_X, (int)MAP_DEFAULT_CALIB_Y);
        map_calibrate(MAP_DEFAULT_CALIB_X, MAP_DEFAULT_CALIB_Y);
    }

    mecanum_odom_t o;
    mecanum_get_odom(&o);
    int32_t mx, my;
    int16_t yaw_c;
    map_get(&mx, &my, &yaw_c);

    uint8_t f[15] = {0xAA, 0x0D, 0xFE, 0x05};
    f[4]  = (uint8_t)(mx >> 24); f[5] = (uint8_t)(mx >> 16);
    f[6]  = (uint8_t)(mx >> 8);  f[7] = (uint8_t)mx;
    f[8]  = (uint8_t)(my >> 24); f[9] = (uint8_t)(my >> 16);
    f[10] = (uint8_t)(my >> 8);  f[11] = (uint8_t)my;
    f[12] = (uint8_t)(yaw_c >> 8); f[13] = (uint8_t)yaw_c;
    // flags: bit0=moving, bit1=calibrated（标定真相，web 标定状态显示）
    f[14] = (o.moving ? 0x01 : 0x00) | (calib_done ? 0x02 : 0x00);
    Serial.write(f, sizeof f);
}
