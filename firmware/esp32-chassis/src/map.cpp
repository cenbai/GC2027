#include "map.h"
#include "mecanum.h"
#include "chassis_config.h"

#include <Arduino.h>
#include <math.h>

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
// 锚定为量化目标角（docs/06 §4.2）。位置换算始终按启动常量旋转
// （里程计保持在启动朝向系），只有航向上报用此基准。
static float   heading_origin_deg = MAP_HEADING_DEG;

// ── 到位上报（ARRIVED）─────────────────────────────────────
// 流程：位置命令提交(map_nav_arm) → 四轮 REACHED → 静止确认
// MAP_NAV_SETTLE_MS → 回调上报 ARRIVED(reason)；看门狗防卡死。
typedef enum { NAV_IDLE, NAV_MOVING, NAV_SETTLING } nav_state_t;
static nav_state_t nav_state = NAV_IDLE;
static uint8_t  nav_reason = 0;          // 0=平移到位 1=转向到位
static uint32_t nav_armed_ms = 0;
static uint32_t nav_settle_ms = 0;
static int32_t  nav_turn_target_c = 0;   // TURN_TO 量化目标角（0.01°）
static bool     nav_turn_pending = false;
static map_arrived_cb_t arrived_cb = NULL;

static float wrap_pi(float angle) {
    while (angle > (float)M_PI) angle -= 2.0f * (float)M_PI;
    while (angle < -(float)M_PI) angle += 2.0f * (float)M_PI;
    return angle;
}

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

static float map_heading_deg(const mecanum_odom_t *o);  // 前向声明

// 里程计（车体系：+X=车头、+Y=车体左）→ 场地系：
// R(map_heading_deg)·(ox, oy) + 标定偏移。
// 用【动态车头朝向】而非 MAP_HEADING_DEG 常量旋转：TURN_TO 锚定/标定会
// 改变 heading_origin，odom 是纯车体系累积（见 mecanum odom_integrate），
// 必须按当前车头方向旋转才正确（实测：常量旋转在 TURN_TO 后显示错乱）。
// 未标定时直接输出车体系坐标（参考系未定，仅调试用）。
static void odom_to_map(const mecanum_odom_t *o, float *mx, float *my) {
    const float h = map_heading_deg(o) * (float)M_PI / 180.0f;
    const float oxf = (float)o->x, oyf = (float)o->y;
    const float c = cosf(h), s = sinf(h);
    if (!calib_done) {
        *mx = oxf;
        *my = oyf;
        return;
    }
    *mx = calib_map_x + (oxf - calib_odom_x) * c - (oyf - calib_odom_y) * s;
    *my = calib_map_y + (oxf - calib_odom_x) * s + (oyf - calib_odom_y) * c;
}

// 场地系车头朝向角（度，y 下系视觉角）：基准角 - yaw_rel。
static float map_heading_deg(const mecanum_odom_t *o) {
    return heading_origin_deg - o->yaw_rel_rad * 180.0f / (float)M_PI;
}

void map_get(int32_t *mx, int32_t *my, int16_t *heading_c) {
    mecanum_odom_t o;
    mecanum_get_odom(&o);
    float fx, fy;
    odom_to_map(&o, &fx, &fy);
    if (mx) *mx = (int32_t)lroundf(fx);
    if (my) *my = (int32_t)lroundf(fy);
    if (heading_c) *heading_c = (int16_t)lroundf(map_heading_deg(&o) * 100.0f);
}

bool map_move_to(int32_t tx, int32_t ty, uint16_t speed_mm_s) {
    mecanum_odom_t o;
    mecanum_get_odom(&o);
    float mx, my;
    odom_to_map(&o, &mx, &my);
    const float dx_map = (float)tx - mx;
    const float dy_map = (float)ty - my;
    const float yaw_map = map_heading_deg(&o) * (float)M_PI / 180.0f;
    const float c = cosf(-yaw_map), s = sinf(-yaw_map);
    const int32_t dx_body = (int32_t)lroundf(dx_map * c - dy_map * s);
    const int32_t dy_body = (int32_t)lroundf(dx_map * s + dy_map * c);
    return mecanum_move(dx_body, dy_body, speed_mm_s);
}

// 航向取整到四态（0/90/180/270°，输入输出 0.01°）：§4.2 四点量化。
static int32_t quantize_heading_c(int32_t c) {
    c %= 36000;
    if (c < 0) c += 36000;
    return ((c + 4500) / 9000) % 4 * 9000;
}

bool map_turn_to(int32_t target_c) {
    mecanum_odom_t o;
    mecanum_get_odom(&o);
    const int32_t q = quantize_heading_c(target_c);
    const int32_t cur_c = (int32_t)lroundf(map_heading_deg(&o) * 100.0f);
    int32_t delta_c = q - cur_c;                       // 取短程方向
    while (delta_c > 18000) delta_c -= 36000;
    while (delta_c <= -18000) delta_c += 36000;
    const int32_t delta_deg = (int32_t)lroundf((float)delta_c / 100.0f);
    if (delta_deg == 0) {
        // 已在该四态附近（<0.5°）：不动作，锚定基准并立即确认到位。
        heading_origin_deg = (float)q / 100.0f;
        mecanum_reset_yaw_reference();
        map_nav_report(1);
        return true;
    }
    if (!mecanum_turn(delta_deg)) return false;        // 相对转角（度）
    map_nav_arm(1);
    nav_turn_pending = true;
    nav_turn_target_c = q;
    return true;
}

// ── 到位上报实现 ───────────────────────────────────────────
void map_set_arrived_cb(map_arrived_cb_t cb) { arrived_cb = cb; }

void map_nav_arm(uint8_t reason) {
    nav_state = NAV_MOVING;
    nav_reason = reason;
    nav_turn_pending = false;
    nav_armed_ms = millis();
    mecanum_nav_arm();
}

void map_nav_disarm(void) {
    nav_state = NAV_IDLE;
    nav_turn_pending = false;
    mecanum_nav_disarm();
}

static void map_nav_emit(uint8_t reason) {
    if (arrived_cb == NULL) return;
    int32_t mx, my;
    int16_t yaw_c;
    map_get(&mx, &my, &yaw_c);
    arrived_cb(reason, mx, my, yaw_c);
}

void map_nav_report(uint8_t reason) { map_nav_emit(reason); }

static void map_nav_tick(void) {
    const uint32_t now = millis();
    switch (nav_state) {
    case NAV_IDLE:
        break;
    case NAV_MOVING:
        if (mecanum_nav_done()) {
            nav_state = NAV_SETTLING;
            nav_settle_ms = now;
        } else if (now - nav_armed_ms > MAP_NAV_WATCHDOG_MS) {
            // 兜底：电机一直不到位（堵转/断连）也要上报，禁止宿主永久等待。
            map_nav_emit(2);
            map_nav_disarm();
        }
        break;
    case NAV_SETTLING:
        if (now - nav_settle_ms >= MAP_NAV_SETTLE_MS) {
            if (nav_turn_pending) {
                // 转向到位：航向基准锚定为量化目标角并重置 IMU 基准，
                // 吸收本轮转向残差，下一段从干净航向出发（§4.2）。
                heading_origin_deg = (float)nav_turn_target_c / 100.0f;
                mecanum_reset_yaw_reference();
            }
            map_nav_emit(nav_reason);
            map_nav_disarm();
        }
        break;
    }
}

// 周期状态帧：0xAA 0x0D 0xFE 0x05 [map_x_i32][map_y_i32][yaw_i16 0.01°][flags]
void map_tick(void) {
    static uint32_t last_ms = 0;
    const uint32_t now = millis();
    if (now - last_ms < ODOM_PERIOD_MS) return;
    last_ms = now;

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
    f[14] = o.moving ? 0x01 : 0x00;
    Serial.write(f, sizeof f);

    map_nav_tick();  // 到位状态机（ARRIVED 上报）
}
