#include "nav_path.h"

#include "nav.h"
#include "map.h"
#include "mecanum.h"
#include "chassis_config.h"
#include "traj/traj.h"

#include <Arduino.h>
#include <math.h>
#include <string.h>

// ── 路径执行器实现 ─────────────────────────────────────────────
// 状态：IDLE → RECV（BEGIN/POINT 收点）→ RUN（COMMIT 编译后按时间推进）
// 执行：每 NAV_CTRL_PERIOD_MS 取 traj(t) 的 (v, heading_ref)：
//   场地系速度 = v·(cos h, sin h) → 用实测航向旋到车体系 → mecanum_nav_speed
//   航向环 = 前馈（规划转向速率）+ P（实测航向误差），与 nav 同号约定
// 校正：本版纯前馈（无位姿修正）；KF/视觉到位后再加有界修正。
// 链路：桥断链/主机死时不中途急停（时长有限，跑完当前腿会停在站点）——
//   中途急停更容易把车留在车道中间；断链由桥侧如实中止序列并提示读 /status。

typedef enum { PATH_IDLE = 0, PATH_RECV, PATH_RUN } path_state_t;

static path_state_t s_state = PATH_IDLE;
static uint8_t  s_ver = 0;
static uint8_t  s_n = 0;
static uint16_t s_mask = 0;                    // 已收到的点位位图（n≤16）
static traj_wp_t s_wp[TRAJ_MAX_WP];
static traj_plan_t s_plan;
static uint32_t s_start_ms = 0;                // 计划时间零点
static uint32_t s_ctrl_ms = 0;                 // 控制拍节流
static uint32_t s_prog_ms = 0;                 // 停滞检测：最近一次实质进展
static int32_t  s_last_x = 0, s_last_y = 0;
static float    s_last_head = 0.0f;
static float    s_lag_s = 0.0f;                 // 计划时钟落后墙钟的累计量（自适应冻结）

#ifndef NAV_PATH_STALL_MM
#define NAV_PATH_STALL_MM 5.0f                 // 停滞判据：位置进展阈值
#endif
#ifndef NAV_PATH_STALL_DEG
#define NAV_PATH_STALL_DEG 1.0f                // 停滞判据：航向进展阈值
#endif

static float norm180_deg(float a)
{
    while (a > 180.0f) a -= 360.0f;
    while (a < -180.0f) a += 360.0f;
    return a;
}

bool nav_path_begin(uint8_t ver, uint8_t n)
{
    if (n < 1 || n > TRAJ_MAX_WP) return false;
    if (s_state == PATH_RUN) return false;     // 运行中不重收，先 ABORT
    // 同一版本重发 BEGIN = ACK 丢失后的重试：保留已收点位，不清表。
    if (s_state == PATH_RECV && ver == s_ver && n == s_n) return true;
    s_ver = ver;
    s_n = n;
    s_mask = 0;
    memset(s_wp, 0, sizeof(s_wp));
    s_state = PATH_RECV;
    return true;
}

bool nav_path_point(uint8_t ver, uint8_t idx, int16_t x, int16_t y,
                    uint8_t flags, uint16_t speed_cap_mm_s)
{
    if (s_state != PATH_RECV || ver != s_ver || idx >= s_n) return false;
    s_wp[idx].x_mm = x;
    s_wp[idx].y_mm = y;
    s_wp[idx].flags = flags;
    s_wp[idx].speed_cap_mm_s = speed_cap_mm_s;
    s_mask |= (uint16_t)(1u << idx);
    return true;
}

bool nav_path_commit(uint8_t ver)
{
    // 同一版本重发 COMMIT（ACK 丢失后的重试）：已经在跑，直接成功。
    if (s_state == PATH_RUN && ver == s_ver) return true;
    if (s_state != PATH_RECV || ver != s_ver) return false;
    if (s_mask != (uint16_t)((1u << s_n) - 1u)) return false;   // 点位没收全
    if (nav_is_busy()) return false;                            // nav 另一条执行链在忙
    if (!map_is_calibrated()) return false;                     // 坐标系未建立

    int32_t mx = 0, my = 0;
    int16_t hc = 0;
    map_get(&mx, &my, &hc);

    const traj_cfg_t cfg = {
        .v_max_mm_s = (float)NAV_PATH_V_MAX_MM_S,
        .a_acc_mm_s2 = (float)NAV_PATH_ACC_MM_S2,
        .a_dec_mm_s2 = (float)NAV_PATH_DEC_MM_S2,
        .a_lat_mm_s2 = (float)NAV_PATH_A_LAT_MM_S2,
        .w_max_deg_s = (float)NAV_PATH_W_MAX_DEG_S,
        .corner_radius_mm = (float)NAV_PATH_CORNER_R_MM,
        .turn_threshold_deg = (float)NAV_PATH_TURN_THRESH_DEG,
        .turn_settle_s = (float)NAV_PATH_TURN_SETTLE_S,
    };

    if (!traj_build(&s_plan, s_wp, s_n, &cfg, (float)mx, (float)my,
                    true, (float)hc / 100.0f)) {
        return false;
    }

    s_start_ms = millis();
    s_ctrl_ms = 0;
    s_lag_s = 0.0f;
    s_prog_ms = s_start_ms;
    s_last_x = mx;
    s_last_y = my;
    s_last_head = (float)hc / 100.0f;
    s_state = PATH_RUN;
    Serial.printf("[P] path ver=%u n=%u total=%.2fs start=(%ld,%ld,%.1f)\n",
                  (unsigned)s_ver, (unsigned)s_n, (double)s_plan.total_s,
                  (long)mx, (long)my, (double)s_last_head);
    return true;
}

void nav_path_abort(void)
{
    if (s_state == PATH_RUN) mecanum_nav_speed(0, 0, 0.0f);
    s_state = PATH_IDLE;
    s_mask = 0;
    s_n = 0;
}

bool nav_path_running(void) { return s_state == PATH_RUN; }
uint8_t nav_path_version(void) { return s_ver; }

void nav_path_tick(uint32_t now_ms)
{
    if (s_state != PATH_RUN) return;
    if (now_ms - s_ctrl_ms < NAV_CTRL_PERIOD_MS) return;
    s_ctrl_ms = now_ms;

    // 计划时钟 = 墙钟 − 累计冻结量。TURN 的 settle 段若航向还没收进带内，
    // 就冻结计划时钟（不推进后续相位），等转向真正完成再继续——固定时间表
    // 在实机上会把后续直线截短（实测 L 形停在目标前 68mm 的根因）。
    const float t_wall = (float)(now_ms - s_start_ms) * 0.001f;
    float t = t_wall - s_lag_s;
    if (t < 0.0f) t = 0.0f;
    traj_out_t out;
    traj_at(&s_plan, t, &out);

    int32_t mx = 0, my = 0;
    int16_t hc = 0;
    map_get(&mx, &my, &hc);
    const float heading = (float)hc / 100.0f;

    if (out.done) {
        mecanum_nav_speed(0, 0, 0.0f);
        s_state = PATH_IDLE;
        nav_report(0);                       // 末点停稳 = 到位（reason 0）
        return;
    }

    // 停滞保护：位置/航向长时间无实质进展 → 停（只报真实故障，不按时长判失败）
    const float dx = (float)(mx - s_last_x);
    const float dy = (float)(my - s_last_y);
    const float prog_move = sqrtf(dx * dx + dy * dy);
    const float prog_turn = fabsf(norm180_deg(heading - s_last_head));
    if (prog_move >= NAV_PATH_STALL_MM || prog_turn >= NAV_PATH_STALL_DEG) {
        s_prog_ms = now_ms;
        s_last_x = mx;
        s_last_y = my;
        s_last_head = heading;
    } else if (now_ms - s_prog_ms > NAV_STALL_TIMEOUT_MS) {
        mecanum_nav_speed(0, 0, 0.0f);
        s_state = PATH_IDLE;
        Serial.printf("[P!] 停滞停车 pos=(%ld,%ld) t=%.2fs\n", (long)mx, (long)my, (double)t);
        nav_report(2);
        return;
    }

    // 场地系速度 → 车体系（用实测航向旋转；名义方向来自规划）
    const float hr = out.heading_deg * (float)M_PI / 180.0f;
    const float vx_field = out.v_mm_s * cosf(hr);
    const float vy_field = out.v_mm_s * sinf(hr);
    int32_t vx_body = 0, vy_body = 0;
    traj_field_to_body(vx_field, vy_field, heading, &vx_body, &vy_body);

    // 航向环：前馈（跟踪规划转向速率）+ P（实测误差）；与 nav 同号约定
    //（heading 增大 = 物理顺时针 ⇒ 前馈取负；误差 >0 表示车头偏顺时针 ⇒ ω 取正=逆时针）
    const float yaw_err = norm180_deg(heading - out.heading_deg);

    // 自适应冻结：只在"v=0 且参考角速度=0"的转向 settle 段生效；
    // 被 2s 上限夹住，避免航向环收不干净时无限等。
    if (t < s_plan.total_s && out.v_mm_s < 1.0f &&
        fabsf(out.heading_rate_deg_s) < 1e-3f &&
        fabsf(yaw_err) > (float)NAV_PATH_TURN_HOLD_DEG &&
        s_lag_s < (float)NAV_PATH_LAG_MAX_S) {
        s_lag_s += (float)NAV_CTRL_PERIOD_MS * 0.001f;
    }
    float omega = -out.heading_rate_deg_s + NAV_YAW_KP * yaw_err;
    if (omega > NAV_YAW_MAX_DEG_S) omega = NAV_YAW_MAX_DEG_S;
    else if (omega < -NAV_YAW_MAX_DEG_S) omega = -NAV_YAW_MAX_DEG_S;

    if (!mecanum_nav_speed(vx_body, vy_body, omega)) {
        s_state = PATH_IDLE;
        nav_report(2);
    }
}