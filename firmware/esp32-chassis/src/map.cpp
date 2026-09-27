#include "map.h"
#include "mecanum.h"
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

// ── 导航状态机（速度闭环内核，2026-08-15 重构）──────────────
// MOVE_TO/TURN_TO 提交目标后进入 NAV_MOVE/NAV_TURN；map_nav_tick 每
// NAV_CTRL_PERIOD_MS 执行一次位置环 + 航向环，输出车体系速度到
// mecanum_nav_speed。到位：位置/航向误差进死区 → 停车 → 静止确认 →
// ARRIVED(reason)。参考 hh169874 轮速PID+位置环（国奖），用速度模式
// 闭环替代 ZDT 位置模式——获得移动中 IMU 航向主动修正能力。
typedef enum { NAV_IDLE, NAV_MOVE, NAV_TURN, NAV_SETTLING } nav_state_t;
static nav_state_t nav_state = NAV_IDLE;
static uint8_t  nav_reason = 0;          // 0=平移到位 1=转向到位 2=看门狗超时
static uint32_t nav_armed_ms = 0;
static uint32_t nav_watchdog_ms = MAP_NAV_WATCHDOG_MS;  // 动态看门狗（按距离缩放）
static uint32_t nav_stall_ms = 0;         // 停滞检测：最近一次位置/航向变化时刻
static int32_t  nav_last_pos_x = 0, nav_last_pos_y = 0;  // 停滞检测用
static float    nav_stall_yaw_deg = 0.0f;  // 停滞检测：最近一次航向基准（度）
static uint32_t nav_settle_ms = 0;
static bool     nav_settle_turn = false;  // 本次 SETTLING 来自 TURN(true) 还是 MOVE(false)
static int32_t  nav_target_x = 0, nav_target_y = 0;  // MOVE_TO 目标（场地系）
static uint16_t nav_speed_limit = 250;   // MOVE_TO 速度上限
static int32_t  nav_yaw_target_c = 0;    // 航向目标（0.01°，四点量化）
static uint32_t nav_ctrl_last_ms = 0;    // 控制周期计时
// 转向诊断：起始编码器旋转弧长 / 起始场地航向（对照陀螺积分角，反解真实半径）
// 转向标度自检用（常开）：转向起点的编码器旋转弧长与场地航向。
// 【2026-09-27 事故】陀螺量程被写坏 → 陀螺少报 2.6 倍 → 车物理多转 2.6 倍而 odom
// 完全看不出来。故每次转向完成都用"编码器反解半径"交叉校验陀螺标度，超差即报警。
static float    turn_arc0_mm = 0.0f;
static float    turn_head0_deg = 0.0f;
// 临时诊断开关（默认关）：[TN] 转向环频率/指令vs实测、[IR] 每次转向的陀螺vs编码器
#define MAP_DIAG 0
static map_arrived_cb_t arrived_cb = NULL;

// ── 命令队列：nav 忙时排队，当前命令完成后自动执行下一条 ──────
// 解决"连续下发 MOVE_TO/TURN_TO 时后一条静默失败"的时序问题
// （实测：标定后立即 TURN_TO 会因上一命令未完成被拒绝）。
typedef enum { CMD_NONE, CMD_MOVE, CMD_TURN } pending_cmd_t;
static pending_cmd_t pending_cmd = CMD_NONE;
static int32_t  pend_x = 0, pend_y = 0;       // CMD_MOVE 参数
static uint16_t pend_speed = 250;
static int32_t  pend_target_c = 0;            // CMD_TURN 参数

static float wrap_pi(float angle) {
    while (angle > (float)M_PI) angle -= 2.0f * (float)M_PI;
    while (angle < -(float)M_PI) angle += 2.0f * (float)M_PI;
    return angle;
}

// 角度归一化到 (-180, 180]（度）：航向误差短程化，多处共用。
static float norm180_deg(float a) {
    while (a > 180.0f) a -= 360.0f;
    while (a < -180.0f) a += 360.0f;
    return a;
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

static float map_heading_deg(const mecanum_odom_t *o);  // 前向声明
static int32_t quantize_heading_c(int32_t c);                 // 前向声明（四点量化）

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

// 速度闭环平移提交：锁存目标点与目标航向（当前航向四点量化），
// 进入 NAV_MOVE；实际运动由 map_nav_tick 的位置环驱动。
// 零位移（已在目标点）返回 true 不动作——由调用方按需立即确认到位。
bool map_move_to(int32_t tx, int32_t ty, uint16_t speed_mm_s) {
    if (!calib_done) {
        // 未标定禁止移动：复位后坐标基准丢失，执行会按错误坐标系跑飞
        // （实测：复位后 calib=False，车往反方向全速跑 1m+ 撞墙）。
        // 上位机必须先 CALIBRATE 重新建立坐标系。
        return false;
    }
    if (nav_state != NAV_IDLE) {               // 忙：排队待当前命令完成后执行
        pending_cmd = CMD_MOVE;
        pend_x = tx; pend_y = ty;
        pend_speed = (speed_mm_s == 0) ? 250 : speed_mm_s;
        return true;
    }
    int32_t mx, my;
    int16_t hc;
    map_get(&mx, &my, &hc);
    if (tx == mx && ty == my) return true;     // 零位移：调用方立即确认
    nav_target_x = tx;
    nav_target_y = ty;
    nav_speed_limit = (speed_mm_s == 0) ? 250 : speed_mm_s;
    // 移动中保持【提交时刻的真实航向】——不取整到四态。
    // 取整会让 MOVE 的航向环把车头"拽回最近的四态"：上一段转向留下的任何残差
    // （<45°）都被下一段 MOVE 悄悄抹平，口字形因此看起来准，却掩盖了转向本身
    // 的误差（实测 2026-09-27：连续原地转向没有 MOVE 兜底，误差就暴露）。取整
    // 还有隐患：航向偏差 >45° 时会把车转错象限。此处只锁不修——转向的正确性
    // 由转向自己负责（NAV_SETTLING 的到位复核）。
    nav_yaw_target_c = hc;
    // 看门狗按距离缩放：期望 = 距离/速度下限 ×3 + 3s，封顶 MAP_NAV_WATCHDOG_MS。
    // 例：200mm → (200/20)×3+3 = 33s 封顶 15s；实际用 dist/期望速度更准：
    // 期望 = dist/(限速或 max) + 6s。避免 15s 固定窗口下小距离堵转也等满 15s。
    const int32_t dx_ = tx - mx, dy_ = ty - my;
    const float dist_ = sqrtf((float)dx_ * dx_ + (float)dy_ * dy_);
    const float spd = (nav_speed_limit > 0) ? (float)nav_speed_limit
                                            : (float)NAV_MAX_SPEED_MM_S;
    uint32_t wd = (uint32_t)(dist_ / spd * 1000.0f * 3.0f) + 3000;
    nav_watchdog_ms = (wd > MAP_NAV_WATCHDOG_MS) ? MAP_NAV_WATCHDOG_MS : wd;
    nav_state = NAV_MOVE;
    nav_reason = 0;
    nav_armed_ms = millis();
    nav_stall_ms = nav_armed_ms;
    nav_last_pos_x = mx; nav_last_pos_y = my;
    nav_stall_yaw_deg = (float)hc / 100.0f;
    nav_ctrl_last_ms = 0;                      // 下一 tick 立即控制
    return true;
}

// 航向取整到四态（0/90/180/270°，输入输出 0.01°）：§4.2 四点量化。
static int32_t quantize_heading_c(int32_t c) {
    c %= 36000;
    if (c < 0) c += 36000;
    return ((c + 4500) / 9000) % 4 * 9000;
}

// 速度闭环转向提交：锁存量化目标角，进入 NAV_TURN；由 map_nav_tick
// 的航向环驱动（ω = KP×yaw误差），误差进死区后锚定基准并确认到位。
bool map_turn_to(int32_t target_c) {
    if (!calib_done) {
        // 未标定禁止转向（同 map_move_to：复位后坐标系丢失，先标定）
        return false;
    }
    if (nav_state != NAV_IDLE) {               // 忙：排队
        pending_cmd = CMD_TURN;
        pend_target_c = target_c;
        return true;
    }
    mecanum_odom_t o;
    mecanum_get_odom(&o);
    const int32_t q = quantize_heading_c(target_c);
    const int32_t cur_c = (int32_t)lroundf(map_heading_deg(&o) * 100.0f);
    int32_t delta_c = q - cur_c;                       // 取短程方向
    while (delta_c > 18000) delta_c -= 36000;
    while (delta_c <= -18000) delta_c += 36000;
    if (lroundf((float)delta_c / 100.0f) == 0) {
        // 已在该四态附近（<0.5°）：不动作，立即确认到位。
        // 注意：不再锚定 heading_origin / 重置 yaw0——锚定会把显示角强设为
        // 目标角、吃掉真实转向误差，导致位置环投影用假航向 → 轨迹弧线
        // （实测：IMU 高精度但跑一圈偏 15°，根源是锚定制造假航向，2026-08-16）。
        map_nav_report(1);
        return true;
    }
    nav_yaw_target_c = q;
    turn_arc0_mm = mecanum_enc_rot_arc_mm();      // 转向起点（标度自检用）
    turn_head0_deg = map_heading_deg(&o);
    nav_state = NAV_TURN;
    nav_reason = 1;
    nav_armed_ms = millis();
    nav_watchdog_ms = MAP_NAV_WATCHDOG_MS;   // 转向用固定窗口（角度差≤180°，15s 足够）
    nav_stall_ms = nav_armed_ms;
    nav_stall_yaw_deg = map_heading_deg(&o);
    nav_ctrl_last_ms = 0;
    return true;
}

// ── 到位上报实现 ───────────────────────────────────────────
void map_set_arrived_cb(map_arrived_cb_t cb) { arrived_cb = cb; }

void map_nav_disarm(void) {
    nav_state = NAV_IDLE;
    pending_cmd = CMD_NONE;           // 停止时清空命令队列：残留命令不得自动执行
    nav_reason = 0;
    mecanum_nav_speed(0, 0, 0.0f);   // 停车（内部置 chassis_moving=false）
}

static void map_nav_emit(uint8_t reason) {
    if (arrived_cb == NULL) return;
    int32_t mx, my;
    int16_t yaw_c;
    map_get(&mx, &my, &yaw_c);
    arrived_cb(reason, mx, my, yaw_c);
}

void map_nav_report(uint8_t reason) { map_nav_emit(reason); }

// 转向标度自检：同一物理转角的两个独立测量——陀螺积分角 vs 编码器旋转弧长。
// 二者反解出的半径若严重偏离 MECANUM_TURN_RADIUS_MM，说明陀螺标度/量程不对
// （车会物理多转/少转而 odom 看不出来）。超差时按秒节流报警。
//
// 累计正交核对（常开）：odom、闭环残差、单次转向偏差全都和陀螺同源，证明不了
// 标度；唯一判据就是这里的【编码器弧长 ÷ 陀螺转角】。单次转向的打滑/回摆噪声
// 可达 ±2%，远大于要量的 1% 级标度误差，所以按方向把多次转向的 Σ弧长/Σ陀螺角
// 累加，随机噪声按 √n 收敛。打印的"建议 x" = R ÷ MECANUM_TURN_RADIUS_MM，
// 直接乘到该方向的 GYRO_SCALE_CW/CCW 上（R 偏小 = 陀螺多报 = 物理少转 = 标度调小）。
static double   sck_cw_arc = 0.0,  sck_cw_head = 0.0;   // 物理顺时针（航向递增 → GYRO_SCALE_CW）
static double   sck_ccw_arc = 0.0, sck_ccw_head = 0.0;  // 物理逆时针（→ GYRO_SCALE_CCW）
static uint32_t sck_cw_n = 0, sck_ccw_n = 0;

static float sck_r_of(double arc, double head_deg) {
    const double rad = fabs(head_deg) * (double)M_PI / 180.0;
    return (rad > 1e-6) ? (float)(fabs(arc) / rad) : 0.0f;
}

static void map_turn_scale_selfcheck(float gyro_delta_deg, float enc_arc_mm) {
    const float rad = fabsf(gyro_delta_deg) * (float)M_PI / 180.0f;
    if (rad < 0.05f) return;                       // 转角太小，不做判据
    const float r_true = fabsf(enc_arc_mm) / rad;

    // 累计（d_head>0 = 航向递增 = 物理顺时针 = GYRO_SCALE_CW 那一路）
    double   *p_arc, *p_head;
    uint32_t *p_n;
    const char *dir;
    if (gyro_delta_deg > 0.0f) { p_arc = &sck_cw_arc;  p_head = &sck_cw_head;  p_n = &sck_cw_n;  dir = "CW "; }
    else                       { p_arc = &sck_ccw_arc; p_head = &sck_ccw_head; p_n = &sck_ccw_n; dir = "CCW"; }
    *p_arc  += enc_arc_mm;
    *p_head += gyro_delta_deg;
    (*p_n)++;
    const float r_cum = sck_r_of(*p_arc, *p_head);
    Serial.printf("[R] %s 本转 R=%.1fmm | 累计 n=%u R=%.1fmm (Σ陀螺=%+.1f° Σ弧长=%+.1fmm) -> 建议标度 x%.4f\n",
                  dir, r_true, (unsigned)*p_n, r_cum, (float)*p_head, (float)*p_arc,
                  r_cum / (float)MECANUM_TURN_RADIUS_MM);

    const float err = (r_true - (float)MECANUM_TURN_RADIUS_MM) /
                      (float)MECANUM_TURN_RADIUS_MM;
    if (fabsf(err) <= 0.40f) return;               // 容差 40%（含打滑/标定差）
    static uint32_t last_warn_ms = 0;
    const uint32_t now = millis();
    if (now - last_warn_ms < 1000) return;
    last_warn_ms = now;
    Serial.printf("[M!] 航向标度自检异常：编码器反解 R=%.0fmm（应≈%.0f）→ 陀螺量程/标度可疑\n",
                  r_true, (float)MECANUM_TURN_RADIUS_MM);
}

static void map_nav_tick(void) {
    const uint32_t now = millis();

    // 静止确认：位置/航向进死区 → 停车 → 稳定计时 → 【复核】→ 上报到位。
    // 【为什么必须复核 2026-09-27】原先只按时间到点就 ARRIVED：转向/移动的
    // 余速、轮子滑移在 settle 窗口内把姿态带出死区，也被照样放行。口字形每
    // 一步后紧跟 MOVE，MOVE 的航向环会把车头拉回四态、掩盖了这个洞；连续
    // 原地转向没有 MOVE 兜底，误差就一路累积暴露（原地转 360° 物理偏差明显
    // 大于口字形）。复核不通过 → 退回控制环继续修，停滞窗口重新起算。
    if (nav_state == NAV_SETTLING) {
        if (now - nav_settle_ms >= NAV_ARRIVE_SETTLE_MS) {
            mecanum_odom_t o;
            mecanum_get_odom(&o);
            const float yaw_dead_deg = (float)NAV_YAW_DEAD_CDEG / 100.0f;
            const float yaw_err = norm180_deg(map_heading_deg(&o) -
                                              (float)nav_yaw_target_c / 100.0f);
            bool in_tol = fabsf(yaw_err) <= yaw_dead_deg;
            int32_t mx = 0, my = 0;
            if (!nav_settle_turn) {
                int16_t hc;
                map_get(&mx, &my, &hc);
                const float ex = (float)nav_target_x - (float)mx;
                const float ey = (float)nav_target_y - (float)my;
                in_tol = in_tol &&
                         (sqrtf(ex * ex + ey * ey) <= (float)NAV_POS_DEAD_MM);
            }
            if (in_tol) {
                if (nav_settle_turn) {
                    // 常开：转向标度自检（陀螺 vs 编码器）
                    const float d_head = norm180_deg(map_heading_deg(&o) - turn_head0_deg);
                    const float d_arc = mecanum_enc_rot_arc_mm() - turn_arc0_mm;
                    map_turn_scale_selfcheck(d_head, d_arc);
#if MAP_DIAG
                    const float d_rad = fabsf(d_head) * (float)M_PI / 180.0f;
                    if (d_rad > 0.02f) {
                        Serial.printf("[IR] turn: 陀螺Δ=%+.2f°  编码器弧长=%+.1fmm  -> R_true=%.1fmm\n",
                                      d_head, d_arc, fabsf(d_arc) / d_rad);
                    }
#endif
                }
                map_nav_emit(nav_reason);
                nav_state = NAV_IDLE;
                // 取出队列中的下一条命令自动执行（连续下发不丢命令）
                if (pending_cmd == CMD_MOVE) {
                    pending_cmd = CMD_NONE;
                    map_move_to(pend_x, pend_y, pend_speed);
                } else if (pending_cmd == CMD_TURN) {
                    pending_cmd = CMD_NONE;
                    map_turn_to(pend_target_c);
                }
            } else {
                // 带病不过关：退回控制环继续修正
                Serial.printf("[N] settle 复核未过（%s）：yaw_err=%+.2f° 回环重修\n",
                              nav_settle_turn ? "转向" : "平移", yaw_err);
                nav_state = nav_settle_turn ? NAV_TURN : NAV_MOVE;
                nav_ctrl_last_ms = 0;              // 下一 tick 立即控制
                nav_stall_ms = now;                // 停滞窗口重新起算
                nav_stall_yaw_deg = map_heading_deg(&o);
                if (!nav_settle_turn) {
                    nav_last_pos_x = mx;
                    nav_last_pos_y = my;
                }
            }
        }
        return;
    }
    if (nav_state == NAV_IDLE) return;

    // 控制周期节流（与状态帧 ODOM_PERIOD_MS 独立）
    if (now - nav_ctrl_last_ms < NAV_CTRL_PERIOD_MS) return;
    nav_ctrl_last_ms = now;

    // 看门狗：长时间不到位（堵转/打滑/odom 失效）也要上报，禁止宿主永久等待。
    // 双判据：
    //  1) 动态超时（nav_watchdog_ms，按目标距离缩放，提交时算好）
    //  2) 停滞检测：位置/航向持续 NAV_STALL_TIMEOUT_MS 无变化 → 反馈失效/堵转
    if (now - nav_armed_ms > nav_watchdog_ms) {
        mecanum_nav_speed(0, 0, 0.0f);
        map_nav_emit(2);
        nav_state = NAV_IDLE;
        return;
    }
    mecanum_odom_t o;
    mecanum_get_odom(&o);
    // 停滞检测：MOVE 看位置（x,y），TURN 看航向（yaw_rel 变化）
    if (nav_state == NAV_MOVE) {
        const int32_t pos_dx = (int32_t)o.x - nav_last_pos_x;
        const int32_t pos_dy = (int32_t)o.y - nav_last_pos_y;
        if (pos_dx * pos_dx + pos_dy * pos_dy >= NAV_STALL_MOVE_MM2) {
            nav_stall_ms = now;                 // 位置有实质变化：复位停滞计时
            nav_last_pos_x = (int32_t)o.x; nav_last_pos_y = (int32_t)o.y;
        } else if (now - nav_stall_ms > NAV_STALL_TIMEOUT_MS) {
            mecanum_nav_speed(0, 0, 0.0f);      // 堵转/打滑/odom 失效：立即停
            map_nav_emit(2);
            nav_state = NAV_IDLE;
            return;
        }
    } else if (nav_state == NAV_TURN) {
        // 航向变化停滞：当前显示航向与提交时差值 < NAV_STALL_YAW_CDEG 持续超时
        const float stall_yaw_deg = fabsf(map_heading_deg(&o) - nav_stall_yaw_deg);
        if (stall_yaw_deg < (float)NAV_STALL_YAW_CDEG / 100.0f) {
            if (now - nav_stall_ms > NAV_STALL_TIMEOUT_MS) {
                mecanum_nav_speed(0, 0, 0.0f);
                map_nav_emit(2);
                nav_state = NAV_IDLE;
                return;
            }
        } else {
            nav_stall_ms = now;
            nav_stall_yaw_deg = map_heading_deg(&o);
        }
    }
    const float heading = map_heading_deg(&o);          // 场地系视觉角（度）
    // 【轮序翻转后符号】正 omega 物理=逆时针（mecanum.cpp 轮序表），而显示
    // 航向逆时针时递减（heading=origin−yaw_rel，陀螺正=物理逆时针），故误差
    // 取 heading−target 才能让 omega>0 对应"需要逆时针"——负反馈。
    // 翻转前（旧轮序正 omega 物理=顺时针）此式是 target−heading，勿改回。
    float yaw_err = norm180_deg(heading - (float)nav_yaw_target_c / 100.0f);  // 短程化
    const float yaw_dead_deg = (float)NAV_YAW_DEAD_CDEG / 100.0f;

    // ── NAV_TURN：航向环（ω = KP×误差，限幅）──────────────
    if (nav_state == NAV_TURN) {
        if (fabsf(yaw_err) <= yaw_dead_deg) {
            // 到位：不再锚定/重置基准（删除锚定——见 map_turn_to 注释：
            // 锚定制造假航向导致位置环投影错、轨迹弧线、跑圈偏 15°）。
            // 显示角 = 标定角 − 真实陀螺仪累积转角，即真实物理航向。
            mecanum_nav_speed(0, 0, 0.0f);
            nav_settle_turn = true;
            nav_state = NAV_SETTLING;
            nav_settle_ms = now;
            return;
        }
        float omega = NAV_YAW_KP * yaw_err;
        if (omega > NAV_YAW_MAX_DEG_S) omega = NAV_YAW_MAX_DEG_S;
        else if (omega < -NAV_YAW_MAX_DEG_S) omega = -NAV_YAW_MAX_DEG_S;
#if MAP_DIAG
        // ── 临时诊断：转向环每秒统计（控制频率 / 误差 / 指令与实测转速）──
        {
            static uint32_t tn_ms = 0; static uint32_t tn = 0; static double tw = 0.0;
            static float th0 = 0.0f; static bool th0_ok = false;
            tn++; tw += omega;
            if (!th0_ok) { th0 = heading; th0_ok = true; tn_ms = now; }
            if (now - tn_ms >= 1000) {
                Serial.printf("[TN] ctrl=%u/s err=%+.2f° cmdavg=%+.2f°/s meas=%+.2f°/s\n",
                              (unsigned)tn, yaw_err, (float)(tw / tn),
                              norm180_deg(heading - th0));
                tn_ms = now; tn = 0; tw = 0.0; th0 = heading;
            }
        }
#endif
        mecanum_nav_speed(0, 0, omega);
        return;
    }

    // ── NAV_MOVE：位置环 + 航向环 ─────────────────────────
    int32_t mx, my;
    int16_t hc;
    map_get(&mx, &my, &hc);
    const float ex = (float)nav_target_x - (float)mx;   // 场地系误差
    const float ey = (float)nav_target_y - (float)my;
    const float dist = sqrtf(ex * ex + ey * ey);

    // 位置与航向同时进死区 → 停车确认
    if (dist <= (float)NAV_POS_DEAD_MM && fabsf(yaw_err) <= yaw_dead_deg) {
        mecanum_nav_speed(0, 0, 0.0f);
        nav_settle_turn = false;
        nav_state = NAV_SETTLING;
        nav_settle_ms = now;
        return;
    }

    // 车体系误差（场地系误差投影到车体系单位向量，y 下系）
    // 车头方向=(cos h, sin h)，车体左=(sin h, -cos h)，故：
    //   ex_b = ex*cos h + ey*sin h；ey_b = ex*sin h - ey*cos h
    // （旧公式用数学系 -h 旋转，ey_b 符号反；x 方向对称所以直线测试未暴露）
    const float h = heading * (float)M_PI / 180.0f;
    const float ex_b = ex * cosf(h) + ey * sinf(h);
    const float ey_b = ex * sinf(h) - ey * cosf(h);

    // ── 位置环：结构由 NAV_POS_AXIS_INDEP 选择（2026-08-21 A/B 对照）─
    // 模式 1（逐轴独立）：v = KP×误差，各自限幅。**只能逐轴限幅，不能对
    // 合成向量整体缩放**——主轴误差 2000mm 时整体缩放会把次轴 38mm/s 的
    // 修正等比压成 ~4mm/s（弓形复现 32mm 的根因）。对角合成超限用
    // 1.414×限速软上限兜底（仅两轴同时满幅的对角工况）。
    // 模式 0（旧分配）：vx = ex_b/dist × v——长程移动时次要轴修正 ≈ 偏差/
    // 总距离 × 限速（左移 2000 时 x 偏 25mm 仅 ~3mm/s 修正），弓形 ~26mm；
    // 运动轮廓平滑（无连续横向修正），用于 A/B 对照验证打滑差异。
    float vx, vy;
#if NAV_POS_AXIS_INDEP
    vx = NAV_POS_KP * ex_b;
    vy = NAV_POS_KP * ey_b;
#else
    {
        const float dist = sqrtf(ex * ex + ey * ey);
        float v = NAV_POS_KP * dist;
        if (v > (float)NAV_MAX_SPEED_MM_S) v = (float)NAV_MAX_SPEED_MM_S;
        if (v > (float)nav_speed_limit) v = (float)nav_speed_limit;
        if (dist < (float)NAV_SLOW_DIST_MM) {
            const float v_slow = (float)NAV_MAX_SPEED_MM_S * dist / (float)NAV_SLOW_DIST_MM;
            if (v > v_slow) {
                v = v_slow < (float)NAV_MIN_SPEED_MM_S ? (float)NAV_MIN_SPEED_MM_S : v_slow;
            }
        }
        const float inv = dist > 0.001f ? v / dist : 0.0f;
        vx = ex_b * inv;
        vy = ey_b * inv;
    }
#endif

    // ── 航向环→位置环耦合：航向误差 ε≠0 时航向环正把车转回目标方向
    // （ω∝ε），旋转中的路径向旋转侧弯曲 → 叠加反向横向修正，让航向信息
    // 参与位置输出。符号：车头偏右(ε>0) → ω<0 顺时针 → 路径偏右(−Y) →
    // 修正向左(+Y)：vy += −K×ε。单位 mm/s/度（NAV_YAW_POS_KP 可标定）。
    vy += -NAV_YAW_POS_KP * yaw_err;

#if NAV_POS_AXIS_INDEP
    // 逐轴限幅（物理上限与命令限速的最小值）
    const float vcap = (float)NAV_MAX_SPEED_MM_S < (float)nav_speed_limit
                       ? (float)NAV_MAX_SPEED_MM_S : (float)nav_speed_limit;
    if (vx > vcap) vx = vcap; else if (vx < -vcap) vx = -vcap;
    if (vy > vcap) vy = vcap; else if (vy < -vcap) vy = -vcap;

    // 对角软上限（√2×限速，仅两轴同时满幅时触发，保留方向）
    float vmag = sqrtf(vx * vx + vy * vy);
    const float vdiag = vcap * 1.41421356f;
    if (vmag > vdiag) {
        vx *= vdiag / vmag;
        vy *= vdiag / vmag;
        vmag = vdiag;
    }
    // 减速区：接近目标线性降速（两轴误差都小，等比缩放不伤修正方向）
    if (dist < (float)NAV_SLOW_DIST_MM && vmag > 0.001f) {
        const float v_slow = (float)NAV_MAX_SPEED_MM_S * dist / (float)NAV_SLOW_DIST_MM;
        if (vmag > v_slow) {
            vx *= v_slow / vmag;
            vy *= v_slow / vmag;
        }
    }
#endif

    // 航向环：ω 修正（移动中保持目标航向，限幅）
    float omega = NAV_YAW_KP * yaw_err;
    if (omega > NAV_YAW_MAX_DEG_S) omega = NAV_YAW_MAX_DEG_S;
    else if (omega < -NAV_YAW_MAX_DEG_S) omega = -NAV_YAW_MAX_DEG_S;

    mecanum_nav_speed((int32_t)lroundf(vx), (int32_t)lroundf(vy), omega);
}

// 周期状态帧：0xAA 0x0D 0xFE 0x05 [map_x_i32][map_y_i32][yaw_i16 0.01°][flags]
void map_tick(void) {
    const uint32_t now = millis();

    // 到位状态机（NAV 控制环 + ARRIVED 上报）必须每圈都进来：它自己按
    // NAV_CTRL_PERIOD_MS(50ms=20Hz) 节流。【2026-09-27 修复】此前它被下面的
    // 状态帧门控 ODOM_PERIOD_MS(100ms) 一起挡住 → 控制环实际只有 10Hz，
    // NAV_CTRL_PERIOD_MS 形同虚设（实测 [TN] ctrl=10/s）。
    map_nav_tick();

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
