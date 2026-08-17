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
static int32_t  nav_target_x = 0, nav_target_y = 0;  // MOVE_TO 目标（场地系）
static uint16_t nav_speed_limit = 250;   // MOVE_TO 速度上限
static int32_t  nav_yaw_target_c = 0;    // 航向目标（0.01°，四点量化）
static uint32_t nav_ctrl_last_ms = 0;    // 控制周期计时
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
// R(MAP_HEADING_DEG)·(ox, oy) + 标定偏移——【常量旋转】。
// 场地系为 x 右 y 下，y 下系旋转矩阵（视觉角 h，顺时针为正）：
//   mx = Δox*cos h - Δoy*sin h
//   my = -Δox*sin h - Δoy*cos h      （y 下系翻转，勿用数学系公式）
// 验证（MAP_HEADING_DEG=180，启动车头朝西）：+X→(-1,0) 西、+Y→(0,+1) 南 ✓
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
    *mx = calib_map_x + dx * c - dy * s;
    *my = calib_map_y - dx * s - dy * c;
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
    nav_yaw_target_c = quantize_heading_c(hc); // 移动中保持起始航向（四态）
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

// ── 航向双环 PI（Tuzfucius 结构，方案B：外环 PI 消除稳态误差）──────
// 外环：角度差 → 期望角速度 ω_ref = KP×err + KI_ang×∫err（PI，限幅）
// 内环：ω_ref 与实测角速度（gyro_z）之差 → 输出 ω（P，阻尼）
// 外环积分消除 P-P 级联的稳态角度残差（实测纯P双环 90° 转向误差 -1.23°，
// 加积分后应收敛到死区内）。抗积分饱和 + 新目标清零。
static float nav_yaw_int = 0.0f;   // 外环积分（度·控制周期，抗饱和限幅）
static float nav_yaw_omega(float yaw_err_deg) {
    float omega;
    if (NAV_YAW_KI > 0.0f) {
        // 外环 PI：期望角速度（积分消除稳态误差）
        // 误差方向反转（过冲/新目标）清零积分，防超调；抗饱和限幅。
        if (nav_yaw_int * yaw_err_deg < 0.0f) nav_yaw_int = 0.0f;
        nav_yaw_int += yaw_err_deg;   // 每控制周期（50ms）累加
        const float int_lim = NAV_YAW_INT_LIMIT_DEG;
        if (nav_yaw_int > int_lim) nav_yaw_int = int_lim;
        else if (nav_yaw_int < -int_lim) nav_yaw_int = -int_lim;
        float ref = NAV_YAW_KP * yaw_err_deg + NAV_YAW_KI_ANG * nav_yaw_int;
        if (ref > NAV_YAW_MAX_DEG_S) ref = NAV_YAW_MAX_DEG_S;
        else if (ref < -NAV_YAW_MAX_DEG_S) ref = -NAV_YAW_MAX_DEG_S;
        omega = NAV_YAW_KI * (ref - mecanum_yaw_rate_deg_s());
    } else {
        omega = NAV_YAW_KP * yaw_err_deg;
    }
    if (omega > NAV_YAW_MAX_DEG_S) omega = NAV_YAW_MAX_DEG_S;
    else if (omega < -NAV_YAW_MAX_DEG_S) omega = -NAV_YAW_MAX_DEG_S;
    return omega;
}

static void map_nav_tick(void) {
    const uint32_t now = millis();

    // 静止确认：位置/航向已进死区并停车，稳定计时后上报到位
    if (nav_state == NAV_SETTLING) {
        if (now - nav_settle_ms >= NAV_ARRIVE_SETTLE_MS) {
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
    float yaw_err = (float)nav_yaw_target_c / 100.0f - heading;
    while (yaw_err > 180.0f) yaw_err -= 360.0f;         // 短程化
    while (yaw_err < -180.0f) yaw_err += 360.0f;
    const float yaw_dead_deg = (float)NAV_YAW_DEAD_CDEG / 100.0f;

    // ── NAV_TURN：航向环（ω = KP×误差，限幅）──────────────
    if (nav_state == NAV_TURN) {
        if (fabsf(yaw_err) <= yaw_dead_deg) {
            // 到位：不再锚定/重置基准（删除锚定——见 map_turn_to 注释：
            // 锚定制造假航向导致位置环投影错、轨迹弧线、跑圈偏 15°）。
            // 显示角 = 标定角 − 真实陀螺仪累积转角，即真实物理航向。
            mecanum_nav_speed(0, 0, 0.0f);
            nav_state = NAV_SETTLING;
            nav_settle_ms = now;
            return;
        }
        float omega = nav_yaw_omega(yaw_err);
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

    // 速度：比例 + 减速区曲线 + 上限/下限（命令速度参数参与限制）
    float v = NAV_POS_KP * dist;
    if (v > (float)NAV_MAX_SPEED_MM_S) v = (float)NAV_MAX_SPEED_MM_S;
    if (v > (float)nav_speed_limit) v = (float)nav_speed_limit;
    if (dist < (float)NAV_SLOW_DIST_MM) {
        const float v_slow = (float)NAV_MAX_SPEED_MM_S * dist / (float)NAV_SLOW_DIST_MM;
        if (v > v_slow) {
            v = v_slow < (float)NAV_MIN_SPEED_MM_S ? (float)NAV_MIN_SPEED_MM_S : v_slow;
        }
    }

    // 航向环：ω 修正（移动中保持目标航向，双环限幅，见 nav_yaw_omega）
    float omega = nav_yaw_omega(yaw_err);

    const int32_t vx = (int32_t)lroundf(ex_b / dist * v);
    const int32_t vy = (int32_t)lroundf(ey_b / dist * v);
    mecanum_nav_speed(vx, vy, omega);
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
    // flags: bit0=moving, bit1=calibrated（标定真相，web 标定状态显示）
    f[14] = (o.moving ? 0x01 : 0x00) | (calib_done ? 0x02 : 0x00);
    Serial.write(f, sizeof f);

    map_nav_tick();  // 到位状态机（ARRIVED 上报）
}
