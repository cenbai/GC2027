#include "nav.h"
#include "nav_path.h"

#include "map.h"
#include "mecanum.h"
#include "chassis_config.h"

#include <Arduino.h>
#include <math.h>

// ── 导航状态机（速度闭环内核）──────────────────────────────
typedef enum { NAV_IDLE, NAV_MOVE, NAV_TURN, NAV_SETTLING } nav_state_t;
static nav_state_t nav_state = NAV_IDLE;
static uint8_t  nav_reason = 0;          // 0=平移到位 1=转向到位 2=反馈/边界/发送安全故障
static uint32_t nav_armed_ms = 0;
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
static nav_arrived_cb_t arrived_cb = NULL;

// ── 命令队列：nav 忙时排队，当前命令完成后自动执行下一条 ──────
// 解决"连续下发 MOVE_TO/TURN_TO 时后一条静默失败"的时序问题
// （实测：标定后立即 TURN_TO 会因上一命令未完成被拒绝）。
typedef enum { CMD_NONE, CMD_MOVE, CMD_TURN } pending_cmd_t;
static pending_cmd_t pending_cmd = CMD_NONE;
static int32_t  pend_x = 0, pend_y = 0;       // CMD_MOVE 参数
static uint16_t pend_speed = 250;
static int32_t  pend_target_c = 0;            // CMD_TURN 参数

// 角度归一化到 (-180, 180]（度）：航向误差短程化，多处共用。
static float norm180_deg(float a) {
    while (a > 180.0f) a -= 360.0f;
    while (a < -180.0f) a += 360.0f;
    return a;
}

// 速度闭环平移提交：锁存目标点与目标航向（当前航向四点量化），
// 进入 NAV_MOVE；实际运动由 nav_tick 的位置环驱动。
// 零位移（已在目标点）返回 true 不动作——由调用方按需立即确认到位。
// （"未标定拒绝"安全网在 map_move_to 包装层，本函数假设已标定。）
bool nav_move_to(int32_t tx, int32_t ty, uint16_t speed_mm_s) {
    if (nav_path_running()) return false;      // 路径执行期不混跑单目标命令
    if (nav_state != NAV_IDLE) {               // 忙：排队待当前命令完成后执行
        if(pending_cmd!=CMD_NONE)return false; // 满槽拒绝，不覆盖已受理命令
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
    nav_state = NAV_MOVE;
    nav_reason = 0;
    nav_armed_ms = millis();
    nav_stall_ms = nav_armed_ms;
    mecanum_odom_t progress_origin; mecanum_get_odom(&progress_origin);
    nav_last_pos_x=progress_origin.x;nav_last_pos_y=progress_origin.y;
    nav_stall_yaw_deg=map_heading_deg(&progress_origin);
    nav_ctrl_last_ms = 0;                      // 下一 tick 立即控制
    return true;
}

// 航向取整到四态（0/90/180/270°，输入输出 0.01°）：§4.2 四点量化。
static int32_t quantize_heading_c(int32_t c) {
    c %= 36000;
    if (c < 0) c += 36000;
    return ((c + 4500) / 9000) % 4 * 9000;
}

// 速度闭环转向提交：锁存量化目标角，进入 NAV_TURN；由 nav_tick
// 的航向环驱动（ω = KP×yaw误差），误差进死区后锚定基准并确认到位。
bool nav_turn_to(int32_t target_c) {
    if (nav_path_running()) return false;      // 路径执行期不混跑单目标命令
    if (nav_state != NAV_IDLE) {               // 忙：排队
        if(pending_cmd!=CMD_NONE)return false; // 满槽拒绝，不覆盖已受理命令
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
        nav_report(1);
        return true;
    }
    nav_yaw_target_c = q;
    turn_arc0_mm = mecanum_enc_rot_arc_mm();      // 转向起点（标度自检用）
    turn_head0_deg = map_heading_deg(&o);
    nav_state = NAV_TURN;
    nav_reason = 1;
    nav_armed_ms = millis();
    nav_stall_ms = nav_armed_ms;
    nav_stall_yaw_deg = map_heading_deg(&o);
    nav_ctrl_last_ms = 0;
    return true;
}

// ── 到位上报实现 ───────────────────────────────────────────
void nav_set_arrived_cb(nav_arrived_cb_t cb) { arrived_cb = cb; }

// 新增（additive，2026-09-29）：NAV 忙查询，供 exec 互锁
// "nav 忙 → 拒绝一切 manip 动作"（docs/机械臂模块设计.md §6（互锁归 exec））。
// NAV_SETTLING（到位静止确认中）也算忙：避免确认窗口内插入操纵动作。
bool nav_is_busy(void) { return nav_state != NAV_IDLE || nav_path_running(); }

void nav_disarm(void) {
    nav_path_abort();                 // 0x02 STOP：路径执行也一并中止
    nav_state = NAV_IDLE;
    pending_cmd = CMD_NONE;           // 停止时清空命令队列：残留命令不得自动执行
    nav_reason = 0;
    mecanum_nav_speed(0, 0, 0.0f);   // 停车（内部置 chassis_moving=false）
}

static void nav_emit(uint8_t reason) {
    if (arrived_cb == NULL) return;
    int32_t mx, my;
    int16_t yaw_c;
    map_get(&mx, &my, &yaw_c);
    arrived_cb(reason, mx, my, yaw_c);
}

void nav_report(uint8_t reason) { nav_emit(reason); }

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

void nav_tick(void) {
    const uint32_t now = millis();

    // 【2026-10-05 场地边界保护】odom 越界 = 反馈失效/假目标（见 config/nav.h）：
    // 立即停车上报，禁止朝假目标继续追——撞墙事故的直接防线。
    {
        int32_t bx = 0, by = 0;
        int16_t bh = 0;
        map_get(&bx, &by, &bh);
        if (bx < (int32_t)NAV_FIELD_MIN_MM || bx > (int32_t)NAV_FIELD_MAX_MM ||
            by < (int32_t)NAV_FIELD_MIN_MM || by > (int32_t)NAV_FIELD_MAX_MM) {
            static uint32_t oob_last_ms = 0;
            mecanum_nav_speed(0, 0, 0.0f);
            if (nav_path_running()) {
                nav_path_abort();
                nav_emit(2);
            }
            if (nav_state != NAV_IDLE) {
                nav_emit(2);
                nav_state = NAV_IDLE;
                pending_cmd = CMD_NONE; // 边界故障后不自动发旧队列
            }
            if (now - oob_last_ms >= 500) {
                oob_last_ms = now;
                Serial.printf("[N!] odom 越界 pos=(%ld,%ld) 超出 [%d,%d] ⇒ 停车 reason=2\n",
                              (long)bx, (long)by,
                              (int)NAV_FIELD_MIN_MM, (int)NAV_FIELD_MAX_MM);
            }
            return;
        }
    }

    // 路径执行期：控制权交给路径执行器（内部按 NAV_CTRL_PERIOD_MS 节流）。
    if (nav_path_running()) {
        nav_path_tick(now);
        return;
    }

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
            const float yaw_err = norm180_deg(map_heading_deg(&o) -
                                              (float)nav_yaw_target_c / 100.0f);
            // 复核航向容差必须与触发条件一致（统一用停带 0.35°）：曾转向用停带、
            // 平移用 0.2° 死区——NAV_MOVE 触发按 0.35° 停住，200ms 后按 0.2° 复核
            // 必然不过（转向残差常态 ±0.25~0.34°）→ 回环重修振荡直至看门狗误杀
            // （2026-10-01 实测 [N] settle 复核未过 yaw_err=-0.23°，位置早已到位）。
            // 0.35° 对位置的影响：600mm 移动横向 ≈3.7mm，在死区量级且后续段自纠。
            const float yaw_tol = (float)NAV_YAW_HOLD_CDEG / 100.0f;
            bool in_tol = fabsf(yaw_err) <= yaw_tol;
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
                nav_emit(nav_reason);
                nav_state = NAV_IDLE;
                // 取出队列中的下一条命令自动执行（连续下发不丢命令）
                if (pending_cmd == CMD_MOVE) {
                    pending_cmd = CMD_NONE;
                    nav_move_to(pend_x, pend_y, pend_speed);
                } else if (pending_cmd == CMD_TURN) {
                    pending_cmd = CMD_NONE;
                    nav_turn_to(pend_target_c);
                }
            } else {
                // 带病不过关：退回控制环继续修正
                // 【2026-10-05 埋点】原行只打 yaw_err，看不出失败在位置还是航向：
                // 实测 yaw_err 仅 -0.16° 却每次都判"复核未过"→ 失败在位置判据。
                // 这里补打 pos_err 与失败项，用于把"复核窗内位置跑了多少"量出来。
                float pos_err = -1.0f;
                if (!nav_settle_turn) {
                    int32_t px = 0, py = 0;
                    int16_t ph = 0;
                    map_get(&px, &py, &ph);
                    const float pex = (float)nav_target_x - (float)px;
                    const float pey = (float)nav_target_y - (float)py;
                    pos_err = sqrtf(pex * pex + pey * pey);
                }
                const bool yaw_bad = fabsf(yaw_err) > (float)NAV_YAW_HOLD_CDEG / 100.0f;
                const bool pos_bad = (!nav_settle_turn) && (pos_err > (float)NAV_POS_DEAD_MM);
                Serial.printf("[N] settle 复核未过（%s）：yaw_err=%+.2f° pos_err=%.1fmm fail=%s 回环重修\n",
                              nav_settle_turn ? "转向" : "平移", yaw_err, pos_err,
                              pos_bad ? (yaw_bad ? "both" : "pos") : (yaw_bad ? "yaw" : "?"));

                nav_state = nav_settle_turn ? NAV_TURN : NAV_MOVE;
                nav_ctrl_last_ms = 0;              // 下一 tick 立即控制
                nav_stall_ms = now;                // 停滞窗口重新起算
                nav_stall_yaw_deg = map_heading_deg(&o);
                if (!nav_settle_turn) {
                    nav_last_pos_x = o.x;
                    nav_last_pos_y = o.y;
                }
            }
        }
        return;
    }
    if (nav_state == NAV_IDLE) return;

    // 控制周期节流（与状态帧 ODOM_PERIOD_MS 独立）
    if (now - nav_ctrl_last_ms < NAV_CTRL_PERIOD_MS) return;
    nav_ctrl_last_ms = now;

    // 累计耗时不证明故障；仅实际无进展/场地边界等保护可停车。
    mecanum_odom_t o;
    mecanum_get_odom(&o);
    // 停滞检测：MOVE 看位置（x,y），TURN 看航向（yaw_rel 变化）
    if (nav_state == NAV_MOVE) {
        const double pos_dx = (double)o.x - nav_last_pos_x;
        const double pos_dy = (double)o.y - nav_last_pos_y;
        int32_t px,py;int16_t ph;map_get(&px,&py,&ph);
        const double ex=(double)nav_target_x-px,ey=(double)nav_target_y-py;
        const bool position_done=ex*ex+ey*ey <= (double)NAV_POS_DEAD_MM*NAV_POS_DEAD_MM;
        // 位置已达标、只修航向时不要求产生平移；看实际航向进展。
        const bool yaw_progress=fabsf(norm180_deg(map_heading_deg(&o)-nav_stall_yaw_deg)) >= (float)NAV_STALL_YAW_CDEG/100.0f;
        if ((position_done && yaw_progress) || (!position_done && pos_dx * pos_dx + pos_dy * pos_dy >= NAV_STALL_MOVE_MM2)) {
            nav_stall_yaw_deg=map_heading_deg(&o);
            nav_stall_ms = now;                 // 位置有实质变化：复位停滞计时
            nav_last_pos_x = (int32_t)o.x; nav_last_pos_y = (int32_t)o.y;
        } else if (now - nav_stall_ms > NAV_STALL_TIMEOUT_MS) {
            mecanum_nav_speed(0, 0, 0.0f);      // 堵转/打滑/odom 失效：立即停
            nav_emit(2);
            nav_state = NAV_IDLE;
            pending_cmd = CMD_NONE;
            return;
        }
    } else if (nav_state == NAV_TURN) {
        // 航向变化停滞：当前显示航向与提交时差值 < NAV_STALL_YAW_CDEG 持续超时
        const float stall_yaw_deg = fabsf(norm180_deg(map_heading_deg(&o) - nav_stall_yaw_deg));
        if (stall_yaw_deg < (float)NAV_STALL_YAW_CDEG / 100.0f) {
            if (now - nav_stall_ms > NAV_STALL_TIMEOUT_MS) {
                mecanum_nav_speed(0, 0, 0.0f);
                nav_emit(2);
                nav_state = NAV_IDLE;
                pending_cmd = CMD_NONE;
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
        // 停带：|err|≤HOLD（0.35°）即精确停车进 settle——电机最低转速对应 ~1.39°/s，
        // 在 0.2° 死区外用 P 环收不干净（极限环），详见 NAV_YAW_HOLD_CDEG 注释。
        if (fabsf(yaw_err) <= (float)NAV_YAW_HOLD_CDEG / 100.0f) {
            // 到位：不再锚定/重置基准（删除锚定——见 nav_turn_to 注释：
            // 锚定制造假航向导致位置环投影错、轨迹弧线、跑圈偏 15°）。
            // 显示角 = 标定角 − 真实陀螺仪累积转角，即真实物理航向。
            if(!mecanum_nav_speed(0, 0, 0.0f)) {nav_state=NAV_IDLE;pending_cmd=CMD_NONE;nav_emit(2);return;}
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
        if(!mecanum_nav_speed(0, 0, omega)) {
            nav_state=NAV_IDLE;pending_cmd=CMD_NONE;nav_emit(2);
        }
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
    // 航向判据用停带（0.35°）：移动中航向环 ω 同样被最低转速 ~1.39°/s 钳底，
    // 0.2° 死区要靠慢振荡随机命中（到位延迟的隐藏来源），同 NAV_TURN 处理。
    if (dist <= (float)NAV_POS_DEAD_MM &&
        fabsf(yaw_err) <= (float)NAV_YAW_HOLD_CDEG / 100.0f) {
        if(!mecanum_nav_speed(0, 0, 0.0f)) {nav_state=NAV_IDLE;pending_cmd=CMD_NONE;nav_emit(2);return;}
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
        // 分段速度剖面（2026-10-01 定案）+ 里程计滞后前馈：
        //  远端：纯运动学减速 v=√(2·a·dist_eff)（快，全速巡航）
        //  近端：线性逼近 v=KP_end×dist_eff（准，死区 crossing ≤2mm/拍）
        // dist_eff = max(dist − NAV_LAG_COMP_MM, 0)：odom 视图滞后真实位置
        // ~15-25mm（0x36 轮询 + CAN 应答 + 运动后积压泄放），不补偿则命令
        // 速度恒按"偏远的距离"给 → 末端过冲 15~50mm 回摆（实测）。
        const float dist_eff = dist > NAV_LAG_COMP_MM ? dist - NAV_LAG_COMP_MM : 0.0f;
        float v;
        if (dist_eff > (float)NAV_END_DIST_MM)
            v = sqrtf(2.0f * NAV_DECEL_MM_S2 * dist_eff);
        else
            v = NAV_END_KP * dist_eff;
        if (v > (float)NAV_MAX_SPEED_MM_S) v = (float)NAV_MAX_SPEED_MM_S;
        if (v > (float)nav_speed_limit) v = (float)nav_speed_limit;
        if (v < (float)NAV_MIN_SPEED_MM_S) v = (float)NAV_MIN_SPEED_MM_S;
        // 横向主导限速：|ey_b|>|ex_b| 且合成速度超 NAV_LAT_SPEED_CAP → 压到
        // 500。高速蟹移航向保持失稳（2026-10-01 [MV] 实锤：1000mm/s 纯蟹移
        // yaw_err 单调发散到 +25°，ω=77°/s 修正也拉不回，轨迹扭成 S；
        // 500mm/s 时 ±3° 可收敛）。机制：滚筒侧滚让渡纵向抓地，ω 通道被控
        // 对象改变，KP 环正反馈。比赛构图是"转向对准+前进"（执行策略 B），
        // 长距蟹移不该出现；短距精定位由剖面末段低速覆盖。见 nav.h 注释。
        if (fabsf(ey_b) > fabsf(ex_b) && v > (float)NAV_LAT_SPEED_CAP_MM_S)
            v = (float)NAV_LAT_SPEED_CAP_MM_S;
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

#if NAV_MOVE_DIAG
    // 蟹移晃动排障：MOVE 启动后 2s 内 10Hz 打一行（约 20 行/腿，rawlog 可容）。
    // 看 yaw_err/omega 与横向位移的相位关系，分辨晃动是牵引冲击还是控制环振荡。
    {
        static uint32_t mv_last_ms = 0;
        if (now - nav_armed_ms < 2000 && now - mv_last_ms >= 100) {
            mv_last_ms = now;
            Serial.printf("[MV] +%lums ye=%+.2f om=%+.1f (%ld,%ld) v=(%.0f,%.0f)\n",
                          (unsigned long)(now - nav_armed_ms), yaw_err, omega,
                          (long)mx, (long)my, vx, vy);
        }
    }
#endif

    // 【2026-10-05 末端抖动修复】位置已进死区就不再平移。
    // 机理：停车要"位置∧航向同时进带"；当位置已 ≤5mm 而航向仍在带外时，位置通道
    // 不会关，而 NAV_MIN_SPEED_MM_S=40 是**与距离无关的整幅下限** ⇒ 以残差单位向量
    // 整幅 40mm/s 乱推（残差只剩 mm 级噪声）。实测 [NV]：d=5.0 时 vx=+31.6/vy=−24.5，
    // 下一拍 vx=−22.5（方向整幅翻转）⇒ 可见的"结束前窜一下"。
    // 位置达标时只保留航向环，yaw 进带即停车；位置若被带出死区会自动重新接管平移。
    if (dist <= (float)NAV_POS_DEAD_MM) {
        vx = 0.0f;
        vy = 0.0f;
    }

#if NAV_ENDGAME_DIAG
    // 【临时诊断 2026-10-05】末端 40cm 内逐拍（本拍节流 50ms ⇒ 20Hz）打一行。
    if (dist < 400.0f) {
        static uint32_t nv_last_ms = 0;
        const uint32_t nv_gap = now - nv_last_ms;
        nv_last_ms = now;
        Serial.printf("[NV] t=%lu gap=%lu d=%.1f v=%.1f vx=%.1f vy=%.1f om=%+.2f ye=%+.2f p=(%ld,%ld)\n",
                      (unsigned long)now, (unsigned long)nv_gap, dist,
                      sqrtf(vx * vx + vy * vy), vx, vy, omega, yaw_err, (long)mx, (long)my);
    }
#endif

    if(!mecanum_nav_speed((int32_t)lroundf(vx), (int32_t)lroundf(vy), omega)) {
        nav_state=NAV_IDLE;pending_cmd=CMD_NONE;nav_emit(2);
    }
}
