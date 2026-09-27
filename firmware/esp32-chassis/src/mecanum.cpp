#include "mecanum.h"
#include "mecanum_internal.h"
#include "chassis_config.h"
#include "imu.h"  // IMU 私有依赖：仅 mecanum 使用（架构约束）
#include "zdt_motor.h"

#include <Arduino.h>
#include <math.h>

// 轮数属结构常量，机械/运动学参数在 chassis_config.h（可 -D 覆盖）。
#define MECANUM_WHEEL_COUNT 4

// ── 轮序与安装极性（2026-08-20 前后翻转修正；2026-09-27 重装后又反 180°，
//    改由 mecanum_wheel_speeds/odom_integrate 车体系取反修正，见那两处说明）──
// 数组下标与车轮位置一一对应，全文件所有 wheel_mm[] 都按此顺序：
//
//   下标  车位   CAN 地址
//     0   左前 LF    3
//     1   右前 RF    4
//     2   左后 LR    1
//     3   右后 RR    2
//
// 车体坐标系（定义在 mecanum.h）：
//   +X = 车头前方   +Y = 车体左侧   正转 = 逆时针（俯视）
//
// 【翻转修正 2026-08-20】此前轮序表把 1/2 号电机当作前轮（LF/RF），但物理
// 车头（机械臂侧，正对 12 号电机）实为 3/4 号电机一侧——整车前后颠倒，
// "前进"命令实际把车推向物理车尾，odom +X 指向物理后方（方向问题根因）。
// 翻转轮序后：前轮 = 3/4 号、后轮 = 1/2 号，odom +X 恢复为物理车头方向
// （配套：map.cpp odom_to_map 旋转公式同步修正，见该文件注释）。
//
// 极性是"电机脉冲 ↔ 车体系轮位移"的换算系数，随车体系定义翻转整体取反：
// 同一电机轴转向相对新 +X（物理车头）的滚动方向与旧 +X 相反，故四轮极性
// 全部取反。3 号电机"与同侧 1 号命令方向相反"的硬件差异在取反后仍保持
// （m1:+1 vs m3:-1，同侧异号）。若更换电机或修复电机方向参数，须重新
// 实机标定本表（逐轮点动验证）。
static const uint8_t motor_addrs[MECANUM_WHEEL_COUNT] = {3, 4, 1, 2};   // LF, RF, LR, RR
static const int8_t motor_polarity[MECANUM_WHEEL_COUNT] = {-1, -1, 1, -1}; // LF, RF, LR, RR

// 轮位移补偿系数（实机标定）：LR 角（下标2，左后轮位）慢 ~1%
// （500mm 直线四轮编码器增量：LR -494.8mm vs 其他 -500mm）。
// 曾误判为随机波动回退，后确认是"测试撞墙导致数据失真"——补偿方向有效，
// 重新启用并实测验证（补偿属该角车轮/机械特性，更换车轮后需重新标定）。
static const float wheel_comp_mm[4] = {1.0f, 1.0f, 1.0104f, 1.0f};

static int32_t mm_to_pulses(float mm) {
    const float wheel_circumference = (float)M_PI * MECANUM_WHEEL_DIAMETER_MM;
    return (int32_t)lroundf(mm / wheel_circumference * MECANUM_PULSES_PER_REV);
}

static uint16_t mm_s_to_rpm(float speed_mm_s) {
    const float wheel_circumference = (float)M_PI * MECANUM_WHEEL_DIAMETER_MM;
    const float rpm = speed_mm_s / wheel_circumference * 60.0f;

    if (rpm < MECANUM_MIN_RPM) return (uint16_t)MECANUM_MIN_RPM;
    if (rpm > MECANUM_MAX_RPM) return (uint16_t)MECANUM_MAX_RPM;
    return (uint16_t)lroundf(rpm);
}

// 麦轮逆解（全文件唯一实现）：车体速度 (vx, vy) mm/s 与旋转 omega deg/s
// → 四轮线速度 mm/s。顺序固定 LF, RF, LR, RR（见上方轮序说明）。
// 正 omega = 逆时针（左侧后退、右侧前进）。
static void mecanum_wheel_speeds(float vx, float vy, float omega_deg_s,
                                 float out[MECANUM_WHEEL_COUNT]) {
    const float rot_mm_s = omega_deg_s / 360.0f * 2.0f * (float)M_PI *
                           MECANUM_TURN_RADIUS_MM;
    // 【2026-09-27 车体系 180° 修正】麦轮手工重装后，实机（巡检相机三向观测）
    // 确认：命令场地系向西→车physically向东、命令 −y→physically +y，即 (vx,vy)
    // 整体反向，而旋转方向正确（x、y 双反 ⇒ 纯 180° 旋转，行列式+1 保持转向）。
    // 根因：重装改变滚子朝向，2026-08-20 标定的前后向失效。修法=车体系平移
    // 向量取反（−vx,−vy），rot_mm_s 不动（旋转本就正确）；odom_integrate 同步
    // 取反 dx/dy 保持闭环一致。注意：odom 闭环自洽会掩盖此错（口字形"闭合
    // 2.2mm"是假象），唯一判据是外部相机/肉眼实测方向。
    out[0] = -vx - vy - rot_mm_s;  // LF
    out[1] = -vx + vy + rot_mm_s;  // RF
    out[2] = -vx + vy - rot_mm_s;  // LR
    out[3] = -vx - vy + rot_mm_s;  // RR
}

// 停止一台电机：重发 ZDT_STOP_RETRY 次。ZDT 速度模式会保持最后速度直到收到
// 停止帧，而 can_send 在 TX 超时(50ms)时丢帧不重传 —— 丢一条停止帧 = 该轮永久
// 巡航（2026-09-27 实测：A3 因此自己慢慢转，软件却以为已停）。停止必须重试并
// 如实记录失败，不许静默。
static bool stop_wheel_retry(int idx) {
    for (int attempt = 1; attempt <= ZDT_STOP_RETRY; attempt++) {
        if (zdt_stop(motor_addrs[idx], false)) return true;
        if (attempt < ZDT_STOP_RETRY) delay(1);
    }
    Serial.printf("[M] A%u stop FAIL x%d（残留风险！）\n",
                  (unsigned)motor_addrs[idx], ZDT_STOP_RETRY);
    return false;
}

// 残留防护统计（诊断用，经 [M] 日志暴露，不改变协议帧格式）
static uint32_t stop_fail_cnt = 0;       // 停止帧重试后仍失败次数
static uint32_t residual_rescues = 0;    // 空闲残留速度自动补停次数
static uint8_t  residual_streak[MECANUM_WHEEL_COUNT] = {0};  // 空闲连续在动周期数
static uint32_t last_stop_ms = 0;        // 最近一次停车命令时刻（残留判定宽限）

// 停全部四轮（带重试）。返回是否四轮全部确认收到停止帧。
static bool stop_all_motors(void) {
    bool ok = true;
    for (int i = 0; i < MECANUM_WHEEL_COUNT; i++) {
        if (!stop_wheel_retry(i)) {
            ok = false;
            if (stop_fail_cnt < 0x7FFFFFFF) stop_fail_cnt++;
        }
    }
    last_stop_ms = millis();
    for (int i = 0; i < MECANUM_WHEEL_COUNT; i++) residual_streak[i] = 0;
    return ok;
}

// ── 航向保持（速度方向保持）状态 ────────────────────────────
// 速度模式下行驶时，用 IMU yaw 几何旋转 vx/vy 速度向量，
// 让底盘全局移动方向保持起始航向（轨迹直线）。
static bool   heading_active = false;
static float  heading_yaw_target = 0.0f;  // 期望全局方向（锁存的起始 yaw）
static float  heading_err_smooth = 0.0f;  // 低通后的航向误差（弧度）
static uint32_t heading_last_frame_cnt = 0;  // IMU 新鲜度检测
static uint32_t heading_last_frame_ms = 0;
static bool   heading_imu_ok = true;

// 角度回绕到 [-π, π]。
static float wrap_pi(float angle) {
    while (angle > (float)M_PI) angle -= 2.0f * (float)M_PI;
    while (angle < -(float)M_PI) angle += 2.0f * (float)M_PI;
    return angle;
}

// ── 里程计（编码器积分，ZDT 65536 counts/rev）───────────────
// 坐标系：起始朝向系——启动锁存 IMU yaw 为 0 基准，+X = 启动时车头方向。
// 位置精度受轮子打滑影响，方向由 IMU 航向修正补偿。
static int32_t odom_x = 0, odom_y = 0;                    // mm（世界系）
static float   odom_yaw0 = 0.0f;                          // 启动锁存的 IMU yaw（显示基准）
static bool    odom_yaw0_locked = false;
static float   world_yaw0 = 0.0f;                         // 世界系旋转基准（标定可重置）
static bool    world_yaw0_locked = false;                 // 首次锁存=启动锁存
static int32_t odom_wheel_prev[MECANUM_WHEEL_COUNT] = {0};
static int32_t odom_wheel_delta[MECANUM_WHEEL_COUNT] = {0};
static bool    odom_wheel_valid[MECANUM_WHEEL_COUNT] = {false};
static bool    odom_wheel_pending[MECANUM_WHEEL_COUNT] = {false};
static uint32_t odom_last_ms = 0;
static uint32_t odom_degrade_cnt = 0;   // odom 降级次数（单轮断链时累计，诊断用）
static float    enc_rot_arc_mm = 0.0f;  // 编码器反推的旋转弧长（mm，累计带符号，诊断用）
static bool    chassis_moving = false;                   // 状态帧 moving 标志

// ── L3 空闲残留速度自愈 ─────────────────────────────────────
// 判定窗口用里程计那一拍的四轮编码器增量（ODOM_PERIOD_MS=100ms）。
// 空闲（未下发运动命令）期间某轮连续 ZDT_RESIDUAL_CYCLES 拍都在动，就判为
// 残留速度（速度模式保持最后速度 + 停止帧丢失的组合症状）→ 补发停止帧并
// 如实打印。宽限 ZDT_RESIDUAL_GRACE_MS 避开正常减速尾段与人为推车。
static void check_idle_residual(uint32_t now) {
    if (chassis_moving) return;
    if (now - last_stop_ms < ZDT_RESIDUAL_GRACE_MS) return;
    for (int i = 0; i < MECANUM_WHEEL_COUNT; i++) {
        const int32_t d = odom_wheel_delta[i];
        const int32_t ad = d < 0 ? -d : d;
        if (ad > ZDT_RESIDUAL_COUNT_TH) {
            if (residual_streak[i] < 0xFF) residual_streak[i]++;
        } else {
            residual_streak[i] = 0;
        }
    }
    for (int i = 0; i < MECANUM_WHEEL_COUNT; i++) {
        if (residual_streak[i] < ZDT_RESIDUAL_CYCLES) continue;
        Serial.printf("[M] A%u 空闲仍有速度(delta=%ld) → 补停 (第%lu次)\n",
                      (unsigned)motor_addrs[i], (long)odom_wheel_delta[i],
                      (unsigned long)(residual_rescues + 1));
        stop_wheel_retry(i);
        residual_streak[i] = 0;
        if (residual_rescues < 0x7FFFFFFF) residual_rescues++;
    }
}

// 相对启动航向：用纯陀螺仪 Z 轴积分（imu_yaw_gyro_rad），弃用 E56 融合
// 欧拉角——融合混入磁力计，电机磁场干扰下假漂（实测移动假漂 -28°、
// 停止回漂 6°+）；陀螺仪积分不受磁场影响（参考 zpclyn 河北冠 HWT101 方案）。
static float odom_yaw_rel_rad(void) {
    return odom_yaw0_locked ? wrap_pi(imu_yaw_gyro_rad() - odom_yaw0) : 0.0f;
}

// 世界系航向（弧度）：相对 world_yaw0 基准的绝对陀螺仪积分。
// 与 yaw_rel 的区别：world_yaw0 只在【启动】与【带航向标定】时重置，
// 不受 TURN_TO 锚定影响——odom 世界系旋转必须用它，否则搬运污染
// （实测：搬车后 odom 坐标飞 7.9m、车头偏 37°）会永久带进位置换算。
float odom_world_yaw_rad(void) {
    if (!world_yaw0_locked) {  // 首次访问锁存（与 odom_yaw0 同刻，见 mecanum_tick）
        world_yaw0 = imu_yaw_gyro_rad();
        world_yaw0_locked = true;
    }
    return imu_yaw_gyro_rad() - world_yaw0;
}

void mecanum_reset_world_yaw_reference(void) {
    world_yaw0 = imu_yaw_gyro_rad();
    world_yaw0_locked = true;
}

// 里程计数据查询（供 map 定位层换算使用）。
void mecanum_get_odom(mecanum_odom_t *out) {
    if (out == NULL) return;
    out->x = odom_x;
    out->y = odom_y;
    out->yaw_rel_rad = odom_yaw_rel_rad();
    out->moving = chassis_moving;
}

// 重置航向基准：以当前陀螺仪积分航向为 0 基准（标定/转向锚定时调用，
// 等价 zpclyn 河北冠 HWT101_AngleCheck——把当前角度吃掉，消除累积漂移）。
// 不碰 odom 坐标：odom 是纯车体系累积（见 odom_integrate），显示旋转由
// map 层用动态朝向完成，基准重置只影响 map_heading_deg 的显示/换算。
void mecanum_reset_yaw_reference(void) {
    odom_yaw0 = imu_yaw_gyro_rad();
    odom_yaw0_locked = true;
}

// 电机地址 → 轮下标（找不到返回 -1）。
static int wheel_index_of(zdt_addr_t addr) {
    for (int i = 0; i < MECANUM_WHEEL_COUNT; i++) {
        if (motor_addrs[i] == addr) return i;
    }
    return -1;
}

// ZDT 事件转发：0x36 位置应答 → 四轮位移增量（带极性）。
// （0x9F REACHED / 3A 到位标志的到位跟踪已随位置模式执行链废弃，
//   到位上报由 NAV 状态机驱动，见 map_nav_tick。）
void mecanum_handle_zdt_event(const zdt_event_t *event) {
    if (event == NULL) return;
    if (event->type != ZDT_EVENT_SIGNED_U32 ||
        event->function != 0x36) return;
    const int idx = wheel_index_of(event->addr);
    if (idx < 0) return;
    const int32_t counts = event->value.signed_u32.negative
                           ? -(int32_t)event->value.signed_u32.magnitude
                           : (int32_t)event->value.signed_u32.magnitude;
    if (!odom_wheel_valid[idx]) {
        odom_wheel_prev[idx] = counts;  // 首轮只设基准
        odom_wheel_valid[idx] = true;
        return;
    }
    odom_wheel_delta[idx] += counts - odom_wheel_prev[idx];
    odom_wheel_prev[idx] = counts;
    odom_wheel_pending[idx] = true;
}

// 里程计积分：四轮增量齐了才积分一次（麦轮正向运动学）。
// odom 语义：世界系（启动朝向系）累积——车体系位移增量 (dx,dy) 用
// 【绝对陀螺仪角】imu_yaw_gyro_rad()（开机起积分，永不重置）旋转到
// 世界系再累加。这是标准里程计做法；纯车体系累积在 TURN_TO 转向后
// 数学失效（车体系 +X 方向变了仍无条件累加 → odom 不是任何固定系
// 下的真实位移 → 位置环误差方向反 → 冲出，实测 2026-08-16 口字形）。
// reset_yaw_reference 只改显示基准 yaw0，不影响本世界系累积
// （历史"内部旋转错乱"教训源于用会被重置的 yaw_rel 旋转，绝对角无此问题）。
static void odom_integrate(void) {
    float w[MECANUM_WHEEL_COUNT];
    for (int i = 0; i < MECANUM_WHEEL_COUNT; i++) {
        w[i] = (float)odom_wheel_delta[i] * ODOM_MM_PER_COUNT *
               (float)motor_polarity[i];
    }
    // 车体系 +X/+Y 增量：与逆解同步做 180° 取反（见 mecanum_wheel_speeds
    // 2026-09-27 修正说明）——命令与 odom 同源同号，闭环一致且都对齐物理。
    // 旋转弧长（纯旋转时四轮 = [−rot,+rot,−rot,+rot] → 该组合 = rot）：与陀螺对照
    enc_rot_arc_mm += (-w[0] + w[1] - w[2] + w[3]) / 4.0f;
    const float dx = -(w[0] + w[1] + w[2] + w[3]) / 4.0f * ODOM_SCALE_KX;  // 车体系 +X 增量（纵向标定系数）
    const float dy = -(w[0] - w[1] - w[2] + w[3]) / 4.0f * ODOM_SCALE_KY;  // 车体系 +Y 增量（横向标定系数，车体左）
    const float yaw = odom_world_yaw_rad();               // 世界系航向（标定可重置基准）
    const float c = cosf(yaw), s = sinf(yaw);
    // 车体系 → 世界系：dx_w = dx*cos - dy*sin；dy_w = dx*sin + dy*cos
    odom_x += (int32_t)lroundf(dx * c - dy * s);
    odom_y += (int32_t)lroundf(dx * s + dy * c);
    for (int i = 0; i < MECANUM_WHEEL_COUNT; i++) {
        odom_wheel_delta[i] = 0;
        odom_wheel_pending[i] = false;
    }
}

// 速度方向保持：把 (vx, vy) 旋转 α 弧度（大小不变），输出修正后的速度。
static void heading_rotate(float vx, float vy, float alpha,
                           float *out_vx, float *out_vy) {
    const float c = cosf(alpha), s = sinf(alpha);
    *out_vx = vx * c - vy * s;
    *out_vy = vx * s + vy * c;
}

// 主循环周期入口：轮询 IMU + 维护航向状态 + 调试打印。
// 替代原先 main.cpp 直接调用 imu_update/imu_get 的职责。
bool mecanum_tick(void) {
    imu_update();

    const imu_data_t *im = imu_get();
    const uint32_t now = millis();

    // IMU 新鲜度检测：frame_cnt 不增长视为掉线，冻结修正。
    if (im->frame_cnt != heading_last_frame_cnt) {
        heading_last_frame_cnt = im->frame_cnt;
        heading_last_frame_ms = now;
        heading_imu_ok = true;
    } else if (now - heading_last_frame_ms > HEADING_IMU_TIMEOUT_MS) {
        if (heading_imu_ok) {
            Serial.printf("[M] IMU timeout: heading hold frozen\n");
            heading_imu_ok = false;
        }
    }

    // 航向保持激活期间持续更新误差平滑（激活/解锁由 drive_velocity 管理）。
    if (heading_active && heading_imu_ok) {
        const float err_raw = wrap_pi(heading_yaw_target - im->euler[2]);
        heading_err_smooth += HEADING_SMOOTH * (err_raw - heading_err_smooth);
    }

    static uint32_t last_log_ms = 0;
    if (now - last_log_ms >= HEADING_LOG_MS) {
        last_log_ms = now;
        if (heading_active) {
            Serial.printf("[M] HOLD yaw=%+.1f err=%+.1f comp=%+.1f\n",
                   im->euler[2] * 180.0f / (float)M_PI,
                   heading_err_smooth * 180.0f / (float)M_PI,
                   heading_err_smooth * HEADING_KP * 180.0f / (float)M_PI);
        }
    }

    // ── 里程计：周期读四轮编码器 → 积分 → 状态帧 ─────────────
    if (now - odom_last_ms >= ODOM_PERIOD_MS) {
        odom_last_ms = now;
        // 首个陀螺仪积分帧锁存航向基准（延迟 frame_cnt>50 ≈ 2s，与零偏采样
        // 对齐；标定命令也会重置该基准）
        if (!odom_yaw0_locked && im->frame_cnt > 50) {
            odom_yaw0 = imu_yaw_gyro_rad();
            odom_yaw0_locked = true;
            if (!world_yaw0_locked) {   // 世界系基准首次锁存同刻（启动基准）
                world_yaw0 = imu_yaw_gyro_rad();
                world_yaw0_locked = true;
            }
        }
        // 四轮增量齐了才积分（上一轮应答）。
        // 【降级加固 2026-08-16】单轮 CAN 应答间歇断链（实测 A1/A3 都出现过，
        // 接线接触不良）时，四轮齐备要求会让 odom 整体冻结 → 位置环开环 →
        // 全速超跑撞墙。麦轮运动学 3 轮即可解算，缺失轮用其余轮均值补偿：
        // 标记缺失轮，积分时该轮增量按已应答轮均值补（近似，能保住闭环）。
        int missing = 0;
        float sum_ok = 0.0f;
        int count_ok = 0;
        for (int i = 0; i < MECANUM_WHEEL_COUNT; i++) {
            if (odom_wheel_valid[i] && odom_wheel_pending[i]) {
                sum_ok += (float)odom_wheel_delta[i];
                count_ok++;
            } else {
                missing++;
            }
        }
        if (count_ok > 0) {
            if (missing > 0) {
                // 缺失轮用均值近似（降级：精度下降但闭环不断）
                const float avg = sum_ok / (float)count_ok;
                for (int i = 0; i < MECANUM_WHEEL_COUNT; i++) {
                    if (!(odom_wheel_valid[i] && odom_wheel_pending[i])) {
                        odom_wheel_delta[i] = (int32_t)lroundf(avg);
                        odom_wheel_pending[i] = true;
                    }
                }
                if (odom_degrade_cnt < 0x7FFFFFFF) odom_degrade_cnt++;
                if (odom_degrade_cnt == 1) {
                    Serial.printf("[O] odom degraded: %d wheel(s) no reply, using mean\n",
                                  missing);
                }
            }
            check_idle_residual(now);
            odom_integrate();
        }
        // 发下一轮读命令
        for (int i = 0; i < MECANUM_WHEEL_COUNT; i++) {
            zdt_read_position(motor_addrs[i]);
        }
        // 状态帧由 map 模块按同一周期发送（map_tick）
    }
    return true;
}

// 初始化：使能全部四台电机并逐台读 3A 状态自检。
// 此前固件只在收到上位机 ENABLE 命令时使能，上电后电机可能一直松轴；
// 统一在开机时使能，自检结果经 [Z] 事件回调打印（使能=0 或堵转保护=1 即故障轮）。
bool mecanum_init(void) {
    imu_init();
    heading_last_frame_ms = millis();
    odom_last_ms = millis();
    bool ok = mecanum_enable();
    // L1：写电机心跳保护时间（存储，掉电保持）。速度模式丢停止帧时，这是
    // 唯一能兜住"电机自己在转"的机制；回读结果经 [Z] HEARTBEAT 打印核对。
    for (int i = 0; i < MECANUM_WHEEL_COUNT; i++) {
        if (!zdt_set_heartbeat_timeout(motor_addrs[i], ZDT_HEARTBEAT_MS, true)) {
            Serial.printf("[M] A%u 心跳保护写入失败\n", (unsigned)motor_addrs[i]);
            ok = false;
        }
    }
    delay(50);
    for (int i = 0; i < MECANUM_WHEEL_COUNT; i++) {
        zdt_read_motor_status(motor_addrs[i]);
        zdt_read_heartbeat_timeout(motor_addrs[i]);
    }
    return ok;
}

bool mecanum_enable(void) {
    bool ok = true;
    for (int i = 0; i < MECANUM_WHEEL_COUNT; i++) {
        ok = zdt_set_enable(motor_addrs[i], true, false) && ok;
    }
    return ok;
}

bool mecanum_stop(void) {
    chassis_moving = false;
    return stop_all_motors();
}

float mecanum_enc_rot_arc_mm(void) { return enc_rot_arc_mm; }

// 残留防护统计打印：无异常时静默，避免刷屏。
void mecanum_log_safety_stats(void) {
    static uint32_t last_fail = 0, last_rescue = 0;
    if (stop_fail_cnt == last_fail && residual_rescues == last_rescue) return;
    Serial.printf("[M] stop-fail=%lu residual-rescue=%lu\n",
                  (unsigned long)stop_fail_cnt, (unsigned long)residual_rescues);
    last_fail = stop_fail_cnt;
    last_rescue = residual_rescues;
}

static bool submit_position(const int32_t pulses[MECANUM_WHEEL_COUNT],
                            const uint16_t rpms[MECANUM_WHEEL_COUNT]) {
    bool any_motion = false;
    for (int i = 0; i < MECANUM_WHEEL_COUNT; i++) {
        if (pulses[i] != 0) any_motion = true;
    }
    if (any_motion) chassis_moving = true;

    for (int i = 0; i < MECANUM_WHEEL_COUNT; i++) {
        if (!zdt_set_position(motor_addrs[i], pulses[i], rpms[i],
                              MECANUM_ACCELERATION,
                              ZDT_POSITION_RELATIVE_TARGET, any_motion)) {
            stop_all_motors();
            return false;
        }
    }

    if (any_motion && !zdt_sync_trigger()) {
        stop_all_motors();
        return false;
    }
    return true;
}

static bool submit_wheel_distance(const float wheel_mm[MECANUM_WHEEL_COUNT],
                                  float max_speed_mm_s) {
    float max_mm = 0.0f;
    for (int i = 0; i < MECANUM_WHEEL_COUNT; i++) {
        const float abs_mm = fabsf(wheel_mm[i]);
        if (abs_mm > max_mm) max_mm = abs_mm;
    }
    if (max_mm == 0.0f) return true;

    const uint16_t max_rpm = mm_s_to_rpm(max_speed_mm_s);
    int32_t pulses[MECANUM_WHEEL_COUNT];
    uint16_t rpms[MECANUM_WHEEL_COUNT];
    for (int i = 0; i < MECANUM_WHEEL_COUNT; i++) {
        const float comp_mm = wheel_mm[i] * wheel_comp_mm[i];  // 轮补偿（LR 慢 1%）
        pulses[i] = mm_to_pulses(comp_mm) * motor_polarity[i];
        rpms[i] = (uint16_t)lroundf((float)max_rpm * fabsf(comp_mm) / max_mm);
        if (rpms[i] == 0) rpms[i] = MECANUM_MIN_RPM;
    }

    return submit_position(pulses, rpms);
}

bool mecanum_move(int32_t x_mm, int32_t y_mm, uint16_t speed_mm_s) {
    if (x_mm == 0 && y_mm == 0) return true;
    if (speed_mm_s == 0) return false;

    float wheel_mm[MECANUM_WHEEL_COUNT];
    mecanum_wheel_speeds((float)x_mm, (float)y_mm, 0.0f, wheel_mm);
    return submit_wheel_distance(wheel_mm, (float)speed_mm_s);
}

bool mecanum_turn(int32_t omega_deg) {
    if (omega_deg == 0) return true;

    const float turn_speed_mm_s = MECANUM_TURN_SPEED_DEG_S / 360.0f *
                                  2.0f * (float)M_PI * MECANUM_TURN_RADIUS_MM;
    float wheel_mm[MECANUM_WHEEL_COUNT];
    mecanum_wheel_speeds(0.0f, 0.0f, (float)omega_deg, wheel_mm);
    return submit_wheel_distance(wheel_mm, turn_speed_mm_s);
}

// 到位跟踪机制已随位置模式执行链一并废弃（2026-08-16 阶段2）：
// 到位上报现由 NAV 状态机驱动（map_nav_tick：误差死区 + 静止确认），
// 不再依赖电机 REACHED/3A 到位标志；mecanum_nav_speed 自行维护 moving。

bool mecanum_move_combined(int32_t x_mm, int32_t y_mm, int32_t omega_deg,
                           uint32_t duration_ms) {
    if (x_mm == 0 && y_mm == 0 && omega_deg == 0) return true;
    if (duration_ms == 0) return false;

    float wheel_mm[MECANUM_WHEEL_COUNT];
    mecanum_wheel_speeds((float)x_mm, (float)y_mm, (float)omega_deg, wheel_mm);

    float max_mm = 0.0f;
    for (int i = 0; i < MECANUM_WHEEL_COUNT; i++) {
        const float abs_mm = fabsf(wheel_mm[i]);
        if (abs_mm > max_mm) max_mm = abs_mm;
    }
    if (max_mm == 0.0f) return true;

    const float max_speed_mm_s = max_mm * 1000.0f / (float)duration_ms;
    return submit_wheel_distance(wheel_mm, max_speed_mm_s);
}

// ── 导航速度闭环执行（map 层控制器的执行器）────────────────
// 纯速度合成：车体系 (vx, vy) mm/s + 旋转 omega deg/s → 四轮 RPM 下发。
// 不做 IMU 航向保持（map 层 yaw 环已把修正量算进 omega）。
// 与 drive_velocity 区别：无 heading_rotate、无用户意图判定、无最低速钳制
// （0 速度 = 精确停车；map 层负责加减速曲线）。
bool mecanum_nav_speed(int32_t vx_mm_s, int32_t vy_mm_s, float omega_deg_s) {
    if (vx_mm_s == 0 && vy_mm_s == 0 && omega_deg_s == 0.0f) {
        chassis_moving = false;
        stop_all_motors();   // 带重试与失败日志（丢一条停止帧 = 该轮永久巡航）
        return true;
    }
    chassis_moving = true;

    float wheel_mm_s[MECANUM_WHEEL_COUNT];
    mecanum_wheel_speeds((float)vx_mm_s, (float)vy_mm_s, omega_deg_s,
                         wheel_mm_s);

    // 车体速度 → 带极性的四轮 RPM，同时记录最大绝对值。
    float signed_rpm[MECANUM_WHEEL_COUNT];
    float max_abs_rpm = 0.0f;
    for (int i = 0; i < MECANUM_WHEEL_COUNT; i++) {
        signed_rpm[i] = wheel_mm_s[i] / ((float)M_PI * MECANUM_WHEEL_DIAMETER_MM) *
                        60.0f * (float)motor_polarity[i];
        const float abs_rpm = fabsf(signed_rpm[i]);
        if (abs_rpm > max_abs_rpm) max_abs_rpm = abs_rpm;
    }

    // 超过单轮上限时按比例整体缩放，保留运动方向。
    if (max_abs_rpm > MECANUM_MAX_RPM) {
        const float scale = MECANUM_MAX_RPM / max_abs_rpm;
        for (int i = 0; i < MECANUM_WHEEL_COUNT; i++) signed_rpm[i] *= scale;
    }

    for (int i = 0; i < MECANUM_WHEEL_COUNT; i++) {
        const float abs_rpm = fabsf(signed_rpm[i]);
        // 导航闭环速度命令与摇杆不同：低速段由 map 层比例控制，不做
        // 最低速钳制（钳制会破坏合成方向）。低于电机最低可用转速的
        // 分量直接以 MECANUM_MIN_RPM 保持方向（近似不动）。
        const uint16_t rpm = abs_rpm < (float)MECANUM_MIN_RPM
                             ? (uint16_t)MECANUM_MIN_RPM
                             : (uint16_t)lroundf(abs_rpm);
        const zdt_direction_t dir = signed_rpm[i] >= 0.0f ? ZDT_CW : ZDT_CCW;
        if (!zdt_set_speed(motor_addrs[i], dir, rpm, MECANUM_ACCELERATION, false)) {
            stop_all_motors();
            return false;
        }
    }
    return true;
}

// ── 速度模式（摇杆连续控制）──────────────────────────────────
// 与位置模式共用同一套麦轮逆解，只是把"位移"换成"速度"。
// 速度模式没有"走完一段就停"的固有顿挫，电机持续匀速旋转，适合摇杆连续控制。
bool mecanum_drive_velocity(int32_t vx_mm_s, int32_t vy_mm_s,
                            int32_t omega_deg_s) {
    // 全归零：平滑停止。用 sync=false 逐轮停，避免残留缓存；
    // 走带重试的 stop_all_motors()（丢停止帧 = 该轮永久巡航）。
    if (vx_mm_s == 0 && vy_mm_s == 0 && omega_deg_s == 0) {
        chassis_moving = false;
        stop_all_motors();
        return true;
    }
    chassis_moving = true;

    // ── 航向保持（速度方向保持）──────────────────────────────
    // 平移非零且用户无旋转意图时：锁存起始航向，行驶中几何旋转 vx/vy
    // 速度向量，让底盘全局移动方向保持起始方向（轨迹直线）。
    // 旋转方向：err = yaw_target - yaw，α = err×Kp——若实机发现偏航加剧，
    // 说明 IMU yaw 正方向与预期相反，把 α 取反（或互换 R 矩阵符号）。
    const float mag = sqrtf((float)vx_mm_s * vx_mm_s +
                            (float)vy_mm_s * vy_mm_s);
    const bool translating = mag > 10.0f;  // 低于 10mm/s 视为停车
    const bool user_turning = abs(omega_deg_s) >= HEADING_ACTIVE_VTHETA_DEG_S;
    if (translating && !user_turning && heading_imu_ok) {
        if (!heading_active) {
            heading_active = true;
            heading_yaw_target = imu_get()->euler[2];
            heading_err_smooth = 0.0f;
        }
        const float max_alpha = HEADING_MAX_COMP_DEG * (float)M_PI / 180.0f;
        float comp = heading_err_smooth * HEADING_KP;
        if (comp > max_alpha) comp = max_alpha;
        else if (comp < -max_alpha) comp = -max_alpha;
        float vx_f = 0.0f, vy_f = 0.0f;
        heading_rotate((float)vx_mm_s, (float)vy_mm_s, comp, &vx_f, &vy_f);
        vx_mm_s = (int32_t)lroundf(vx_f);
        vy_mm_s = (int32_t)lroundf(vy_f);
    } else {
        heading_active = false;  // 停车 / 用户旋转 / IMU 失效 → 解锁
    }

    float wheel_mm_s[MECANUM_WHEEL_COUNT];
    mecanum_wheel_speeds((float)vx_mm_s, (float)vy_mm_s, (float)omega_deg_s,
                         wheel_mm_s);

    // 车体速度 → 带极性的四轮 RPM，同时记录最大绝对值。
    float signed_rpm[MECANUM_WHEEL_COUNT];
    float max_abs_rpm = 0.0f;
    for (int i = 0; i < MECANUM_WHEEL_COUNT; i++) {
        signed_rpm[i] = wheel_mm_s[i] / ((float)M_PI * MECANUM_WHEEL_DIAMETER_MM) *
                        60.0f * (float)motor_polarity[i];
        const float abs_rpm = fabsf(signed_rpm[i]);
        if (abs_rpm > max_abs_rpm) max_abs_rpm = abs_rpm;
    }

    // 超过单轮上限时按比例整体缩放，保留车体运动方向。
    // 逐轮独立 clamp 会破坏四轮比例，大速度平移+旋转合成时实际方向偏离指令。
    if (max_abs_rpm > MECANUM_MAX_RPM) {
        const float scale = MECANUM_MAX_RPM / max_abs_rpm;
        for (int i = 0; i < MECANUM_WHEEL_COUNT; i++) signed_rpm[i] *= scale;
    }

    // 全部先缓存（sync=true），最后统一触发，保证四轮同步起转。
    for (int i = 0; i < MECANUM_WHEEL_COUNT; i++) {
        const float abs_rpm = fabsf(signed_rpm[i]);
        // 速度模式下，单轮低速不再下发电机停止（停止会造成四轮不同步抖动）。
        // 改为以最低可用转速维持方向，让四轮始终在转。
        const uint16_t rpm = abs_rpm < (float)MECANUM_MIN_RPM
                             ? (uint16_t)MECANUM_MIN_RPM
                             : (uint16_t)lroundf(abs_rpm);
        // 速度为 0 时方向无意义，按正方向处理（rpm 已为最低，实际近似不动）。
        const zdt_direction_t dir = signed_rpm[i] >= 0.0f ? ZDT_CW : ZDT_CCW;
        // 速度命令用 sync=false 立即执行，不用 FF 广播同步触发。
        // 实测：FF(0x000 最高优先级) 会抢占电机 ACK，导致电机端 tx_err 累积
        // BUS-OFF，级联到 ESP32 也 BUS-OFF（现象：速度模式反复 Chassis command failed）。
        // 速度命令每周期都在更新，同步触发无必要。
        if (!zdt_set_speed(motor_addrs[i], dir, rpm, MECANUM_ACCELERATION, false)) {
            stop_all_motors();
            return false;
        }
    }
    return true;
}
