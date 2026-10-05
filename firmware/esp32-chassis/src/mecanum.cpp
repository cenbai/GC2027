#include "mecanum.h"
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

// ── IMU 数据新鲜度检测（frame_cnt 不增长视为掉线）────────────
static uint32_t imu_last_frame_cnt = 0;
static uint32_t imu_last_frame_ms = 0;
static bool   imu_fresh = true;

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
static uint32_t odom_wheel_replies[MECANUM_WHEEL_COUNT] = {0};   // 0x36 应答计数（5s 诊断窗）
static uint32_t odom_wheel_misses[MECANUM_WHEEL_COUNT] = {0};    // 0x36 未决计数（同窗）
static uint32_t odom_last_ms = 0;
static uint32_t odom_degrade_cnt = 0;   // odom 降级次数（单轮断链时累计，诊断用）
static float    enc_rot_arc_mm = 0.0f;  // 编码器反推的旋转弧长（mm，累计带符号，诊断用）
static bool    chassis_moving = false;                   // 状态帧 moving 标志

// ── L3 空闲残留速度自愈 ─────────────────────────────────────
// 判定窗口用里程计那一拍的四轮编码器增量（ODOM_READ_PERIOD_MS=50ms 逐拍）。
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
    odom_wheel_replies[idx]++;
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

// 主循环周期入口：轮询 IMU + IMU 新鲜度检测 + 里程计积分。
// 替代原先 main.cpp 直接调用 imu_update/imu_get 的职责。
bool mecanum_tick(void) {
    imu_update();

    const imu_data_t *im = imu_get();
    const uint32_t now = millis();

    // IMU 新鲜度检测：frame_cnt 不增长视为掉线（打印一次，供现场诊断）。
    if (im->frame_cnt != imu_last_frame_cnt) {
        imu_last_frame_cnt = im->frame_cnt;
        imu_last_frame_ms = now;
        imu_fresh = true;
    } else if (now - imu_last_frame_ms > IMU_DATA_STALE_MS) {
        if (imu_fresh) {
            Serial.printf("[M] IMU data stale\n");
            imu_fresh = false;
        }
    }

    // ── 里程计：周期读四轮编码器 → 积分 ────────────────────────
    // 轮询周期 ODOM_READ_PERIOD_MS(50ms) 独立于状态帧 ODOM_PERIOD_MS(100ms)：
    // 位置反馈滞后直接决定末端逼近的过冲量（2026-10-01 实测 100ms 滞后致
    // ~50mm 过冲回摆）。
    if (now - odom_last_ms >= ODOM_READ_PERIOD_MS) {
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
        uint32_t missing_mask = 0;
        int count_ok = 0;
        for (int i = 0; i < MECANUM_WHEEL_COUNT; i++) {
            if (odom_wheel_valid[i] && odom_wheel_pending[i]) {
                count_ok++;
            } else {
                missing++;
                missing_mask |= (1u << i);
                odom_wheel_misses[i]++;   // 诊断：0x36 未按期应答
            }
        }
        if (count_ok > 0) {
            if (missing > 0) {
                // 【2026-10-05 修：极性域求均值 + prev 同步】
                // 原实现直接在原始 counts 域求均值，而 4 轮里只有 LR(下标2) 极性为 +1、
                // 其余为 −1 ⇒ 补出来的值符号是反的。实机后果（撞墙事故）：CAN
                // ERR_PASSIVE 丢一帧 0x36 就把位置信念推到 (5300,-1085)（场外 2900mm），
                // 位置环朝假目标猛追 → 冲出场地。改为先乘极性求物理量均值、再按该轮极性
                // 还原成 counts；并把 prev 前移同样步长，避免下一次真实应答把这段运动
                // 重复计入（原本 counts-prev 会把错过的一拍一并带回来）。
                float sum_p = 0.0f;
                for (int i = 0; i < MECANUM_WHEEL_COUNT; i++) {
                    if (odom_wheel_valid[i] && odom_wheel_pending[i]) {
                        sum_p += (float)odom_wheel_delta[i] * (float)motor_polarity[i];
                    }
                }
                const float mean_p = sum_p / (float)count_ok;
                for (int i = 0; i < MECANUM_WHEEL_COUNT; i++) {
                    if (!(odom_wheel_valid[i] && odom_wheel_pending[i])) {
                        const int32_t fill =
                            (int32_t)lroundf(mean_p / (float)motor_polarity[i]);
                        odom_wheel_delta[i] = fill;
                        odom_wheel_prev[i] += fill;   // 同步基准：防下拍重复计入
                        odom_wheel_pending[i] = true;
                    }
                }
                if (odom_degrade_cnt < 0x7FFFFFFF) odom_degrade_cnt++;
                // 【2026-10-05】原来只在首次打印一次，"没看到日志"证明不了没发生（本次
                // 事故就是这样被掩盖的）；改为每次打印缺失轮掩码与四轮增量，1s 限流。
                static uint32_t deg_last_ms = 0;
                if (now - deg_last_ms >= 1000) {
                    deg_last_ms = now;
                    Serial.printf("[O] odom degraded: miss=0x%X d=[%d,%d,%d,%d]\n",
                                  (unsigned)missing_mask,
                                  (int)odom_wheel_delta[0], (int)odom_wheel_delta[1],
                                  (int)odom_wheel_delta[2], (int)odom_wheel_delta[3]);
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
    imu_last_frame_ms = millis();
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
// 附 0x36 逐轮应答健康行（每 5s 一条，ok/miss = 该窗内应答/未决），
// 定位"某轮静默 / FORMAT_ERR 顶替 0x36 应答"类总线问题。
void mecanum_log_safety_stats(void) {
    static uint32_t last_fail = 0, last_rescue = 0;
    if (stop_fail_cnt != last_fail || residual_rescues != last_rescue) {
        Serial.printf("[M] stop-fail=%lu residual-rescue=%lu\n",
                      (unsigned long)stop_fail_cnt, (unsigned long)residual_rescues);
        last_fail = stop_fail_cnt;
        last_rescue = residual_rescues;
    }
    Serial.printf("[M] odom0x36: A%lu %lu/%lu  A%lu %lu/%lu  A%lu %lu/%lu  A%lu %lu/%lu\n",
                  (unsigned long)motor_addrs[0],
                  (unsigned long)odom_wheel_replies[0], (unsigned long)odom_wheel_replies[0] + odom_wheel_misses[0],
                  (unsigned long)motor_addrs[1],
                  (unsigned long)odom_wheel_replies[1], (unsigned long)odom_wheel_replies[1] + odom_wheel_misses[1],
                  (unsigned long)motor_addrs[2],
                  (unsigned long)odom_wheel_replies[2], (unsigned long)odom_wheel_replies[2] + odom_wheel_misses[2],
                  (unsigned long)motor_addrs[3],
                  (unsigned long)odom_wheel_replies[3], (unsigned long)odom_wheel_replies[3] + odom_wheel_misses[3]);
    for (int i = 0; i < MECANUM_WHEEL_COUNT; i++) {
        odom_wheel_replies[i] = 0;
        odom_wheel_misses[i] = 0;
    }
}

// 位置模式执行链（submit_position/submit_wheel_distance/mecanum_move/
// mecanum_turn）已随 P4 移除：0x01/0x04 命令 2026-09 起统一走 NAV 速度闭环
// （map_move_to/map_turn_to），全库无位置模式调用方。到位上报由 NAV 状态机
// 驱动（map_nav_tick：误差死区 + 静止确认），不依赖电机 REACHED/3A 到位标志。

// ── 导航速度闭环执行（map 层控制器的执行器）────────────────
// 纯速度合成：车体系 (vx, vy) mm/s + 旋转 omega deg/s → 四轮 RPM 下发。
// 不做 IMU 航向保持（map 层 yaw 环已把修正量算进 omega）。
// 低于电机最低可用转速的分量以 MECANUM_MIN_RPM 保持方向（近似不动）；
// 0 速度 = 精确停车（map 层负责加减速曲线）。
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

// （速度模式摇杆连续控制 mecanum_drive_velocity 已随 Xbox 手柄子系统一并移除，
//   纯速度合成下发现由 mecanum_nav_speed 独家承担。）
