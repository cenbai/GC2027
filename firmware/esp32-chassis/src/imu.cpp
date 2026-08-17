#include <Arduino.h>
#include <string.h>
#include "imu.h"
#include "chassis_config.h"  // IMU_YAW_DELTA_MAX_DEG / IMU_EULER_JUMP_DEG（yaw 突变过滤）

// ── 引脚与波特率 ───────────────────────────────────────────
// 实测：IMU TX 接 GPIO6（数据流），IMU RX 接 GPIO7
#define IMU_RX_PIN 6   // 收 IMU TX
#define IMU_TX_PIN 7   // 发 IMU RX
#define IMU_BAUD   115200

static imu_data_t imu;

// ── 纯陀螺仪 Z 轴积分航向（软件 HWT101，见 imu.h 注释）────────
static float   yaw_gyro_rad = 0.0f;   // 积分航向（弧度，相对积分起点）
static float   gyr_bias = 0.0f;       // Z 轴零偏（开机静止采样均值）
static uint32_t bias_cnt = 0;         // 零偏采样计数（25Hz 下 50 帧=2s）
static bool    gyr_bias_done = false;
static uint32_t last_gyro_ms = 0;     // 上一帧时刻（积分 dt 用实测帧间隔）
// 融合欧拉角 yaw 跳变过滤状态（kirltrz EIC 思想，见 0x26 分支）
static bool    euler_yaw_prev_ok = false;   // 是否有上一帧合法 yaw
static float   euler_yaw_prev = 0.0f;       // 上一帧 yaw（弧度）
static uint32_t imu_euler_drop_cnt = 0;     // 跳变帧丢弃计数（诊断，仅打印一次）

// 陀螺仪 Z 轴标度校正系数（实测标定 2026-08-16，三点迭代）：
//  GYRO_SCALE=1.00 → 90×4 超转 7°（实际 367°）
//  GYRO_SCALE=1.02 → 欠转 1.5°（实际 358.5°）
//  线性插值 ≈1.015 → 实测"刚刚好"。
// 2026-08-16 追加：已发 E56 官方校准命令（0x70）——若校准生效，
// 标度应回到 1.0（验证中：回退 1.0 测物理，若准则校准成功）。
#define GYRO_SCALE 1.0f

// yaw 突变过滤阈值（度→弧度，见 chassis_config.h 注释）
#define IMU_YAW_DELTA_MAX_RAD (IMU_YAW_DELTA_MAX_DEG * 0.0174532925199433f)
#define IMU_EULER_JUMP_RAD     (IMU_EULER_JUMP_DEG     * 0.0174532925199433f)

// ── 帧解析状态机（E56 协议：0x7E 0x23 LEN FUNC DATA SUM）──
// LENGTH=总字节数，SUM=0x7E 起（含校验位前）全部字节累加低 8 位
enum { ST_HDR1, ST_HDR2, ST_LEN, ST_FUNC, ST_DAT } st = ST_HDR1;
static uint8_t flen = 0, func = 0, buf[64], bix = 0;

static int16_t to_i16(const uint8_t *p) { return (int16_t)((p[1] << 8) | p[0]); }
static float to_f32(const uint8_t *p) {
    float v;
    memcpy(&v, p, sizeof v);
    return v;
}

static void parse_frame(void) {
    const uint8_t *d = buf; // 数据段（不含校验）
    const uint16_t dl = flen - 4; // 数据段长度
    switch (func) {
    case 0x81: { // 校准/参数设置应答：[cmd][status]（1=成功 0=失败）
        if (dl >= 2) {
            Serial.printf("[I] calib resp cmd=0x%02X status=%u %s\n",
                          buf[0], buf[1], buf[1] == 1 ? "OK" : "FAIL");
        }
        break;
    }
    case 0x04: { // 原始数据：accel+gyr+mag 各 3×int16
        if (dl >= 18) {
            for (int i = 0; i < 3; i++) imu.acc[i] = to_i16(&d[i*2]) * (16.0f / 32767.0f);
            for (int i = 0; i < 3; i++) imu.gyr[i] = to_i16(&d[6+i*2]) * (2000.0f / 32767.0f);
            for (int i = 0; i < 3; i++) imu.mag[i] = to_i16(&d[12+i*2]) * (800.0f / 32767.0f);
        } else return;
        // 陀螺仪航向积分：开机静止采样 50 帧（≈2s@25Hz）做零偏，
        // 之后每帧按实测间隔积分 Z 轴角速度（gyr 单位 °/s）。
        if (!gyr_bias_done) {
            gyr_bias += imu.gyr[2];
            if (++bias_cnt >= 50) { gyr_bias /= 50.0f; gyr_bias_done = true; }
        } else {
            const uint32_t now = millis();
            if (last_gyro_ms != 0) {
                const float dt = (float)(now - last_gyro_ms) * 0.001f;
                if (dt > 0.0f && dt < 0.5f) {  // 丢弃异常大间隔（掉帧）
                    // yaw 突变过滤（kirltrz EIC 国赛）：单帧积分增量超物理上限
                    // 视为坏帧丢弃，防陀螺仪毛刺让积分航向瞬时突跳、污染 odom
                    // 世界系旋转（正常转向 ≤40°/s×~0.04s ≈1.6°/帧）。
                    const float drad = (imu.gyr[2] - gyr_bias) * dt *
                                       0.01745329252f * GYRO_SCALE;
                    if (fabsf(drad) <= IMU_YAW_DELTA_MAX_RAD) {
                        yaw_gyro_rad += drad;
                    }
                }
            }
            last_gyro_ms = now;
        }
        break;
    }
    case 0x16: // 四元数 4×float32
        if (dl >= 16) memcpy(imu.quat, d, 16);
        else return;
        break;
    case 0x26: { // 欧拉角 3×float32（弧度）
        if (dl < 12) return;
        float ne[3];
        memcpy(ne, d, 12);
        // yaw 跳变过滤（kirltrz EIC 国赛）：相邻帧跳变超阈值视为坏帧保留旧值。
        // E56 融合角混入磁力计，电机磁场/冲击会瞬时跳变几十度（实测直线假漂
        // -28°），heading hold 消费过滤后稳定值（阈值见 chassis_config.h）。
        const float kPi = 3.14159265358979f;
        bool accept;
        if (!euler_yaw_prev_ok) {
            euler_yaw_prev_ok = true; accept = true;
        } else {
            float dy = fabsf(ne[2] - euler_yaw_prev);
            while (dy > kPi) dy = 2.0f * kPi - dy;   // 环绕短程差
            accept = (dy <= IMU_EULER_JUMP_RAD);
        }
        if (accept) {
            memcpy(imu.euler, ne, 12);
            euler_yaw_prev = ne[2];
        } else if (imu_euler_drop_cnt++ == 0) {
            Serial.println("[I] euler yaw jump filtered (bad frame)");
        }
        break;
    }
    case 0x32: // 气压 4×float32
        if (dl >= 16) memcpy(imu.baro, d, 16);
        else return;
        break;
    case 0x01: // 固件版本
        if (dl >= 3) memcpy(imu.version, d, 3);
        else return;
        break;
    default:
        imu.bad_cnt++;
        return;
    }
    imu.frame_cnt++;
}

void imu_update(void) {
    while (Serial2.available()) {
        uint8_t b = Serial2.read();
        switch (st) {
        case ST_HDR1:
            if (b == 0x7E) st = ST_HDR2;
            break;
        case ST_HDR2:
            st = (b == 0x23) ? ST_LEN : ST_HDR1;
            break;
        case ST_LEN:
            if (b >= 7 && b <= sizeof buf) { flen = b; st = ST_FUNC; }
            else st = ST_HDR1;
            break;
        case ST_FUNC:
            func = b; bix = 0; st = ST_DAT;
            break;
        case ST_DAT:
            buf[bix++] = b;
            if (bix >= flen - 4) { // 数据段收满（含校验末字节）
                uint8_t sum = 0;
                sum += 0x7E + 0x23 + flen + func;
                for (int i = 0; i < flen - 5; i++) sum += buf[i];
                if (sum == buf[flen - 5]) parse_frame();
                else imu.bad_cnt++;
                st = ST_HDR1;
            }
            break;
        }
    }
}

bool imu_init(void) {
    memset(&imu, 0, sizeof imu);
    Serial2.begin(IMU_BAUD, SERIAL_8N1, IMU_RX_PIN, IMU_TX_PIN);
    Serial.printf("[I] IMU UART2 %d baud (RX=%d TX=%d)\n", IMU_BAUD, IMU_RX_PIN, IMU_TX_PIN);
    return true;
}

const imu_data_t *imu_get(void) { return &imu; }

// E56 官方陀螺仪/加速度计校准（协议 0x70）：
// 发送 0x7E 0x23 0x07 0x70 0x01 0x5F <sum>，IMU 在静止状态下采样并
// 将零偏/标度写入内部 EEPROM。应答 0x81 0x70 [status]（1=成功）。
// 校准期间车必须完全静止（IMU 内部采样，通常需要数秒）。
bool imu_calibrate_gyro(void) {
    const uint8_t cmd[] = {0x7E, 0x23, 0x07, 0x70, 0x01, 0x5F, 0x00};
    uint8_t sum = 0;
    for (int i = 0; i < 6; i++) sum += cmd[i];
    // 构造可写数组计算校验
    uint8_t frame[7];
    memcpy(frame, cmd, 6);
    frame[6] = sum;  // SUM=帧头到校验位前累加低 8 位
    Serial2.write(frame, sizeof frame);
    Serial2.flush();
    Serial.printf("[I] gyro calib cmd sent (sum=0x%02X), keep still!\n", sum);
    return true;
}

float imu_yaw_gyro_rad(void) { return yaw_gyro_rad; }

float imu_yaw_rate_deg_s(void) {
    // 实测 Z 轴角速度（去零偏；零偏未完成采样时返回原始值）
    return imu.gyr[2] - (gyr_bias_done ? gyr_bias : 0.0f);
}
