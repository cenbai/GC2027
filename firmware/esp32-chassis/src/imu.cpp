#include <Arduino.h>
#include <string.h>
#include "imu.h"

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
                    yaw_gyro_rad += (imu.gyr[2] - gyr_bias) * dt * 0.01745329252f;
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
    case 0x26: // 欧拉角 3×float32（弧度）
        if (dl >= 12) memcpy(imu.euler, d, 12);
        else return;
        break;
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

float imu_yaw_gyro_rad(void) { return yaw_gyro_rad; }
