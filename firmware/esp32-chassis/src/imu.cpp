#include <Arduino.h>
#include <string.h>
#include "imu.h"

// ── 引脚与波特率 ───────────────────────────────────────────
// 按 GC2027PCB-v260920-2 原理图：IMU 接在模块的 UART0 脚（符号上标 RX/TX）
//   TX-IMU（IMU 发）→ U0RXD = GPIO44 → IMU_RX_PIN
//   RX-IMU（IMU 收）→ U0TXD = GPIO43 → IMU_TX_PIN
// 注意：GPIO43/44 是 ROM 引导的默认串口脚，上电瞬间引导信息会打到 IMU 线上。
#define IMU_RX_PIN 44   // 收 IMU TX
#define IMU_TX_PIN 43   // 发 IMU RX
#define IMU_BAUD   115200

static imu_data_t imu;

// ── 纯陀螺仪 Z 轴积分航向（软件 HWT101，见 imu.h 注释）────────
static float   yaw_gyro_rad = 0.0f;   // 积分航向（弧度，相对积分起点）
static float   gyr_bias = 0.0f;       // Z 轴零偏（开机静止采样均值）
static uint32_t bias_cnt = 0;         // 零偏采样计数（25Hz 下 50 帧=2s）
static bool    gyr_bias_done = false;
static uint32_t last_gyro_ms = 0;     // 上一帧时刻（积分 dt 用实测帧间隔）

// 陀螺仪 Z 轴标度校正系数（实测标定 2026-08-16，三点迭代）：
//  GYRO_SCALE=1.00 → 90×4 超转 7°（实际 367°）
//  GYRO_SCALE=1.02 → 欠转 1.5°（实际 358.5°）
//  线性插值 ≈1.015 → 实测"刚刚好"。
// 2026-08-16 追加：已发 E56 官方校准命令（0x70）——若校准生效，
// 标度应回到 1.0（验证中：回退 1.0 测物理，若准则校准成功）。
// 2026-08-18 物理标定（死区 0.2° 修复后重测）：
//  死区欠转已排除，5 圈（1800° 指令）物理仍超转 15° → 陀螺少报 0.83%。
//  补偿：GYRO_SCALE_new = 1815/1800 = 1.00833。
//  验证方式：5 圈原地转后实机量车头方向，odom 会显示 ~0 但物理应回到起点。
// 2026-08-18 二次标定（胶带参考线精确测量，精度 ±0.5°）：
//  GYRO_SCALE=1.0083 下纯 CW 5 圈（1800°）稳定欠转 ~2.7°（三样本 −2/−3/−3°）
//  → 标度仍偏大 0.15%（2.7/1800=0.0015）。
//  GYRO_SCALE_new = 1.0083×(1−2.7/1800) = 1.00679。
//  验证：改后纯 CW 5 圈（temp/rotate_cw.py）胶带法应落回 ~0°。
// 2026-08-18 方向不对称（CW 修好后 CCW 暴露）：
//  GYRO_SCALE=1.0068 下 CW 5 圈 ~0°，但 CCW 每转稳定超转 ~0.9°
//  （CCW×5=+17°、CCW×1=+4°），方向相关（CW 欠 / CCW 超，静止零漂）。
//  机理：旋转时运动诱发零偏（~0.09°/s，热/振动整流，静止消失）或
//  传感器方向不对称标度；单标度无法同时修正两方向。
//  修复：积分按旋转方向选标度。CCW 方向迭代调参（与 CW 同方法论，反复烧录收敛）：
//  1.0068→欠转15°、0.9985→欠转12°、0.9918→超调13°、0.9953→超调5°、
//  0.9962→超调4° → 满补偿 0.9962×(1+4/1800)=0.9984。
//  【符号】E56 gyr[2] 与视觉角相反：物理顺时针(用户CW)时 gyr[2]<0 → 用 CW 标度；
//  物理逆时针(用户CCW)时 gyr[2]>0 → 用 CCW 标度。
#define GYRO_SCALE_CW  1.0068f   // 用户 CW（物理顺时针，gyr[2]<0）已实测回归 ~0°
#define GYRO_SCALE_CCW 0.9984f   // 用户 CCW（物理逆时针，gyr[2]>0）超调4°→ 0.9962×1804/1800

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
                    // 方向相关标度：正/负向陀螺标度不一致（实测标定），按角速度符号选标度。
                    // 【符号】E56 gyr[2] 与视觉角约定相反：物理顺时针(用户CW,heading递增)
                    // 时 gyr[2]<0，物理逆时针(CCW,heading递减)时 gyr[2]>0（map_heading 取负）。
                    const float rate = imu.gyr[2] - gyr_bias;
                    const float gs = (rate >= 0.0f) ? GYRO_SCALE_CCW : GYRO_SCALE_CW;
                    yaw_gyro_rad += rate * dt * 0.01745329252f * gs;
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
