// ── IWT603 后端（维特智能 IWT603，UART/WIT 私有协议）：实现 imu_backend_t ──
// 硬件面职责（策略层在 src/imu.cpp，见 imu_backend.h 分层说明）：
//   UART 数据流泵（devices/imu_iwt603 协议层）、上电配置（RSW/RRATE/WZSTATIC）、
//   官方校准 = 静止均值写 GZOFFSET 寄存器（模块 EEPROM）。
// 模块与协议要点（2026-09-29 规格书+官方协议文档核实，详见
// temp/wit_iwt603/PROTOCOL_NOTES.md）：
//   · 陀螺量程固定 ±2000°/s 不可设 → 无 E56 量程写坏坑
//   · WZSTATIC 默认 0.3°/s：低于它持续 500ms 模块把输出强清 0 且停积分
//     （慢速段静默丢积分，odom 看不见）→ 上电必须配 0 并读回验证
//   · 陀螺静止零漂 ±0.5~1°/s（比 E56 大）：软件零偏采样为主，GZOFFSET 清残差
//   · 垂直轴符号由策略层 IMU_VERT_SIGN 定（本 env 初值 +1，到货手转验证）

#include <Arduino.h>
#include "link/usb_tx.h"
#include <string.h>
#include "imu_backend.h"
#include "devices/imu_iwt603/imu_iwt603.h"

#define IWT_RAD2DEG 57.2957795f
#define IWT_DEG2RAD 0.01745329252f

static bool iwt_ok = false;

static bool iwt_init(void)
{
    iwt_ok = false;
    if (!iwt603_begin()) return false;   // 波特率自适应 + 等首帧在协议层
    iwt_ok = true;

    // ── 上电配置（一次解锁会话写完再保存；WZSTATIC=0 是头号项）─────
    {
        const uint8_t cfg[] = {
            IWT_REG_RSW,      (uint8_t)(IWT603_RSW & 0xFF),   (uint8_t)(IWT603_RSW >> 8),
            IWT_REG_RRATE,    (uint8_t)(IWT603_RRATE & 0xFF), (uint8_t)(IWT603_RRATE >> 8),
            IWT_REG_WZSTATIC, 0x00, 0x00,
        };
        iwt603_write_regs(cfg, sizeof cfg / 3);
        delay(120);   // 保存生效 + 新输出率稳定
        uint16_t rb[4];
        // 读回带重试：boot 期 CAN/显示并发时单次 300ms 窗易无应答（实测误报 FAILED）。
        bool wz_ok = false;
        for (int tries = 0; tries < 3 && !wz_ok; tries++) {
            if (iwt603_read_reg(IWT_REG_WZSTATIC, rb, 300)) {
                wz_ok = true;
                break;
            }
            delay(200);
        }
        if (wz_ok) {
            LOG.printf("[I] IWT603 WZSTATIC readback=%u (0=zero-gate OFF, 期望 0)\n", rb[0]);
            if (rb[0] != 0)
                LOG.println("[I!] WZSTATIC 写 0 被拒收（退路：改 0.05°/s=50，待实机验证）");
        } else {
            LOG.println("[I!] WZSTATIC readback FAILED x3（读命令持续无应答，检查协议兼容性）");
        }
        if (iwt603_read_reg(IWT_REG_VERSION, rb, 300))
            LOG.printf("[I] IWT603 version reg = 0x%04X\n", rb[0]);
    }
    return true;
}

static bool iwt_poll(imu_sample_t *s)
{
    memset(s, 0, sizeof *s);
    iwt603_data_t *w = const_cast<iwt603_data_t *>(iwt603_get());

    s->gyr_new = iwt603_pump();          // UART 推送流：泵出新帧
    if (w->acc_fresh) {
        memcpy(s->acc, w->acc, sizeof s->acc);
        s->acc_new = true; w->acc_fresh = false;
    }
    if (w->angle_fresh) {
        for (int i = 0; i < 3; i++) s->euler[i] = w->euler_deg[i] * IWT_DEG2RAD;
        s->euler_new = true; w->angle_fresh = false;
    }
    if (s->gyr_new) memcpy(s->gyr, w->gyr, sizeof s->gyr);   // °/s，未乘标度
    s->bad_cnt = w->rx_bad;
    return s->gyr_new || s->acc_new || s->euler_new;
}

// 官方陀螺校准（0x11）：策略层已校验静止（gyr_bias_done）并给出投影轴残差，
// 这里写进模块 GZOFFSET（单位 0.0001°/s）并保存。
// 【待实机验证】OFFSET 符号；纯偏航时投影轴 = 模块 Z 轴。
static bool iwt_calibrate_gyro(float vert_bias_dps)
{
    if (!iwt_ok) return false;
    int32_t off = (int32_t)lroundf(-vert_bias_dps * 10000.0f);
    off = constrain(off, -32768, 32767);
    if (!iwt603_write_reg(IWT_REG_GZOFFSET, (uint16_t)(int16_t)off)) {
        LOG.println("[I!] IWT603 GZOFFSET write FAILED");
        return false;
    }
    LOG.printf("[I] IWT603 GZOFFSET <- %ld (vert bias %.4f deg/s)\n",
                  (long)off, vert_bias_dps);
    return true;
}

static const imu_backend_t s_iwt603_backend = {
    .name = "IWT603(UART)",
    .init = iwt_init,
    .poll = iwt_poll,
    .calibrate_gyro = iwt_calibrate_gyro,
};

const imu_backend_t *imu_backend_get(void) { return &s_iwt603_backend; }
