#ifndef X3_LIDAR_H
#define X3_LIDAR_H

// ═══════════════════════════════════════════════════════════════
// YDLIDAR X3 驱动（ESP32-S3 / Arduino）
//
// 职责：UART 收流 → 包校验（AA55 + 完整 CT 异或）→ 点云（车体系极坐标）
//       → 供上层消费；同时用 LEDC 驱动 M_CTR 控制转速。
// 不负责：位置推算 / 场地系换算（红线：只归 map.cpp）、避障决策、上报协议。
//
// 迁移进底盘三步：
//   1) 把下面所有配置宏搬进 chassis_config.h（都是 #ifndef 保护，可用 -D 覆盖）
//   2) setup() 里调 x3_lidar_init()；loop() 里调 x3_lidar_tick()
//   3) 消费端二选一：
//        · 调试：x3_lidar_take_scan() 取整圈点，自己编码上行
//        · 底盘：周期 take 后做分桶/最近距离环（车体系），再交给 map.cpp 换场地系
// ═══════════════════════════════════════════════════════════════

#include <stdbool.h>
#include <stdint.h>

// ── 配置（实测标定值，见 temp/lidar/README.md，勿随手改）───────
#ifndef X3_UART_NUM
#define X3_UART_NUM        2      // UART2（2026-09-30 串口分配定案：UART2=雷达、UART1=IMU、UART0=臂端相机预留）
#endif
#ifndef X3_RX_PIN
#define X3_RX_PIN          6      // 雷达 Tx → 此脚（X3 只有 Tx，没有 Rx，所以不挂 TX）
                                 // ⚠ 2026-10-06 实机边沿探针定案：本板 TX 在 GPIO6、M_CTR 在
                                 // GPIO7（与 09-30"7/6 对调"定案相反，旧定案实测反了——GPIO7 是
                                 // 真 M_CTR、GPIO6 是真 TX，对调后出数正常）。
#endif
#ifndef X3_MCTR_PIN
#define X3_MCTR_PIN        7      // M_CTR ← LEDC PWM（0~3.3V，直连）
#endif
#ifndef X3_BAUD
#define X3_BAUD            115200
#endif
#ifndef X3_RX_RING
#define X3_RX_RING         8192   // IDF 环缓：9.4kB/s 下 ≈871ms 裕度（默认 256B 只有 27ms）
#endif
#ifndef X3_RX_FIFO_THRESH
#define X3_RX_FIFO_THRESH  64     // FIFO 半满即中断：溢出余量 5.5ms（默认 112B 只剩 1.4ms）
#endif
#ifndef X3_MIN_RANGE_MM
#define X3_MIN_RANGE_MM    50     // 丢弃近零垃圾读数（实测 raw=1/3 占 2.25% 点，100% 的圈都有）
#endif
#ifndef X3_MAX_LSN
#define X3_MAX_LSN         64     // 单包最大点数（实测 40）
#endif
#ifndef X3_SCAN_MAX_POINTS
#define X3_SCAN_MAX_POINTS 1200   // 单圈点上限（实测 6.5Hz 时 ~630，12.4Hz 时 ~325）
#endif
#ifndef X3_TASK_CORE
#define X3_TASK_CORE       0      // 解析任务摆放（Arduino loopTask 在 core1）；迁移时按底盘负载再定
#endif
#ifndef X3_TASK_PRIO
#define X3_TASK_PRIO       5
#endif
#ifndef X3_TASK_STACK
#define X3_TASK_STACK      4096
#endif
#ifndef X3_PWM_FREQ_HZ
#define X3_PWM_FREQ_HZ     10000  // 手册典型值 10kHz
#endif
#ifndef X3_PWM_CHANNEL
#define X3_PWM_CHANNEL     4      // LEDC 通道：0-3 已被舵机驱动占用（servo_id_t 一一对应，
                                 // 2026-10-06 实机确认），X3 用 4；再冲突往 5-7 挪
#endif
#ifndef X3_DUTY_DEFAULT
// 上电占空比（%）。**转速与"单圈轮廓密度"是反向的**：X3 采样率恒定 ~4050 点/s，
// 转得越快每圈点数越少（2026-10-06 实机 A/B，车在启停区2、靶=地面圆柱）：
//   duty  50% → 9.1Hz  291 点/圈   靶上 2.0 点
//   duty 100% → 12.1Hz 222 点/圈   靶上 2.0 点（**最疏**）
//   duty  25% →  ~7Hz  363 点/圈   靶上 2.6 点
//   duty  10% → ~6.5Hz 411 点/圈   靶上 ~2.8 点
//   duty   0% → 5.9Hz  461 点/圈   靶上 3.6 点（**最密**，但延迟最差）
// 取 10%：密度约为最大值的 89%，同时保住 ≥6.5Hz（150ms/圈）的响应。
// 要改：运行时发 0x13 SET_RADAR_DUTY（只存 RAM），或改这个宏。
#define X3_DUTY_DEFAULT    10
#endif

// ── 数据类型 ──────────────────────────────────────────────────
typedef struct { uint16_t ang_cdeg; uint16_t dist_mm; } x3_point_t;   // 0.01° / mm

typedef struct {
    x3_point_t pts[X3_SCAN_MAX_POINTS];
    uint16_t   n;
    uint32_t   seq;        // 圈序号（从 0 递增，供消费端判丢圈）
    uint32_t   t_ms;       // 发布时刻 millis()
    float      sf_hz;      // 零位包上报的实时扫描频率
} x3_scan_t;

typedef struct {
    uint32_t bytes, pkt, samples, hits, zero;          // 收字节/有效包/采样点/有回波点/零位包
    uint32_t chkerr, resync, junk;                     // 校验失败/重同步/丢弃字节
    uint32_t ovf, buf_full, frame_err, parity_err, brk;// UART 异常事件
    uint32_t parse_us;                                 // 解析累计耗时(us)
    uint32_t bufmax;                                   // 环缓堆积峰值(B)
    uint32_t drop_pts;                                 // 单圈点超上限被丢的点
    uint32_t dmin, dmax;                               // 最近/最远距离(mm)
    uint32_t scans;                                    // 完成圈数
    float    sf_hz;                                    // 实时扫描频率
} x3_stats_t;

// ── 接口 ─────────────────────────────────────────────────────
bool  x3_lidar_init(void);                 // 幂等；UART 装不上返回 false（PWM 失败不影响返回值）
bool  x3_lidar_inited(void);               // init 是否成功（供健康行常驻显示，免找启动日志）
void  x3_lidar_tick(void);                 // 主循环周期调用（当前只维护健康信息）
void  x3_lidar_set_duty(uint8_t pct);      // M_CTR 占空比 0..100
uint8_t x3_lidar_get_duty(void);
bool  x3_lidar_pwm_ok(void);               // LEDC 是否配置成功
int   x3_lidar_pwm_hz(void);               // 实际生效的 PWM 频率（失败为 0）

// 取一圈点（有新圈才拷贝并返回 true；无阻塞，内部三缓冲，可被主循环安全调用）
bool  x3_lidar_take_scan(x3_scan_t *out);   // 推进游标：唯一"主消费者"用（障碍物聚类）
bool  x3_lidar_peek_scan(x3_scan_t *out);   // 不动游标：旁路诊断用，避免与主消费者抢圈
const x3_stats_t *x3_lidar_stats(void);
void  x3_lidar_stats_reset(void);
uint32_t x3_lidar_ms_since_data(void);     // 距最近一次收到字节的毫秒数（健康判据）

#endif // X3_LIDAR_H
