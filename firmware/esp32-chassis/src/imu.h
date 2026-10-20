#pragma once

// IMU 对外契约 + 分层（后端接口见 imu_backend.h）：
//   src/imu.cpp          策略层（唯一）：零偏采样/安装方向/垂直轴投影/航向积分/
//                        运行时可调标度/frame_cnt 语义——后端无关，勿在后端复制
//   src/imu_iwt603.cpp   IWT603 后端（维特智能，UART0/WIT 私有协议，协议层在
//                        devices/imu_iwt603/，资料 temp/wit_iwt603/PROTOCOL_NOTES.md）
// 换 IMU 型号 = 新增后端 .cpp 实现 imu_backend_t + platformio.ini src_filter 更换，
// 策略层/mecanum/map 零改动。（E56 已于 2026-09-29 移除，勿回退引用。）
// 契约要点（任意后端一致）：
//   · imu_data_t 字段与单位：acc g、gyr °/s、mag 相对值、quat、euler 弧度、frame_cnt
//   · imu_yaw_gyro_rad()：纯陀螺 Z 轴积分（连续无回绕，开机永不重置）
//   · imu_set/get_gyro_scale()：运行时标度（0x12 命令依赖，cw/ccw/coarse 语义见下）
//   · imu_calibrate_gyro()：官方零偏校准（0x11 命令依赖，车必须完全静止）
//   · frame_cnt 25Hz 语义（mecanum 新鲜度检测 frame_cnt>50≈2s 按此标定）

#include <stdint.h>

typedef struct {
    float acc[3];      // 加速度 g
    float gyr[3];      // 角速度 °/s
    float mag[3];      // 磁力计（相对值）
    float quat[4];     // 四元数 w x y z
    float euler[3];    // 欧拉角 弧度 [roll pitch yaw]
    float baro[4];     // 高度m 温度℃ 气压Pa 气压差Pa
    uint8_t version[3];
    uint32_t frame_cnt; // 有效帧计数
    uint32_t bad_cnt;   // 校验失败/未知帧计数
} imu_data_t;

bool imu_init(void);
// 主循环调用：默认在 loop 内读串口+解析；IMU_PUMP_EN=1（config/imu.h）时后端
// poll 由 core0 泵任务独占，本函数只消费样本快照（零偏/投影/积分仍在本层）。
void imu_update(void);
const imu_data_t *imu_get(void);

// ── 纯陀螺仪 Z 轴积分航向（弧度，连续，无回绕）──────────────
// 参考 zpclyn 河北冠 HWT101 方案：E56 融合欧拉角混入磁力计，
// 电机电流磁场干扰下假漂（实测：直线移动假漂 -28°、停止后回漂 6°+）；
// 陀螺仪积分不受磁场影响，静止零漂由开机静止采样校准。
// 比赛流程中 map_calibrate / TURN_TO 锚定会周期重置基准（等价 HWT101_AngleCheck）。
float imu_yaw_gyro_rad(void);

// ── E56 官方校准（UART2 直发命令）─────────────────────────────
// 陀螺仪/加速度计校准（协议 0x70）：车必须完全静止时触发。
// 校准将 IMU 内部零偏/标度写入 EEPROM——从未校准过的 IMU 标度可能
// 偏差 1.5%（实测 2026-08-16：360° 转向原始积分仅 354.68°）。
// 返回：true=命令已发送（结果经串口打印 0x81 应答）。
bool imu_calibrate_gyro(void);

// ── 运行时可调陀螺标度（0x12 SET_GYRO_SCALE，调试台/页面微调用）──────
// 三个标度都是【陀螺原始角速度 → 实际使用的角速度】的乘数：
//   coarse = 全局量程补偿（模块量程被写坏后的兜底）
//   cw/ccw = 方向相关细标度（物理顺时针/逆时针各一条）
// 编译期宏是初值；运行时改的值只存 RAM，ESP32 复位即回到宏值——所以每次
// 改完和每次 BOOT 都由固件主动上报 0x0B（桥/httpd 的 /status 里回读）。
// 超界参数被逐项忽略（保持原值），不会把标度打成离谱值。
void imu_set_gyro_scale(float cw, float ccw, float coarse);
void imu_get_gyro_scale(float *cw, float *ccw, float *coarse);

// 振动分桶统计（诊断）：启动 ms 毫秒窗口，按 250ms 分桶累计垂直轴角速度 rms，
// 窗口结束**只打一行**。用途：把"臂晃得厉害"变成数字。臂绕 ψ 摆动的反作用是
// 车体偏航，所以看垂直轴（=航向积分用的那个速率）。
// ⚠ 绝不逐样本打印：ESP32 上 ~40 行/s 的 printf 会把主循环拖垮并触发软件复位
//   （实测 rst:0xc，140s 内 19 次）。
void imu_vib_start(uint16_t ms);
