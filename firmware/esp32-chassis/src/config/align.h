#ifndef CONFIG_ALIGN_H
#define CONFIG_ALIGN_H

// ── 站点精定位闭环默认参数（0x16 STATION_ALIGN；全部可运行时改，RAM，复位回本宏）──
// 数据来源：2026-10-20 实机标定（臂 ψ=180°、伸缩 80mm、升降 100mm 标准观测位姿）：
//   车体前进 20mm → 环心 u +41px；车体右移 20mm → 环心 v +37px（框 183×183 不变）。
//   实测是世界系位移，按当时航向（≈185°）旋回车体系后交叉项 ≈0.09px/mm ⇒ 近似解耦。
// ⚠ 换相机安装/换观测臂位姿后 J 失效，必须重标；标定方法见 temp/ring_relation.json。
//
// J = 车体系 2×2（px / 所命令的 mm），Δe = J·(Δf, Δr)ᵀ：
//   Δf = 车头方向位移，Δr = 车体右向位移。
#ifndef STATION_ALIGN_J0
#define STATION_ALIGN_J0 2.054f   // ∂u/∂f
#endif
#ifndef STATION_ALIGN_J1
#define STATION_ALIGN_J1 0.094f   // ∂u/∂r
#endif
#ifndef STATION_ALIGN_J2
#define STATION_ALIGN_J2 0.079f   // ∂v/∂f
#endif
#ifndef STATION_ALIGN_J3
#define STATION_ALIGN_J3 1.832f   // ∂v/∂r
#endif

// 验收精度 1cm（用户要求）：闭环在"还需修正 ≤8mm"时收手，留 2mm 余量。
// 硬件地板：NAV 位置环死区 5mm + 小位移轮子打滑（实测 3~7mm 的修正不可靠），
// 所以 tol 不能压到 2~3mm——那会把打滑噪声变成来回抖。
#ifndef STATION_ALIGN_TOL_MM
#define STATION_ALIGN_TOL_MM 8.0f
#endif
#ifndef STATION_ALIGN_SPEED_MM_S
#define STATION_ALIGN_SPEED_MM_S 80    // 修正移动限速（短距、要稳）
#endif
#ifndef STATION_ALIGN_MAX_CORR_MM
#define STATION_ALIGN_MAX_CORR_MM 150  // 单次修正上限（防野值一脚油门）
#endif
#ifndef STATION_ALIGN_MAX_ENTER_MM
#define STATION_ALIGN_MAX_ENTER_MM 300 // 首次修正上限：超过说明根本不在这站/环错了，拒绝动
#endif
#ifndef STATION_ALIGN_MAX_TOTAL_MM
#define STATION_ALIGN_MAX_TOTAL_MM 400 // 累计修正上限（安全网；正常 1~2 步收敛）
#endif
#ifndef STATION_ALIGN_MIN_UPDATES
#define STATION_ALIGN_MIN_UPDATES 30   // 每阶段最少 KF 量测帧数（≈0.5s @59fps）
#endif
#ifndef STATION_ALIGN_MAX_ITER
#define STATION_ALIGN_MAX_ITER 8       // 迭代上限（安全界，不是失败判据）
#endif
#ifndef STATION_ALIGN_PROGRESS_MM
#define STATION_ALIGN_PROGRESS_MM 1.0f // 相邻两步修正量必须至少小这么多，否则记"无进展"
#endif
#ifndef STATION_ALIGN_CAM_TIMEOUT_MS
#define STATION_ALIGN_CAM_TIMEOUT_MS 2500   // 开上行后等首帧（链路/相机故障判据）
#endif
#ifndef STATION_ALIGN_MEAS_TIMEOUT_MS
#define STATION_ALIGN_MEAS_TIMEOUT_MS 2500  // 等 KF 量测帧数（同上）
#endif
#endif // CONFIG_ALIGN_H