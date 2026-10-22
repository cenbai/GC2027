# AGENTS.md — arm 机械臂模块

> 本模块说明书，只写 **arm 专有**内容：模块边界、机构语义、安全地图、链式取放、改哪里先读什么。
> 项目级约束（执行纪律、构建/烧录、协议帧、文档约定、实机风险）见[仓库根 AGENTS.md](../../../../../AGENTS.md)，本文件不重复。
> 设计全文见 [docs/机械臂模块设计.md](../../../../../docs/机械臂模块设计.md)（设计公理 + 模块边界 + 协议）；本模块当前状态**以源码为准**。写法依据 https://agents.md。

## 这个模块是什么

机械臂（SCARA 类：升降 + 伸缩 + 转臂 + 夹爪 + 车载物料盘）的**唯一执行子系统**。
对外只经 [arm.h](arm.h) 一个门面；`main.cpp` / `exec/` / `app/` 不得触碰内部头。

> [arm.h](arm.h) 自身 include 了 `ctrl.h` / `align.h` / `scan.h`，是为了**复用只读遥测类型**
> （`ctrl_state_t` / `align_status_t` / `arm_scan_status_t`），刻意不复制字段以免产生第二套口径。
> 模块外对这些类型**只读**，不得据此参与控制计算。

## 仓库地图

| 路径 | 是什么 |
|---|---|
| [arm.h](arm.h) / [arm.cpp](arm.cpp) | 唯一对外门面：生命周期、tick 调度、CAN 事件路由、状态汇总、急停分发 |
| [arm_types.h](arm_types.h) | 公共数据面（唯一定义处）：`arm_pose_t` / `arm_state_t` / 校准结果 / 扫描提示 / 定位结果 / `arm_safe_error_t` |
| [ctrl/ctrl.h](ctrl/ctrl.h) / [ctrl/ctrl.cpp](ctrl/ctrl.cpp) | **唯一运动入口** + 准入判定：绝对/单轴/相对/连续速度、几何安全查询、末端任务入口 |
| [ctrl/device.h](ctrl/device.h) / [device.cpp](ctrl/device.cpp) | 器件适配：mm/度 ↔ counts/rpm/PWM，含下发预检 `device_check_*` |
| [ctrl/device_axis.cpp](ctrl/device_axis.cpp) / [device_home.cpp](ctrl/device_home.cpp) / [device_internal.h](ctrl/device_internal.h) | 轴级速度闭环/停止补发/软限位、软接触回零与完整校准 |
| [ctrl/safe_geometry.h](ctrl/safe_geometry.h) / [safe_geometry.cpp](ctrl/safe_geometry.cpp) | **底盘安全地图（ctrl 私有）**：实测扫掠包络表 + 72/170mm 深度上限 + ψ-guard |
| [getring/getring.h](getring/getring.h) / [getring/getring.cpp](getring/getring.cpp) | 定位协调：普通模式（一次流程三环）/ **链式模式**（逐环交付 + `getring_next()` 继续） |
| [getring/scan/](getring/scan/) | 扫描入口姿态 + 一次开环粗定位（`arm_scan_center_box`），不做观测/安全判定 |
| [getring/align/](getring/align/) | 精确对齐：视觉观测 → 可执行位姿的**唯一换算点** |
| [task/task.h](task/task.h) / [task.cpp](task/task.cpp) | 原子动作编排（0x20 路径，action 1..7）+ 逐槽取料参数唯一来源 |
| [task/effector.h](task/effector.h) / [effector.cpp](task/effector.cpp) | 夹爪/物料盘**任务动作**入口（不是轴位姿，故不属 ctrl） |
| [task/chain.h](task/chain.h) / [chain.cpp](task/chain.cpp) | **三环链式取放**：定位一环 → 取料 → 放料 → 下一环（15 步/环） |

## 依赖方向（树状，不得越层）

```text
arm.cpp
 ├── ctrl/            ← 唯一运动入口
 │    ├── safe_geometry/   （纯几何，ctrl 私有）
 │    └── device/          （器件边界，ctrl 私有）
 ├── getring/{scan,align}/ → 只经 ctrl.h
 └── task/{chain,effector}/ → 只经 ctrl.h / getring.h
```

- `device.h` 与 `safe_geometry.h` **只允许 `ctrl/` 目录内的实现文件包含**。
- 外部要几何安全判定时走 `ctrl_geometry_ok()` / `ctrl_sweep_geometry_ok()`，**不得**直接 include 几何层。
- 禁止反向依赖：`device → ctrl`、`safe_geometry → 上层`、`scan/align → task`、`task/chain → device`。
- **chain 不碰像素也不碰几何**：定位全部归 getring（scan/扫弧/预测/align），chain 只消费 `arm_ring_pose_result_t`；运动只经 ctrl，夹爪/物料盘只经 effector，chain 不做安全判定。

### 权能归属（易错点）

| 权能 | 归属 | 为什么不放别处 |
|---|---|---|
| 轴位姿（三轴一次提交） | `ctrl` | 唯一运动入口 |
| 几何安全判定 | `ctrl/safe_geometry`（私有） | 纯函数、可穷举；但不外露，避免多方持有判定权 |
| 器件安全（校准/维护/离线/行程/停止未确认） | `device` | 器件边界是任何入口都绕不过的结构性落点 |
| 夹爪/物料盘**任务动作** | `task/effector` | 语义层级高于"轴位姿"，不是 ctrl 的权能 |
| 视觉观测 → 可执行位姿 | `getring/align` | 唯一换算点；重复换算会产生口径偏差 |
| 定位协调（含链式逐环交付） | `getring` | 扫描/扫弧/预测/对中的编排权 |
| 取放动作编排（含链式 15 步） | `task` / `task/chain` | 只编排与核对，不重算位姿、不做安全判定 |
| 全机互锁 / 急停 | `exec/` | 不属于臂域局部安全 |

## ⚠⚠ 机构坐标语义（改代码前必读，已因缺此声明被误读两次）

| 轴 | 零点 | 数值增大 | 机构效果 |
|---|---|---|---|
| **升降** `lower_mm` | **上端定位块**（收拢极限） | 计数增大 | **下降**（离开零点） |
| **伸缩** `retract_mm` | **伸长端机械限位** | 计数增大 | **缩回**（离开零点） |
| **转臂** `rotate_cmd_deg` | — | — | **命令角**，无位置反馈，不是实测机械角 |

- `lower_mm` = 从顶端零位往下的**下降深度**：**数值越大＝越低/越深**。
- `retract_mm` = 从伸长端限位往里的**收回读数**：**数值越大＝伸得越短＝末端越靠近转轴**。
- **禁止**用"上/下""高/低"描述这两个数值差。历史事故：注释写"105mm 在其上有约 49mm 余量"，被读成"空间高 49mm"；正确含义是"允许**多下降** 49mm"。
- 顶在零点＝持续堵转（升降实测 1692~1860mA、伸缩 1141mA）⇒ 任何位姿都要留正余量。
- 公共接口**只出现 mm 与度**；counts/脉冲/脉宽/CAN 地址只能在 `device` 实现内部出现（历史事故：编码器 65536/圈 与命令脉冲 3200/圈差 20.48 倍被混用）。

## 安全地图（实测，改前必读）

数据来源：**2026-10-18 实机逐点实测**（每个点都是"末端刚好在底盘投影区外、再往里就进底盘"的转臂角 + 收回读数）。旧"一条直边 + 反算 38.891mm"模型已废弃（对实测表 RMS 8.5~31mm，形状不成立）。

**深度上限两档（实测，不可互换）**：

| 上限 | 常量 | 适用 |
|---|---|---|
| 底盘投影区内 | `ARM_SAFE_DEPTH_CHASSIS_MM` = **72mm** | 末端在底盘投影区内 |
| 底盘投影区外 | `ARM_SAFE_DEPTH_OUTSIDE_MM` = **170mm** | 末端在底盘投影区外 |

**扫掠包络表**（转臂角 ψ → 允许的最大收回读数；超出 ⇒ 末端在底盘投影区内）：

```text
ψ(°) : 90    115   125   130   140   150   160   170   180   190   200   210   220   230
r(mm): 40.93 36.09 42.99 60.37 82.15 99.77 116.68 121.39 126.09 120.54 114.96 102.34 74.63 49.43
```

- 相邻实测点线性插值；`ψ<90` 或 `ψ>230` 无实测包络 ⇒ 一律按"在底盘投影区内"处理。
- **包络只在臂已降到可能撞底盘的高度时适用**：`lower_mm > ARM_SAFE_ENVELOPE_MIN_DEPTH_MM`（=72mm）才判；臂在底盘上方作业（如车载物料盘取料 `lower=65.34mm`）不判包络。
- 另有 **ψ-guard**：`ψ < ARM_LIFT_PSI_GUARD_DEG`（100°）时升降最深只允许到约 105mm（`ARM_LIFT_PSI_GUARD_COUNTS`），否则会撞底盘。
- 工作深度上的放料（144.81mm 级）**不套**这张"降到盘下"地图：chain 的落点校验只做转臂量程/伸缩行程/升降行程/ψ-guard 的算术核对，套地图会误拒实测可用位姿（实测：环3 ψ=139.13°/d=82.72mm/z=144.73mm 被误拒）。
- **"以前跑通过"不构成安全依据**：只有实测表、72/170 两档与 ψ-guard 是判据；换车/换场地需重测。

## 链式取放（task/chain，0x20 action=7）

- 流程：**定位一环 → 取料 → 放料 → 下一环**（按定位顺序 **环3→环2→环1**），不再等三环全定位完再动臂。
- 每环 **15 步**（`build_ring_steps`）：物料盘转槽角 → 降 45mm 安全高度 → 转取料角（41°/63°）→ 伸取料读数（104.62/143.21mm）→ 夹爪 50° → 降抓取高度 65.34mm → 闭爪 10° → 稳定 → 提 2mm → 伸缩到该环精确收回读数 → 转该环精确命令角 → 降到该环精确深度 → 张爪 90° → 稳定 → 抬离 50mm。
- 环↔槽映射是**运行时量**：默认占位 1→1/2→2/3→3，运行时用 `0x3A CHAIN_MAP` / 桥 `POST /chain_map` 下发（必须 1..3 排列）；非法映射拒绝且不改变现有值。**只在段首下发**：固件不锁链运行中改映射，中途改会影响后续环槽位。
- 轨迹连续：放料结束停在**该环精确位姿**；下一环搜索从当前位姿继续（环3→环2 扫弧、环2→环1 用 `P1=2·P2−P3` 预测后对中），不回 HOME、不回扫描入口。
- 环号语义以**定位顺序**为准（第一环=环3、第二=环2、第三=环1）；视觉环号只做核对，不一致大声打印。
- 失败处理：停轴并保留现场，**不**松爪/不横摆；同时中止定位链；如实上报，不盲目自救。
- `0x02 STOP`：冻结（不再推进、不回报 0x29），冻结后可正常重启；结果上报由 task 层统一走 `0x29`。

## 改哪里先读什么

| 改哪里 | 先读 |
|---|---|
| 设计公理 / 设备归属 / 坐标归属 | [docs/机械臂模块设计.md](../../../../../docs/机械臂模块设计.md) §一（A0–A5） |
| 模块边界 / 对外接口 | 本文件 + [arm.h](arm.h) + [arm_types.h](arm_types.h) |
| 安全地图 / 深度上限 / 包络 / ψ-guard | [docs/机械臂模块设计.md](../../../../../docs/机械臂模块设计.md) §5.3 + [src/config/manip.h](../../config/manip.h) 的 `ARM_SAFE_*`/`ARM_LIFT_PSI_GUARD_*` 段 + [ctrl/safe_geometry.h](ctrl/safe_geometry.h) |
| 运动下发 / 预检 / 停止未确认 / 运动帧重发 | [ctrl/ctrl.h](ctrl/ctrl.h) + [ctrl/device.h](ctrl/device.h) + `ARM_STOP_STILL_MS` + `ARM_SERVO_RESEND_MS` |
| 器件边界 / 校准 / 软限位 | [ctrl/device_axis.cpp](ctrl/device_axis.cpp) + [ctrl/device_home.cpp](ctrl/device_home.cpp) + [docs/机械臂模块设计.md](../../../../../docs/机械臂模块设计.md) §二/§9.3 |
| 定位 / 扫描 / 对中 | [docs/机械臂模块设计.md](../../../../../docs/机械臂模块设计.md) §5.5–5.7 + [getring/](getring/) + `ARM_SWEEP_OUTER_MARGIN_MM`（扫弧/预测外端余量） |
| 链式取放 / 步表 | [docs/机械臂模块设计.md](../../../../../docs/机械臂模块设计.md) §5.9 + [task/chain.h](task/chain.h) + [task/chain.cpp](task/chain.cpp) |
| 原子动作 / 逐槽取料参数 | [task/task.h](task/task.h) + [task/task.cpp](task/task.cpp) |
| 夹爪 / 物料盘任务动作 | [task/effector.h](task/effector.h) + [task/effector.cpp](task/effector.cpp) |
| 协议 / 上报 | [docs/机械臂模块设计.md](../../../../../docs/机械臂模块设计.md) §七 + [src/main.cpp](../../main.cpp) |

## arm 专有注意事项（根文件未覆盖）

- **复位即自动回零**：`ARM_CAL_AUTO_EN` 使上电/烧录复位后自动执行完整校准，两轴停在各自零点（**顶住硬限位**，实测持续堵转）⇒ 上机第一件事是用 `0x26 ARM_MOVE_MM` 退出余量。
- **`/status.arm_pos` 是上次 `0x27` 查询的缓存**，`0x26` 执行完不会自动刷新；要坐实位置必须显式查一次。
- **转臂无位置反馈**：`servo_busy` 只是按 PWM 斜坡估算，不代表机械已到位；命令角↔脉宽映射按 270° 量程推算，`ARM_ROT_SOFT_MAX_DEG=230°` 只是软件上限，物理朝向需目视确认。
- **扫描/对中/链式的"到位"依赖估算与视觉确认**，现场必须目视复核，不能只看日志。
- **停止 ACK 丢失**：除 ACK 外，`ARM_STOP_STILL_MS`（200ms 位置回读连续不变）可作为停止已生效的第二证据；这是放宽解锁，不是失败门。
- **两轴保护与"故障锁存"口径**（改 device 前必读）：下发准入只判**当前**状态（校准/维护态/停止未确认/离线/行程）；`lower_fault/retract_fault` 是历史锁存，只上报不拦，新运动命令清除（规范 §一.2/§十一 删除自造安全网；实测 2026-10-22 12:20 一次锁存曾让两轴全禁、只有 0x25 能解）。顶住/堵转**没有固件判据**：过载归驱动器状态位 `0x08`/`0x80`。目标位置模式 `cmd_rpm` 未变时每 `ARM_SERVO_RESEND_MS`（100ms）重发运动帧，防止"漏一帧/被驱动器停到 0 后再无帧"变成永久零进展。
- **扫弧/环1 预测的外端余量**：伸缩读数下限是 `ARM_SWEEP_OUTER_MARGIN_MM`（10mm），不是 0——伸缩零点＝伸长端机械限位，d≈0 顶住即堵转（实测 2026-10-22 13:27 目标 6.2mm 顶在 4.25mm 后零进展）。
- 主机回归 `tests/host/`（`main` 分支）直接编真实源码做故障注入；当前分支无此目录，主机侧以 `pio run` + Python 回归为准。

## TODO（勿当成已验收；标签：TODO=计划内 / FIXME=已知缺陷 / XXX=需决策）

已实测（非 TODO）：链式 10+ 轮 result=0（62.2~72.2s，无一堵转），`0x02 STOP` 中途冻结实测两轴停下且不报 0x29；不等于长期重复可靠性验收。

- **TODO** **三槽批任务（`0x33`）固件未实现**：桥端 `/onboard_batch` 入口存在，但 ESP32 无 `case 0x33`（ACK=0 → 桥回 403）；`0x32` 进度上报已定义但无调用。不要声称三槽批生产可用。
- **TODO** **实机待标定/验证**：四路舵机脉宽↔角度映射（0x2A 逐点标定，C09/D 组）；转臂命令角→物理朝向（无反馈，需目视）；扫描/扫弧/预测在更多摆位与光照下的成功率；链式取放在不同环→槽映射下的验证；第二趟码垛/完整跑图。
- **XXX** **安全地图是 2026-10-18 单车实测点**：换车/换场地后必须重新实测，不得沿用。

## 禁止回退的机制

1. `0x22` 原始点数/角度直控已删除：臂运动入口收敛为 `0x26`（mm），上位机不接触计数与方向符号。
2. `arm_scan_start_center()` "一趟走完"已删除：`0x38 sub=3` 明确拒绝。
3. 公共接口出现 counts/pulses 已删除：单位只在 `device` 内部。
4. 像素/方位角 → mm/度只允许在 `align` 换算一次；task/chain 重算即回退。
5. 包络/深度不得改回"直边 + 反算 38.891mm"旧模型；只用实测表 + 72/170 两档。
6. 禁止把定位工作塞进 chain；禁止 chain/task 直接调 device/舵机/CAN。
7. "长时间无进展/停滞"判据与"轴故障锁存"下发准入门不得加回：过载归驱动器状态位（`0x08`/`0x80`），锁存只上报不拦；两轴保护保持为"失联 + 每拍软限位 + 驱动器故障位"三条（规范 §一.2/§十一）。
