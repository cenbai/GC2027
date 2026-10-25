# AGENTS.md — arm 机械臂模块

> 本模块说明书，只写 **arm 专有**内容：模块边界、机构语义、安全地图、链式取放、改哪里先读什么。
> 项目级约束（执行纪律、构建/烧录、协议帧、文档约定、实机风险）见[仓库根 AGENTS.md](../../../../../AGENTS.md)，本文件不重复。
> 设计全文见 [docs/机械臂模块设计.md](../../../../../docs/机械臂模块设计.md)（设计公理 + 模块边界 + 规范化对照）；
> 编码规范见 [docs/底盘固件架构与编码规范.md](../../../../../docs/底盘固件架构与编码规范.md)。本模块当前状态**以源码为准**。

## 这个模块是什么

机械臂（SCARA 类：升降 + 伸缩 + 转臂 + 夹爪 + 车载物料盘）的**唯一执行子系统**。
对外只经 [arm.h](arm.h) 一个门面；`main.cpp` / `app/` 不得触碰内部头。

### 执行模型（改代码前先读这三条）

1. **动作 = 阻塞函数**。命令任务（`loop`）一次一条、串行执行；臂动作命令的形态是
   启动（返回 false 即被拒，此时回 ACK=0）→ 回 ACK → 阻塞到收尾（`arm_*_wait()`）。
   内部状态机只是"视觉闭环的迭代节拍"，不是对外接口。
2. **控制拍是独立任务**。器件巡检 + 20ms 轴闭环在 `ctrl` 创建的 `arm_ctrl` 任务里跑，
   命令任务阻塞期间照常运行；运动帧只有这一个发送者。主机回归用 `ctrl_control_step()` 驱动同一拍。
3. **没有跨命令的故障锁存/恢复网**。一次动作异常收尾只置"动作结果位"（`ctrl_axis_failed`），
   下一条命令照常受理；机械安全来自结构（软限位、ψ-guard、实测包络、器件边界强判），
   不来自运行时的重试/配额/锁存。详见设计文档 §十一。

## 仓库地图

| 路径 | 是什么 |
|---|---|
| [arm.h](arm.h) / [arm.cpp](arm.cpp) | 唯一对外门面：生命周期、上电启动动作、阻塞动作驱动、CAN 事件路由、状态汇总、停止分发 |
| [arm_types.h](arm_types.h) | 公共数据面（唯一定义处）：`arm_pose_t`/`arm_state_t`/校准结果/扫描提示/定位结果/拒绝原因 |
| [arm_settle.h](arm_settle.h) | 轴到位判据的语义档位（`ARM_SETTLE_CONTACT` / `ARM_SETTLE_TRANSIT`） |
| [arm_cmd.h](arm_cmd.h) / [arm_cmd.cpp](arm_cmd.cpp) | 臂域协议命令分发与 0x28/0x29/0x30/0x31/0x39 上报 |
| [ctrl/ctrl.h](ctrl/ctrl.h) / [ctrl.cpp](ctrl/ctrl.cpp) | **唯一运动入口** + 准入判定 + 几何安全查询 + 控制拍任务 |
| [ctrl/device.h](ctrl/device.h) / [device.cpp](ctrl/device.cpp) | 器件边界：状态、巡检、CAN 事件路由、单位换算、下发预检 |
| [ctrl/device_motion.cpp](ctrl/device_motion.cpp) | 轴运动启动：预检 → 速度模式 / 位置模式(0xFD) / 连续速度意图 |
| [ctrl/device_axis.cpp](ctrl/device_axis.cpp) | 控制拍：待发帧（停止/零速/位置）+ 20ms 闭环推进 + 收尾报告 |
| [ctrl/device_home.cpp](ctrl/device_home.cpp) | 软接触回零与完整校准（同步阻塞，独占两轴） |
| [ctrl/device_effector.cpp](ctrl/device_effector.cpp) | 夹爪 / 物料盘槽位角 / 舵机直控（器件侧入口） |
| [ctrl/device_internal.h](ctrl/device_internal.h) | device 实现文件的内部共享面（并发模型在此说明） |
| [ctrl/safe_geometry.h](ctrl/safe_geometry.h) / [.cpp](ctrl/safe_geometry.cpp) | **底盘安全地图（ctrl 私有）**：实测扫掠包络 + 72/170mm 深度上限 |
| [getring/getring.h](getring/getring.h) / [.cpp](getring/getring.cpp) | 定位协调：对外入口、状态、结果交付、环表 |
| [getring/getring_flow.cpp](getring/getring_flow.cpp) | 定位状态机：发现 → 精对齐 → 交付 / 扫弧续接 |
| [getring/getring_plan.cpp](getring/getring_plan.cpp) | 期望半径、环表、环1 预测、验收 |
| [getring/getring_sweep.cpp](getring/getring_sweep.cpp) | 环2 扫弧几何与逐站 |
| [getring/ring_geom.h](getring/ring_geom.h) | 半径 ↔ 收回读数换算的唯一落点（含环间距锚定） |
| [getring/scan/](getring/scan/) | 扫描入口姿态 + 一次开环粗定位，不做观测/安全判定 |
| [getring/align/](getring/align/) | 精确对齐：视觉观测 → 可执行位姿的**唯一换算点** |
| [task/task.h](task/task.h) / [task.cpp](task/task.cpp) | 原子动作编排（0x20 路径，action 1..8）+ 逐槽取料参数唯一来源 |
| [task/effector.h](task/effector.h) / [effector.cpp](task/effector.cpp) | 夹爪/物料盘**任务动作**入口（不是轴位姿，故不属 ctrl） |
| [task/chain.h](task/chain.h) / [chain.cpp](task/chain.cpp) | **三环链式取放**：定位一环 → 取料 → 放料 → 下一环（13 步/环） |

## 依赖方向（树状，不得越层）

```text
arm.cpp
 ├── ctrl/            ← 唯一运动入口（内含私有 device/ 与 safe_geometry/）
 ├── getring/{scan,align}/ → 只经 ctrl.h
 └── task/{chain,effector}/ → 只经 ctrl.h / getring.h
```

- `device.h` 与 `safe_geometry.h` **只允许 `ctrl/` 目录内的实现文件包含**。
- 外部要几何安全判定时走 `ctrl_geometry_ok()` / `ctrl_sweep_geometry_ok()`，**不得**直接 include 几何层。
- 禁止反向依赖：`device → ctrl`、`safe_geometry → 上层`、`scan/align → task`、`task/chain → device`。
- **chain 不碰像素也不碰几何**：定位全部归 getring，chain 只消费 `arm_ring_pose_result_t`；
  运动只经 ctrl，夹爪/物料盘只经 effector，chain 不做安全判定。

### 权能归属（易错点）

| 权能 | 归属 | 为什么不放别处 |
|---|---|---|
| 轴位姿（三轴一次提交） | `ctrl` | 唯一运动入口 |
| 几何安全判定 | `ctrl/safe_geometry`（私有） | 纯函数、可穷举；不外露，避免多方持有判定权 |
| 器件边界（校准/维护态/离线/行程/ψ-guard） | `device` | 任何入口都绕不过的结构性落点 |
| 夹爪/物料盘**任务动作** | `task/effector` | 语义层级高于"轴位姿"，不是 ctrl 的权能 |
| 视觉观测 → 可执行位姿 | `getring/align` | 唯一换算点；重复换算会产生口径偏差 |
| 定位协调（含链式逐环交付） | `getring` | 扫描/扫弧/预测/对中的编排权 |
| 取放动作编排（含链式 13 步） | `task` / `task/chain` | 只编排与核对，不重算位姿、不做安全判定 |
| 全机急停 / 0x02 STOP | `main`（USB RX 任务置中断标志） | 不属于臂域局部安全 |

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
- 公共接口**只出现 mm 与度**；counts/脉冲/脉宽/CAN 地址只能在 `ctrl/` 实现内部出现
  （例外：`0x28` 回读字段 `pos_counts` 与 align/scan 的只读遥测字段，只作显示，不参与目标位姿计算）。

## 安全地图（实测，改前必读）

数据来源：**2026-10-18 实机逐点实测**（每个点都是"末端刚好在底盘投影区外、再往里就进底盘"的转臂角 + 收回读数）。

**深度上限两档（不可互换）**：底盘投影区内 `ARM_SAFE_DEPTH_CHASSIS_MM` = **72mm**；投影区外 `ARM_SAFE_DEPTH_OUTSIDE_MM` = **170mm**。

**扫掠包络表**（转臂角 ψ → 允许的最大收回读数；超出 ⇒ 末端在底盘投影区内）：

```text
ψ(°) : 90    115   125   130   140   150   160   170   180   190   200   210   220   230
r(mm): 40.93 36.09 42.99 60.37 82.15 99.77 116.68 121.39 126.09 120.54 114.96 102.34 74.63 49.43
```

- 相邻实测点线性插值；`ψ<90` 或 `ψ>230` 无实测包络 ⇒ 一律按"在底盘投影区内"处理。
- **包络只在臂已降到可能撞底盘的高度时适用**：`lower_mm > ARM_SAFE_ENVELOPE_MIN_DEPTH_MM`（=72mm）才判。
- 另有 **ψ-guard**：`ψ < ARM_LIFT_PSI_GUARD_DEG`（100°）时升降最深只允许到约 105mm，否则会撞底盘。
- 工作深度上的放料（144.81mm 级）**不套**这张"降到盘下"地图：chain 的落点校验只做转臂量程/伸缩行程/升降行程/ψ-guard 的算术核对。
- 连续速度模式（视觉闭环）不判"禁方向"，只做**每拍纯谓词的速率门**（越包络且仍在加深 ⇒ 限速 15mm/s）；实测正常对中本身就会短时越出包络。
- **"以前跑通过"不构成安全依据**：只有实测表、72/170 两档与 ψ-guard 是判据；换车/换场地需重测。

## 链式取放（task/chain，0x20 action=7）

- 流程：**定位一环 → 取料 → 放料 → 下一环**（按定位顺序 **环3→环2→环1**），不再等三环全定位完再动臂。
- 每环 **13 步**（`build_ring_steps`）：物料盘转槽角 → 转盘安全高度 45mm → 转取料角 → 伸取料读数 → 夹爪 50° → 降抓取高度 65.34mm → 闭爪 10° → 提 2mm（带夹爪落稳裕量）→ 伸缩到该环精确收回读数 → 转该环精确命令角 → 降到该环精确深度 → 张爪 90° → 抬离 50mm（带落稳裕量）。
- 步间不盲等：每步带 `extra_deps` 轴掩码 + 可选 `settle_ms`，只等真正相关的器件收尾；settle 档位由 `ARM_SETTLE_*` 决定。
- 环↔槽映射是**运行时量**：默认占位 1→1/2→2/3→3，运行时用 `0x3A CHAIN_MAP` / 桥 `POST /chain_map` 下发（必须 1..3 排列）；非法映射拒绝且不改变现有值。**只在段首下发**。
- 轨迹连续：放料结束停在**该环精确位姿**；下一环搜索从当前位姿继续，不回 HOME、不回扫描入口。
- 环号语义以**定位顺序**为准（第一环=环3、第二=环2、第三=环1）；视觉环号只做核对，不一致大声打印。
- 失败处理：停轴并保留现场，**不**松爪/不横摆；同时中止定位链；如实上报，不盲目自救。
- `0x02 STOP`：冻结（不再推进、不回报 0x29），冻结后可正常重启；结果上报由 task 层统一走 `0x29`。

## 改哪里先读什么

| 改哪里 | 先读 |
|---|---|
| 设计公理 / 设备归属 / 坐标归属 / 规范化裁决 | [docs/机械臂模块设计.md](../../../../../docs/机械臂模块设计.md) §一、§十一 |
| 动作模型 / 控制拍 / 阻塞语义 | 本文件"执行模型" + [arm.cpp](arm.cpp) + [ctrl/ctrl.cpp](ctrl/ctrl.cpp) |
| 模块边界 / 对外接口 | 本文件 + [arm.h](arm.h) + [arm_types.h](arm_types.h) |
| 安全地图 / 深度上限 / 包络 / ψ-guard | 设计文档 §5.3 + [src/config/manip.h](../../config/manip.h) 的 `ARM_SAFE_*`/`ARM_LIFT_PSI_GUARD_*` 段 + [ctrl/safe_geometry.h](ctrl/safe_geometry.h) |
| 运动下发 / 预检 / 到位判据 | [ctrl/ctrl.h](ctrl/ctrl.h) + [ctrl/device.h](ctrl/device.h) + [arm_settle.h](arm_settle.h) |
| 器件边界 / 校准 / 软限位 | [ctrl/device_motion.cpp](ctrl/device_motion.cpp) + [ctrl/device_axis.cpp](ctrl/device_axis.cpp) + [ctrl/device_home.cpp](ctrl/device_home.cpp) + 设计文档 §二/§9.3 |
| 定位 / 扫描 / 对中 | 设计文档 §5.5–5.7 + [getring/](getring/) |
| 链式取放 / 步表 | 设计文档 §5.9 + [task/chain.h](task/chain.h) + [task/chain.cpp](task/chain.cpp) |
| 原子动作 / 逐槽取料参数 | [task/task.h](task/task.h) + [task/task.cpp](task/task.cpp) |
| 夹爪 / 物料盘任务动作 | [task/effector.h](task/effector.h) + [task/effector.cpp](task/effector.cpp) |
| 协议 / 上报 | 设计文档 §七 + [arm_cmd.cpp](arm_cmd.cpp) + [src/main.cpp](../../main.cpp) |

## arm 专有注意事项（根文件未覆盖）

- **复位即自动回零**：`ARM_CAL_AUTO_EN` 使上电/烧录复位后自动执行完整校准，两轴停在各自零点（**顶住硬限位**，实测持续堵转）⇒ 上机第一件事是用 `0x26 ARM_MOVE_MM` 退出余量。
- **`/status.arm_pos` 是上次 `0x27` 查询的缓存**，`0x26` 执行完不会自动刷新；要坐实位置必须显式查一次。
- **转臂无位置反馈**：`servo_busy` 只是按 PWM 斜坡估算，不代表机械已到位；`ARM_ROT_SOFT_MAX_DEG=230°` 只是软件上限，物理朝向需目视确认。
- **器件心跳保护时间**由 `device_init` 一次性写入（掉电保持），不是运行时机制。
- **轴收尾零速保持分两档**：过渡步 `ARM_SERVO_HOLD_TICKS_TRANSIT`=2 拍（40ms）、接触步 `ARM_SERVO_HOLD_TICKS`=4 拍（80ms），档位由 chain 步表与视觉调用点显式传。过渡档只提前"宣布到位"，不改变停点与控制律，实测到位残差分布不变。
- **`ARM_VIS_PSI_OBSERVE_MS`=250ms 兜的是舵机小步的机械响应时间**，不是图像管线延迟：改成"伺服空闲 + 3 个新帧"(≈51ms) 实测导致粗修循环在同一批新帧上重复下发同向步长（粗修步数 8→82、整轮 40.1s→51.8s，甚至一轮不收尾）。要压这条之前必须先做舵机阶跃响应实测。
- **臂动作执行期间命令任务被占用**：其他臂命令（如 `0x27` 位置回读）排队等待，桥端该 HTTP 请求会超时（504）。周期性遥测用 `GET /status` 快照（读缓存，不受影响），不要在长动作期间发即时命令。
- **扫描/对中/链式的"到位"依赖估算与视觉确认**，现场必须目视复核，不能只看日志。
- **主机回归**：`(cd firmware/esp32-chassis && python tests/host/run.py)`（真实源码 + Arduino/FreeRTOS 桩 + 假 ZDT/舵机/臂端相机模型；含 arm 的单位/几何/闭环/步表/协议交叉用例）。**构建与主机回归不等于物理验收**。

## TODO（勿当成已验收；标签：TODO=计划内 / FIXME=已知缺陷 / XXX=需决策）

已实测（非 TODO）：链式 10+ 轮 result=0；`0x02 STOP` 中途冻结实测两轴停下且不报 0x29；LIFT 位置模式整轮 43.65s；**「动作间停顿」调优首轮 40.68s→38.75s（n=12，result 全 0）**，详见 [2026-10-22arm动作间停顿调优](../../../../../docs/实测/2026-10-22arm动作间停顿调优.md)。不等于长期重复可靠性验收。

- **TODO** **实机待标定/验证**：四路舵机脉宽↔角度映射（0x2A 逐点标定）；转臂命令角→物理朝向（无反馈，需目视）；扫描/扫弧/预测在更多摆位与光照下的成功率；链式取放在不同环→槽映射下的验证；第二趟码垛/完整跑图。
- **TODO** **原料区电动转盘取料（action 9/10）参数全部未标定**：停窗判定 `getring/raw_turn_wait` 已落地（纯逻辑 + 主机回归），但动作位姿（转盘面抓取深度/伸缩读数/转臂角/放料位姿）在 `config/manip.h` 是哨兵值、总开关 `ARM_RAW_PICK_ENABLE=0` ⇒ 启动被拒。命题只给"转盘顶面总高度 80-100mm"**区间**，必须实机实测；**这与环作业的地面接触深 144.81mm 不是一套，勿混**（分界见 [docs/原料区取料与环取放口径分界.md](../../../../../docs/原料区取料与环取放口径分界.md)）。
- **TODO** **实机回归已做一轮（2026-10-22 晚，见 [docs/实测/2026-10-22arm模块规范化主机回归.md](../../../../../docs/实测/2026-10-22arm模块规范化主机回归.md) §八）**：控制拍独立任务、阻塞动作、STOP 冻结链式、STOP 打断校准、链式 2 轮 result=0 均已实机通过。**仍未做的**：10+ 轮重复可靠性（本次链式 4 轮 result=0）、失败路径现场处置流程。
- **XXX** **安全地图是 2026-10-18 单车实测点**：换车/换场地后必须重新实测，不得沿用。
- **TODO** **三环共线残差与环2 交付角需 paired 复核**：停顿调优后共线残差均值 9.6mm→11.7mm，但同一固件 12 轮内该值单调漂移（环2 ψ 178.4°→175.3°、环3 d 57.2→54.8mm，而 3-2+2-1 总跨距不变）⇒ 疑为重复空夹取放蹭移环/伸缩零点热漂。下次先交替跑两版固件各 4 轮判定归因；若确认物理漂移，赛前必须重摆环并复测[安全地图](#安全地图实测改前必读)。
- **FIXME** **运动帧不周期重发**：目标位置与连续速度两条闭环都只在 `rpm != sv->cmd_rpm` 时发帧（见 [ctrl/device_axis.cpp](ctrl/device_axis.cpp)）；ZDT 速度模式"保持最后速度"，丢一帧或被驱动器自身保护停到 0 后再无帧把速度写回。当前由「无进展终止」在 900ms 兜底（本条动作失败、不锁轴），**周期重发未落地**。实测形态与后果见 [2026-10-22 臂测量锁死修复与多轮实机验收](../../../../../docs/实测/2026-10-22-臂测量锁死修复与验收.md)（批次 E：EXT 冲/顶到 2258 counts 后 2523ms 零进展 ⇒ LOCATE 2/3 失败）。
- **FIXME** **扫弧末站与环1 预测的伸缩外端没有余量**：[getring/getring_sweep.cpp](getring/getring_sweep.cpp) 显式 clamp 到 `0.0f`、[getring/getring_plan.cpp](getring/getring_plan.cpp) 的环1 预测（`ring_d_of_radius_mm`，严格反函数）无任何外端下限；伸缩读数 0 ＝伸长端机械限位，站点点位会把 EXT 指向顶死（同实测批次 E：目标 6.2mm、顶在 4.25mm）。修复方向与外端余量实测（10mm）见同一实测记录。

## 禁止回退的机制

1. `0x22` 原始点数/角度直控已删除：臂运动入口收敛为 `0x26`（mm），上位机不接触计数与方向符号。
2. `arm_scan_start_center()` "一趟走完"已删除：`0x38 sub=3` 明确拒绝。
3. 公共接口出现 counts/pulses 已删除：单位只在 device 内部（0x28 回读字段与只读遥测除外）。
4. 像素/方位角 → mm/度只允许在 align 换算一次；task/chain 重算即回退。
5. 包络/深度不得改回"直边 + 反算 38.891mm"旧模型；只用实测表 + 72/170 两档。
6. 禁止把定位工作塞进 chain；禁止 chain/task 直接调 device/舵机/CAN。
7. **不得恢复**：故障分类/锁存、恢复网（方向否决/探路行程/恢复限速）、`0x3D` 人工确认次数门（故障锁存的"三连确认才清"）、跨轴连坐、停止帧补发、连续速度 TTL、心跳定期回读。裁决与物理依据见设计文档 §十一。
8. **不得把控制拍搬回 `loop()`**：命令任务阻塞期间控制拍必须照常运行。
9. 不得把臂动作改回 fire-and-forget（启动即返回、由命令任务的空闲拍后台推进）：臂动作必须是阻塞函数，收尾结果在函数返回前确定。
10. **「无进展终止」不得按底盘域的"停滞判据"禁项删除**：它是**动作结果判据**——只终止本条动作并如实上报、不锁存、不设次数/时长配额、不影响后续命令受理，且只在本拍确实给了非零速度时成立；[规范](../../../../../docs/底盘固件架构与编码规范.md) §一.2 已显式豁免，物理依据见设计文档 §11.4②。
