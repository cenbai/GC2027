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
| [arm_reach.h](arm_reach.h) / [.cpp](arm_reach.cpp) | **臂可达带唯一口径**：伸缩可执行带（行程端点扣伺服速度余量）+ 转臂量程；入口可达性、位姿核对与伺服夹紧共用 |
| [arm_cmd.h](arm_cmd.h) / [arm_cmd.cpp](arm_cmd.cpp) | 臂域协议命令分发与 0x28/0x29/0x30/0x31/0x39 上报 |
| [ctrl/ctrl.h](ctrl/ctrl.h) / [ctrl.cpp](ctrl/ctrl.cpp) | **唯一运动入口** + 准入判定 + 几何安全查询 + 控制拍任务 |
| [ctrl/device.h](ctrl/device.h) / [device.cpp](ctrl/device.cpp) | 器件边界：状态、巡检、CAN 事件路由、单位换算、下发预检 |
| [ctrl/device_motion.cpp](ctrl/device_motion.cpp) | 轴运动启动：预检 → 速度模式 / 位置模式(0xFD) / 连续速度意图 |
| [ctrl/device_axis.cpp](ctrl/device_axis.cpp) | 控制拍：待发帧（停止/零速/位置）+ 20ms 闭环推进 + 收尾报告 |
| [ctrl/device_home.cpp](ctrl/device_home.cpp) | 软接触回零与完整校准（同步阻塞，独占两轴） |
| [ctrl/device_effector.cpp](ctrl/device_effector.cpp) | 夹爪 / 物料盘槽位角 / 舵机直控（器件侧入口） |
| [ctrl/device_internal.h](ctrl/device_internal.h) | device 实现文件的内部共享面（并发模型在此说明） |
| [ctrl/safe_geometry.h](ctrl/safe_geometry.h) / [.cpp](ctrl/safe_geometry.cpp) | **底盘安全地图（ctrl 私有）**：实测扫掠包络 + 72/170mm 深度上限 |
| [getring/getring.h](getring/getring.h) / [.cpp](getring/getring.cpp) | 本站三环位姿：对外入口、状态、环表、`arm_station_rings_establish` 的落点 |
| [getring/getring_flow.cpp](getring/getring_flow.cpp) | 流程状态机：环2 就地精定位（入口 = 0x16 观测构型）→ 环3（环2 实测推种子 → 扫描 → 对中）→ 环1（递推种子 → 扫描 → 对中，实测） |
| [getring/getring_plan.cpp](getring/getring_plan.cpp) | 环表、环1 递推种子（方向=环2/环3 实测连线，间距=物理 150mm）、三环共线等距自检 + 约束纠偏 |
| [getring/ring_geom.h](getring/ring_geom.h) | 半径 ↔ 收回读数换算的唯一落点（含环心距 150mm） |
| [getring/scan/](getring/scan/) | 调用方给定入口姿态 + 一次开环粗定位（`select_outer` = 内外端倾向），不做观测/安全判定 |
| [vision_servo/](vision_servo/) | 公共观测会话与位姿估计：已选目标的新帧观测 → 可测残余；统一在线增益、运动后观察与残余→目标位姿换算 |
| [getring/align/](getring/align/) | 三环定位适配：预置、下降排他、选环与环位姿交付（交付只认最终视觉确认）；二维闭环经 vision_servo |
| [getRaws/getRaws.h](getRaws/getRaws.h) / [.cpp](getRaws/getRaws.cpp) | 原料适配：选料、连续关联、转盘停稳与目标位姿交付；观测修正和位姿估计经 vision_servo |
| [task/task.h](task/task.h) / [task.cpp](task/task.cpp) | 原子动作编排（0x20 路径，action 1..12）+ 逐槽取料参数唯一来源 |
| [task/effector.h](task/effector.h) / [effector.cpp](task/effector.cpp) | 夹爪/物料盘**任务动作**入口（不是轴位姿，故不属 ctrl） |
| [task/chain.h](task/chain.h) / [chain.cpp](task/chain.cpp) | **三环批量作业**：读本站环表（到站事务建立）按任务环序执行车载槽→环或环→车载槽（13步/环），支持码垛层 |

## 依赖方向（树状，不得越层）

```text
arm.cpp
 ├── ctrl/            ← 唯一运动入口（内含私有 device/ 与 safe_geometry/）
 ├── vision_servo/ → 经 link/arm_cam.h 消费已选目标，经 ctrl 做公共二维闭环
 ├── getring/{scan,align}/ → 三环领域适配；二维闭环经 vision_servo
 ├── getRaws/ → 原料领域适配；二维闭环经 vision_servo
 └── task/{chain,effector}/ → 只经 ctrl.h / getring.h / getRaws.h
```

- `device.h` 与 `safe_geometry.h` **只允许 `ctrl/` 目录内的实现文件包含**。
- 外部要几何安全判定时走 `ctrl_geometry_ok()` / `ctrl_sweep_geometry_ok()`，**不得**直接 include 几何层。
- 禁止反向依赖：`device → ctrl`、`safe_geometry → 上层`、`scan/align → task`、`task/chain → device`。
- **chain 不碰像素也不碰几何、也不发起定位**：三环位姿全部归 getring（到站事务建立的本站环表），
  chain 只按环号读 `getring_ring_t`；运动只经 ctrl，夹爪/物料盘只经 effector，chain 不做安全判定。

### 权能归属（易错点）

| 权能 | 归属 | 为什么不放别处 |
|---|---|---|
| 轴位姿（三轴一次提交） | `ctrl` | 唯一运动入口 |
| 几何安全判定 | `ctrl/safe_geometry`（私有） | 纯函数、可穷举；不外露，避免多方持有判定权 |
| 器件边界（校准/维护态/离线/行程/ψ-guard） | `device` | 任何入口都绕不过的结构性落点 |
| 夹爪/物料盘**任务动作** | `task/effector` | 语义层级高于"轴位姿"，不是 ctrl 的权能 |
| 已选目标的观测修正与目标位姿估计 | `vision_servo` | 唯一拥有粗/精修、在线增益、运动后观察、终态稳定与残余→位姿换算；不认识环号或物料语义 |
| 环视觉观测 → 可执行位姿 | `getring/align` | 选环、下降排他、环几何与最终视觉确认；二维修正委托公共会话 |
| 原料物料框 → 停稳目标 / 任意停位目标位姿 | `getRaws` | 选料、锁料关联与转盘停稳；不查固定工位、不碰环几何，观测修正与位姿估计委托公共会话 |
| 本站三环位姿（环2 → 环3 → 环1） | `getring` | 扫描/对中与三环实测的编排权（环1 也实测，测不到退回递推；**入口不是它的权能**：入口 = 0x16 观测构型，由 `Chassis_Correct_RingsEntry` 保证）；环表是 `0x20 action=7/11` 与航向量测的统一来源 |
| 取放动作编排（含链式 13 步） | `task` / `task/chain` | 只编排与核对，不重算位姿、不发起定位、不做安全判定 |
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
- 工作深度上的放料（150.00mm 级）**不套**这张"降到盘下"地图：chain 的落点校验只做转臂量程/伸缩行程/升降行程/ψ-guard 的算术核对。
- 连续速度模式（视觉闭环）不判"禁方向"，只做**每拍纯谓词的速率门**（越包络且仍在加深 ⇒ 限速 15mm/s）；实测正常对中本身就会短时越出包络。
- **"以前跑通过"不构成安全依据**：只有实测表、72/170 两档与 ψ-guard 是判据；换车/换场地需重测。

## 原料区电动转盘定位与取料（getRaws，0x20 action=9/10/12）

- 原料与三环的位姿获取本质相同：由有效观测、当前命令位姿和局部增益估计目标位姿，**不把机械实际对齐或像素归零当作定位目标**。领域差异只在选目标、转盘停稳、观测尺度和结果验收。
- 命题给定量：物料中心在 **φ200** 圆上，盘面总高 **80–100mm**（`ARM_RAW_TABLE_HEIGHT_MIN_MM/MAX_MM`），转盘间歇旋转、停位带误差 ⇒ **够不着是常态，不是故障**；不复用三环的下降排他、环宽度模型或半径验收。
- 三种量禁止混用：① **示教位 ×3** = (ψ, d) **(180°,125mm) / (200°,5mm) / (160°,5mm)**（[task.cpp](task/task.cpp) `k_raw_slot_psi_deg`／`k_raw_slot_retract_mm`）——只回答"去哪儿等"，**不参与抓取位姿**，示教读数先夹进可达带；② **等待观测深度** `ARM_RAW_OBSERVE_LOWER_MM`=**20.00mm**；③ **抓取深度** `ARM_RAW_GRAB_LOWER_MM`=**65.00mm**，**标定量**（前提 = 当前盘面高 + 臂座安装高度），换场地/换盘高按 [config/manip.h](../../config/manip.h) 注释重标。
- 主流程（每件）：示教位上 **peek 只看不动**读颜色 → 颜色≠目标 ⇒ **原地继续看**（不挪位、不定位）→ 颜色==目标 ⇒ **一次轻量定位** → 三轴同步降 65.00mm 抓 → 提到持料高度 → 物料盘槽位放料 → 回入口或收臂。步数：`action=10` **6 步**、`action=9` **16 步**、末件（动作内收臂）**18 步**（`build_raw_steps`）。
- `action=9 PICK_RAW`：`param` 高4位=任务码颜色 1..6、低4位=车载槽 1..3、bit7=末尾收臂；颜色由 `decode_raw_param` **真写**进 `s_raw_color`，只抓该色，未出现继续等，**不得拿最近物料代替**。
- `action=10 LOCATE_RAW`：纯定位调试，`param` 高4位=颜色 0..6（0=不限色）、低4位=示教位槽号 1..3（0 视为 1）；只到示教位 + 观测深度、开爪、交付位姿并执行转臂/伸缩接近，步表不含降到 65.00mm、闭爪、提料、放料。
- `action=12 PICK_RAW_BATCH`：**一条指令抓完整批**。批次规格 = 0x3F palette：件数 = `arm_raws_palette_count()`（palette 条数），第 i 件 → 车载槽 i+1，末件动作内收臂；件间不回上位机（上一件收尾直接重建下一件步表）。
- palette 链（0x3F）：固件留副本并转发相机 `EXPECTED_PALETTE`（LAB 三色配对回填 `target_slot`）；`arm_raws_set_palette()` 要求颜色 1..6 互异且**条数 ==** `ARM_RAW_PALETTE_MAX`(=3，相机配对容量），否则拒绝；回执由 `arm_cam_expected_palette_acked()` 校验、`arm_raws_palette_ensure()` 缺失即重发并打印（1s 限流），**不静默退化成单帧判色**。
- 选料与停稳：`getRaws` 按颜色 ID 过滤 + 像素邻域连续关联；**可用观测 = `VALID|IS_BALL` 且 `target_slot` 1..6**（`raws_item_is_material`），`target_slot=0` 的候选**不算料**。停稳放行 = 窗口锚点起 `ARM_RAW_STABLE_MS`(**150ms**) 内累计位移 ≤ `ARM_RAW_STABLE_PX`(**6px**) 且 ≥ `ARM_RAW_STABLE_MIN_SAMPLES`(**4**) 个独立样本；它只决定"能否拿来测"。相机按需上行（A5）：收尾回 STANDBY（`arm_raws_cam_idle`），peek 自己拉 PERIODIC。
- **定位形态 = 一次耦合移动 + 一次抓取位姿**：粗修每步用 `ctrl_pose_start_pos` 同拍提交转臂角与伸缩读数，步长按 kψ/kd 走满残余（上限 `ARM_RAW_COARSE_MAX_PX`=160px、阻尼 `ARM_RAW_COARSE_DAMP`=0.9）；残余进 `ARM_RAW_QUICK_U_PX/V_PX`(30/50px) 带、且两轴增益已实测或残余小到模型误差可忽略即按"当前位姿+残余"交付（`deliver_after_iters=1`、`res_limited_exit`、绝对粗修、耦合步），命中快速交付不进 FINE 的 6 帧窗；观测修正与 `arm_vs_estimate_pose` 经 [vision_servo](vision_servo/)。增益初值 `ARM_RAW_K_PSI`=7.0 px/°、`ARM_RAW_K_D_PX_PER_MM`=2.4 px/mm，割线只按 0.6~1.6× 物理带采信；前馈 `ARM_RAW_LEAD_MS`(350ms)／`ARM_RAW_LEAD_MAX_PX`(12px)。抓取接近与车载放料归 task/effector。
- **入口 = 示教位1**：`action=9`/`action=12` 一律从示教位1 进入（`s_raw_slot`=1；示教值 ψ180°/d125mm，伸缩读数先夹进可达带）；示教位2/3 只由 `action=10` 的 param 低4位选（逐槽标定入口位姿）。
- **S0（0x02 STOP）**：停止标志**唯一来源 = `ctrl_request_stop / ctrl_stop_requested / ctrl_clear_stop_request`**（[ctrl.h](ctrl/ctrl.h)；[arm.h](arm.h) 门面只转发）。看色循环与回入口等待都要查（`arm_stop_requested()` == `ctrl_stop_requested()`）；收到即冻结：不推进、不上报 0x29。
- **S1（回入口）**：任何一次定位会话结束（成功/失败/颜色变化/STOP 恢复）后，只要命令位姿已偏离该示教位入口（`ARM_RAW_ENTRY_TOL_PSI_DEG`=2.0°、`ARM_RAW_ENTRY_TOL_D_MM`=5.0mm），**必须先 go_entry 回入口再进 peek**。
- **没有失败出口**：定位未交付 / 定位期间颜色变了 / 估计位姿不可执行（`arm_raws_reach_ok_pose`）⇒ 回看色重来，不看累计时长或次数；只有 0x02 STOP（冻结、不上报 0x29）与真实硬件故障（臂离线、`ctrl_axis_failed`）收尾。0x29 结果码只有 0/1/2/3/4，原料域没有"取不到"码（[task.h](task/task.h)）。

## 三环批量作业（task/chain，0x20 action=7/11）

- **三环精修的机械分辨率终止**：上一条转臂修正 ≤ `ARM_VIS_PSI_RES_DEG`(0.5°) 且本次观测无改善（<0.4px）、残余 |u| ≤ 20px ⇒ 判「转臂到机械极限」，按当前残余交付（`centered()` 同步放过 u 轴，否则 SETTLE 会踢回 FINE 形成死循环）。对三环与原料两条通路都生效（原料侧由 getRaws 置 `res_limited_exit`）。依据：0.34° 的重复修正在 7 次到站里连续 3~4 次 u 不变、每次空转 ~650ms。见 [实测](../../../../../docs/实测/2026-11-01-三环位姿段机械分辨率终止.md)。
- **位姿来源 = 本站环表**：由三环唯一入口（`Chassis_Correct_RingsEntry`：摆观测构型 → 0x16 → 环2 就地精定位 → 环3 精定位 → 环1 实测（递推种子 → scan → align）→ 三环共线等距自检/约束纠偏）一次建立，按物理环号写 getring 环表。chain 启动时按环号 1..3 读表，**缺任一环即如实拒绝启动**（ACK=0）；本模块不发起定位、不复测。
- **三环认对环不变量**：任一环的实测点与已实测环的间距 < `ARM_RING_PITCH_MM/2`(75mm) ⇒ 判锁到相邻/同一个环（实测出现过环1 锁到环2）；环1 退回递推，环2/环3 丢弃观测重新发现。
- **三环共线等距自检 + 约束纠偏**：三环齐全后按“一条直线 + 相邻 150mm”最小二乘纠偏（只对实测点定基准，写回环表）；自检门 = 实测相邻间距落在 150±`STATION_HEADING_PITCH_TOL_MM`(30mm，与航向两点定线“认对环”同一常量)；不过就不纠偏、保留实测值。实测间距的抖动是测量误差，不是形状证据。
- `action=7 CHAIN_PICK`：param 低2位=码垛层0..3、**bit7=末件动作内收臂**（其余位非法 ⇒ ACK=0）；收臂只在"本批之后要离开本站"时才需要——放料批次后面紧跟同站回取时桥给 0，省掉"回 HOME 再立刻伸回环上"的 4 条指令往返（实测 -1.07s/站）；车载槽→环，`build_ring_steps` **11步**：物料盘转槽角 → 安全高度45mm → 取料角 → 取料读数 → 夹爪50° → 抓取高62.00mm → 闭爪10° → **三轴协调步（提2mm + 该环读数 + 该环角同拍）** → 该环落点 → 张爪50° → 抬离。三轴协调步只许用在两端深度都 ≤72mm 的段（包络只在 >72mm 判）。第二层起落点按命题物料标称总高60mm上移（命题图5：上段Ø30×8 + 锥体44 + 下段Ø50×8）。
- `action=11 CHAIN_PICKBACK`：param 未用（一律末件收臂：回取批次总是本站最后一个臂动作）；环→车载槽，`build_pickback_steps` **13步**：安全抬升→环位→夹爪接近→降到环位→闭爪→安全抬升→物料盘槽角→槽取放角→槽半径→槽取放深→张爪→落稳→收拢。
- 步间不盲等：每步带 `extra_deps` 轴掩码 + 可选 `settle_ms`，只等真正相关的器件收尾；settle 档位由 `ARM_SETTLE_*` 决定。
- 环↔槽映射与任务环序是**运行时量**：全流程用 `0x3A CHAIN_MAP` 6B 原子包 `[环1槽][环2槽][环3槽][环1序][环2序][环3序]`；3B 仅旧调试。非法映射/环序拒绝且不改变现有值。
- 三件消费**同一套环位姿**（本次停靠内车身不动，环位姿不复测）；每件仍从车载槽到指定环往返，放料结束停在环位，下一件读环表的下一环位姿。
- 环号语义：环表按**物理环号**存（环1/环2/环3 全实测；环1 测不到时退回递推值并标 `verified=false`），任务消费顺序以桥下发环序为准；视觉环号只核对，不一致大声打印。
- 失败处理：**只停轴**并保留现场，**不**松爪/不横摆；如实上报，不盲目自救。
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
| 定位 / 扫描 / 对中 / 二维伺服 | 设计文档 §5.5–5.7 + [getring/](getring/) + [vision_servo/](vision_servo/) |
| 三环批量取放 / 步表 | 设计文档 §5.9 + [task/chain.h](task/chain.h) + [task/chain.cpp](task/chain.cpp) |
| 原子动作 / 逐槽取料参数 | [task/task.h](task/task.h) + [task/task.cpp](task/task.cpp) |
| 夹爪 / 物料盘任务动作 | [task/effector.h](task/effector.h) + [task/effector.cpp](task/effector.cpp) |
| 协议 / 上报 | 设计文档 §七 + [arm_cmd.cpp](arm_cmd.cpp) + [src/main.cpp](../../main.cpp) |

## arm 专有注意事项（根文件未覆盖）

- **复位即自动回零**：`ARM_CAL_AUTO_EN` 使上电/烧录复位后自动执行完整校准，两轴停在各自零点（**顶住硬限位**，实测持续堵转）⇒ 上机第一件事是用 `0x26 ARM_MOVE_MM` 退出余量。
- **`/status.arm_pos` 是上次 `0x27` 查询的缓存**，`0x26` 执行完不会自动刷新；要坐实位置必须显式查一次。
- **转臂无位置反馈**：`servo_busy` 只是按 PWM 斜坡估算，不代表机械已到位；`ARM_ROT_SOFT_MAX_DEG=230°` 只是软件上限，物理朝向需目视确认。
- **转臂装配补偿 = `ARM_ROT_TRIM_DEG`（唯一改点）**：频繁拆装后的固定偏差只加在 `servo.cpp` 的 `deg_to_duty()`（命令角 → 舵机角），示教位/步表/视觉交付/安全包络/ψ-guard 都按真实角建模、**不要跟着改**。当前值 6.0°（2026-11-03 换臂后目视欠转判定）；重新装配后必须用车外基准（转台/量角器/贴墙）重测——视觉与里程计与舵机同源，证不了它。
- **器件心跳保护时间**由 `device_init` 一次性写入（掉电保持），不是运行时机制。
- **轴收尾零速保持分两档**：过渡步 `ARM_SERVO_HOLD_TICKS_TRANSIT`=2 拍（40ms）、接触步 `ARM_SERVO_HOLD_TICKS`=4 拍（80ms），档位由 chain 步表与视觉调用点显式传。过渡档只提前"宣布到位"，不改变停点与控制律，实测到位残差分布不变。
- **`ARM_VIS_PSI_OBSERVE_MS`=250ms 兜的是舵机小步的机械响应时间**，不是图像管线延迟：改成"伺服空闲 + 3 个新帧"(≈51ms) 实测导致粗修循环在同一批新帧上重复下发同向步长（粗修步数 8→82、整轮 40.1s→51.8s，甚至一轮不收尾）。要压这条之前必须先做舵机阶跃响应实测。
- **臂动作执行期间命令任务被占用**：其他臂命令（如 `0x27` 位置回读）排队等待，桥端该 HTTP 请求会超时（504）。周期性遥测用 `GET /status` 快照（读缓存，不受影响），不要在长动作期间发即时命令。
- **扫描/对中/链式的"到位"依赖估算与视觉确认**，现场必须目视复核，不能只看日志。
- **主机回归**：`(cd firmware/esp32-chassis && python tests/host/run.py)`（真实源码 + Arduino/FreeRTOS 桩 + 假 ZDT/舵机/臂端相机模型；含 arm 的单位/几何/闭环/步表/协议交叉用例）。**构建与主机回归不等于物理验收**。

## TODO（勿当成已验收；标签：TODO=计划内 / FIXME=已知缺陷 / XXX=需决策）

已实测（非 TODO）：链式 10+ 轮 result=0；`0x02 STOP` 中途冻结实测两轴停下且不报 0x29；LIFT 位置模式整轮 43.65s；**「动作间停顿」调优首轮 40.68s→38.75s（n=12，result 全 0）**，详见 [2026-10-22arm动作间停顿调优](../../../../../docs/实测/2026-10-22arm动作间停顿调优.md)。不等于长期重复可靠性验收。

- **TODO** **实机待标定/验证**：四路舵机脉宽↔角度映射（0x2A 逐点标定）；转臂命令角→物理朝向（无反馈，需目视）；环2 就地精定位 / 环3 入口（环2 实测 + 环心距 + 环线参考角种子）在更多摆位与光照下的成功率；全流程六件、颜色识别、反向回取、同色码垛与完整跑图尚未实机验收（当前只有主机仿真）。
- **TODO** **原料区电动转盘取料（getRaws / action=9/12）**：2026-10-30 实机首轮三件中，前两件实物确认入槽、第三件在转盘转至近端后成功；远端停位超出伸缩行程时定位按 `UNREACHABLE` 收尾（可达性语义，不是故障），回看色继续等转盘送料。`action=10` 纯定位已两轮实机通过且到位残差 1.951/1.475px，见[原料纯定位实机验收](../../../../../docs/实测/2026-10-30-原料纯定位实机验收.md)。全流程的 0x3F palette + `action=12` 整批、`action=11` 回取只在主机仿真验证；仍需多停位与真实抓取统计，不做无边界重试。
- **TODO** **实机回归已做一轮（2026-10-22 晚，见 [docs/实测/2026-10-22arm模块规范化主机回归.md](../../../../../docs/实测/2026-10-22arm模块规范化主机回归.md) §八）**：控制拍独立任务、阻塞动作、STOP 冻结链式、STOP 打断校准、链式 2 轮 result=0 均已实机通过。**仍未做的**：10+ 轮重复可靠性（本次链式 4 轮 result=0）、失败路径现场处置流程。
- **XXX** **安全地图是 2026-10-18 单车实测点**：换车/换场地后必须重新实测，不得沿用。
- **TODO** **三环共线残差与环2 交付角需 paired 复核**：停顿调优后共线残差均值 9.6mm→11.7mm，但同一固件 12 轮内该值单调漂移（环2 ψ 178.4°→175.3°、环3 d 57.2→54.8mm，而 3-2+2-1 总跨距不变）⇒ 疑为重复空夹取放蹭移环/伸缩零点热漂。下次先交替跑两版固件各 4 轮判定归因；若确认物理漂移，赛前必须重摆环并复测[安全地图](#安全地图实测改前必读)。
- **运动帧周期重发（三条通路都有，`ARM_SERVO_RESEND_MS`=100ms）**：速度模式与连续速度模式按当前目标速度幂等重发（rpm 未变也发）；位置模式**只在"该动却没动"时补**——连续 100ms 位置无进展且残差仍在死区外，按最新回读重算剩余脉冲补发（0xFD 是相对脉冲，照抄原值会多走，必须重算）。历史形态与后果见 [2026-10-22 臂测量锁死修复与多轮实机验收](../../../../../docs/实测/2026-10-22-臂测量锁死修复与验收.md)（批次 E：EXT 冲/顶到 2258 counts 后 2523ms 零进展 ⇒ LOCATE 2/3 失败）。
- **环1 递推/纠偏的伸缩读数已夹外端余量**：`GR_EXT_OUT_MARGIN_MM`（唯一来源 [ring_geom.h](getring/ring_geom.h)）同时用于环3 入口、环1 递推与三环纠偏，伸缩读数不再被指向 0（原 FIXME 已消除）。复现判据与台架数据见 [2026-11-04-三环全测与几何约束台架](../../../../../docs/实测/2026-11-04-三环全测与几何约束台架.md)。

## 禁止回退的机制

1. `0x22` 原始点数/角度直控已删除：臂运动入口收敛为 `0x26`（mm），上位机不接触计数与方向符号。
2. `arm_scan_start_center()` "一趟走完"已删除：`0x38 sub=3` 明确拒绝。
3. 公共接口出现 counts/pulses 已删除：单位只在 device 内部（0x28 回读字段与只读遥测除外）。
4. 已选目标的二维视觉修正只允许在 vision_servo 下发；环/原料残余→目标位姿统一经 `arm_vs_estimate_pose`，环几何验收留在 align，原料选料/停稳留在 getRaws；task/chain 不得重算或查固定工位。
5. 包络/深度不得改回"直边 + 反算 38.891mm"旧模型；只用实测表 + 72/170 两档。
6. 禁止把定位工作塞进 chain；禁止 chain/task 直接调 device/舵机/CAN。
7. **不得恢复**：故障分类/锁存、恢复网（方向否决/探路行程/恢复限速）、`0x3D` 人工确认次数门（故障锁存的"三连确认才清"）、跨轴连坐、停止帧补发、连续速度 TTL、心跳定期回读。裁决与物理依据见设计文档 §十一。
8. **不得把控制拍搬回 `loop()`**：命令任务阻塞期间控制拍必须照常运行。
9. 不得把臂动作改回 fire-and-forget（启动即返回、由命令任务的空闲拍后台推进）：臂动作必须是阻塞函数，收尾结果在函数返回前确定。
10. **「无进展终止」不得按底盘域的"停滞判据"禁项删除**：它是**动作结果判据**——只终止本条动作并如实上报、不锁存、不设次数/时长配额、不影响后续命令受理，且只在本拍确实给了非零速度时成立；[规范](../../../../../docs/底盘固件架构与编码规范.md) §一.2 已显式豁免，物理依据见设计文档 §11.4②。
11. **chain 不得重新发起定位**：不得恢复环2 扫弧，也不得用"再定位一遍"当失败回退（环1 实测属 `getring` 入口内的增强项：递推种子 + scan + align，失败退回递推并标 `verified=false`，不是 chain 的权能）；位姿只来自三环唯一入口建立的本站环表（`getring_station_start` 只由 `arm_station_rings_establish` 调用，它又只由 `Chassis_Correct_RingsEntry`（0x1B 到站段 / 0x20 action=8）调用），缺环即拒绝启动、如实上报。
12. **三环不得再有独立入口**：不得恢复"调用方传入口位姿"、"上电内累计平均"、"默认示教扫描入口"，也不得让 `0x20 action=8` 绕过 0x16 位置纠正直接定位 —— 入口位姿与三环的实际测量构型必须由构造相同。
