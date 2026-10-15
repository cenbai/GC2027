# AGENTS.md — arm 机械臂模块

> 本模块说明书，只写 **arm 专有**内容：模块边界、机构语义、安全地图、改哪里先读什么。
> 项目级约束（执行纪律、构建/烧录、协议帧、文档约定、实机风险）一律见[仓库根 AGENTS.md](../../../../../AGENTS.md)，本文件不重复。
> 写法依据 https://agents.md；细节设计在 `docs/`，本模块当前状态**以源码为准**。

## 这个模块是什么

机械臂（SCARA 类：升降 + 伸缩 + 转臂 + 夹爪 + 车载物料盘）的**唯一执行子系统**。
对外只经 [arm.h](arm.h) 一个门面；`main.cpp` / `exec/` / `app/` 不得触碰内部头。

> `arm.h` 自身 include 了 `ctrl.h` / `align.h` / `scan.h`，是为了**复用只读遥测类型**
> （`ctrl_state_t` / `align_status_t` / `arm_scan_status_t`），刻意不复制字段以免产生第二套口径。
> 模块外对这些类型**只读**，不得据此参与控制计算。

## 仓库地图

| 路径 | 是什么 |
|---|---|
| [arm.h](arm.h) / [arm.cpp](arm.cpp) | 唯一对外门面：生命周期、tick 调度、CAN 事件路由、状态汇总、急停分发 |
| [arm_types.h](arm_types.h) | 公共数据面（唯一定义处）：`arm_pose_t` / `arm_state_t` / 校准结果 / 扫描提示 / 定位结果 / `arm_safe_error_t` |
| [ctrl/ctrl.h](ctrl/ctrl.h) / [ctrl.cpp](ctrl.cpp) | **唯一运动入口**：位姿提交、状态跟踪、几何安全查询、末端机构入口 |
| [ctrl/device.h](ctrl/device.h) / [device.cpp](ctrl/device.cpp) | 器件适配层：mm/度 ↔ counts/rpm/PWM，含下发预检 `device_check_*` |
| [ctrl/device_axis.cpp](ctrl/device_axis.cpp) / [device_home.cpp](ctrl/device_home.cpp) / [device_internal.h](ctrl/device_internal.h) | 轴级速度闭环/停止补发/软限位、软接触回零与完整校准 |
| [ctrl/safe_geometry.h](ctrl/safe_geometry.h) / [safe_geometry.cpp](ctrl/safe_geometry.cpp) | **底盘安全地图（ctrl 私有）**：转臂角↔安全伸缩包络、下降深度分档 |
| [getring/getring.h](getring/getring.h) / [getring.cpp](getring/getring.cpp) | 定位协调：scan 一次 → 逐候选 align → 交付可执行位姿 |
| [getring/scan/](getring/scan/) | 扫描：单向步进转臂 + 逐帧跟踪 + 三环几何判据，**只发现、只给粗略方位** |
| [getring/align/](getring/align/) | 精确对齐：视觉观测 → 可执行位姿的**唯一换算点** |
| [task/task.h](task/task.h) / [task.cpp](task/task.cpp) | 抓取/放置/码垛动作序列编排（`0x20` 协议路径） |
| [task/effector.h](task/effector.h) / [effector.cpp](task/effector.cpp) | 末端与车载物料盘的任务动作入口（夹爪开合、槽位选择） |

## 依赖方向（树状，不得越层）

```text
arm.cpp
 ├── ctrl/            ← 唯一运动入口
 │    ├── safe_geometry/   （纯几何，ctrl 私有）
 │    └── device/          （器件边界，ctrl 私有）
 ├── getring/{scan,align}/ → 只经 ctrl.h
 └── task/effector/        → 只经 ctrl.h
```

- `device.h` 与 `safe_geometry.h` **只允许 `ctrl/` 目录内的实现文件包含**。
- 外部要几何安全判定时走 `ctrl_geometry_ok()` / `ctrl_sweep_geometry_ok()`，**不得**直接 include 几何层。
- 禁止反向依赖：`device → ctrl`、`safe_geometry → 上层`、`scan/align → task`。

> **为什么这是红线**：曾把几何头暴露给 `scan.cpp` 直调、让 `effector.cpp` 直连 `device.h`、
> 把错误码定义塞进 `device.h`。后果是**扫描器也拥有了安全判定权**，依赖图从树变成网，
> 层次归属不可判定。树状依赖是硬约束，不是风格偏好。

### 权能归属（易错点）

| 权能 | 归属 | 为什么不放别处 |
|---|---|---|
| 轴位姿（三轴一次提交） | `ctrl` | 唯一运动入口 |
| 几何安全判定 | `ctrl/safe_geometry`（私有） | 纯函数、可穷举；但不外露，避免多方持有判定权 |
| 器件安全（校准/维护/离线/行程） | `device` | 器件边界是任何入口都绕不过的结构性落点 |
| 夹爪/物料盘**任务动作** | `task/effector` | 语义层级高于"轴位姿"，不是 ctrl 的权能 |
| 视觉观测 → 可执行位姿 | `getring/align` | 唯一换算点；重复换算会产生口径偏差 |
| 全机互锁 / 急停 | `exec/` | 不属于臂域局部安全 |

## ⚠⚠ 机构坐标语义（改代码前必读，已因缺此声明被误读两次）

| 轴 | 零点 | 数值增大 | 机构效果 |
|---|---|---|---|
| **升降** `lower_mm` | **上端定位块**（收拢极限） | 计数增大 | **下降**（离开零点） |
| **伸缩** `retract_mm` | **伸长端机械限位** | 计数增大 | **缩回**（离开零点） |
| **转臂** `rotate_cmd_deg` | — | — | **命令角**，无位置反馈，不是实测机械角 |

- `lower_mm` = 从顶端零位往下的**下降深度**：**数值越大＝越低/越深**。
- `retract_mm` = 从伸长端限位往里的**收回读数**：**数值越大＝伸得越短＝末端越靠近转轴**。
- **禁止**用"上/下""高/低"描述这两个数值差。历史事故：注释写"105mm 在其上有约 49mm 余量"，
  被读成"空间高 49mm"；正确含义是"允许**多下降** 49mm"。
- 顶在零点＝持续堵转（升降实测 1692~1860mA、伸缩 1141mA）⇒ 任何位姿都要留正余量。
- 公共接口**只出现 mm 与度**；counts/脉冲/脉宽/CAN 地址只能在 `device` 实现内部出现
  （历史事故：编码器计数 65536/圈 与命令脉冲 3200/圈差 20.48 倍被混用）。

## 安全地图（实测，改前必读）

深度上限**两档各管一段，不可互换**（用户 2026-10-15 现场定案）：

| 上限 | 常量 | 适用 |
|---|---|---|
| 底盘限制 | `ARM_SAFE_DEPTH_CHASSIS_MM` = 105mm | 臂在**底盘投影区内**（θ<90 无条件；其余角段 `r>Rm` 时） |
| 扫描窗口 | `ARM_SAFE_DEPTH_SCAN_WINDOW_MM` = 144.81mm | `[140,230]` 且 `r<=Rm`（末端在底盘外） |

半径包络（**上限**判据，不是下限）：

```text
Rm(ψ) = 38.891 / cos(ψ − 185°)
ψ=140°/230° ⇒ 55.0mm（实测临界）    ψ=185° ⇒ 38.891mm（最紧）
```

- `r > Rm(ψ)` ⇒ 末端进入底盘投影区 ⇒ **必须先让升降抬到护栏之上**才允许深下降。
- `144.81 > 105` 表示扫描窗口内允许下降得**更深**，不是"位置更高"。
- `[140,230]` 之外该直线模型不成立 ⇒ 一律按"升降必须先高于底盘"处理。
- **"以前跑通过"不构成安全依据**：历史 `r=21.91`（扫描）与 `r=71.65`（取放）都动过，
  但只有实测包络与深度上限才是判据。生产扫描半径已改为 `ARM_SCAN_RADIUS_COUNTS = 11641`（21.91mm）。

## 改哪里先读什么

| 改哪里 | 先读 |
|---|---|
| 模块边界 / 对外接口 | 本文件 + [arm.h](arm.h) + [arm_types.h](arm_types.h) |
| 安全地图 / 深度上限 / 包络 | `src/config/manip.h` 的 `ARM_SAFE_*` 段 + [ctrl/safe_geometry.h](ctrl/safe_geometry.h) |
| 运动下发 / 预检 | [ctrl/ctrl.h](ctrl/ctrl.h) + [ctrl/device.h](ctrl/device.h) |
| 器件边界 / 校准 / 软限位 | [ctrl/device_axis.cpp](ctrl/device_axis.cpp) + [ctrl/device_home.cpp](ctrl/device_home.cpp) + `docs/机械臂模块设计.md` §9.5 零点口径表 |
| 扫描 / 对中控制律 | `docs/机械臂视觉伺服对中设计.md` + `docs/机械臂模块设计.md` |
| 取放序列 / 步表 | `docs/操纵子系统设计.md` §6 + [task/task.cpp](task/task.cpp) |
| 设备所有权 / 分工边界（前置约束） | `docs/机械臂设计公理.md`（A0~A5，冲突以其为准） |

## arm 专有注意事项（根文件未覆盖）

- **复位即自动回零**：`ARM_CAL_AUTO_EN` 使上电/烧录复位后自动执行完整校准，
  两轴停在各自零点（**顶住硬限位**，实测持续堵转）⇒ 上机第一件事是用 `0x26 ARM_MOVE_MM` 退出余量。
- **`/status.arm_pos` 是上次 `0x27` 查询的缓存**，`0x26` 执行完不会自动刷新；要坐实位置必须显式查一次。
- **转臂无位置反馈**：`servo_busy` 只是按 PWM 斜坡估算，不代表机械已到位；
  命令角到脉宽的映射按 270° 量程推算，`ARM_ROT_SOFT_MAX_DEG=230°` 只是软件上限，物理朝向需目视确认。
- **扫描/对中的"到位"依赖估算**，现场必须目视确认，不能只看日志。
- 主机回归 `tests/host/` **直接编真实源码**做故障注入（当前 10/10 通过）：
  测试编译单元按需 include `src/` 实现文件，**改动依赖后测试侧要同步**
  （例：`device.cpp` 依赖 `safe_geometry.cpp`，`arm_can_fault.cpp` 因此需编入后者）。

## 尚未完成（勿当成已验收）

- **实机验证待做**：扫描构型（140–230° 扫掠空间）、STOP 的**机械静止**（非仅 ACK）、
  抓取落点重复性均需现场逐项验收；当前只有离线回归与单次历史取放记录。
- **三槽批任务（`0x33`）固件侧未实现**：桥端能打包/解析 `0x32` 进度，但 ESP32 **无 `case 0x33`**、
  也未调用 `app_send_batch_progress()`。且"车载 3 个物料位是否即车载物料盘三槽"本身仍待用户决策
  （`docs/机械臂模块设计.md` §十二·3）。不要声称三槽批生产可用。
