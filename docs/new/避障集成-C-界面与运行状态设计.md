# 避障集成 C：真实运行状态判定与 web 面板改造设计

> 定位：本文是**规划案**（`docs/new/`），只做设计，不含实现改动。给实现者的目标是：
> 照着本文能把 `firmware/maixcam-chassis/web/index.html` 的「路径规划 / 联合跑」面板改成
> **只保留「模拟运行」+「真实运行」两个按钮、障碍与发车区全部取自真实 `/status`**。
> 分层归属与数据通路见 A 篇；封点/膨胀/重规划算法见 B 篇；本文只负责
> **「真实状态怎么判」+「面板长什么样、怎么交互」+「判不出时怎么显示与降级」**。

标签约定：**【现状事实】**（已读源码/文档确认）｜**【本设计】**（本文给出的方案）｜
**【待用户决策】**（需要用户拍板）｜**【待实测】**（需要实机取数才能定）。

---

## 0. 结论速览（一页）

1. **发车区不靠用户选、也不靠「地图上小车画在哪」判**，只从 `GET /status` 的
   `x/y/heading_deg/calibrated/boot` 判：先过「复位闸门（假绿防护）」，再按
   「车心距区中心 ≤300mm 且落在该区所在半区」判 1/2 区，并给出偏差量。
   **判不出、或置信度不足时，面板显示「发车区 未确认」且禁用「真实运行」**，
   绝不回退到默认值猜。【本设计】
2. **复位假绿是本设计的头号敌人**：ESP32 复位后 3s，固件自己把当前位置播种成
   启停区1 (2250,150)（`MAP_DEFAULT_CALIB_EN=1`），`/status` 会报
   `x=2250,y=150,calibrated=true`——"看起来完美，其实车位可能错 2100mm"。
   可靠的机器可判依据是 **`/status.boot` 事件**（`seq` 变化或 `boot.age_s` 很小）
   ＋ **复位后必须重新做「带航向的显式重播种」，面板用「yaw 是否被锚定」做代理证据**
   （复位不改 `MAP_HEADING_DEG=180`，所以此时 `yaw≈180°` 不能单独作为已播种的证明，
   它只能作为"航向没被两参数标定污染"的必要条件）。【现状事实】+【本设计】
3. **障碍只用 `/status.radar`**：当圈结果分别定义「规划集」与「显示集」——
   规划用当圈且判定有效的（confirmed 优先），显示才叠加现有 1.2s 保持；
   `age_s` 超 3s 或 `stat.calibrated=false` 时面板显示「雷达数据不可用」，
   规划层退回只考虑静态场地几何，并在按钮上方明说。【本设计】
4. **面板 = 只读的真实来源摘要 + 两个按钮**：删掉 `startZoneBtn`/`placeBtn`/
   `obsCount`/`obsCountText`/`randomObstaclePosition`/`blocksSafePoint`/
   `OBSTACLE_FORBIDDEN`；保留 `simBtn`（改造）；把 `dispWholeBtn` 改成
   `runRealBtn`「真实运行」（整条 `/run`）；`dispLegBtn` 与 `dispStopBtn` 的
   去留见 §5.4 与 §10-D1/D2。【本设计】
5. 「模拟运行」和「真实运行」**共用同一个 `buildPlan(runState)`**，按钮上方列出
   前置闸门 ✓/✗ 与具体原因，两个按钮按下时都会显示**将要下发的 JSON 原文**
   （`#wirePreview`）——这样"模拟"与"实车"在构造上不可能不一致。【本设计】

---

## 1. 数据源与现状事实

### 1.1 `GET /status` 全字段（来源：`app/bridge.py:362-398`）

| 字段 | 类型/单位 | 来源 | 备注 |
|---|---|---|---|
| `x`,`y` | int mm，场地系 | 固件 0x05 状态帧 | 未标定时是里程计原始值（`map.cpp:82-86`）；上电 3s 后默认播种启停区1 |
| `heading_deg` | float，度，归一化 ±180 | 固件 0x05 | 场地系 y 下视觉角：0=东 90=南 180=西 270=北 |
| `moving` | bool | 0x05 flags bit0 | 来自 `mecanum_odom_t.moving` |
| `calibrated` | bool | 0x05 flags bit1 | **只表示"播种过"，不表示"播种对了"**（假绿根因） |
| `connected` | bool | 桥派生：`link.open && frame_age_s ≤ STATUS_TTL_S(1.0)` | `bridge.py:385` |
| `serial.frame_age_s` | float s | 桥派生 | 最后一帧上报距今；是"数据新不新"的真值 |
| `serial.maintenance` | bool | 桥 | 桥内烧录期，一切命令 503 |
| `boot` | `{reason,seq,at}` 或 null | 固件 0x0A | `bridge.py:287-294`；`at` 是桥的 `time.time()`；**桥从不清它**（直到下一次 BOOT） |
| `radar` | `{obstacles[],stat,age_s}` 或 null | 固件 0x2C/0x2D | `bridge.py:266-291` |
| `last_arrived` | `{reason,x,y,yaw_deg,at}` 或 null | 固件 0x09 | `reason`: 0=平移 1=转向 2=看门狗 |
| `gyro_scale` | `{cw,ccw,coarse,at}` 或 null | 固件 0x0B 回读 | 复位后置 null 直到下次回读 |
| `cmds` | `{sent,acked,timeouts,rejected,last,last_ts}` | 桥 | "命令发出去但被拒/无应答"看这里 |
| `raw.lines` | `[{age_s,text}]` | ESP32 printf 行 | 命令 ACK=1 但车不动时唯一的现场证据 |

`/status.radar` 细字段（`app/protocol.py:217-231` + `radar_obst.cpp:16-35`）：

| 字段 | 单位 | 说明 |
|---|---|---|
| `obstacles[].idx` | u8 | 本批序号（0 起，按到车距离升序） |
| `obstacles[].x`,`y` | int mm | **场地系质心**（换算与聚类都在 ESP32） |
| `obstacles[].w`,`h` | mm | 点云包围盒，**cm 量化、只有 10mm 分辨率**，且远小于真实物体（§9.30：90mm 靶 → 10~20mm 框） |
| `obstacles[].n` | u8 | 簇内点数（累积模式下可能是栅格格数，见 §4.3） |
| `obstacles[].dist` | u16 mm | 到**车中心**最近距离 |
| `obstacles[].confirmed` | bool | 多圈确认（flags bit1；累积模式下恒 true） |
| `stat.radar_x`,`radar_y` | int mm | 雷达场地位姿（外参 175/−75 + 车姿） |
| `stat.blind_mm` | mm | 自身回波扇区剔除距离上限（450） |
| `stat.points/rejected/kept/clusters` | u16/u8 | 本圈点数/剔除/保留/簇数 |
| `stat.calibrated` | bool | `map_radar_origin()` 是否成功（= 固件 `calib_done`） |
| `radar.age_s` | float s | 批次年龄（桥侧计算，可信，不依赖浏览器时钟） |

**【现状事实】上报频率**：状态帧 `ODOM_PERIOD_MS=100` → 10Hz（`map.cpp:216`）；
障碍批 `RADAR_OBST_PERIOD_MS=200` → 5Hz，但受"同一圈不重复算"门控（`radar_obst.cpp:402`），
实测 8.9Hz 点云 ⇒ 批龄 0.11~0.23s。网页 `pollStatus` 是 500ms（2Hz，`index.html:1774`）。

### 1.2 面板现状（`web/index.html`）

`#planPanel`（`index.html:310-334`）现有 DOM：

| id | 行 | 现状行为 |
|---|---|---|
| `planToggle` | 313 | 显示规划层开关（保留） |
| `startZoneBtn` | 315 | **手选**发车区，在 `4,0`/`4,4` 间来回切（`index.html:1204-1209`） |
| `placeBtn` | 316 | 按数量**随机**摆障碍并重规划（`index.html:1210` → `placeObstacles`） |
| `obsCount` / `obsCountText` | 318 | 0~4 障碍滑杆 |
| `obsInfo` | 319 | 封点/断路计数 |
| `routeInfo` | 320 | 路径文字 |
| `simBtn` | 322 | 本地预演（`startSim`/`stopSim`，双态"模拟运行/停止模拟"） |
| `dispWholeBtn` | 328 | `POST /run` 整条（`dispatchWhole`，`reset:true`） |
| `dispLegBtn` | 329 | 逐段下发（`dispatchNextLeg`，`execCursor` 记进度，第 1 段 `reset:true`） |
| `dispStopBtn` | 330 | `POST /stop` |
| `planMsg` | 332 | 文字回显 |

规划器现状（`index.html:774-1221`）：`GRID` 5×5（`x/y = 350/775/1200/1625/2050`）、
`PLAN_OBSTACLES`（4 个 450 块 + 暂存区 + 粗加工区 + 原料区 + 二维码区）、
`CAR_CLEAR={halfX:150,halfY:150}`、`OBSTACLE_RADIUS=25`、`computeObstacleEffect()`（封点/断边）、
BFS `shortestPath`、`planRoute`（起点→`TASK_SEQUENCE`→回起点）、`buildExec()`（转向对准+直行到拐角，
共线段合并）、`toRunSteps()`（`{turn}`/`{move:[x,y],speed:1000}`）、`startSim`（本地动画）、
`dispatchWhole`/`dispatchNextLeg`。

**与实车对接的唯一通道**：`POST /run {zone, steps[], reset?, heading_deg?, speed?}`
（`app/httpd.py:202-226` → `app/sequence.py:59-177`）；入口 `reset:true` 时发
**带航向**的 0x06 `CALIBRATE(启停区中心, heading)`，然后回读 `/status` 校验
`|yaw−期望| ≤ SEQ_RESET_TOL_DEG=1.0°`，再逐条下发并等 0x09 `ARRIVED`；
任一步失败/看门狗立即中止并如实回报。

### 1.3 现状缺口（为什么现在"看起来能用其实会骗人"）

1. **发车区是手选的**（`startZoneBtn`），与"按真实情况来"直接冲突；选错时
   `/run` 会把车的位置基准错误地定义到另一个区中心（错 2100mm），序列照样"成功"。
2. **障碍是随机的**，位置/数量与现场无关；`OBSTACLE_FORBIDDEN` 还依赖随机点避开
   安全点，逻辑本身只为"随机摆"服务。
3. **面板缺少"数据来源与时效"**：状态帧停了、雷达掉了、桥在烧录、ESP32 刚复位，
   面板都还是照常显示上一次的读数，按钮也照样可点。
4. **`car.x/car.y` 是显示态**：标定拖动期间被 `overridePos` 冻结（`index.html:1343`）、
   航向还要加 `headingOffset`（`localStorage "hc"`，`index.html:1347`）——
   判定必须直接用 `status` 原始字段，不能用 `car`。【本设计据此规定】
5. **`calibrated=true` 被当成"位置可信"**：复位后 3s 固件自动播种启停区1，
   这条断言就不成立了（AGENTS.md 红线）。

---

## 2. 判定模型：`/status` 快照 → RunState（纯函数）

### 2.1 设计原则

- **单一输入**：一个 `status` 对象 + 上一次的 `RunState`（只为迟滞与 BOOT 检测）。
  **不读 `car`、不读 `zoneOf()` 的按钮状态、不读地图画的位置。**
- **纯函数、可离线单测**：`evaluateRunState(status, prev, nowMs, radarBlock)` 无副作用，
  便于 §8 的"假 /status 剧本"逐条验收。
- **不确定就降级**：任何一条判据不满足 → 对应闸门 `false` + 一句人话原因；
  **不填默认值、不猜**。
- **只读**：本模型不下发任何命令（含标定）；需要标定的动作由用户显式点按钮。

### 2.2 常量（初值，全部集中定义在文件顶部靠近 `GRID` 的位置）

```js
// 启停区真值（与 app/params.py ZONES、web DOCK、index.html:830 保持一致）
const ZONES = {
  1: { key: "4,0", x: 2250, y: 150,  heading: 180 },
  2: { key: "4,4", x: 2250, y: 2250, heading: 180 },
};
const ZONE_HIT_MM    = 300;   // 车心落在区中心 300mm 内才算"在该区"（区本身 300×300）
const ZONE_HYST_MM   = 150;   // 一旦锁定某区，解除锁定要偏出 300+150=450mm
const ZONE_GOOD_MM   = 150;   // ≤150mm 记"精确"
const ZONE_MID_Y     = 1200;  // 两区 y 分界（两中心相距 2100mm，取中分线余量最大）
const YAW_TOL_DEG    = 30;    // 朝向判定容差（四态量化，物理摆位误差远小于 30°）
const CALIB_TOL_DEG  = 1.0;   // 与 app/params.py CALIB_HEADING_TOL_DEG 对齐
const BOOT_MUTE_S    = 15;    // 复位后静默期：期间不认任何"已校准"（需 boot.age_s）
const RADAR_TTL_S    = 3.0;   // 障碍批超过该年龄 → 不可用于规划
const OBST_HOLD_MS   = 1200;  // 现有显示保持（radarTrack），只作用于"显示集"
const OBST_MIN_W_MM  = 60;    // 尺寸不可靠：显示与膨胀用的最小可信边长
const OBST_PLAN_R_MM = 250;   // 进规划的最小有效半径（size ∩ 250，供 B 篇定稿；见 §4.3）
```

### 2.3 输出结构（RunState，实现者按此字段名写）

```js
{
  tsMs: 1780000000000,          // 收到该快照的浏览器时刻（只用于"冻结时长"显示）
  ageMs: 0,                     // nowMs - tsMs
  connected: true,              // status.connected
  frozenMs: 0,                  // 连续拿不到 /status 的时长（见 §6.2）
  pose: { x, y, headingDeg, moving },     // 直接来自 status（不加 headingOffset）
  calib: {
    firmwareCalibrated: true,   // status.calibrated
    yawExpected: 180,           // ZONES[zone].heading（区未定时按 MAP_HEADING_DEG=180）
    yawNow: 179.97,
    yawErrDeg: -0.03,           // 归一化到 ±180 的差
    yawAnchored: true,          // |yawErrDeg| <= CALIB_TOL_DEG
    bootSeq: 7,                 // status.boot?.seq ?? null
    bootAgeS: 62.0,             // status.boot?.age_s ?? null（桥侧时间，见 §7）
    resetDetected: false,       // boot.seq 变化 / bootAgeS <= BOOT_MUTE_S / 静默期内
    resetMuted: false,          // resetDetected 且静默期未过
    plantedAfterReset: true     // resetDetected && !resetMuted && calibrated && yawAnchored
  },
  zone: {
    id: 1,                      // 1 | 2 | null
    errMm: 1.3,                 // 到该区中心距离（id=null 时为 null）
    radiusRuleMm: 300,          // 本次实际用的半径（迟滞命中时 450）
    confidence: "high",         // high | medium | low | none
    reason: ""                  // 判不出/低置信的人话原因
  },
  radar: {
    hasBatch: true, batchAgeS: 0.3, statCalibrated: true,
    freshEnough: true,          // batchAgeS <= RADAR_TTL_S
    points, rejected, kept, clusters,
    planItems: [...],           // 规划集（当圈、判定有效）
    displayItems: [...],        // 显示集（planItems ∪ 1.2s 保持，带 stale 标记）
    nearEmergency: false        // 存在 confirmed && dist <= 250mm
  },
  gates: { linkOk, poseOk, zoneOk, radarOk, bootOk },
  blockers: ["…"],              // 人话，直接渲染到面板
  executable: false             // 硬闸门全过才 true → 决定「真实运行」是否可点
}
```

### 2.4 判定规则（逐条，含依据）

**G1 链路闸门 `linkOk`**
- `connected === true`（桥：`link.open && frame_age_s ≤ 1.0`）
- `serial.maintenance === false`（烧录期一律 503）
- 面板轮询成功（`pollStatus` 未进 catch，或与最后一次成功快照间隔 < 2s）
- 依据：`bridge.py:385`、`params.py:19`。

**G2 位姿闸门 `poseOk`**
- `firmwareCalibrated === true` **且** `yawAnchored === true`
- `|yaw − 期望发车朝向 180°| ≤ 1.0°`
- 含义：证明**航向零点**与物理车头一致，做法与 `sequence.py:96-108` 的入口自检同源。
- 依据：AGENTS.md「运动前必须读 /status 确认 yaw ≈ 期望朝向」；
  `params.CALIB_HEADING_TOL_DEG=1.0`。
- ⚠ **它不证明位置**：复位后固件自动播种时 yaw 恰好也是 180°，所以 `yawAnchored`
  单独存在**不足以**放行——必须叠加 G3 与 G5。

**G3 发车区闸门 `zoneOk`**

```js
function zoneFromPose(x, y, prevId) {
  const hits = [];
  for (const id of [1, 2]) {
    const z = ZONES[id];
    const tol = (prevId === id) ? ZONE_HIT_MM + ZONE_HYST_MM : ZONE_HIT_MM;
    const d = Math.hypot(x - z.x, y - z.y);
    const half = (id === 1) ? (y <= ZONE_MID_Y) : (y > ZONE_MID_Y);
    if (d <= tol && half) hits.push({ id: id, errMm: d });
  }
  if (hits.length === 1) return hits[0];
  if (hits.length === 2) return { id: null, errMm: null, why: "两区判据同时命中（几何异常）" };
  return { id: null, errMm: null, why: "车心不在任一启停区 ±300mm 内（或停在两区之间的通道里）" };
}
```

- 依据：【现状事实】启停区 300×300、中心 (2250,150)/(2250,2250)（AGENTS.md 常量表、
  `params.ZONES`、`index.html:382-385`）；两中心相距 2100mm，分界取 y=1200 余量最大。
- **为什么不用"离谁近算谁"**：车停在 (2250,1200) 时"最近"仍会给出一个区，
  而 `/run` 的入口重置会把车的位置**定义**成那个区中心——1050mm 的误差会整体平移整条路径。
  所以宁可 `id=null`。

**G4 障碍闸门 `radarOk`**
- `radar` 非空 且 `radar.stat != null` 且 `statCalibrated === true` 且 `batchAgeS ≤ 3.0`
- `stat.clusters` 与 `planItems.length` 不一致只记信息，**不**作为门
  （confirmed 门槛会过滤掉单圈簇，属预期）。
- **缺数据 ≠ 闸门失败**：`radarOk=false` 时「真实运行」仍**可以**放行，但规划层必须
  只用静态几何，并在面板明写「雷达数据不可用，本次不考虑实障碍」；是否允许放行见 §10-D3。

**G5 复位闸门 `bootOk`（假绿防护，本文核心）**

判据（任一命中即视作"复位后未重播种"）：
- `bootAgeS != null && bootAgeS <= BOOT_MUTE_S(15)` → 复位静默期；
- `bootSeq` 在浏览器会话内发生变化（与 `prev.calib.bootSeq` 比较）。

解除条件（必须**同时**满足才认为"复位后已重播种"）：
- 静默期已过（`bootAgeS > 15`，或会话内检测到 seq 变化后本地计时超过 15s）；
- `firmwareCalibrated === true`；
- `yawAnchored === true`（`|yaw − 180| ≤ 1°`）。

> **为什么"yaw 锚定"能当"已重播种"的代理证据**：【现状事实】复位把
> `heading_origin_deg/world_heading_deg` 都重置为 `MAP_HEADING_DEG=180`
> （`map.cpp:27,33`），而固件 3s 后的自动播种走的是 **2 参数** `map_calibrate()`
> （`map.cpp:224-228`），**不动**航向原点。所以复位后读到 `yaw≈180°` 只有两种解释：
> (a) 车头确实朝西 + 位置可能是启停区1 的假绿（继续被 G5 挡）；
> (b) 复位后用户做过一次**带航向**的显式重播种（`POST /run {zone}` 或
> `/calibrate {x,y,heading_deg:180}`）——此时位置被显式定义，闸门放行。
> 反之，复位后只发 **2 参数** `/calibrate {x,y}`（旧脚本的习惯）：航向零点仍是 boot 值，
> 若物理车头不在西，`yaw` 会显示真实（非 180）→ `yawAnchored=false` → 继续挡。
> 【结论】`yawAnchored` 是**必要条件**，放行还需叠加 G3 与静默期已过。

**G6 运动锁 `dispatching`**（面板状态，不是 `/status` 判据）
- 一次 `/run` 在飞时，「真实运行」「模拟运行」都禁用（避免实车跑动时改规划/重发）。
- `/run` 的 fetch 结束（成功/失败/超时）后解锁；**解锁不依赖"车停了"**：
  `/run` 结束 = 序列结束或中止，两种情况桥侧都已停手（`sequence.py` 逐条等 ARRIVED，
  失败即 return，不下发后续动作）。

### 2.5 置信度分级

| 级别 | 条件 | 面板显示 | 「真实运行」 |
|---|---|---|---|
| `high` | G1..G6 全过，errMm ≤ 150 | 绿色「启停区1（偏差 12mm）」 | 可点 |
| `medium` | G1..G6 全过，150 < errMm ≤ 300 | 黄色「启停区1（偏差 240mm，摆正些更稳）」 | 可点（二次确认写明偏差） |
| `low` | zone 几何命中，但 ① 链路/位姿/复位闸门任一不过，或 ② 300 < errMm ≤ 450（迟滞命中） | 黄色「启停区1 待确认」 | 不可点 |
| `none` | 任一硬闸门失败（未连接/未标定/复位静默/yaw 未锚定/区判不出） | 红色「发车区 未确认：<原因>」 | 不可点，给出缺什么 |

### 2.6 「判不出」的行为契约（硬性）

1. 面板**绝不**在判不出时填默认值（不写死"启停区1"，不按地图上小车图标的位置判）。
2. 「真实运行」`disabled`，`title` 给第一条 blocker，文字同时写在 `#runHint`。
3. 提示必须可执行，不许只写"未知"：
   - `errMm` 已知但 >300：显示「车心离启停区1 中心 380mm，请把车摆进区内（≤300mm）」；
   - 区判不出且无 `errMm`：显示「请读 /status 的 x/y 并与车实际位置核对」；
   - `yawAnchored=false`：显示「yaw=92.4°，与发车朝向 180° 差 87.6°——先摆正车头再重播种」。
4. 命令层面**不新增**"猜一个区"的路径：`/run` 的 `zone` 必须来自 `zone.id`（非 null），
   否则**根本不发请求**（`dispatchReal()` 首行 return 并写 `planMsg`）。
5. 允许用户**显式人工确认**发车区（下拉 + 二次确认），但 UI 必须标注
   「人工确认（自动判定失败）」并把选择记进 `#planMsg`。**该功能是否落地取决于 §10-D7**；
   未获批准时，判不出就是判不出，只有「模拟运行」可用。

### 2.7 边界情况矩阵（实现者照此写用例）

| # | `/status` 现场 | zone | confidence | 真实运行 | 面板文案要点 |
|---|---|---|---|---|---|
| 1 | 未连接（`connected=false`） | 上次判定（标灰，不授权） | low（从未有过数据则 none） | 禁用 | 「未连接：链路断开 3.2s」+ 坐标水印（最后已知值 @ 多久前） |
| 2 | 桥维护态（`serial.maintenance=true`） | 上次判定（标灰，不授权） | low（从未有过数据则 none） | 禁用 | 「桥正在烧录 ESP32（串口已让出）」 |
| 3 | **复位 3s 后**：x=2250,y=150,heading=180,calibrated=true,boot.age_s=4 | null | none | 禁用 | 「检测到 ESP32 复位 4s：位置可能是默认播种启停区1（错 2100mm）」 |
| 4 | 复位 20s、未重播种、车其实在启停区2 | null | none | 禁用 | 同上；提示「先 POST /run {zone:2} 或面板重播种」 |
| 5 | 复位后 `/run {zone:2}` 已跑：x≈2250,y≈2250,yaw≈180 | 2 | high | 可点 | 「启停区2（偏差 18mm）」 |
| 6 | 复位后只发 2 参数 `/calibrate`，车头实际朝南 | null | none | 禁用 | 「yaw=92.4° 与期望 180° 差 87.6°：航向零点未重定义」 |
| 7 | 车停在 (2250,1200) 通道正中 | null | none | 禁用 | 「车心不在任一启停区 ±300mm 内」 |
| 8 | 车在启停区1 但偏 380mm | null | none | 禁用 | 「离启停区1 中心 380mm，请摆回区内（≤300mm）」 |
| 9 | 雷达批 `age_s=8`、其余正常 | 正常 | high | 可点 | 「雷达数据过期 8.0s（本次不考虑实障碍）」 |
| 10 | `stat.calibrated=false`（雷达无位姿） | 正常 | high | 可点 | 「雷达未标定：障碍不可用」 |
| 11 | `/status.radar=null`（雷达没数据/被关） | 正常 | high | 可点 | 「无雷达数据（RADAR_OBST_EN=0？接线？）」 |
| 12 | `/status` 连续 3 次请求失败 | 上次判定（标灰，不授权） | low（从未有过数据则 none） | 禁用 | 「状态快照冻结 1.5s」 |

---

## 3. 发车区判定的三条防线（为什么不会被"假绿"骗）

```
                        ┌──────────────────────────────────────────┐
   /status 每 500ms ───▶│ evaluateRunState(status, prev, now, rd)   │
                        └───────┬──────────────────────────────────┘
                                ▼
   ┌── 防线 1：复位闸门（G5）─────────────────────────────────────────┐
   │ boot.seq 变化 / boot.age_s ≤ 15s  →  resetDetected = true         │
   │ 静默期内：calibrated 与 yaw 全部不采信 → ⛔ 真实运行禁用           │
   └──────────────────────────────────────────────────────────────────┘
                                ▼
   ┌── 防线 2：航向锚定 + 位置在区内（G2+G3）──────────────────────────┐
   │ |yaw − 180°| ≤ 1°                → 航向零点与物理车头一致（必需）  │
   │ 车心距区中心 ≤ 300mm 且同侧半区  → zone = 1|2（必需）              │
   │ 两条都过才给 confidence ≥ medium                                   │
   └──────────────────────────────────────────────────────────────────┘
                                ▼
   ┌── 防线 3：人工确认兜底（§10-D7）─────────────────────────────────┐
   │ 自动判定失败时用户可显式选区（下拉+二次确认），UI 标注"人工确认"   │
   │ 不满足 G5 静默期/未连接 → 依然禁用                                 │
   └──────────────────────────────────────────────────────────────────┘
```

**残余风险（必须写进面板提示，不许假装没有）**：防线 2 无法区分"车真的在启停区1"
与"车在别处却被显式误播种成启停区1"（用户在车停启停区2 时点错面板跑了 `/run {zone:1}`，
此后 `/status` 会一直报 (2250,150)/yaw=180，本设计会**放行**——因为拿不到更多证据）。
物理旁证只有雷达，但要小心同源陷阱：

> ⚠ **同源警告**：`map_radar_origin()` 用的是 `odom_to_map()`，与 `/status.x/y`
> **完全同源**（`map.cpp:151-169`）。因此雷达位姿**不能**发现"位置基准错"，
> 只能发现"外参/朝向换算异常"（例如 yaw 反了 180° 时它会露出来）。
> 【本设计】只把它当**内部一致性自检**：`zone.id=1` 时若
> `|stat.radar_x − 2075| ≤ 300 && |stat.radar_y − 175| ≤ 300` 不成立，
> 或 `zone.id=2` 时 (2075,2175) 不成立，则 confidence 降为 low 并提示
> 「雷达位姿与所报车姿不符，坐标基准可疑」——**不写"位置正确"**。

---

## 4. 障碍真实来源与处理

### 4.1 取数（`pollStatus` 内）

```js
const rad = status.radar;
if (rad && rad.stat) {
  const display = mergeRadar(rad.obstacles || [], performance.now()); // 现有 1.2s 保持
  runState.radar = {
    hasBatch: true,
    batchAgeS: rad.age_s,
    statCalibrated: !!rad.stat.calibrated,
    freshEnough: rad.age_s <= RADAR_TTL_S,
    points: rad.stat.points, rejected: rad.stat.rejected,
    kept: rad.stat.kept, clusters: rad.stat.clusters,
    planItems: pickPlanItems(rad.obstacles || [], rad.stat, rad.age_s), // 当圈 = 规划集
    displayItems: display,                                             // 含保持 = 显示集
    nearEmergency: (rad.obstacles || []).some(
      (o) => o.confirmed && o.dist <= EMERGENCY_MM),
  };
} else {
  runState.radar = { hasBatch: false, batchAgeS: null, statCalibrated: false,
                     freshEnough: false, planItems: [], displayItems: [],
                     nearEmergency: false };
}
```

### 4.2 规划集 vs 显示集（**必须分开**）

| | 规划集 `planItems` | 显示集 `displayItems` |
|---|---|---|
| 数据 | **当圈** `status.radar.obstacles` | 当圈 ∪ 最近 `OBST_HOLD_MS=1200` 内见过的（`radarTrack`） |
| 用途 | 封点/断边/路线（`computeObstacleEffect`） | 画布与列表 |
| 时效 | `age_s ≤ 3.0` 且 `stat.calibrated=true`；否则 `planItems=[]` | 只影响"过期"角标，不参与规划 |
| 理由 | 1000mm/s 下 1.2s = 1200mm，用过期位置规划会把车送进障碍 | 小目标每圈只回 2~4 点会闪断，显示保持是为了不"眨眼" |

> 【现状事实】网页已有 `radarTrack`/`mergeRadar`（`index.html:418-429`）做显示保持；
> 但它现在**没有**接到规划上（规划用的是随机 `obstacles`，`index.html:1131-1143`）。
> 改造后：`planItems` → 规划，`displayItems` → 只给 `drawRadar`。

### 4.3 尺寸不可靠的处置（三处分别对待）

【现状事实】障碍框 = 点云包围盒，`cm` 量化（10mm 步进，`protocol.py:221`），
实测 90mm 靶只给 10×20mm（§9.30/§9.31）；多圈累积对凸目标不生长。

| 用途 | 处置 |
|---|---|
| 画布 | 画 `max(w, 60)` × `max(h, 60)` 的框（现状已 `Math.max(o.w,40)`，`index.html:706`），并在框旁**标注原始字段**（如 `10×20mm(bbox)`），避免把框当真实尺寸 |
| 规划（膨胀半径） | **不要用 `w/h` 当几何**。用 `R_eff = clamp(max(w,h)/2, OBST_PLAN_R_MM, 500)`，把障碍当**圆**处理（`dist(o, p) ≤ R_eff + 车体半径`）。理由：`w/h` 只有 10~20mm 而真身 90mm+，用框会严重低估 |
| `n` 计数 | 【待实测】累积模式下 `n` 可能是**栅格格数**（`acc_cluster` 里 `n=cnt` 是格数，`radar_obst.cpp:353`），单圈模式下是点数。面板只显示 `n=…`，不据此判可靠性 |

【待实测】`OBST_PLAN_R_MM` 只是初值（依据：车半宽 150 + 最小安全余量 100）。
赛时障碍物真实尺寸未在任何现行文档里量过，验证方法：
1. 场地摆已知尺寸障碍（90mm 圆柱靶、450mm 方块），车放启停区2 静止；
2. 连续 60s 记 `GET /status` 的 `radar.obstacles[]` 的 `w/h/x/y`；
3. 判据：**位置**用卷尺核对（已有先例残差 8mm）；**尺寸**记 `max(w,h)` 的分布，
   与卷尺真值比对反推 `R_eff`；
4. 若 450 方块只给 30×40mm 框，则 `R_eff` 必须 ≥ 225mm（半对角），把
   `OBST_PLAN_R_MM` 提到 250~300 并回填本文与 B 篇。**在此之前不要用雷达尺寸做避障判据。**

### 4.4 UI 上如何区分「真实雷达障碍」与「静态场地几何」

必须区分，否则用户会以为规划器"看见了场地里本来没有的东西"。【本设计】

- **画布分层**：静态几何（`PLAN_OBSTACLES`：4 个 450 块 / 暂存区 / 粗加工区 / 原料区 /
  二维码区）沿用浅黄填充；**雷达障碍**用现有红色（实线=confirmed，虚线=保持/未确认）；
  两者**不合并**渲染。
- **面板文字分层**（`#srcInfo`）：分两段计数，例如
  「真实障碍 2（确认 1 / 保持 1）· 静态几何 8 · 封点 3 / 断路 4」。
- **图例文案**（`#legendPanel`，`index.html:337-345`）：
  - 「450×450 区域 / 作业工位」= 场地固有（地图常量，永远显示）
  - 「雷达障碍（实线=多圈确认，虚线=单圈或 1.2s 保持）」= **本次真实观测**

### 4.5 大结构（场地固有 vs 真障碍）

【现状事实】§9.30 实测 (180,450) 附近 680×340mm 稳定大结构（判为场地固有）、
(1757,21)/(2120,40) 断续结构；固件已把 `>RADAR_OBST_MAX_SIZE_MM=1200` 的簇丢弃
（`radar_obst.cpp:347-348`）。

【本设计】默认策略：**`planItems` 里所有条目都参与封点**（保守，安全侧），
但把 `max(w,h) ≥ 600mm` 的条目标为「大结构」并在面板单列。理由：
- 若它是真障碍，忽略它 = 撞；
- 若它是场地固有（已由 `PLAN_OBSTACLES` 建模），重复封点只会更保守
  （最多误封 1~2 个节点导致无解，此时 `taskFeasible()` 报"无可行路径"，由用户判断）。

【待实测】车静止在启停区2，30s 采 `/status.radar`：
1. 列出稳定条目及其 `x/y/w/h`；
2. 与 `PLAN_OBSTACLES` 的矩形比对：若某个雷达大结构**落在**某静态矩形内部，
   说明它就是那处场地设施 → 是否从规划输入排除由用户决定（白名单判据：
   落在静态几何内 且 30s 稳定）；
3. 若它**不在**任何静态几何内，则是真实障碍/未建模设施 → 保留封点，
   并考虑补进 `PLAN_OBSTACLES`（地图常量维护，超出本文范围）。

### 4.6 发车前的近距障碍应急规则（安全底线）

即使本期不做动态避障（见 B 篇），面板必须有一条"别撞上去"的底线：

- 【本设计】`freshEnough` 且存在 `o.confirmed && o.dist <= EMERGENCY_MM(250)` 时：
  `#srcInfo` 变红 + `#runHint` 写「近距障碍 Nmm，请勿发车」，**「真实运行」禁用**
  （UI 层拒绝，不下发命令）。
- 【现状事实】车跑起来以后**没有任何自动刹停**：`sequence.py` 只等 ARRIVED/超时，
  固件 NAV 闭环不看雷达。所以本规则**只在发车前生效**，运行中不提供保护——
  这点必须写进面板黄字，不能让人误以为有避障。

---

## 5. 面板改造设计

### 5.1 改造原则

1. **面板只回答两个问题**：「现在真实情况是什么」+「发不发车 / 预演一遍」。
2. **面板上没有任何"设定"控件**：发车区、障碍数量、障碍位置全部只读（来自 `/status`）。
   唯一控件是两个按钮（＋保留 `planToggle` 显示层开关）。
3. **"看起来能用其实没数据"是不允许的**：每个只读字段都有"无数据"态（§6.3），
   每个按钮都有明确的启用条件（§6.1）。
4. 两个按钮**共用同一份计划对象**，并把"将要下发的 JSON"显示出来（`#wirePreview`）。

### 5.2 改造后的 DOM（`#planPanel` 全量替换 `index.html:310-334`）

```html
<details class="panel" id="planPanel" data-persist open>
  <summary>路径规划 / 运行</summary>
  <div class="toolbar" style="margin-top:8px">

    <!-- ① 真实来源水印：三格徽标，全部只读 -->
    <div class="row">
      <span id="rsLink"  class="badge">链路 --</span>
      <span id="rsPose"  class="badge">位姿 --</span>
      <span id="rsRadar" class="badge">雷达 --</span>
    </div>

    <!-- ② 发车区判定（自动、只读；失败时给可执行提示） -->
    <div class="row" id="zoneInfo">发车区：判定中…</div>

    <!-- ③ 障碍来源与规划输入 -->
    <div class="row" id="srcInfo">障碍：--</div>
    <div class="row" id="routeInfo">--</div>
    <div class="row" id="planWarn" style="color:#e9b922;display:none"></div>

    <!-- ④ 两个按钮（唯一控件） -->
    <div class="row">
      <button id="simBtn" type="button"
        title="本地预演：与真实运行同一份步骤，不动实车">模拟运行</button>
      <button id="runRealBtn" type="button" disabled
        title="POST /run {zone,steps,reset:true}：先带航向重置到启停区，再逐条执行">真实运行</button>
    </div>
    <div class="row" id="runHint" style="font-size:12px;color:#aeb3b8">--</div>
    <div class="row" id="planMsg" style="color:#aeb3b8">--</div>

    <!-- ⑤ 报文预览：模拟与真实共用（可展开、可复制） -->
    <details id="wireBox">
      <summary style="font-size:12px">将要下发的报文（与真实运行完全一致）</summary>
      <pre id="wirePreview"
        style="max-height:180px;overflow:auto;font-size:11px;white-space:pre-wrap"></pre>
    </details>

    <label class="toggle"><input id="planToggle" type="checkbox" checked>显示规划层</label>
  </div>
</details>
```

**保留 / 新增 / 删除 id 汇总**

| 处置 | id | 说明 |
|---|---|---|
| 保留 | `planPanel` `planToggle` `simBtn` `planMsg` `routeInfo` | 其中 `simBtn` 的文案与行为改造（§5.4-A） |
| 新增 | `rsLink` `rsPose` `rsRadar` `zoneInfo` `srcInfo` `planWarn` `runRealBtn` `runHint` `wireBox` `wirePreview` | 全部只读渲染 |
| 删除 | `startZoneBtn` `placeBtn` `obsCount` `obsCountText` `obsInfo` | 计数职责并入 `srcInfo` |
| 待决策 | `dispLegBtn` `dispStopBtn` | §5.4-C、§10-D1/D2 |

### 5.3 交互与状态机

```
        pollStatus(500ms) ──▶ evaluateRunState() ──▶ renderRunState()
                                   │                     │
                                   │                     ├─ rsLink/rsPose/rsRadar 三徽标
                                   │                     ├─ zoneInfo / srcInfo / runHint
                                   │                     ├─ runRealBtn.disabled = !executable || dispatching
                                   │                     └─ 规划集变化 → replan()（触发规则见 B 篇）
                                   ▼
       simulate ──▶ buildPlan(rs) ──▶ ghost 动画 + wirePreview        （不动实车）
       real     ──▶ buildPlan(rs) ──▶ POST /run ──▶ 等响应 ──▶ planMsg
                        ▲
                  闸门不过：首行 return，绝不发请求
```

- **`pollStatus` 不受 `/run` 影响**：`/run` 是一条长时间占用的 HTTP 请求
  （`ThreadingHTTPServer`，`httpd.py:393`），`/status` 仍可正常轮询 →
  运行中面板继续刷新小车位置/移动徽标，用户能看到"车在动"。
- **运行中进度**：`#planMsg` 显示已运行秒数 + 最近一条 `last_arrived`
  （reason/坐标），并提示「可 `POST /stop` 打断」。
- **`/run` 请求本身失败**（网络/超时）：**不要**据此认为车停了；`planMsg` 明写
  「请求异常，车可能仍在跑——看地图上小车是否在动，必要时停止」。
- 输入框/滑杆一律不做（面板只剩按钮）。

### 5.4 两个按钮的语义建议

#### A. `#simBtn`「模拟运行」（保留，改造）

- **做什么**：`plan = buildPlan(runState)`，用 `ghost` 动画按 `plan.exec.steps` 走一遍
  （沿用 `startSim/advanceSim`，`index.html:1082-1118`），并渲染 `#wirePreview`。
  **不写任何串口/HTTP 命令**。
- **双态**：运行中 → 文案「停止模拟」（这是**本地动画**开关，不是急停，title 必须写明）。
- **离线可用**：未连接时仍可模拟，但必须 (1) `#wirePreview` 上方显示
  「离线预演：使用上次快照 / 无快照时用离线上限（启停区1 + 无实障碍）」；
  (2) 面板横幅写明"离线预演，不代表实车状态"。见 §10-D4。

#### B. `#runRealBtn`「真实运行」（建议 = 现有"下发整条"，`reset:true`）

推荐：**整条一次 `POST /run`**，理由（都能落到代码）：

1. `sequence.py` 已经是"逐条等 ARRIVED、失败即中止"的执行器（`sequence.py:119-171`），
   整条下发**没有**"盲跑"风险；
2. 逐段（`dispatchNextLeg`）的唯一优势是"人工分段看进度"，代价是必须有人守着点 N 次；
   赛时没有这个余量；
3. **掉线行为**：整条由桥的 HTTP 线程独立执行，浏览器关掉/刷新/断网都不影响序列；
   逐段则会在"下一段"处停住等人工——这正是要避免的中间态；
4. 整条与"模拟运行"的步骤同源（`buildPlan`），可逐字节对比 `#wirePreview`。

请求体（与现状 `runSteps` 一致，`index.html:1151-1158`）：

```json
{ "zone": 1, "steps": [{"turn":0},{"move":[2250,550],"speed":1000}, ...], "reset": true }
```

- `zone` **只能**取 `runState.zone.id`（非 null 才发）；`heading_deg` 省略 → 桥用
  `RUN_DEFAULT_HEADING_DEG=180`（`params.py:43`），与判定所假定的发车朝向一致；
  **若将来改成车头不朝西发车，必须同时改 `ZONES[*].heading` 与这里**。
- 二次确认：`high` 用 `confirm()` 列出发车区/步数/速度；`medium` 在 confirm 里额外写偏差 mm。
- 【现状事实】`ROUTE_SPEED` 代码里是 **1000mm/s**（`index.html:833`），
  而同文件注释（`index.html:325`）与 AGENTS.md 写 **500mm/s（2×）**——**代码与文档不一致**。
  改造时面板**必须显示实际使用的值**，不能照抄文档。见 §10-D5。

#### C. 原来的 `dispLegBtn`「下发下一段」与 `dispStopBtn`「停止」

- `dispLegBtn`：本设计建议**删除**（理由见 B.1–B.4）。等价能力：跑完如需接着跑，
  重新规划再整条下发（`reset:true` 语义干净）。若用户坚持逐段，见 §10-D2。
- `dispStopBtn`：**本设计强烈建议保留**（改名「急停（POST /stop）」、红色样式），
  尽管与"只保留两个按钮"字面冲突。理由：
  1. `/run` 在飞时没有任何 UI 手段打断，而整条可能跑几分钟；
  2. 现状是唯一入口（`index.html:1196-1201`），删掉后只能靠 curl 发 `POST /stop`，
     比赛现场不现实；
  3. 撞墙/堵转是大电流事故（AGENTS.md 安全清单），急停入口的价值远大于"少一个按钮"。
  若用户坚持删除，替代方案（任选其一，且必须在面板显式给出）：
  (a) 面板上写死一行可手输的地址 `POST http://<host>:8080/stop`；
  (b) 在 `#planMsg` 旁放一个文本链接（`<a>`，不是 button）；
  (c) 挂隐藏入口 —— **不推荐**（不可发现）。
  → 【待用户决策】**§10-D1 是本设计最需要用户拍板的一条。**
- 另外：`calibBtn`「标定位置」、方向/点动/陀螺标度/图例都不在 `#planPanel` 内，
  按字面理解不受影响；若用户意图是"整页只留两个按钮"，需要另一轮决策（§10-D6）。

### 5.5 颜色与文案

| 元素 | 规则 |
|---|---|
| `#rsLink` | 绿「链路 OK（帧龄 0.1s）」／黄「帧龄 0.9s」／红「未连接 3.2s」／黄「桥维护中（烧录）」 |
| `#rsPose` | 绿「位姿 已标定 yaw=180.0°」／红「未标定」／红「yaw 偏差 87.6°」／红「复位后疑似假绿」 |
| `#rsRadar` | 绿「雷达 2 个障碍（0.3s）」／黄「雷达数据过期 8.0s」／黄「雷达未标定」／红「无雷达数据」 |
| `#zoneInfo` | 绿「发车区：启停区1（偏差 12mm）· 自动判定」／黄「…待确认：偏差 380mm」／红「发车区 未确认：<原因＋下一步操作>」／紫「发车区：启停区1 · 人工确认（自动判定失败）」 |
| `#runRealBtn` | `disabled` 时 title = 第一条 blocker；`high` 用现有样式；`medium` 加 warn 描边 |

### 5.6 地图图层（与面板配套，必须同步）

【本设计】`drawField()` 给判定的启停区加**双色描边**：
- 绿描边 = 已判定且 confidence ≥ medium 的区；
- 灰描边 = 另一个区（未启用）；
- 红描边 + 「?」= 未判定（`id=null`），并在画布叠一行「发车区未确认」提示条。

理由：现状画布把两个启停区都画成蓝块（`index.html:668`），用户容易把"车图标在那附近"
当成"系统知道我在哪个区"——这正是要消除的错觉。

---

## 6. 降级显示与失败处理

### 6.1 按钮启用矩阵

| 条件 | 模拟运行 | 真实运行 |
|---|---|---|
| 未连接 | 可用（离线预演，打水印） | 禁用 |
| 桥维护态（烧录） | 可用 | 禁用 |
| 已连接但未标定 / 复位静默 / yaw 偏差 >1° | 可用（水印注明"按可疑位姿预演"） | 禁用 |
| 区内且 `medium`（150 < err ≤ 300mm） | 可用 | 可用（二次确认写明偏差） |
| 区未判定（`zone.id=null`） | 可用（提示"起点未定，仅看路径形状"） | 禁用 |
| 雷达过期 / 无数据 | 可用 | 可用（只用静态几何 + 黄字提示，见 §10-D3） |
| 近距 confirmed 障碍 `dist≤250mm` | 可用 | 禁用（§4.6） |
| 无可行路径（`planRoute` 返回空） | 可用（提示无解） | 禁用 |
| `dispatching=true` | 禁用 | 禁用 |

### 6.2 三类"看起来能用其实没数据"的堵漏

1. **状态快照冻结**：`pollStatus` 进 catch 时不要只置 `connected=false`，
   还要累计 `frozenMs`（`now − lastOkMs`）；面板所有徽标从"上次值"切到"冻结态"
   （灰底 + 「冻结 2.4s」）。**冻结超过 2s 一律禁用真实运行**（即使上次是 `high`）。
2. **雷达"上次的障碍"**：`age_s` 与关卡时刻都要显示；`displayItems` 里
   `stale=true` 的条目不参与规划，列表中标「(1.2s 保持)」。
3. **`calibrated=true` 不等于可信**：面板禁止单独用 `calibrated` 渲染绿标，
   必须走 `gates` 与 `confidence`（§2.4）。

### 6.3 无数据态文案（实现时逐字用）

- 未连接：「链路：未连接（已冻结 3.2s）」、「位姿：--（最后已知 (2250,150) 180.0°，3.2s 前）」、
  「雷达：--（最后一批 0.3s 前，已过期）」
- 连接但雷达从未上报：「雷达：无数据（固件 RADAR_OBST_EN=0 / 雷达未接 / 未标定）」
- 复位静默：「位姿：ESP32 复位 4s —— 坐标系已重建但未重播种，坐标疑似假绿」
- 区未判定：「发车区 未确认：车心离启停区1 中心 480mm，请摆进区内（≤300mm）后自动重判」

---

## 7. 可选：桥侧最小数据补丁（本文只提需求，不实现）

实现 §2 需要两个桥侧字段才能做到"零猜测"。【本设计】

1. **`boot.age_s`**（强烈建议）：在 `bridge.snapshot()` 里给 `boot` 加
   `age_s = now - boot["at"]`（与 `radar.age_s` 同样由**桥侧**算，避免浏览器与
   MaixCAM 时钟不同步）。补丁位置：`app/bridge.py:370-372`，一行。
2. ~~在 `/status` 里下发判定结果~~（不必要）：判定是**前端策略**（阈值要随现场调），
   放前端便于迭代；桥保持"只报事实"。若将来屏幕 UI 也要显示发车区，再抽到
   `app/params.py` 常量表 + `app/ui.py`。**本次不做。**

在缺 `boot.age_s` 时的回退实现（必须写进代码，不能只靠补丁）：
- 会话内记录 `bootSeq`；`seq` 变化 → 置 `resetDetected` 并开始本地计时
  （`BOOT_MUTE_S=15s` 静默）；
- 会话**第一次**拿到 `status` 时若 `boot` 非空，**不**视为"刚复位"（无法判断多旧），
  按 §2.4 G5 的"yaw 锚定 + 位置在区内"判，并在徽标标
  「复位状态未知（桥未提供 boot.age_s）」。⚠ 该回退会让"打开页面时车正好处于假绿态"
  漏过一次防护 → 因此**仍建议打补丁**。

---

## 8. 验收判据

### 8.1 静态/离线（不需要实车，必须先过）

1. **纯函数单测**（新增 `firmware/maixcam-chassis/tests/test_run_state.py` 或 .js）：
   `evaluateRunState` 对 §2.7 矩阵 12 条输入逐条断言
   `zone.id / confidence / executable / blockers.length`。
   怎么跑：`cd firmware/maixcam-chassis && python tests/test_run_state.py`
   （把纯函数逻辑与剧本用同一份 JSON 表达，Python 侧复刻或调用 Node 均可，
   不引入前端测试框架）。
2. **假桥 + 无头浏览器**（有先例：§9.30 就是用"假桥 + 无头浏览器截图"验的渲染）：
   写一个只读假桥（放 `temp/`，`http.server` 返回 §2.7 的固定 `/status` JSON
   并回显 `/run` 收到的 body），`index.html?host=127.0.0.1:8080` 无头打开，逐条截图核对：
   - 剧本 3/4：`#zoneInfo` 必须红字"未确认"，`#runRealBtn` 必须 `disabled`；
   - 剧本 5：绿字"启停区2（偏差 18mm）"，按钮可点；
   - 剧本 9：`#rsRadar` 黄字"过期"，`#planWarn` 出现"只考虑静态几何"；
   - 全剧本：点「模拟运行」后 `#wirePreview` 的 JSON 与"真实运行"将要发的对象**逐字节相同**
     （用假桥记录收到的 body 与页面显示比对）。
   看什么数据：截图 + 假桥日志里的请求体。
3. **回归不破**：`cd firmware/maixcam-chassis && python tests/test_protocol_radar.py`、
   `python tests/test_sequence.py`、`python tests/test_bridge_maintenance.py` 全过
   （本次不改桥与协议，仅作回归）。
4. **DOM 盘点核对**：对 `web/index.html` 执行
   `grep -n "startZoneBtn\|placeBtn\|obsCount\|randomObstaclePosition\|blocksSafePoint\|OBSTACLE_FORBIDDEN"`
   必须**零命中**；`grep -n "simBtn\|runRealBtn"` 命中且监听器各一个。

### 8.2 实机（每次改完行为必须做，逐步、一次一变量）

| # | 步骤 | 判据（看什么数据） |
|---|---|---|
| R1 | 车放启停区1、车头朝西，**不断电**，打开面板 | `#zoneInfo` 绿「启停区1（偏差 <150mm）」；`yaw≈180.00` |
| R2 | **复位 ESP32**（不断 MaixCAM），复位后 5s 内看面板 | 红「复位 5s，坐标疑似假绿」+ 真实运行禁用（`/rawlog` 应有 `[B] BOOT`、`[M] Auto-calibrate`） |
| R3 | 同上，复位后 30s 再看（未做任何重播种） | 仍**不得**放行：`#rsPose` 标「复位后疑似假绿」；位置显示 (2250,150) 但 `confidence≠high` |
| R4 | 车**实际在启停区2**，做一次显式重播种（`/run {zone:2}` 或带航向 `/calibrate`） | 绿「启停区2」；`/status` 的 `x≈2250,y≈2250`；雷达位姿 `(2075,2175)` |
| R5 | 车头摆成朝南（yaw 读到 ≈90）后不动 | 红「yaw 偏差 90°，航向零点未重定义」；真实运行禁用 |
| R6 | 车摆到 (2250,1200) 通道正中 | 红「不在任一启停区 ±300mm 内」 |
| R7 | 场地摆一个真实障碍，车静止，点「模拟运行」 | 地图出现红框（位置与卷尺一致，量级按已有实测 ~8mm 看）；`#srcInfo` 障碍数与 `stat.clusters` 相符；`#wirePreview` 的 steps 绕开被封节点 |
| R8 | 拔雷达（或烧 `-DRADAR_OBST_EN=0`）后看面板 | `#rsRadar` 红/黄「无雷达数据」，真实运行仍可用 + 黄字"不考虑实障碍" |
| R9 | 真实运行整条（先短路径） | 车走到位；`#planMsg` 有步数与用时；`last_arrived.reason` 全 0/1（无 2） |
| R10 | 运行中点「急停」（若保留） | `POST /stop` 返回 ok；`/status.moving=false`；序列中止、`/run` 返回 `ok:false` |

> 纪律提醒：R2/R3/R4 涉及复位与移车，**必须先与用户对齐**（AGENTS.md「涉及实机动作先确认」）。
> 撞墙/堵转 = 大电流，控制范围。

---

## 9. 与 A/B 两篇的接口边界

| 事项 | 归属 | 本文档提供 |
|---|---|---|
| 点云→场地系换算、聚类、上报 | **固件**（现行案，不改） | 只读 `/status.radar` |
| 障碍→节点封点/边切断、膨胀半径、重规划触发 | **B 篇** | `planItems`（当圈、判定有效）与字段可靠性标注（§4.2/§4.3） |
| 规划器放前端还是搬进 MaixCAM | **A 篇** | 本期沿用前端；搬迁时 `evaluateRunState` 是纯函数可直接复用 |
| `RunState` 判定、面板、降级 | **本文** | §2 / §5 / §6 |
| `POST /run` 契约 | 现行案（`app/sequence.py`） | 只规定"什么时候才允许发"（§2.6/§5.4），不改契约 |

**本次明确不做**：动态避障/避让轨迹、自动绕障、把规划器搬进 MaixCAM、新增串口帧、
改固件、改桥接口（除 §7 的可选字段）、给面板加任何"设定"控件。

---

## 10. 待用户决策（每条都给了推荐）

- **D1（最重要）**：是否保留「急停 `POST /stop`」按钮？
  推荐：**保留**（红字按钮，或至少留一个可点的文本入口）。理由见 §5.4-C。
  这是安全入口，与"只保留两个按钮"直接冲突，必须用户明确。
- **D2**：是否保留「逐段下发」？推荐：**删除**（整条已在失败步中止，掉线更安全）。
  若保留，建议降级为折叠区里的次要按钮，并注明只用于现场排障。
- **D3**：`radarOk=false`（雷达没数据/过期）时是否允许真实运行？
  推荐：**允许**（只用静态几何 + 面板黄字明示"本次不考虑实障碍"）。
  若要求"没雷达就不许跑"，雷达一坏整台车停摆，赛时风险更大。
- **D4**：未连接时「模拟运行」允许吗？推荐：**允许**，用水印标明"离线预演
  （启停区1 + 无实障碍）"，并禁止据此判断实车状态。
- **D5**：路径平移速度取 500 还是 1000mm/s？
  【现状事实】代码 `ROUTE_SPEED=1000`（`index.html:833`），注释与 AGENTS.md 写
  500mm/s（2×）。推荐：**按实测定档**，面板显示实际值；定下来之前不要改代码值。
- **D6**：「只保留两个按钮」的范围是**仅 `#planPanel`**，还是**整页**？
  推荐：仅 `#planPanel`（其余面板是底盘调试工具，超出本任务）。
- **D7**：自动判定失败时，是否允许"人工确认发车区"（下拉 + 二次确认、UI 标注）？
  推荐：**允许**（否则判定边角情形无法继续实测），但必须与自动判定在 UI 上区分并留痕。
- **D8**：`OBST_PLAN_R_MM` 初值取 200 还是 250mm？
  推荐：**250mm**（车半宽 150 + 100 余量），待 §4.3 实测后回填。

## 11. 待实测（每条都给了验证方法与观察数据）

| # | 待测 | 怎么验证 | 看什么数据 |
|---|---|---|---|
| M1 | 复位后"假绿"窗口的真实时长 | 复位 ESP32，脚本每 0.5s 记 `/status` 的 `calibrated/x/y/heading_deg/boot`，持续 60s | `calibrated` 何时变 true；`x/y` 是否突变为 (2250,150)；`/rawlog` 的 `[B] BOOT`/`[M] Auto-calibrate` 时刻 → 定 `BOOT_MUTE_S` |
| M2 | 带航向重播种是否真能"钉住" yaw | 复位后做 `/run {zone:2}`，读前后 `/status` | `yaw` 读数 vs 物理车头（场地基准/量角器），残差应 ≤1° |
| M3 | 障碍框尺寸 ↔ 真实尺寸的关系 | 已知尺寸障碍（90mm 圆柱、450 方块）摆不同距离/角度，各采 30 次 | `w/h` 分布 + 卷尺真值 → 定 `OBST_PLAN_R_MM` |
| M4 | `n` 字段语义（格数还是点数） | 同一目标比对 `-DRADAR_OBST_ACC_EN=1/0` 两种构建的 `n` | 累积模式 `n` 是否 ≈ 格数、单圈模式是否 ≈ 点数 |
| M5 | 稳定"大结构"是否场地固有 | 车静止 30s 采 `radar.obstacles`，与 `PLAN_OBSTACLES` 比对 | 稳定条目及其与静态矩形的位置关系 → §4.5 |
| M6 | 近距障碍的 `dist` 下限与急停阈值 | 障碍逐步移近（450→250mm），看 `dist` 与 confirmed | `EMERGENCY_MM=250` 是否合适（过早起效/太晚） |
| M7 | MaixCAM 时钟能否当 epoch 用 | `ssh` 看 `date` 与 PC 对比 | 决定 `boot.age_s` 是否必须由桥算（本文已按"必须"处理） |

---

## 附录 A：`evaluateRunState` 参考实现（JS，可直接落地）

```js
// ── 真实运行状态判定（纯函数、无副作用；不读 car / 不读按钮 / 不下发命令）──
function norm180(a) { return ((a + 180) % 360 + 360) % 360 - 180; }
const EMERGENCY_MM = 250;

function zoneFromPose(x, y, prevId) {
  const hits = [];
  for (const id of [1, 2]) {
    const z = ZONES[id];
    const tol = (prevId === id) ? ZONE_HIT_MM + ZONE_HYST_MM : ZONE_HIT_MM;
    const d = Math.hypot(x - z.x, y - z.y);
    const half = (id === 1) ? (y <= ZONE_MID_Y) : (y > ZONE_MID_Y);
    if (d <= tol && half) hits.push({ id: id, errMm: d });
  }
  if (hits.length === 1) return hits[0];
  if (hits.length === 2) return { id: null, errMm: null, why: "两区判据同时命中" };
  // 判不出时仍给"最近区距离"供面板提示怎么摆——这不是判定，只是提示
  const d1 = Math.hypot(x - ZONES[1].x, y - ZONES[1].y);
  const d2 = Math.hypot(x - ZONES[2].x, y - ZONES[2].y);
  const near = d1 <= d2 ? { id: 1, d: d1 } : { id: 2, d: d2 };
  return { id: null, errMm: null, nearest: near,
           why: "车心不在任一启停区 ±" + ZONE_HIT_MM + "mm 内（最近为启停区" +
                near.id + "，距离 " + Math.round(near.d) + "mm）" };
}

// radarBlock 由 pollStatus 预填（见 §4.1），本函数只判闸门并组装
function evaluateRunState(status, prev, nowMs, radarBlock) {
  const rs = {
    tsMs: nowMs, ageMs: 0, connected: false, frozenMs: 0,
    pose: { x: 0, y: 0, headingDeg: 0, moving: false },
    calib: {}, zone: { id: null, errMm: null, confidence: "none", reason: "" },
    radar: radarBlock || { hasBatch: false, batchAgeS: null, statCalibrated: false,
                           freshEnough: false, planItems: [], displayItems: [],
                           nearEmergency: false },
    gates: { linkOk: false, poseOk: false, zoneOk: false, radarOk: false, bootOk: false },
    blockers: [], executable: false,
  };
  if (!status || typeof status !== "object") {
    rs.blockers.push("拿不到 /status（轮询失败）");
    rs.zone.reason = "未连接";
    return rs;
  }
  const prevCalib = (prev && prev.calib) || {};
  const prevZone = (prev && prev.zone) || {};

  // ── G1 链路 ──
  const maint = !!(status.serial && status.serial.maintenance);
  const frameAge = (status.serial && status.serial.frame_age_s != null)
    ? status.serial.frame_age_s : null;
  rs.connected = !!status.connected;
  rs.gates.linkOk = rs.connected && !maint;
  if (maint) rs.blockers.push("桥正在烧录 ESP32（串口已让出给 esptool）");
  else if (!rs.connected) rs.blockers.push("未连接/状态帧停止" +
    (frameAge == null ? "" : "（帧龄 " + frameAge.toFixed(1) + "s）"));

  // ── G2/G5 位姿与复位闸门（假绿防护）──
  const zidPrev = (prevZone.id != null) ? prevZone.id : 1;   // 只为取期望发车朝向（两区都是 180）
  const yawExpected = ZONES[zidPrev].heading;
  const yawNow = Number(status.heading_deg);
  const yawErr = norm180(yawNow - yawExpected);
  rs.pose = { x: status.x, y: status.y, headingDeg: yawNow, moving: !!status.moving };

  const boot = status.boot || null;
  const bootSeq = boot ? boot.seq : null;
  const bootAgeS = (boot && boot.age_s != null) ? boot.age_s : null;   // 见 §7 补丁
  const seqChanged = (bootSeq != null && prevCalib.bootSeq != null && bootSeq !== prevCalib.bootSeq);
  const resetDetected = (seqChanged) ||
                        (bootAgeS != null && bootAgeS <= BOOT_MUTE_S) ||
                        !!(prevCalib.resetDetected && !prevCalib.cleared);
  const inMute = (bootAgeS != null) ? (bootAgeS <= BOOT_MUTE_S)
                                    : (seqChanged ? true : !!prevCalib.resetMuted);
  const yawAnchored = Math.abs(yawErr) <= CALIB_TOL_DEG;
  const plantedAfterReset = resetDetected && !inMute && !!status.calibrated && yawAnchored;
  rs.calib = {
    firmwareCalibrated: !!status.calibrated, yawExpected: yawExpected,
    yawNow: yawNow, yawErrDeg: yawErr, yawAnchored: yawAnchored,
    bootSeq: bootSeq, bootAgeS: bootAgeS, resetDetected: resetDetected,
    resetMuted: inMute, plantedAfterReset: plantedAfterReset,
    cleared: resetDetected && plantedAfterReset,          // 供下一帧判定用
  };
  rs.gates.bootOk = !resetDetected || plantedAfterReset;
  rs.gates.poseOk = !!status.calibrated && yawAnchored;
  if (!status.calibrated) rs.blockers.push("固件未标定（calibrated=false）");
  else if (!yawAnchored) rs.blockers.push("yaw=" + yawNow.toFixed(2) +
    "° 与发车朝向 " + yawExpected + "° 差 " + yawErr.toFixed(2) + "°：航向零点未重定义");
  if (!rs.gates.bootOk) rs.blockers.push("检测到 ESP32 复位" +
    (bootAgeS != null ? "（" + bootAgeS.toFixed(0) + "s 前）" : "") +
    "：车位可能是默认播种的启停区1（错 2100mm），必须显式重播种");

  // ── G3 发车区 ──
  const z = zoneFromPose(status.x, status.y, prevZone.id);
  rs.zone.reason = z.why || "";
  if (z.id == null) {
    rs.blockers.push("发车区未确认：" + z.why);
  } else if (z.errMm > ZONE_HIT_MM) {          // 迟滞命中：锁定但必须摆回区内
    rs.blockers.push("车心离启停区" + z.id + " 中心 " + Math.round(z.errMm) +
                     "mm（需 ≤" + ZONE_HIT_MM + "mm，已是迟滞锁定）");
  } else {
    rs.zone.id = z.id; rs.zone.errMm = z.errMm;
  }
  // 置信度按 §2.5 的规则，顺序不能换：
  //   1) zone 判不出（z.id == null）        → none（绝不猜）
  //   2) 链路/位姿/复位任一不过            → low（zone 仅供显示，不授权发车）
  //   3) 迟滞命中（errMm > 300）           → low（要求摆回区内）
  //   4) errMm ≤ 150 → high；≤ 300 → medium
  const hardGates = rs.gates.linkOk && rs.gates.poseOk && rs.gates.bootOk;
  if (z.id != null) rs.zone.id = z.id;
  if (z.id == null) { rs.zone.confidence = "none"; rs.zone.id = null; }
  else if (!hardGates || z.errMm > ZONE_HIT_MM) rs.zone.confidence = "low";
  else rs.zone.confidence = (z.errMm <= ZONE_GOOD_MM) ? "high" : "medium";
  rs.zone.radiusRuleMm = (z.errMm > ZONE_HIT_MM) ? (ZONE_HIT_MM + ZONE_HYST_MM) : ZONE_HIT_MM;
  const hardOk = hardGates && z.id != null && z.errMm <= ZONE_HIT_MM;

  // ── G4 雷达（不阻断真实运行，只标黄）──
  rs.gates.radarOk = !!(rs.radar.hasBatch && rs.radar.statCalibrated && rs.radar.freshEnough);
  if (!rs.gates.radarOk) rs.blockers.push("雷达数据不可用（本次规划只用静态场地几何）");
  if (rs.radar.nearEmergency) rs.blockers.push("近距障碍（≤" + EMERGENCY_MM + "mm），请勿发车");

  rs.executable = hardOk && rs.zone.confidence !== "none" && !rs.radar.nearEmergency;
  return rs;
}
```

## 附录 B：给实现者的最小改动顺序（建议）

1. 抽常量 `ZONES/ZONE_*/YAW_TOL_DEG/CALIB_TOL_DEG/BOOT_MUTE_S/RADAR_TTL_S/EMERGENCY_MM`（顶部）；
2. 实现 `norm180/zoneFromPose/evaluateRunState`（纯函数，先不接 UI）；
3. 改 `pollStatus`：调用 `evaluateRunState`，把 `planItems` 喂给规划用的 `obstacles`，
   `displayItems` 只进 `drawRadar`（拆开显示与规划）；
4. 替换 `#planPanel` 的 HTML（§5.2），删 §5.2 表里"删除"行的 DOM 与对应函数；
5. `planInit` 重写为：绑定 `simBtn`/`runRealBtn`/`planToggle`，删
   `startZoneBtn`/`placeBtn`/`obsCount` 的监听；
6. `startSim` 改成消费 `buildPlan(rs)` 并渲染 `#wirePreview`；`dispatchWhole` 改名
   `dispatchReal`，首行加闸门与 `zone.id` 检查；
7. `renderRunState`：三徽标 + `#zoneInfo` + `#srcInfo` + `#runHint` + 按钮禁用（§5.5/§6.1）；
8. 画布：启停区描边（§5.6）、障碍框尺寸与 `(bbox)` 标注（§4.3）、图例文案（§4.4）；
9. 按 §8.1 跑离线验收，再按 §8.2 实机逐步验证（先直线、再整条）。

**改动规模预估**：`web/index.html` 内约 −120 行 / +260 行；不涉及其它文件
（§7 的桥补丁可选，一行）。
