# 避障集成 A：感知-决策分层与数据通路设计

> 规划案（docs/new/）。本文只设计**分层归属 + 数据通路 + 帧/端点契约 + 时效 + 降级**，
> 不设计规划算法本身（B：`docs/new/避障集成-B-规划算法设计.md`）与面板 UI（C：`docs/new/避障集成-C-界面与运行状态设计.md`）。
> 标签约定：**【现状事实】**＝读代码/实测得到的现状；**【本设计】**＝本文给出的方案；**【待用户决策】**；**【待实测】**（附"怎么验证、看什么数据"）。
> 所有【现状事实】均标注了文件与行号，可直接复核。

---

## 0. 一页结论（TL;DR）

| 问题 | 结论 | 依据 |
|---|---|---|
| **谁算**（点云→障碍） | ESP32 固件 `radar_obst.cpp`，维持现状不动 | 【现状事实】地图唯一维护者红线；点云→场地系只有 `map.cpp` 有外参 |
| **谁决策**（建图/选路/重规划） | **底盘 MaixCAM #1 桥进程内的 Python 规划器**（新增 `app/planner.py`） | 【本设计】§3 |
| **前端 web 干什么** | **只显示 + 本地模拟 + 触发**，不参与实时回路 | 【本设计】§3.3；【现状事实】现在规划在 JS 里（`web/index.html` 774–999）与"MaixCAM=决策核"冲突 |
| **谁执行** | ESP32 `nav/`，维持现状不动 | 【现状事实】`docs/软件系统设计.md` §一/§二 |
| **要不要新增串口帧** | **不新增**。0x2C/0x2D 字段够用，带宽只占 4.6% | 【本设计】§4.6 |
| **障碍数据走哪条路** | 复用现成的 `GET /status.radar`（桥内存快照），新增 `GET /plan`、`POST /plan/eval` | 【本设计】§4.4 |
| **决策周期** | 200ms 采样、**默认只在段边界（车已停稳）重规划**；行驶中只做"走廊被侵入→0x02 STOP" | 【本设计】§5.2 |
| **车速硬约束** | `ROUTE_SPEED=1000mm/s` 下"感知→决策→停车"物理上做不成（制动包络 >1000mm）；**要动中避障必须先降到 ≤300mm/s** | 【本设计】§5.4，算式见该节 |
| **安全侧默认** | 雷达未标定 / 数据过期 / 点云空 → **拒绝真实运行（403）**，不静默放行 | 【本设计】§6 |

---

## 1. 范围

**覆盖**：分层归属定案；ESP32↔桥↔web 的数据通路与契约；帧/端点字段；带宽账；实时性与障碍时效；失败降级矩阵；一页数据流图；"本次不做"的边界；验收判据。

**不覆盖**：节点膨胀半径/封点规则/重规划算法/Dijkstra 改造（B）；web DOM 改造与发车区判定（C）；任何固件代码改动。

---

## 2. 【现状事实】现状盘点（决定分层的前提）

### 2.1 已有的三段处理链

| 环节 | 位置 | 现状 |
|---|---|---|
| 点云 → 场地系障碍物 | ESP32 `src/radar_obst.cpp` | 每 `RADAR_OBST_PERIOD_MS=200`ms 一节流：取最新整圈 → 近场剔除 → 跳变聚类 → 累积栅格连通域 → 最多 `RADAR_OBST_MAX_REPORT=4` 条 |
| 障碍 → 语义快照 | 桥 `app/bridge.py` `_on_report()` | 把 0x2C/0x2D 合成 `self.radar`，`snapshot()` 加 `age_s` 输出到 `GET /status.radar` |
| 障碍 → 画面/规划 | 前端 `web/index.html` | 只画（`drawRadar()`，697–739）；规划器整套在 JS 里（774–999 + 1082–1219） |

### 2.2 链路与频率实数（复核过的值）

| 量 | 值 | 出处 |
|---|---|---|
| 串口 | USB CDC，桥以 `SERIAL_BAUD=115200` 打开 | `app/params.py:14,18` |
| 状态帧 0x05 | 15B/帧，`ODOM_PERIOD_MS=100` → **150 B/s** | `src/config/nav.h:137`、`src/map.cpp:236` |
| 障碍帧 0x2C | 15B/条，每批 ≤4 条 → 最多 **60 B/批** | `src/radar_obst.cpp:372` |
| 统计帧 0x2D | 15B/批 → **15 B/批** | `src/radar_obst.cpp:386` |
| 障碍批周期 | `RADAR_OBST_PERIOD_MS=200`ms → 5 批/s | `src/config/radar_obst.h:86` |
| 雷达单圈 | duty 10% → ~6.5Hz、411 点/圈（单点最坏等待 154ms） | `src/devices/x3_lidar/x3_lidar.h:69–79` |
| 采样率 | 恒定 ~4050 点/s（硬约束，不是可调项） | 技术债 §9.30/§9.31 |
| NAV 控制环 | `NAV_CTRL_PERIOD_MS=50`（20Hz） | `src/config/nav.h:30` |
| 到位判定 | 位置死区 5mm、航向死区 0.2°、稳定确认 200ms | `src/config/nav.h:38,107,132` |
| 车速 | 前端规划器下发 `ROUTE_SPEED=1000`mm/s；`/move` 默认 500 | `web/index.html:833`、`app/params.py:20` |
| 桥状态轮询 | web `setInterval(pollStatus, 500)`（2Hz） | `web/index.html:1774` |
| 显示保持 | `RADAR_HOLD_MS=1200`（**只影响显示**，不进规划） | `web/index.html:419` |

### 2.3 三个必须先钉掉的现状问题（都与我这份设计直接相关）

**P1｜桥会发布"半个批次"，障碍会瞬态消失。**
`bridge.py:266–286`：收到 0x2C 的 `idx==0` 就清空并重建批次，**每收到一条 0x2C 就立刻重发 `self.radar`**；只有 0x2D 到达时才算收尾。因此 5Hz 轮询 `GET /status.radar` 的消费者可能看到**某一批的前 1~3 条**（子集）。
- 对显示无害（1.2s 保持兜住）；
- **对避障是危险信号**：把"子集"当"全集"会把消失的障碍判成"已清除"。
- 【本设计】要求快照暴露 `complete` 标志（§4.3），规划器**只消费 complete 批次**。

**P2｜规划器在前端，掉线行为不可控。**
`web/index.html` 的 `dispatchWhole()`/`dispatchNextLeg()`（1160–1195）是"一次 HTTP 丢一整条/一整段"，浏览器关掉不影响已下发的那条 `/run`；但"下一段要不要发、要不要改道"完全依赖页面活着、且依赖 2Hz 轮询的 JS 状态。这与"底盘 MaixCAM = 决策核"（`docs/软件系统设计.md` §二）不符。

**P3｜`/status.radar.stat` 没有雷达视向字段。**
`web/index.html:696` 的注释列了 `radar_heading_deg`，但固件 0x2D 实际只发 `rx,ry,blind,pts,rej,ncls,flags`（`radar_obst.cpp:386–394`），`protocol.py:224–231` 也只解析这些。**注释与实现不一致**，属文档噪声；本次不新增该字段（前端也不需要，见 §4.6）。

---

## 3. 【本设计】分层归属定案

### 3.1 三层职责表（谁算 / 谁决策 / 谁执行）

| 层 | 承担者 | 输入 | 输出 | 周期 | 掉线后果 |
|---|---|---|---|---|---|
| **L-感知**（算障碍） | ESP32-S3 `radar_obst.cpp` | 雷达点云 + `map.cpp` 位姿 | 0x2C/0x2D 场地系障碍 | 200ms（5Hz） | 串口断 → 桥 `connected=false` → 禁运动 |
| **L-决策**（建图/选路/重规划） | **底盘 MaixCAM #1 桥进程内 `app/planner.py`** | 桥快照（0x05 位姿 + /status.radar 障碍）+ 静态场地几何 | 可执行 step 序列（turn/move 目标点） | 200ms 采样，段边界决策 | 桥挂 → 车走完当前段后由 NAV 看门狗兜底（§6.4） |
| **L-执行**（轨迹/闭环/安全网） | ESP32-S3 `nav/` + `exec/` | 0x07/0x08/0x01/0x04 目标 | NAV 速度闭环、ARRIVED、看门狗 | 20Hz 控制 | 固件挂 → 心跳三层 + 空闲自愈（现状） |
| **L-呈现/触发** | 前端 web | `GET /status`、`GET /plan` | 画面、按钮 | 2Hz 显示 | 关页面零影响（不在回路） |

### 3.2 为什么决策不放在前端 JS

| 论据 | 具体到行为 |
|---|---|
| **不在实时回路** | 浏览器标签页会被节流/休眠（后台 tab 的 `setInterval` 可被压到 ≥1s 甚至冻结）。决策周期需要稳定 200ms 级。 |
| **掉线即失能** | 关页面/断 WiFi 后 `dispatchNextLeg()` 永远不会被调用 → 车跑完当前段就停在半路。 |
| **状态源二义** | 前端必须自己维护一份"规划状态"（`exec`/`execCursor`/`obstacles`，`index.html:847–858`），与桥快照重复且会漂移；刷新页面即丢失进度。 |
| **不可被脚本/其他消费者复用** | `script/` 下的实机脚本、以后的任务状态机都在 MaixCAM 侧，前端算的路径它们拿不到。 |
| **红线冲突** | AGENTS.md：底盘 MaixCAM #1 = 决策核。规划器在浏览器里等于决策核在 PC 浏览器上。 |

**保留前端合理职责**：画地图/写标签/播预演动画（纯 UI，不需要自己算）；把用户的"模拟运行"/"真实运行"意图变成一次 HTTP 调用。**前端不再复刻规划逻辑**——模拟也走桥的 `POST /plan/eval`（§4.4.2），避免「两份实现漂移」这种经典事故；前端只负责把返回的 `steps` 播成动画。

### 3.3 为什么决策也不放在 ESP32

- RAM/Flash 紧张、无文件系统式迭代便利（累积栅格 20mm 已经吃掉 33.4% RAM，技术债 §9.31）；
- 规划是"任务级"行为（要跨段、要跟任务状态机/航点表对齐），归属决策核才一致；
- 固件里已有的 20Hz `nav_tick()` 是**执行闭环**，不该被 5Hz 的建图/选路打扰；
- 因此**本轮固件零改动**。若日后确实需要「固件内前方 250mm 硬底急停」这类局部兜底，那属于**安全网**（`src/config/safety.h` / `src/exec/`），不是避障决策，应另立设计，不在本方案内。

### 3.4 落地形态（推荐 = A1）

| 选项 | 描述 | 评价 |
|---|---|---|
| **A1（推荐）** | 规划器作为**桥内模块** `app/planner.py`，与 `bridge.py` 同进程，直接读快照、直接调 `sequence.run_sequence()`，**不经过 HTTP** | 延迟最低（省一次 HTTP 往返 + JSON）、与调试桥同生命周期、`/status` 已经在那里 |
| A2 | 独立的常驻进程/独立 app（严格把"决策核"与"调试桥"分开），两者经本地 HTTP 通信 | 架构更干净，但多一份部署/守护/端口；**当桥重启时决策核与执行链会脱节**，本轮不值得 |
| A3 | 维持在前端 JS | **否决**，理由见 §3.2 |

【本设计】**选 A1**。约束：`planner.py` 只允许读 `bridge.snapshot()`、只允许经 `sequence.run_sequence()` 下发，**不自己解析串口帧、不自己维护位置**（把红线写进代码注释与 code review 清单）。

---

## 4. 【本设计】数据通路与契约

### 4.1 通路一：ESP32 → 桥（**不改帧**）

| 帧 | 线上字节 | 字段（大端） | 频率 | 备注 |
|---|---|---|---|---|
| `0x2C` 障碍 | 15B（`AA 0D FE 2C` + 11） | `idx u8` / `x i16` mm / `y i16` mm / `w u8` cm / `h u8` cm / `n u8` / `dist u16` mm / `flags`(bit0=本批最后·bit1=多圈确认) | 每批 ≤4 条 | x/y 均为**场地系质心**；`dist`=到**车中心**最近距离 |
| `0x2D` 统计 | 15B | `rx i16`/`ry i16` 雷达场地系位置 / `blind u8`×10mm / `pts u16` / `rej u16` / `ncls u8` / `flags`(bit0=已标定·bit1=本批结束) | 每批 1 条 | `kept = pts - rej`（桥端推导，`protocol.py:230`） |

**必须遵守的语义（写入规划器注释）**：

1. `w/h` 是**点云包围盒的最小外接矩形**，实测 90mm 靶只有 **10~20mm**（技术债 §9.30/§9.31）。**不得当物体真实尺寸用**；避障一律用固定膨胀半径（B 的取值域）。
2. `blind_mm`（现 450）以内的**任何方向**都可能是"没看见"而不是"没有"——特别是：`RADAR_OBST_MIN_MM=250` 的硬底意味着 **<250mm 一律不上报**。
3. 上报条数被 `RADAR_OBST_MAX_REPORT=4` 截断；`ncls > len(obstacles)` 时**存在未上报障碍**，必须按"未知"处理（§4.3 `truncated`）。
4. 障碍位置准（实机残差 8mm）；**空批 ≠ 无障碍**（可能雷达离线/被遮挡，见 §6.2）。

### 4.2 通路二：桥内部（快照 = 唯一真相源）

现有：`bridge.snapshot()`（`bridge.py:362–398`）返回 `{x,y,heading_deg,moving,calibrated,connected,serial,cmds,radar,last_arrived,boot,gyro_scale,events,raw,uptime_s}`。

【本设计】规划器**只允许**通过 `snapshot()` 取数；禁止直接读 `bridge.status`/`bridge.radar` 内部字段（避免绕过锁与 age 计算）。

### 4.3 通路三：桥 → web（`GET /status`，复用 + 最小扩字段）

`/status.radar` 现有结构（`bridge.py:373–377`）：

```json
{ "obstacles": [{"idx":0,"x":1842,"y":1838,"w":10,"h":15,"n":3,"dist":578,"confirmed":true}],
  "stat": {"radar_x":2075,"radar_y":2175,"blind_mm":450,"points":411,"rejected":160,
           "kept":251,"clusters":2,"calibrated":true},
  "age_s": 0.09 }
```

【本设计】**只新增 4 个派生字段**（不改任何串口帧、不改已有字段语义）：

| 新字段 | 类型 | 定义 | 为什么必须 |
|---|---|---|---|
| `radar.complete` | bool | 最近一次`0x2D`收尾后收到的批次是否完整（`stat != null`） | 解决 P1：规划器只消费 complete 批次 |
| `radar.batch_seq` | int | 桥侧自增，每收到 `idx==0` 或收尾 `0x2D` 时 +1 | 让规划器判"换了新批"、做消失迟滞 |
| `radar.obstacle_count` | int | `len(obstacles)` | 便于 web/脚本一行判空 |
| `radar.truncated` | bool | `stat.clusters > obstacle_count` | 上报被 `MAX_REPORT=4` 截断 ⇒ 有未知障碍 |

同时【本设计】规定：`radar` 在 `boot`（ESP32 复位）时置 `null`（**现状已是如此**，`bridge.py:290`），前端/规划器必须处理 `null`。

### 4.4 通路四：桥 → 协商与下发（新增 2 个端点，复用 1 个）

#### 4.4.1 `GET /plan`（只读：拿"如果现在就跑，计划是什么"）

```json
{
  "ok": true,
  "plan_id": "3f9c1a7b",          // = sha1(zone|进度|位姿桶|障碍集) 前 8 位
  "feasible": true,
  "degraded": false,               // 数据未标定/不新鲜/被截断时 true（只读接口如实标注，不假装正常）
  "reason": null,                  // 不可行时："必达点被切断" / "障碍包围无人区" / ...
  "inputs": {
    "zone": 2, "car": {"x":2250,"y":2250,"heading_deg":180.0,"calibrated":true},
    "radar_age_s": 0.09, "radar_complete": true, "radar_truncated": false,
    "obstacles_used": [{"x":1842,"y":1838,"r_expand":175,"source":"radar"}],
    "static_blocks_used": 8                       // 静态场地几何条目数
  },
  "steps": [{"turn":180},{"move":[2250,775]},{"turn":90},{"move":[775,775]}],
  "legs": [{"label":"原料区","steps":[...]}, ...],
  "generated_at": 1759750000.12
}
```

- **只读、无副作用、可任意频率调用**（web 2Hz 轮询 plot 也无所谓）。
- `plan_id` 的用途见 4.4.3：把"前端看到的计划"和"实车将要执行的计划"绑在一起。
- 【本设计】`/plan` 的算法必须与"模拟运行"**同一份代码**（前端不再复刻规划逻辑，见 §4.4.2）。

#### 4.4.2 `POST /plan/eval`（模拟运行：真数据、零动作）

请求：`{"zone":2, "from":{...可选覆盖起点...}, "obstacles":[...可选覆盖障碍...], "static":true}`
响应：与 `GET /plan` 同构 + `"simulated": true`。

- **语义**：用户点"模拟运行" → 前端调本端点 → 桥用**当前真实快照**（含真实雷达障碍）算一遍 → 前端只负责把返回的 `steps` 播成动画。
- 关键点：**"按真实情况来"这条需求在数据侧就满足了**——模拟用真障碍、真实发车区（C 负责判定），不再有"随机障碍"（`randomObstaclePosition()`，`index.html:863` 删除）。
- **零动作保证**：`/plan/eval` 内部**不允许**调用 `bridge.send()`。实现上做成 planner 的纯函数入口，写测试断言"本端点执行前后 `bridge.cmds.sent` 不变"。

#### 4.4.3 `POST /run`（真实运行：**复用现有契约 + 加一个可选守卫**）

现有契约（`httpd.py:202–226`）：`{zone, steps[], reset?, heading_deg?, speed?}` → `sequence.run_sequence()`，返回 `{ok, steps[], elapsed_s, failed_step, error}`。

【本设计】新增**可选**字段，向后兼容 `script/*.py` 与旧页面：

| 字段 | 类型 | 语义 |
|---|---|---|
| `plan_id` | string，可选 | 若提供：桥在**下发前**用当前快照重算 `plan_id`；不一致 → **409 + reason + 新 plan**，**不下发任何命令**（防"拿旧计划发实车"） |
| `source` | string，可选 | `"web"`/`"planner"`/`"script"`，只进日志与响应回显 |
| `max_obstacle_age_s` | float，可选 | 覆盖默认时效阈值（§5.2）；缺省用 `PLAN_FRESH_S=0.5`（超过即判 STALE → 拒绝） |

**不提供 `plan_id` 时行为完全不变**（纯脚本仍可裸发 steps）——这是兼容红线。

#### 4.4.4 并发契约（必须实现）

【现状事实】桥有 `_cmd_lock` 串行化**单条命令**（`bridge.py:13,306`），但**没有序列级锁**：两个并发 `/run` 会交错下发 turn/move，把彼此的 ARRIVED 等串。
【本设计】：
1. 加 `sequence.SEQ_LOCK`（`threading.Lock`）；`POST /run` 抢不到 → **409 `{"error":"已有序列在执行"}`**，不排队。
2. 规划器 tick 在 `SEQ_LOCK` 被占用期间**只读不写**（只更新"待执行计划"，不发命令）。
3. `POST /stop` **不加锁**（急停必须能插队），语义仍为现状：清队列、不发 ARRIVED；正在跑的 `/run` 会因等不到 ARRIVED 而中止并如实回报。

### 4.5 通路五：桥 → ESP32 的命令（不改）

沿用现状：`0x06` 带航向标定（`/run` 入口）、`0x08 TURN_TO`、`0x07 MOVE_TO`、`0x02 STOP`。规划器产出**只允许**这三种（+复位标定），**不得**产出 `0x01/0x04`（相对移动，会让"已标定位姿"的语义变模糊）。这与 `buildExec()` 现在的产出（`toRunSteps()`，`index.html:1146`）一致。

### 4.6 带宽账（115200 口径 + 实测口径两条）

**下行（ESP32 → 桥）稳态**：

| 项 | 计算 | B/s |
|---|---|---|
| 0x05 状态帧 | 15B × 10Hz | 150 |
| 0x2C 障碍（满载 4 条） | 4×15B × 5Hz | 300 |
| 0x2D 统计 | 15B × 5Hz | 75 |
| ACK（4B/条，命令 ~1/s） | 4B × 1Hz | 4 |
| **小计** | | **≈ 529 B/s** |
| 可用带宽（8N1，115200） | 115200/10 | **11520 B/s** |
| **占用率** | 529/11520 | **4.6%（余量 ≈ 10.99 KB/s）** |

**同一链路上还有 printf 日志**（`raw_lines`）：`[R] X3 …` 每 2s 约 120B（≈60 B/s，`main.cpp:406`）、`[Z]` 轮询行、`[M]` 状态行。按 200 B/s 粗留，仍只用到 ~6.3%。**结论：避障数据通路在带宽上完全没有压力，不需要压缩、不需要抽帧。**

**上行（桥 → ESP32）**：`0x08` 10B、`0x07` 14B、`0x02` 4B，一条完整路径 30~40 步 ≈ 500B/趟，可忽略。

**HTTP 侧（不占串口带宽，但占 MaixCAM 网络/CPU）**：`/status` JSON ≈ 1.2~2KB（`events` 40 条 + `raw` 150 行是大头，`bridge.py:378–379`）。web 2Hz → **3~4 KB/s**，WiFi 无压力。
- 【本设计】建议（非必须）：给 `/status` 加 `?lite=1` 只回状态/雷达、不回首事件与日志，供规划器与面板高频轮询用，把单次响应压到 **<600B**。

**【待实测】带宽口径核对**（USB CDC 通常忽略波特率）：
- 怎么做：车静止、雷达正常，读 `GET /status` 的 `raw.bytes` 与 `serial.frames`，隔 60s 再读一次做差。
- 看什么：`Δraw.bytes/60`（下行实际字节率）、`Δframes`（帧率，应 ≈ 10Hz 状态 + 5 批/s）。
- 判据：`Δraw.bytes/60` 与 529 B/s 同量级 → 按 115200 计账成立；若远高（USB CDC 真带宽），则带宽从来不是约束，**文档仍按 11520 B/s 保守计账**。

---

## 5. 【本设计】实时性与障碍时效

### 5.1 端到端延迟链（逐段给数，能测的都标了"待实测"）

| # | 环节 | 时长 | 依据 |
|---|---|---|---|
| 1 | 障碍进入激光束 → 该点被采到 | 0 ~ 154ms（duty10%，6.5Hz/圈） | `x3_lidar.h:77` |
| 2 | 整圈完成（最后一束）→ core0 解析发布 `x3_scan_t` | **待实测**（估计 <20ms） | 无实测数据 |
| 3 | `radar_obst_tick` 取到该整圈 | 0 ~ 200ms（200ms 节流，平均 100ms） | `config/radar_obst.h:86` |
| 4 | 聚类计算（qsort 411 点 + 连通域 15625 格） | **待实测**（估计 5~20ms） | 无实测数据 |
| 5 | 串口送出 75B | 75×10/115200 ≈ 6.5ms（+USB CDC 缓冲，待实测） | 计算值 |
| 6 | 桥 reader 切帧 + 收尾（0x2D） | <5ms | 纯 Python 微秒级/字节，量级判断 |
| 7 | 规划器 tick 采样 | 0 ~ 200ms（5Hz tick） | 本设计 |
| 8 | 建图 + Dijkstra(5×5) + 生成 steps | <5ms | 规模极小 |
| 9 | 下发 → `nav_tick` 生效 | 0 ~ 50ms | `NAV_CTRL_PERIOD_MS=50` |
| **合计（P50）** | | **≈ 200 ~ 300ms** | |
| **合计（P95，待实测确认）** | | **≈ 450ms** | |

**验收目标**：静止状态下 `/status.radar.age_s` 的 P95 **< 0.35s**；端到端（1+2+3+4+5+6）P95 **< 0.5s**。

### 5.2 障碍 age 容忍度（分级，写死初值）

| age_s | 判定 | 用途 |
|---|---|---|
| `< 0.5` | **FRESH** | 可参与建图、可用于"前方无障碍"结论 |
| `0.5 ~ 1.0` | **STALE** | 只允许"保守"用途：障碍仍按存在处理（**只加不减**）；**禁止**据此判定障碍消失 |
| `> 1.0` | **EXPIRED** | 视为没有有效障碍信息 → §6.3 |

初值常量（桥 `params.py` 新增）：
```python
PLAN_TICK_MS      = 200     # 规划器采样周期
PLAN_FRESH_S      = 0.5     # 新鲜窗
PLAN_EXPIRE_S     = 1.0     # 过期窗（>此值禁"无障碍"结论）
PLAN_CLEAR_BATCHES= 3       # 障碍"消失"需连续 3 个 complete 批次确认（600ms 迟滞）
PLAN_CORRIDOR_MM  = 400     # 走廊带宽（= 车道宽，待 B 定稿）
```

### 5.3 决策周期与 NAV 20Hz 的关系（**分层：慢环决策、快环执行**）

- ESP32 `nav_tick()` 20Hz 是**执行闭环**，它的输入是"一个目标点 + 速度"，不是路径。**规划器绝不介入 20Hz 环**（介入会造成目标抖动 → 航向环正反馈，`NAV_LAT_SPEED_CAP_MM_S` 那条 1000mm/s 蟹移失稳就是这么来的）。
- 规划器 5Hz 采样、**只在段边界决策**：`sequence.run_sequence()` 每条 step 等 ARRIVED 才发下一条（`sequence.py:143`），因此"段边界"天然是**车已停稳**的时刻（到位稳定 200ms，`NAV_ARRIVE_SETTLE_MS`）。
- 行驶中规划器**只做一件事**：判"计划走廊是否被新障碍侵入"，是 → 立刻 `POST /stop` 语义（内部直接 `bridge.send(STOP)`）。**不改目标、不重发 move**——半路改目标 = 让 NAV 中断当前段，会与看门狗/互锁打架。

### 5.4 **车速硬约束（本文最重要的一条量化结论）**

**制动距离**（`NAV_DECEL_MM_S2=800`，`config/nav.h:88`；该值是标定参数，非实测极限，**待实测**）：
`d_brake = v² / (2a)`

| 车速 v | 制动距离 | 反应窗（取 0.4s 链路） | 停车包络 | 雷达硬底 250mm 内是否可救 |
|---|---|---|---|---|
| 1000 mm/s（现值 `ROUTE_SPEED`） | **625mm** | 400mm | **1025mm** | ✗ 不可能 |
| 500 mm/s（`/move` 默认） | 156mm | 200mm | 356mm | ✗ 边际不可靠 |
| 300 mm/s | 56mm | 120mm | **176mm** | ✓ 可救（余量 74mm） |
| 1800 mm/s（`NAV_MAX_SPEED`） | 2025mm | 720mm | 2745mm | ✗ 绝无可能 |

**结论（可直接落到实现）**：
1. **`ROUTE_SPEED=1000` 与"动中避障"互斥**。1000mm/s 下从"看见"到"停住"要 1m 以上，而车道只有 400mm。
2. 【本设计】默认策略 = **静态快照 + 段边界重规划**（车停稳时才决策）→ **1000mm/s 可以保留**，因为决策发生在速度为 0 的时刻。
3. 【本设计】若用户要求"行驶中遇到障碍能停下来"→ **`ROUTE_SPEED` 必须 ≤ 500，推荐 300**（且要 §10 实测真实制动位移后再定稿）。
4. 紧急停车的兜底仍保留 `0x02 STOP`（`exec/` 全机急停），但**它的有效性受上表约束**，不要把它当成"必然停住"。

---

## 6. 【本设计】失败与降级矩阵（全部安全侧）

| # | 情形 | 判定依据（可编程） | 静止时行为 | 行驶中行为 |
|---|---|---|---|---|
| 6.1 | **雷达未标定** | `radar.stat.calibrated == false` 或 `radar == null` 或 `status.calibrated == false` | **拒绝真实运行**：`POST /run` → 403 + `error:"雷达未标定，避障不可用"`；`/plan` 仍可回静态几何计划，但必须标 `degraded=true`（`feasible` 由「能否走通」决定） | 立即 `0x02 STOP` |
| 6.2 | **点云空/雷达离线** | `stat.points == 0` 或 `stat.kept == 0` 连续 **3 批（600ms）** | 视为"雷达失效"，**不得**当作"无障碍"；拒绝真实运行 | 立即 `0x02 STOP` |
| 6.3 | **`/status.radar` 过期** | `radar.age_s > PLAN_EXPIRE_S(1.0)` | 拒绝真实运行（403，`hint` 指向 /rawlog） | 立即 `0x02 STOP` |
| 6.4 | **桥进程掉线/重启** | 前端 `GET /status` 失败；或 `serial.frame_age_s > STATUS_TTL_S` → `connected=false` | 前端只显示、禁发命令（现有行为） | 车走完**当前段**后停：段内是 ESP32 本地闭环；此后无人发下一条 → NAV 看门狗 reason=2 兜底（**15s，待实测**） |
| 6.5 | **ESP32 复位（BOOT 0x0A）** | `status.boot` 时间戳变化 | 桥已置 `calibrated=false`、`radar=null`（现状，`bridge.py:287–294`）→ 禁运动 + 前端显式提示"需重新标定" | 与 6.4 同（复位即丢队列） |
| 6.6 | **障碍被截断** | `radar.truncated == true` | **降级规划**：把未上报的簇按"存在但未知位置"处理 → 保守膨胀/拒绝走未验证走廊（策略由 B 定稿）；至少不得输出"走廊清空" | 同左（不据此判定清空） |
| 6.7 | **半个批次** | `radar.complete == false` | **不消费**该批次，用上一 complete 批次 + age 判定 | 同左 |
| 6.8 | **串口维护态（桥内烧录）** | `serial.maintenance == true` | 一切命令 503（现状） | 不能发命令 → 相当于 6.4 |
| 6.9 | **互锁拒绝** | `/run` 返回 403 且 `error` 含"未标定"或 ACK=0 | 如实显示错误，不重试、不静默 | — |

**贯穿原则**：
- **安全侧默认是"不知道就不走"**：未标定/过期/空点云一律拒绝下发，而不是"没看到障碍就当没有"。
- **只加不减**：`STALE` 障碍只能让计划更保守，绝不能让计划更乐观。
- **消失需要证据**：`PLAN_CLEAR_BATCHES=3` 个连续 complete 批次。
- **绝不自动续跑**：桥重启/ESP32 复位后必须由人再点一次"真实运行"（与 C 的面板需求一致）。

---

## 7. 一页数据流图

```
        ┌──────────── 场地：障碍物 / 静态几何(4×450块 + 暂存/粗加工/原料/二维码) ────────────┐
        └───────────────────────────────┬────────────────────────────────────────────────┘
                                        │ 905nm 激光（X3，4050 点/s 恒定；duty10% ≈6.5Hz/圈，411 点/圈）
                                        ▼
╔════════════════════════════ ESP32-S3 ── 唯一地图维护者 ────────────────────────────────╗
║ devices/x3_lidar（core0 解析整圈） ──► x3_scan_t                                       ║
║ map.cpp：外参(175,−75)/β0=180.05° ──► map_radar_to_field()  ← 只有这里有坐标系          ║
║ radar_obst.cpp：近场剔除 → 跳变聚类 → 20mm 栅格累积 → 连通域 → 按距离取前 4            ║
║   每 200ms：0x2C×N(≤4) + 0x2D   ≈75B/批                                                ║
║ nav/nav.cpp：20Hz 速度闭环 ← 0x07/0x08 ←── 0x02 STOP（全机急停，exec/）                ║
╚═══════════════════════════════════════╤════════════════════════════════════════════════╝
                                        │ USB CDC 115200（唯一链路）
                                        │ 下行实测口径 ≈529 B/s = 4.6%（余量 10.99 KB/s）
                                        ▼
╔═════════════════ MaixCAM #1 底盘桥（决策核的落地载体）═════════════════════════════════╗
║ app/bridge.py  reader：切帧 → snapshot()【唯一真相源：位姿 0x05 / 障碍 0x2C/0x2D】     ║
║                                                                                        ║
║ app/planner.py 【本设计新增，5Hz】                                                     ║
║   ├─ 时效门：complete? age? calibrated? truncated?      ──否──► 降级/拒绝(§6)          ║
║   ├─ 建图：静态 PLAN_OBSTACLES ⊕ 真实障碍(固定膨胀)                                    ║
║   ├─ 选路：5×5 节点图 + Dijkstra（算法细节见 B）                                        ║
║   └─ 产出：steps[{turn}|{move}] + plan_id                                              ║
║        │                                                                               ║
║        ├─ 段边界（车已停稳）→ 重规划 → sequence.run_sequence()（进程内直调，不走 HTTP）║
║        └─ 行驶中仅监视：走廊被侵入 → bridge.send(0x02 STOP)                            ║
║                                                                                        ║
║ app/sequence.py：逐条下发、等 ARRIVED、失败即中止（现状，加 SEQ_LOCK 串行化）          ║
║ app/httpd.py：GET /status(.radar)  GET /plan  POST /plan/eval  POST /run  POST /stop   ║
╚═══════════════════════════════╤════════════════════════════════════════════════════════╝
                                │ HTTP :8080（WiFi）
                                │ 显示 2Hz / 触发 事件驱动
                                ▼
        ┌───────────── 前端 web（只显示 + 模拟 + 触发；不在实时回路）─────────────┐
        │ 画：车/静态几何/真实雷达障碍(age 明示)/计划                              │
        │ 「模拟运行」→ POST /plan/eval（真数据、零动作）→ 本地播动画              │
        │ 「真实运行」→ POST /run(plan_id)（桥重算校验，不符即 409 拒绝）          │
        └─────────────────────────────────────────────────────────────────────────┘

红线：位置/坐标换算只在 ESP32 map.cpp；桥/web 只读快照、只下发目标/标定值。
      规划只在桥内；web 的规划逻辑只服务"模拟运行"预览，不参与实车下发。
```

---

## 8. 本次不做的边界（明确写死，防扩散）

1. **不改任何串口帧**（0x2C/0x2D/0x2D 字段不动，不新增 0x2E）。
2. **不做固件侧避障/局部避障**（不引入 DWA/VO/势场，不做"固件内前方走廊查询"）。
3. **不做动态障碍跟踪/预测**（赛时障碍不动；技术债 §9.31 已实测凸目标不生长）。
4. **不做障碍尺寸/形状估计**（实测不可靠：90mm 靶只有 10~20mm 框）。
5. **不做桥掉线后的自主恢复/自动续跑**。
6. **不做多车协同/对手车建模**。
7. **不改 web 的 DOM/按钮布局**（属 C）。
8. **不调雷达硬件参数**（duty 已定 10%；"提高点密度"两条路线已实测否决）。
9. **不改 NAV/互锁/急停的既有语义**。

---

## 9. 【待用户决策】

| # | 决策点 | 选项 | 我的建议 |
|---|---|---|---|
| D1 | 决策核落地形态 | A1 桥内模块 / A2 独立常驻进程 / A3 维持前端 | **A1**（§3.4） |
| D2 | 是否允许"行驶中重规划" | 默认关（只在段边界重规划）/ 开（走廊被侵入时也重规划） | **默认关**；档由 `allow_moving_replan` 保留 |
| D3 | 真实运行车速 | 保留 1000mm/s（只有出发前静态规划）/ 降到 300~500（可动中避障） | 若必须"动中避障"→ ≤300；否则 **保留 1000 但禁止动中避障** |
| D4 | 雷达未标定/数据过期时 | 拒绝真实运行 / 允许无避障发车（打警告） | **拒绝**（§6 原则） |
| D5 | 障碍"消失"后是否抄近路 | 不回头（只影响未执行段）/ 立刻重规划回更短路 | **不回头**（迟滞 + 段边界） |
| D6 | 规划器代码落点 | `firmware/maixcam-chassis/app/planner.py` / 新建 `firmware/maixcam-chassis/planner/` | 放 `app/`（与 bridge 同进程，且 `app/` 已是该 app 的模块目录） |
| D7 | 是否给 `/status` 加 `?lite=1` | 加 / 不加 | 加（省 WiFi 与 MaixCAM CPU，便于高频轮询） |

---

## 10. 【待实测】清单（每条给"怎么做、看什么数据"）

| # | 待测项 | 怎么做 | 看什么数据 | 判据 |
|---|---|---|---|---|
| M1 | 链路分段延迟 | 靶从车前 800mm 处快速出现；同时录屏（画面里有桥时钟/网页时间戳）+ 抓 `x3_scan_t.t_ms` 与桥收到 0x2C 的时刻 | 桥侧记录"0x2C 到达时刻 − 固件 t_ms"；网页显示 `radar.age_s` | 端到端 P95 < 0.5s |
| M2 | `age_s` 分布 | 车静止 5 分钟、车 300mm/s 走 3 趟，脚本 5Hz 轮询 `/status` 记 `radar.age_s` | P50/P95/max | P95 < 0.35s（静止/行驶都测） |
| M3 | **真实制动位移** | 匀速直线（300/500/1000mm/s），在固定地面标记处发 `POST /stop`；用卷尺量最终停车点 | 实测位移 vs 理论 `v²/1600` | 决定 D3 的车速上限 |
| M4 | 前视硬底 | 靶放车头正前 200/250/300/450/600mm，读 `[RO]`/`/status.radar` | 是否上报、`dist` 值 | 确认"<250mm 不可见"的实际边界 |
| M5 | 部分批次比例 | 桥加计数（收到 0x2C 但未收 0x2D 的批次） | `partial/total` | <1%（验证 P1 的真实发生率） |
| M6 | 累积栅格幽灵障碍 | 300mm/s 直线从靶旁 400mm 通过 | 过靶后 `/status.radar` 里该框的存活时间 | ≤1.5s 内消失（对齐 1.2s 淡出设计） |
| M7 | 桥掉线时车的行为 | 跑一条 4 步序列，第 2 步执行中 `kill` 桥进程 | 车何时停、是否报 ARRIVED（需另行抓串口）、停在哪 | 确认"走完当前段 + NAV 看门狗 15s"是否成立 |
| M8 | 聚类耗时 | 固件临时打印 `radar_obst_tick()` 入口/出口 `millis()` 差（bring-up 构建，**不常开**） | 单次耗时 | <30ms（否则 200ms 周期被吃掉） |
| M9 | USB CDC 实际字节率 | 见 §4.6 | `Δraw.bytes/60` | 与 529 B/s 同量级 |

---

## 11. 验收判据（可执行、可判定）

**契约类**
1. `GET /status.radar` 每 200ms 一批；`complete/batch_seq/truncated` 三字段存在且语义正确。
2. `GET /plan` 为只读：连续调用 100 次，`/status.cmds.sent` 不变。
3. `POST /plan/eval` 为只读：同上，且返回 `simulated=true`。
4. `POST /run` 带错误 `plan_id` → **409 且不产生任何串口命令**（`cmds.sent` 不变）。
5. `POST /run` 不带 `plan_id` → 行为与今日完全一致（`script/square_lap.py` 回归通过）。
6. 并发：同时发两个 `/run` → 一个 200、一个 409，串口命令不交错。
7. `tests/test_protocol_radar.py` 17 项全过，并新增 ≥3 项：批次收尾、`truncated`、`boot` 清空后 `complete=false`。

**分层类**
8. **关掉浏览器**（页面关闭）后已下发的整段仍跑完 → 证明 web 不在回路。
9. 从 `web/index.html` 删除 JS 规划器后，"真实运行"仍可用（由 `/plan`+`/run` 驱动） → 证明决策在桥内。

**时效/安全类**
10. 静止 `age_s` P95 < 0.35s（M2）。
11. 拔掉雷达（或遮住）：≤1s 内 `GET /status.radar` 转为失效（`age_s>1` 或 `points=0`); `POST /run` 返回 **403** 且车不动。
12. `POST /calibrate {x,y}`（两参数，不重定义航向）后发 `/run`：行为如实（未标定则 403），不静默放行（现状红线回归）。
13. ESP32 `0x0A BOOT` 后：`/status.radar==null`、`calibrated=false`，真实运行被拒。
14. 障碍摆在实际走廊上（如 (1625,1625)），`GET /plan` 必须绕开且 `feasible=true`；摆成封死唯一通路时必须 `feasible=false` 且 `/run` 拒绝下发。

---

## 12. 实施拆分（给下一位工程师的文件级清单）

| 序 | 文件 | 改动 | 依赖 |
|---|---|---|---|
| 1 | `firmware/maixcam-chassis/app/bridge.py` | `_on_report` 加 `complete/batch_seq/obstacle_count/truncated`；`snapshot()` 输出四字段 | 无 |
| 2 | `firmware/maixcam-chassis/app/params.py` | 加 §5.2 常量（`PLAN_TICK_MS`/`PLAN_FRESH_S`/`PLAN_EXPIRE_S`/`PLAN_CLEAR_BATCHES`） | 无 |
| 3 | `firmware/maixcam-chassis/app/sequence.py` | 加 `SEQ_LOCK`；`run_sequence` 加 `plan_id`/`max_obstacle_age_s` 前置校验钩子 | 1,2 |
| 4 | `firmware/maixcam-chassis/app/planner.py` | **新建**：时效门 → 建图 → Dijkstra → steps（算法细节照 B 定稿） | 1,2 |
| 5 | `firmware/maixcam-chassis/app/httpd.py` | 新增 `GET /plan`、`POST /plan/eval`；`/run` 接 `plan_id`；`/status` 支持 `?lite=1` | 4 |
| 6 | `firmware/maixcam-chassis/tests/` | 新增 planner/时效/plan_id 用例 | 4,5 |
| 7 | `firmware/maixcam-chassis/web/index.html` | 删 JS 规划器与本地规划状态；改为调 `/plan`、`/plan/eval`（**细节与 DOM 属 C**） | 5 |

**给 B 的输入契约**：B 的建图/重规划函数签名建议为
`plan(car:{x,y,heading_deg}, obstacles:[{x,y,w,h,n,dist,confirmed,age_s}], stat:{...}, zone:int|None, progress:{completed_legs:int}) -> {feasible, reason, steps, legs, inputs, plan_id}`。
**给 C 的输入契约**：C 只需消费 `GET /status`（发车区判定、`radar.complete/truncated/age_s` 显示）与 `GET /plan`、`POST /run`；不需要知道规划算法。

---

## 13. 附：本文引用的现状位置（复核用）

- `firmware/maixcam-chassis/app/protocol.py:12–17,217–231`（0x2C/0x2D 解析）
- `firmware/maixcam-chassis/app/bridge.py:252–301`（快照合成）、`362–398`（snapshot）
- `firmware/maixcam-chassis/app/httpd.py:100–141,202–226`（路由与 /run）
- `firmware/maixcam-chassis/app/sequence.py:143–167`（等 ARRIVED、看门狗中止）
- `firmware/maixcam-chassis/web/index.html:774–999,1082–1219,1328–1351,1774`
- `firmware/esp32-chassis/src/radar_obst.cpp:106–195,397–451`、`src/config/radar_obst.h`
- `firmware/esp32-chassis/src/config/lidar.h`、`src/config/nav.h:30–138`
- `firmware/esp32-chassis/src/map.cpp:205–245`、`src/link/link.cpp:37–47`
- `docs/架构梳理与技术债.md` §9.29 / §9.30 / §9.31（**注意**：AGENTS.md 提醒技术债结论非严格控制变量，引用前看现场实测）
- `docs/软件系统设计.md` §一/§二/§五（分层与状态机归属）
