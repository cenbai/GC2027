# maixcam-chassis — MaixCAM 底盘调试桥（标准 MaixCAM app）

MaixCAM Pro ↔ ESP32 底盘的调试/遥控入口（正式链路见 `docs/跑图方案.md`；底盘协议唯一权威是
`docs/底盘固件架构与编码规范.md` §九）。

```
浏览器(本地 index.html) → HTTP :8080 → MaixCAM app(chassis_bridge) → /dev/ttyACM* → ESP32 → CAN → ZDT 电机
```

桥是**标准 MaixCAM 应用**：由 launcher 启动，屏幕左上角有退出按钮，屏上是实时调试信息，
HTTP 服务由 app 自己提供（没有独立的后台脚本，也没有单独的 /maixapp/web 部署目录）。

| 文件 | 作用 |
|---|---|
| `app.yaml` / `main.py` | MaixCAM app 元数据与入口（runpy → `app/__main__.py`） |
| `app/params.py` | 端口/波特率/超时 + 界面布局常量（调参只改这里） |
| `app/protocol.py` | ESP32 帧协议：组帧 / 定长切帧 / ACK（与 `esp32-chassis/src/main.cpp` 对齐） |
| `app/bridge.py` | 桥核心：串口发现与重连、状态快照、维护态（烧录时让出/收回串口） |
| `app/flash.py` | 桥内 esptool 烧录：收固件 → 让出串口 → 跑 esptool → 收回重连 |
| `app/httpd.py` | HTTP API 线程 |
| `app/ui.py` | 屏幕面板：退出按钮 + 调试信息布局 + 截图落盘 |
| `app/__main__.py` | 组装与主循环（信号处理、退出清理） |
| `web/index.html` | 浏览器调试地图（本地打开，`?host=IP:8080` 指定桥地址） |
| `web/path-planning.html` | 路径规划辅助页 |
| `deploy.py` | 部署 / 启动 / 停止 / 拉屏幕截图 |

## 屏幕界面

```
┌────────┬─────────────────────────────────────────────┐
│ 退出    │ 底盘调试桥 v2.0.0            ← 顶栏（按钮只占左侧）
├────────┴─────────────────────────────────────────────┤
│ 串口      /dev/ttyACM0 @115200  ●已连接                │
│ HTTP      192.168.x.x:8080  ●监听中  请求 12           │
│ ESP32     状态帧 345  最后 0.2s前                      │
│ ...       （标定/坐标/航向/最近到位/BOOT/命令统计）      │
│ 最近事件  ...                                          │
│ 运行 00:12:34  时钟 12:46:52 UTC  10Hz  截图 /screenshot│
└──────────────────────────────────────────────────────┘
```

- 退出按钮：左上角红框，**按下点与松开点都在按钮矩形内**才优雅退出（`app.set_exit_flag`）；
  按钮只在被按到时变黄（按下反馈），点屏幕别处按钮不变色。
- 布局红线：按钮只占顶栏左侧（x 6..94），标题从 x=108 开始，调试信息从 y=55 开始，
  三者互不相交（几何实测见 `app/params.py`）。
- 颜色即状态：绿=正常，红=异常（未发现串口 / 无状态帧 / 超时与拒绝），黄=需注意（未标定 / BOOT 事件）。

## HTTP API

| 方法 | 路径 | 说明 |
|---|---|---|
| GET | `/status` | 位置/航向/标定/运动 + 桥自诊断（串口、帧龄、命令统计） |
| GET | `/ping` | 存活探测 |
| GET | `/` | 接口清单 |
| GET | `/screenshot` | 让界面线程把当前帧落盘，返回路径（deploy.py 拉图用） |
| POST | `/run` | **标定序列（推荐入口）**：`{"zone":1\|2, "steps":[{"turn":deg}\|{"move":[tx,ty][,"speed"]}], "heading_deg"?:deg, "reset"?:true}`。入口先发一次**带航向 0x06 重置【航向 + odom】**，再逐条原样执行 steps、每条等到位；任一步失败即中止。**`reset:false`**（默认 true）= 不重置、从当前已标定位姿续跑（逐段下发用，见下"标定序列"）。传 `legs` 时改走**连续路径**（`app/planner.py` 输出的 legs 原样）：`{"zone":1, "legs":[{"label":"二维码","steps":[{"move":[2050,150],"speed":1000},{"turn":90},...]}, ...]}`，逐腿下发一帧 **0x0C PATH_LEG**（腿内不停车、C2 连续路径、航向与平移解耦），每条腿只等一次 ARRIVED；腿内最后一个 move 之后的 turn（站点收尾转向）由桥补一条 0x08 TURN_TO。 |
| GET | `/routine` | 桥本机序列状态（只读）：`running/step/total/done/error/observations`；观测只取协议帧（0x3B），不解析文本日志 |
| POST | `/routine` | `{"name":"round"\|"return"\|"observe"}` 启动一条桥本机序列（一次触发、桥本地逐步推进）：`round`=粗加工区⇄暂存区站点事务全流程，`return`=只回程，`observe`=`LOCATE → ARM(180,80,100) → HEADING 0 → ALIGN`（**故意不 STOW**，复现"从环位直接摆观测位姿"的回归路径） |
| POST | `/calibrate` | `{"x":mm,"y":mm,"heading_deg":deg}` → 0x06 带航向：位置 + **就地重定义航向零点**。缺 `heading_deg` 时只播位置，响应里会带 `warning`（见下"标定契约"） |
| POST | `/move` | `{"tx":mm,"ty":mm[,"speed":mm_s]}` → 0x07 |
| POST | `/turn` | `{"heading_deg":deg}` → 0x08 |
| POST | `/stop` | 0x02 停机 + 清队列 |
| POST | `/imu_calib` | 0x11 IMU 官方陀螺校准（IWT603 写 GZOFFSET，**车必须完全静止**）；ACK 只表示帧已下发，校准是否生效看 `/rawlog` 里的 `[I] IWT603 GZOFFSET <- ...` |
| POST | `/gyro_scale` | `{"scale":f}`（单值：物理转角 / 陀螺积分角）→ 0x12 运行时改陀螺标度，**只存 RAM**，ESP32 复位回固件宏值。真值一律看 `/status.gyro_scale`（固件 0x0B 周期回读），**不要信本地缓存** |
| GET | `/align_history` | 站点精定位历史（每趟 0x3B 一条，有界 400）：`code/iters/du_px/dv_px/df0_mm/dr0_mm`。**`df0/dr0` = 首次修正量 = 该程走偏量**（收尾 `du/dv` 已被闭环压到 tol 内，不能当走偏量看），跨轮次误差辨识与收敛判据用它取样 |
| POST | `/align_station` | `{"op":0/1/2}`（启动 / 调参 `{"op":1,"param":id,"value":f}` / 中止）→ 0x16 站点精定位闭环；非阻塞，结果看 `/status.station_align`（0x3B）。参数只存 RAM |
| GET | `/esp/state` | 桥内烧录状态：`phase`(idle/holding/running/done/failed/aborted)、进度、输出尾部、耗时 |
| GET | `/esp/log` | 完整 esptool 输出（同时落盘 `/maixapp/tmp/esp_flash.log`） |
| POST | `/esp/firmware` | 上传固件（raw 二进制 body，校验 ESP32 镜像魔数 + 原子落盘） |
| POST | `/esp/flash` | 让出串口并烧录，立即返回；进度轮询 `/esp/state`（可选 `{"address","baud"}`） |
| POST | `/esp/abort` | 中止本次烧录（SIGTERM esptool） |

命令响应四态，**只有收到 ESP32 ACK=1 才回 `ok:true`**：

| 情况 | HTTP |
|---|---|
| ACK=1 执行 | 200 `{"ok":true,...}` |
| ACK=0 被固件拒绝（如未标定） | 403 + `hint` |
| 串口未连接 | 503 |
| 写成功但无 ACK | 504 |

### 路径规划 + 联合跑（`web/index.html` 已融合）

调试地图页（本地打开、`?host=IP:8080` 指桥）在实况图上叠了路径规划层（融合自
`web/path-planning.html`，后者仍保留为纯离线规划器）：

- 侧栏"路径规划 / 运行"面板：`发车区`自动判定、`模拟运行`（本地预演，不动实车）、
  `真实运行`（`POST /run`，带 plan_id 守卫）、`急停`（`POST /stop`）。
- **执行策略**：连续路径由 planner `legs` 决定（每条腿内不停车、位置走 C2 连续曲线、车头与平移解耦）；
  无 legs 时退回逐 step 通路（转向对准行进方向 + 直行到拐角），作为调试/回退。
- **速度**：planner 的 `ROUTE_SPEED = 1000 mm/s`（与 `web/index.html` 的 `ROUTE_SPEED` 同值）是路径腿速；
  `/run` 未带 `speed` 时逐 step 通路用 `params.DEFAULT_SPEED_MM_S = 500`。
- **底盘执行 = `POST /run`**：planner 生成 plan（steps + legs），桥按 `body.legs` 走**连续路径**
  （每条腿一帧 0x0C PATH_LEG，腿内不停车、C2 连续路径、航向与平移解耦，只等一次 ARRIVED），无 legs 时退回
  逐 step 通路。点位执行器只有 `0x0C PATH_LEG` 与逐 step `0x07/0x08` 两条通路。
- 实车位姿实时从 `/status` 叠在蓝色规划线上；预演车是半透明蓝框。
- **障碍是页面随机模拟的，不是真实感知**：下发前自己确认路线合理、车已摆正、周围无人。

### 陀螺标度在线微调（0x12 写 / 0x0B 回读）

调航向标度时"改一个数烧一次固件"太慢，所以固件开了运行时通道：

- 写：`POST /gyro_scale {"scale":0.9904}` → 0x12（单值：物理转角 / 陀螺积分角；
  不做方向相关标度——逐样本非对称标度会把振动整流成航向漂）。
- 读：ESP32 **每次改完 + 每次 BOOT + 周期**主动上报 0x0B（固定 15B 帧
  `FE 0B [scale_i16 ×10000]`），桥解析后放进 `/status.gyro_scale`。必须回读：
  运行时值只存 RAM，ESP32 一复位就回编译期宏值。
- 页面：`web/index.html` 侧栏"陀螺标度微调"面板（± 步进、应用、填入固件当前值、
  二分助手）＋"顺时针/逆时针一圈"按钮（走 `POST /run`，不裸发 `/turn`）。
- 定稿后把值写回 `chassis/Chassis_Config.h` 的 `IMU_GYRO_SCALE` 再烧一版：
  运行时值不持久化是**故意的**，避免"哪一版在跑"说不清。

## 部署 / 使用

### 桥内烧录 ESP32（烧录是高频操作，不停桥、不重启 MaixCAM）

```bash
python ../../.agents/skills/maixcam-esp-flash/scripts/maixcam_esp_flash.py \
  flash --project ../../firmware/esp32-chassis        # 本机构建 → 走桥烧录
```

链路：本机构建 → `POST /esp/firmware` 上传 → `POST /esp/flash`（桥自己让出串口）
→ 桥内 `python3 -m esptool write-flash` → 桥收回串口并自动重连。

- 维护期（让出串口期间）`/move` `/turn` `/calibrate` `/stop` `/imu_calib` `/gyro_scale` 一律 503，
  不允许静默写失败；屏幕"烧录"行与"串口"行会显示进度/已让出。
- 只有解析到 esptool 的 `Hash of data verified.` 才算成功；否则 `ok=false` 并回传尾部输出。
- ESP32 复位后 `/dev/ttyACM* ` 会重枚举，桥每秒重连自动跟上（实测烧录 56s，桥全程存活）。
- 只有桥不可用时才退回 `--via ssh`（老流程，需要串口空闲；必要时先 `deploy.py --stop`）。

### 部署

```bash
python deploy.py                 # 推送 + 注册桌面应用 + 启动（设备自动发现）
python deploy.py --host <IP>
python deploy.py --run           # 启动后前台实时跟日志（Ctrl+C 只停跟日志）
python deploy.py --keep          # 启动后不跟日志
python deploy.py --stop          # 停 app + 清 auto_start + 恢复桌面
python deploy.py --full          # 先清空设备端 app 目录再全量推送
python deploy.py --shot          # 拉一张当前屏幕截图到 temp/bridge_ui.png
```

目标设备解析顺序：`--host` > 环境变量 `MAIXCAM_IP` > mDNS 自动发现底盘相机（[maixcam-ssh 技能](../../.agents/skills/maixcam-ssh/SKILL.md) 的 `discover --role chassis`，与 MaixVision 同机制）> 设备名 `maixcam-714d.local` > 历史候选地址探测（SSH 22 端口命中即用）。设备名固定在设备上，IP 随 DHCP 漂移，所以仓库里默认用名字而不是 IP。

## 设备端布局与自启动

- `/maixapp/apps/chassis_bridge/` — app 全量代码（`app.yaml` + `main.py` + `app/`）
- `/maixapp/auto_start.txt` — 注册表（内容 `chassis_bridge`）
- `/maixapp/tmp/last_run.log` — launcher 收集的 stdout（含 `[app]/[bridge]/[ui]/[http]` 日志）
- `/maixapp/tmp/bridge_ui.png` — 最近一次 `GET /screenshot` 落盘的界面帧

链路：开机 → launcher 读 `auto_start.txt` → 跑 app → 起 HTTP :8080 + 屏幕面板。

行为约定：

- **ESP32 上电晚于 app 也没关系**：串口线程每秒重试发现 `/dev/ttyACM*`，插上即连（USB 重枚举换号也能跟上）。
- **断开即如实标注**：状态帧 1s 内没刷新，界面 `ESP32` 行转红、`/status` 的 `connected` 变 false，不保留"假连接"。
- **MaixVision 连接会停掉 launcher 当前 app**（实测收到 SIGINT），要桥常驻就别在运行时连 MaixVision；
  验证界面用 `deploy.py --shot`，不需要连 IDE。
- 命令被 `_cmd_lock` 串行化：同一时刻只有一条命令在等 ACK，避免 `/move` 与 `/turn` 并发互抢应答。

## 标定序列 `POST /run`（做移动/转向试验的唯一正确入口）

**为什么有它**：绝对航向命令（`/turn` `/move`）的正确性完全依赖"标定基准 = 车的物理位姿"。
开机锚定后基准会随时间漂移，把"重置"收进接口本身（入口必做），调用方不需要记得做。

语义（只做这些，不做多余的事）：

1. 入口先发 **一次** 带航向的 `0x06 CALIBRATE(启停区中心, heading)` —— 航向 + odom 一起重定义；
2. 回读 `/status` 校验航向 ≈ 期望（超容差就中止，**绝不带着坏基准跑**）；
3. 逐条执行 `steps`：**原样下发**，不量化、不改向、不插值、不加动作；每条等 ESP32 的
   `ARRIVED` 再发下一条；
4. 命令被拒 / STOP / BOOT / 维护使序列中止 → 如实回报未完成步骤（不继续跑剩下的）。

请求：

```json
POST /run
{
  "zone": 1,                                  // 必填：1=启停区1(2250,150)  2=启停区2(2250,2250)
  "heading_deg": 180,                         // 可选：默认 180（车头朝西）。按车的实际摆放传
  "speed": 250,                               // 可选：move 默认速度（缺省用 params.DEFAULT_SPEED_MM_S）
  "steps": [ {"turn": 90}, {"move": [2250, 550]}, {"turn": 180} ]
}
```

响应（失败时 HTTP 409，参数错 400）：

```json
{"ok": true, "zone": 1,
 "reset": {"zone_x":2250,"zone_y":150,"heading_deg":180.0,
           "readback": {...}, "heading_err_deg": 0.0},
 "steps": [{"i":1,"kind":"turn","target":90.0,"heading_deg":90.02,"err_deg":0.02,
            "reason":1,"dt_s":4.9}, ...],
 "elapsed_s": 45.2}
```

- `zone` 只决定**坐标**；`heading_deg` 是"车怎么摆"的属性、与哪个区无关（默认 180=朝西）。
- **边界（软件无法自查）**：车的**物理摆放**。重置的语义是"把车当前朝向定义为 heading"——
  摆错了就是定义错了。放车前先确认车在区内、车头朝西（或用 `heading_deg` 传真实朝向）。
- 长序列会占用该 HTTP 请求（`ThreadingHTTPServer`，其它接口不受影响）：调用方给足超时；
  中途 `POST /stop` 可打断（序列会因等不到到位而中止）。

## 标定契约（改行为/写脚本前必读）

**"重置标定"= 把小车【当前朝向】定义为指定场地朝向，这是一条软件命令，不需要复位 ESP32。**

| 形态 | 固件路径 | 位置 | 航向零点 | 用途 |
|---|---|---|---|---|
| `{"x","y","heading_deg"}` | `Map_CalibrateHeading()`（chassis/Map.cpp） | 重播种 | **就地重定义**（把当前车头方向定义为 heading） | 主用：摆好车后一次到位 |
| `{"x","y"}`（缺 heading） | `Map_Calibrate()`（chassis/Map.cpp） | 重播种 | 只锚位置，**不改"当前朝向=哪个方向"** | 仅位置修正；搬车/复位后单独用会留固定航向偏差 |

- 航向零点的**默认**来源是"ESP32 复位瞬间车头朝向"（boot 基准），带航向标定是**在任意时刻就地覆盖**它——所以赛时"车摆进启停区→按键重标定"成立。
- 上电默认位姿由 `MAP_BOOT_X_MM / MAP_BOOT_Y_MM / MAP_BOOT_HEADING_DEG`（底盘固件 `chassis/Chassis_Config.h`）定义：启停区1 `(2250,150)`、车头朝西 180°。
- **运动前自检（必须）**：`GET /status` 的 `yaw` 必须 ≈ 期望朝向；对不上就再发带 `heading_deg` 的标定，**不要**先发 `/turn` 或 `/move` 去"试"。
- **`reset:false` 续跑**：逐段下发时只有第一段带重置，后续段 `reset:false` 从当前位姿续跑
  （每段都重置会把位姿错误地拉回启停区中心）。前置：必须先跑过一次带重置的段，否则
  MOVE_TO 以复位后的默认位姿为基准（位置是假绿）。
- **只发两参数会留固定航向偏差**：固件仍按"boot 车头 = 180°"换算，`TURN_TO` 整体偏。
  搬车/复位后必须发带 `heading_deg` 的标定。
- **锁序红线**：`_lock → _ser_lock` 合法，`_ser_lock → _lock` 会与 reader 成环死锁。
  串口关闭动作只走 `_close_ser()`（只碰 `_ser_lock`），任何"持 `_ser_lock` 再等 `_lock`"
  的写法都会让桥卡死。
- 烧录后 ESP32 回到默认标定 `(2250,150) 180°` 且 `calibrated=true`，是"看似已标定"的
  默认值，**重新标定前不要发运动命令**；也不要拿 `POST /move` 当探活（已标定时会真开动）。