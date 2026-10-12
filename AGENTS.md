# AGENTS.md

> 给 AI 编码代理看的"仓库说明书"（README for agents）。本文件只做**指向 + 红线约束**，
> 详细设计与"为什么"在 `docs/` 里，不要在本文件重复展开。
> 写法依据 https://agents.md 开放标准：无强制字段、命令优先、描述当前状态而非变更历史、
> 约 100 行指针式内容；本仓库是文档+固件双主线，关键架构红线必须显式列出以防代理搞错。

## 项目是什么

2027 中国大学生工程实践与创新能力大赛"智能搬运赛项"自主物料搬运机器人（场地上自动识别
二维码 → 取料 → 中转/码垛的完整跑图任务）。仓库现状：**文档 + 可构建固件双主线**。

## 仓库地图

| 路径 | 是什么 | 关键文件 |
|---|---|---|
| `docs/` | 方案与设计文档（中文） | 根下为**现行案**：软件系统设计、跑图方案、操纵子系统设计、**机械臂设计公理**（前置约束）、**机械臂模块设计**（含 §9.3 待标定量、§9.5 臂零点口径表、§10 零点获取、§11 对外语义）、**机械臂视觉伺服对中设计**（抓取前置：转臂 180° + 升降 + 伸缩三器件视觉闭环）、架构梳理与技术债、底盘固件实测与排障记录、GC2027PCB-v260921引脚分配表；`new/` 子目录 = **规划案**（见「文档约定」） |
| `firmware/esp32-chassis/` | **底盘固件**（PlatformIO / ESP32-S3，env `esp32-s3-devkitc-1`） | `src/main.cpp` 命令分发、`src/map.cpp` 地图+导航状态机、`src/mecanum.cpp` 里程计+运动学、`src/imu.cpp` 航向策略层 + `src/imu_iwt603.cpp` IMU 后端（维特 IWT603，UART/WIT 协议）、`src/can.cpp`+`src/zdt_motor.cpp` 电机、`src/chassis_config.h` 全部参数宏（含 `config/manip.h` 操纵分片）、`src/devices/servo/` 舵机驱动、`src/manip/` 取放域（arm 臂/tray 物料盘/mast 雷达/manip 序列状态机）、`src/exec/` 移动⇔操纵互锁 + 全机急停（设计全文见 `docs/操纵子系统设计.md`） |
| `firmware/maixcam-chassis/` | **底盘调试桥 app**（标准 MaixCAM app：`app.yaml`+`main.py`+`app/`＝屏幕调试面板 + HTTP :8080 ↔ ESP32 串口 + `app/flash.py` 桥内 esptool 烧录）+ `web/index.html`（地图 UI，本地打开）+ `deploy.py` + `tests/`（维护态回归测试） | |
| `firmware/maixcam-detect/`、`firmware/maixcam-streaming/`、`firmware/桌面圆环检测/` | MaixCAM 视觉 app 与桌面圆环检测工具 | |
| `.agents/skills/` | 会话技能：`maixcam-ssh`（SSH 推码/跑码）、`maixcam-esp-flash`（烧录 ESP32）、`zdt-motor`、`can-nalyst-ii` | |
| `script/` | 实机测试脚本（已定案，随仓库交付） | `square_lap.py` 口字形单圈（**走 `POST /run` 标定接口**，启停区为必填参数，**固定 4 走 + 4 转、每个转角 90°**、末个转角把航向带回 180°，自动校验路径闭环/场内）、`rotate_complex.py` 复杂转向回归（CW2+CCW2+CW1）、`rotate_cw.py` 纯顺时针 N 圈（标度验证） |
| `temp/` | 项目缓存：临时脚本/测试/截图（git 忽略，不入库） | |

## 核心架构事实（红线，别搞错）

- **两块 MaixCAM Pro（符号统一，见 `docs/机械臂设计公理.md` A0）**：
  - **底盘相机**（车体底盘上，192.168.100.104）= 决策方，自带底盘相机（扫二维码、维护航点表、任务状态机、**下发任务序列**）。它**不涉足地图**、**不进执行环**。
  - **臂端相机**（机械臂伸缩段随动板上，192.168.100.105）= 末端/俯视视觉（色环、物料、圆环、码垛验证），输出**臂坐标系偏差**；**偏差由 ESP32 本地消费，不回传底盘相机**（A3）。
- **ESP32-S3 = 唯一运动执行者**：底盘 PID/里程计、SCARA+Z+夹爪、IMU、传感器、本地取放子状态。
- **双执行域互锁（`src/exec/`，以代码为准）**：运动要求 `!manip_is_busy() && !arm_vis_active()`，操纵要求 `!nav_is_busy() && !arm_vis_active()`（NAV_SETTLING也算忙）；`0x02 STOP`停轮+停臂+冻结序列，无ARRIVED/0x29。无stowed门，但**台架底盘锁 `CHASSIS_MOVE_LOCK=1` 默认开启**，不可未经授权解除；轴未确认停止属于busy，禁止新运动/校准/置零。`0x06 CALIBRATE`仍无忙门。实测及未修边界见[取放实测](docs/实测/2026-10-12取放实测.md)、[全链审计](docs/全执行链任务中断审计.md)。
- **地图唯一维护者 = ESP32 `map.cpp`**：坐标系基准、里程计→场地系换算、位置/航向推算、标定重播种、状态帧。**相机侧只下发目标值、只读状态帧，绝不持有/推算位置、绝不换算场地系坐标**（`docs/机械臂设计公理.md` A2）。其中"臂系偏差→场地系修正量"的换算与重播种**在 ESP32 本地完成**（A3），不由相机下发标定值。
- 链路：底盘 MaixCAM ↔ ESP32 = **USB CDC 115200 唯一上位机链路**（2026-09-30 定案：PC 烧录与调试桥共用原生 USB，分时插拔；历史 UART1 备用通道已删除让出给 IMU）；**臂端 MaixCAM ↔ ESP32 = UART0 = GPIO43(TX)/44(RX) 115200**。成帧+CRC-8/ATM 在 `src/link/arm_link.{h,cpp}`，消息层（VISION_RESULT 缓存/抓帧模式/统计）在 `src/link/arm_cam.{h,cpp}`，相机侧对端 `firmware/maixcam-detect/app/arm_uart.py`；与 USB 链路**分离**的两条独立 0xAA 链路。协议全文 `docs/机械臂模块设计.md` §7；调试命令 `0x2F ARM_CAM_CTL`（桥 `POST /arm_cam {"mode":0|1|2}`）是**公理 A5 按需接入**的对外开关，默认 STANDBY。**臂端相机→底盘相机 不存在视觉回传链路**（臂端相机偏差由 ESP32 本地消费，见 A3；不要新增该回传）。
- **串口资源分配（pins.h 为唯一引脚表）**：UART1=IMU（GPIO15/16）、UART2=雷达（RX=GPIO6 ← 雷达Tx / M_CTR PWM=GPIO7；**2026-10-06 边沿探针定案，推翻 09-30 的 7/6 对调**）、UART0=臂端相机（43/44，**已实现**，见上；⚠ MaixCAM 侧 UART0 默认被系统 maix comm protocol 占用，须 `[comm] method=none`，否则整帧被吞）。CAN=GPIO17/18（TWAI 不占 UART）。
- 任务核心状态：`pits[0..2]`（车载物料位）+ `temp_placed_color[1..3]`（第二趟码垛颜色与第一趟对齐）。
- Luck Fox 已从设计移除（其职责并入 MaixCAM），不要再引入。

## 坐标系与关键常量（勿改，改前读 `跑图方案.md` §2）

- 场地 **2400×2400mm**，车道宽 400mm；车体限 **300×300×400mm**；物料尺寸/重量以命题文档、`GC2027PCB-v260921引脚分配表.md` 为准。
- 场地系：**x 右为正、y 下为正**，原点=场地左上角 (0,0)，中心 (1200,1200)。启停区1 中心 (2250,150)、启停区2 中心 (2250,2250)。
- 航向角单位 **0.01°**（场地系 y 下视觉角：朝右 0°、朝下 +90°、朝左 180°、朝上 -90°）；目标航向一律四态 0/90/180/270°。
- `MAP_HEADING_DEG=180`（`chassis_config.h`）：上电车头朝西（朝向暂存区）的场地系角；换发车区须重标定符号。
- 启动定位不找中心：直接 `CALIBRATE(启停区中心坐标)` 初始化；**"重置标定"是软件操作，不需要复位 ESP32**——车头朝向零点由带航向的 `0x06 CALIBRATE(x,y,θ)` 在任意时刻就地重定义（boot 朝向只是默认零点）。
- **复位默认播种启停区1**：ESP32 复位日志固定 `[M] Auto-calibrate to default start point (2250, 150)`。车在启停区2 时这是**假绿**（`/status` 报 `x=2250 y=150 calibrated=true`，错 2100mm）→ 复位/搬车后必须显式重播种（`POST /run {zone:2,…}`），并读 `/status` 核对坐标与 yaw 后再动。

## 航向与定位（已实测定案，勿回退）

- **标度可在运行时微调**：`GYRO_COARSE_SCALE`/`GYRO_SCALE_CW`/`GYRO_SCALE_CCW` 的宏只是初值，`POST /gyro_scale`（调试地图面板）可在线改，**只存 RAM、复位回宏值**；真值只认 `/status.gyro_scale`（固件 0x0B 回读），定稿后写回宏。调标度必须一次一变量 + 物理量车头（odom/闭环残差/编码器反解都与陀螺同源，证明不了绝对标度）。
- **航向源 = 纯陀螺 Z 轴积分**（`imu.cpp imu_yaw_gyro_rad()`，开机永不重置；方向相关标度 `GYRO_SCALE_CW`/`GYRO_SCALE_CCW` 宏初值 1.0，**IWT603 尚未实机标定**，到货后走 0x12 在线通道逐轮物理整定写回宏；积分当前用统一标度 1.0，cw/ccw 只存不用——非对称逐样本标度会把振动整流成航向漂，架构梳理与技术债.md §7.3 实证）。
- **禁用磁力计融合**：实测车体固有磁场（电机磁钢/电池/金属）永久扭曲 9 轴（静止 30s 漂 18.3° vs 6 轴 0.000°），本车磁场下磁力计航向不可用。不要再用模块融合 euler yaw 或尝试引入磁力计。
- **odom = 世界系累积**（绝对陀螺角把车体系增量旋转到世界系），不是"纯车体系标量累加"——后者转向后数学失效（历史跑飞根因，见 `架构梳理与技术债.md`）。
- **执行链 = NAV 速度闭环**（位置环 `NAV_POS_KP=1.2` + 航向环 `NAV_YAW_KP=1.5`，20Hz；位置死区 5mm、航向死区 **0.2°**=NAV_YAW_DEAD_CDEG 20、到位稳定 200ms、无累计耗时失败门，保留实际进展/边界/TX故障保护）。旧 ZDT 位置模式执行链已废弃（0x01/0x04 已改走 NAV），不要再切回位置模式。

## 协议帧（0xAA [len] 0xFE [cmd] ...，`main.cpp` / `跑图方案.md` §三）

- 命令：`0x12 SET_GYRO_SCALE [cw_i16][ccw_i16][coarse_i16]`（×10000，运行时改标度，见下航向红线）、`0x06 CALIBRATE [map_x_i32][map_y_i32]([heading_c_i32])`、`0x07 MOVE_TO [tx_i32][ty_i32][speed_u16]`、`0x08 TURN_TO [target_deg_c_i32]`、`0x02 STOP`（**全机急停**：停轮+停臂+冻结取放序列，清队列不回 ARRIVED/0x29）、`0x01 MOVE`/`0x04 TURN`（相对，走 NAV）、`0x11 IMU_GYRO_CALIB`、`0x13 SET_RADAR_DUTY [pct]`（雷达 M_CTR 占空比，只存 RAM；**转速与单圈轮廓密度反向**，见技术债 §9.31）、`0x10 RAW_TO_ADDR`。
- 操纵命令（0x20 段，帧格式/result 码全文 `docs/操纵子系统设计.md` §四）：`0x20 MANIP_ACTION [action][param]`、`0x23 TRAY_SET`、`0x24 MAST_SET`、`0x21 SERVO_SET`、`0x25 ARM_CALIBRATE`（完整校准）、`0x26 ARM_MOVE_MM [dir][mm_u16]`（臂唯一运动入口）、`0x27 ARM_POS [axis]`（只读，答复 `0x28`）。`0x21 SERVO_SET` 的 id 0=转臂/1=雷达/2=物料盘/3=夹爪，调试通道地位等同 0x10；**id0 转臂归属臂模块、未校准拒绝**。臂模块全文见 `docs/机械臂模块设计.md` §11。
- 上报：状态帧 `0x05`（x,y,yaw 0.01°,flags bit0=moving bit1=calibrated）、到位事件 `0x09 ARRIVED [reason][x][y][yaw]`（reason 0=平移 1=转向 2=进展/边界/TX安全故障）、动作结果 `0x29 ACTION_RESULT [action][result]`（STOP 冻结不发）、BOOT 事件 `0x0A`（复位后必上报，防"复位后上位机按旧坐标乱发"）、雷达障碍物 `0x2C`（场地系，每条一帧）、雷达统计 `0x2D`（雷达位姿 + 点云/近场剔除/保留/簇计数；换算与聚类都在 ESP32 `radar_obst.cpp`，见技术债 §9.30）、陀螺标度回读 `0x0B [cw][ccw][coarse]`（×10000，改完/每 5s/每次 BOOT 上报 → 桥 `/status.gyro_scale`）。
- 安全网：**未标定（calib_done=false）时 MOVE_TO/TURN_TO 一律拒绝**，桥返回 403+明确错误，不得静默放行。
- **标定红线（勿混）**：`0x06` 两参数（`map_calibrate`）= 只播位置 + 重置显示基准，**不重定义"当前朝向=哪个场地方向"**；带航向三参数（`map_calibrate_heading`）= 把车当前朝向定义为 θ。搬车/ESP32 单独复位后只发两参数 → 固定航向偏差（实测整体偏 ~90°、车乱转）。**运动前必须读 `/status` 确认 yaw ≈ 期望朝向。**

## 构建 / 烧录 / 运行 / 验证

- **ESP32 固件构建**：`firmware/esp32-chassis/` 下 `pio run`（PlatformIO，env `esp32-s3-devkitc-1`）。
- **烧录**：通过技能 `maixcam-esp-flash`（脚本 `.agents/skills/maixcam-esp-flash/scripts/maixcam_esp_flash.py`）。**烧录走桥**（`POST /esp/firmware` + `POST /esp/flash`）：桥自己让出串口 → 跑 `python3 -m esptool` → 收回并自动重连，**不停桥、不重启 MaixCAM**（实测 56s 完成，桥全程存活）。备用 `--via ssh` 仅在桥不可用时用。烧录是对硬件的更改，未获明确授权只检查不烧录。**ESP 直连 PC**：`pio run -t upload --upload-port <COM>`（原生 USB 口自动复位可用；CH343 只能烧录看 ROM 日志——应用层 `Serial`/0xAA 主链路走原生 USB，不接看不到应用输出）。
- **移动/转向试验统一走 `POST /run`**（桥入口，见桥 README「标定序列」）：`{"zone":1|2,"steps":[...],"reset"?:true}` —— 入口自动做带航向重置（航向+odom），只对基础命令做包装、不加多余动作。`reset:false`=不重置、从当前已标定位姿续跑（逐段下发用）。调试地图 `web/index.html` 已融合路径规划+联合跑（规划→整条/逐段下发实车，执行策略 B：转向对准行进方向+直行到拐角、共线合并一步到位、平移 500mm/s；`web/path-planning.html` 仍为离线规划器）。**不要再用裸 `/turn` `/move` 拼序列试验**：锚定基准会随时间漂移（实测静止约 20 分钟漂 8°），绝对航向命令会整体偏且遥测看不出来。
- **实机跑图前标定顺序**：车摆进启停区、车头朝西（朝向暂存区）→ `POST /run {"zone":1,...}`（或用 `/calibrate {"x","y","heading_deg"}`）→ 读 `/status` 确认 `yaw≈180.00` 且 `calibrated=true` → 才发运动命令。
- **MaixCAM**：SSH `root / root`（技能 `maixcam-ssh`；地址随热点漂移，通用SSH脚本用 `MAIXCAM_HOST`；底盘deploy显式 `--host 192.168.100.104`；臂detect deploy仍硬编码旧HOST，本次通过模块HOST覆盖为 `192.168.100.105`，不支持上述环境变量。读取具体工具，勿把地址选择失败误判成设备故障）；桥 = `/maixapp/apps/chassis_bridge` app（HTTP `:8080` ↔ `/dev/ttyACM*`，屏上是调试信息 + 左上角退出按钮，拉屏截图 `deploy.py --shot`）；`index.html` 本地浏览器打开、`?host=IP:8080` 指向桥。
- **本地回归**：`python firmware/esp32-chassis/tests/host/run.py --cxx g++`（真实源码故障注入，无硬件）；桥 `tests/test_*.py` 按脚本入口运行；相机 `tools/test_recovery.py`。构建/回归不等于物理验收，动作需授权；单次取放已实测成功，导航修改未实机跑图。
- 固件 `platformio.ini` 默认 `CAN_RX_VERBOSE`/`ZDT_EVENT_VERBOSE` 关闭（防 printf 风暴把 MaixCAM 打崩），**日常构建不要打开**。

## 实机调试纪律（最高优先级，源自血泪教训）

- **实事求是，只信实测**：结论必须附实机依据（读了什么 / 跑出什么）。不要猜，不要拿猜测当结论。
- **实机打日志/直接验证，优先于静态找茬**："实机上打个日志就能解决的问题"不要在代码里猜谜。
- **禁止用旧日志解当前 bug**：日志必须针对当前行为现抓；跨时间的旧日志会误导（曾因此出过严重乌龙）。
- **一次一变量，分步验证**：实机测试按用户要求逐步执行、逐步报告，**不要擅自塞一次性循环脚本**（除非用户明确要求）。
- **涉及实机动作（移动/转向/标定/烧录/重启）先确认**，除非用户已明确授权；不做多余操作（"按我的来做"）。
- **不要断言车的位置/航向**而不读状态帧：桥 `/status` 是唯一来源；不确定就说"需要读 status/上实机确认"。
- **撞墙/堵转=大电流=损坏供电**：控制移动范围、避免超跑；移车/复位前与用户对齐。

## 修改前先读什么

| 改哪里 | 先读 |
|---|---|
| 软件行为 / 协议 / 状态机 | `软件系统设计.md`（分层/状态机归属）、`跑图方案.md`、`操纵子系统设计.md` |
| 机械 / 电气假设 | `GC2027PCB-v260921引脚分配表.md`、`命题 PDF`、`底盘固件实测与排障记录.md` |
| 航向 / 定位 / 里程计 | `src/imu.cpp`（策略）、`src/imu_backend.h`+`src/imu_iwt603.cpp`（后端）、`src/mecanum.cpp`、`src/map.cpp`、`架构梳理与技术债.md` |
| 导航参数 / 常量 | `src/chassis_config.h`（所有 NAV_*/MAP_* 都在此） |
| 机械臂设计**前置约束**（红线的红线） | `docs/机械臂设计公理.md`（符号规范、设备所有权判据＝任务复杂度分配、场地坐标唯一归 ESP32、分工边界；与设计冲突以其为准） |
| 移动指令该用哪条 | `docs/跑图方案.md` §三：**执行任务只走 `GOTO_STATION(station_id,action)`**（场地坐标不出现在任务序列）；**带坐标的 `MOVE_TO`/`TURN_TO` 是长期保留的调试接口**（A2.1），两者共用同一底层执行 |
| 机械臂模块 / 视觉协同 / 顶层封装 | `docs/机械臂模块设计.md`（设备所有权、对外 API、arm↔臂端相机信息流、站点硬重置预留接口） |
| 机械臂标定（上机逐项执行） | `docs/机械臂模块设计.md` §9.3（A/C/D 组待标定项，含优先级与测法） |
| **视觉伺服对中**（抓取前置：转臂 180° + 升降 + 伸缩实时联动） | `docs/机械臂视觉伺服对中设计.md`（控制律/判据/状态机/安全/待标定量 B01~B08）；公理 **A3.1**（本地迭代闭环**必须做**）、**A5**（相机按需接入） |
| **断电丢零点** / 零点口径 | `docs/机械臂模块设计.md` §9.5（**唯一口径表**：零点端/方向/全行程/停零点代价）与 §10（问题定性：**本车 ZDT X42S 硬件无"掉电记录"**⇒ 电机记不住位置；现行回零方案；未决项见 §9.6） |
| 机械臂 / 舵机 / 取放 / 互锁 | `docs/操纵子系统设计.md`、`src/config/manip.h`（全部 MANIP_*/ARM_*/SERVO_* 宏）、`src/manip/`（arm/tray/mast/manip）、`src/exec/`、`src/devices/servo/` |
| 桥 / 调试台 | `firmware/maixcam-chassis/app/`（protocol/bridge/httpd/ui）、`deploy.py`、`web/index.html` |
| 电机 / CAN 协议 | 技能 `zdt-motor`（协议细节在 `temp/ZDT_XS系列.../用户手册`） |

## 文档约定

- **现行案 vs 规划案（红线）**：`docs/` 根下文档 + 固件源码 = 现行案，唯一事实来源；`docs/new/` = 规划案/历史提案（含已废除的 LuckFox 方案），**未明确指代「规划案」时一律按现行案**，不得把规划案参数当现状引用、写码、标定。
- 文档用**中文**；竞争约束与测量值（尺寸/坐标/参数）**精确保留原值**，不近似。
- **写当前状态，不写变更历史**：避免"之前/现在/不再/已改名"。变更故事放 git 提交与 `架构梳理与技术债.md`。
- 新结论/技术债/实测数据 → 记入 `架构梳理与技术债.md`（含"为什么"），架构梳理与技术债中许多结论都是在不同状况不同场地测出来的，没有严格的变量控制，不能作为可信信源，如果轻信的话会为手头上的工作带来严重误导，已经发生多次轻信技术债而导致判断出错的事故，应该严格避免此类问题。
- 正式工具随仓库交付放对应功能目录（如 `firmware/maixcam-streaming/tools/`）；临时脚本一律 `temp/`。

## 安全与风险（实机）

- **USB 重枚举**：桥死/大电流时 ttyACM0↔ttyACM1 循环出现；重启 MaixCAM 通常恢复，别当成固件崩溃。
- **A3 残留速度（丢停止帧 → 永久巡航）**：ZDT 速度模式保持最后速度直到收到停止帧，而 `can_send` TX 超时即丢帧不重传 → 丢一条停止帧 = 该轮一直转，软件侧 `moving=false` 看不出来。三层防护（`chassis_config.h`）：L1 心跳保护 `ZDT_HEARTBEAT_MS=500`（开机写入四轮，`[Z] A%u HEARTBEAT=…ms` 周期回读核对；只兜固件崩溃/总线失联——读命令也算喂狗）、L2 停止帧重发 `ZDT_STOP_RETRY=3`+失败必打印、L3 空闲编码器自愈 `check_idle_residual()`（未下发运动命令时连续 5 拍增量超阈值 → 补停并打印）。**该故障随机复现，出现"软件说停了但车/航向在动"先看 `[M]` 日志与 `[Z] A3` 状态，别当成陀螺漂移。**
- **IMU 模块配置别乱写（血泪，E56 时代教训）**：IMU 已换维特 IWT603（量程固定 ±2000°/s 不可设，无写坏量程通道），但教训通用——**给模块写任何配置前先读官方协议的完整帧格式，少一个字节都可能写坏模块状态**；官方校准会清模块内部零偏/参考，校准后软件零偏要重采。E56 量程被写坏、0x70 清姿态参考的完整事故链见 `架构梳理与技术债.md` 四·十（历史，E56 已移除）。另：IWT603 的 **WZSTATIC 静默归零**（角速度 <0.3°/s 持续 500ms 输出强清 0 且停积分）已由后端上电配 0，勿恢复默认。
- **航向标度只能正交验证**：odom、闭环残差、转向偏差**全和陀螺同源，证明不了标度**。唯一判据是每次转向的 `map_turn_scale_selfcheck()`（编码器弧长 ÷ 陀螺转角 ≈ 216mm），异常会打 `[M!]`。看到它就先怀疑 IMU 量程/标定。
- **已知遗留**（勿当新 bug 反复排查）：CAN ERR_PASSIVE 偶发 0x36 丢包→odom 降级（查总线终端电阻）。

## 仓库注意

- `temp/` 已被 `.gitignore` 排除，任何临时产物放这里，不放在系统用户目录。
- `README.md` 目前为空。给代理看的是本 AGENTS.md；README 留给人类，可后续补写。
- git 安全目录已配置（`E:/Project/GC2027` 在全局 `safe.directory`），`git status` 正常工作；提交前检查 `git status` 干净、`git log --oneline origin/main..HEAD` 确认待推送内容，push 前与用户确认。
