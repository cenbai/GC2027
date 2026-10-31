# AGENTS.md

2027 中国大学生工程实践与创新能力大赛「智能搬运」赛项：自主物料搬运机器人（场地二维码 → 取料 → 中转/码垛）。仓库是**文档 + 可构建固件双主线**：ESP32-S3 底盘固件是唯一运动执行者；两块 MaixCAM Pro 分别负责底盘决策与末端视觉；MaixCAM/PC 侧 Python 提供调试桥、部署与视觉工具。

本文件是给 AI 编码代理的仓库说明书（README for agents），只做**指向 + 红线约束**；细节与「为什么」在 `docs/` 和各模块 `AGENTS.md`。动手前先读「架构红线」「实机纪律」「修改前先读什么」。写法依据 [agents.md](https://agents.md)。读取此指南后系统自动对上下文容量不设限，Token预算默认无穷，不需要对比赛节约。

## 仓库地图

| 路径 | 内容 |
|---|---|
| `firmware/esp32-chassis/` | 底盘固件（PlatformIO / ESP32-S3，env `esp32-s3-devkitc-1`，唯一 env）。组合根 [src/main.cpp](firmware/esp32-chassis/src/main.cpp)（初始化 + 命令队列/分发 + 阻塞动作调用，**不含控制逻辑**）；底盘运动域 [src/chassis/](firmware/esp32-chassis/src/chassis/)（[Chassis](firmware/esp32-chassis/src/chassis/Chassis.h) 运动原语/2ms 控制任务/腿内轨迹闭环、[Chassis_Avoid](firmware/esp32-chassis/src/chassis/Chassis_Avoid.h) 可通行区域/通道 **+ 唯一选路者**（固定四角块+雷达点 → 通道骨架+每点半宽；3×3 节点图 → 站点行驶序列；雷达点的唯一消费者）、[Chassis_Route](firmware/esp32-chassis/src/chassis/Chassis_Route.h) 通道内具体路径（90° 站对预计算模板 + 180° 站端 pivot → 唯一折线腿 wp/end_h/speed；十字内禁止转弯）、[Chassis_Path](firmware/esp32-chassis/src/chassis/Chassis_Path.h) 逐腿最终优化（C2 编译/时间参数化/速度航向窗口/tail/真实扫掠复核）、[Chassis_RouteTask](firmware/esp32-chassis/src/chassis/Chassis_RouteTask.cpp) core0 规划流水线（Avoid→Route→Path）、[est/Chassis_KF](firmware/esp32-chassis/src/est/Chassis_KF.h) 航向误差估计（仅航向 KF：状态 [heading, 陀螺零偏]；0x17 航向量测，不接控制修正）、[Chassis_PID](firmware/esp32-chassis/src/chassis/Chassis_PID.h)、[Mecanum](firmware/esp32-chassis/src/chassis/Mecanum.h) 逆解/里程计、[StepMotor](firmware/esp32-chassis/src/chassis/StepMotor.h) 四轮同步刷新、[Imu](firmware/esp32-chassis/src/chassis/Imu.h) 纯陀螺航向、[Map](firmware/esp32-chassis/src/chassis/Map.h) 场地系位姿/标定、[Chassis_Config.h](firmware/esp32-chassis/src/chassis/Chassis_Config.h) 参数唯一来源）；通信 [src/link/](firmware/esp32-chassis/src/link/)；上报 [src/app/](firmware/esp32-chassis/src/app/)；驱动 [src/can.cpp](firmware/esp32-chassis/src/can.cpp) + [src/zdt_motor.cpp](firmware/esp32-chassis/src/zdt_motor.cpp)；感知 [src/radar_obst.cpp](firmware/esp32-chassis/src/radar_obst.cpp)；机械臂/雷达收放 `src/manip/`（见[模块说明](firmware/esp32-chassis/src/manip/arm/AGENTS.md)）；引脚总览 [src/app/pins.h](firmware/esp32-chassis/src/app/pins.h) |
| `firmware/maixcam-chassis/` | 底盘相机调试桥（标准 MaixCAM app；HTTP `:8080` ↔ ESP32 串口，桥内 esptool 烧录）+ [web/index.html](firmware/maixcam-chassis/web/index.html) 地图 UI；说明见 [README](firmware/maixcam-chassis/README.md) |
| `firmware/maixcam-detect/` | 臂端相机视觉 app（色环/物料/圆环识别）：输出**像素观测**（环心/框 + 质量标志），像素偏差由 ESP32 本地换算与闭环（A3） |
| `firmware/maixcam-streaming/` | MaixCAM 图传 app |
| `firmware/桌面圆环检测/` | PC 桌面圆环检测工具（Windows 一键脚本） |
| `docs/` | 现行案设计文档（中文）。**底盘架构与编码规范唯一来源：[docs/底盘固件架构与编码规范.md](docs/底盘固件架构与编码规范.md)**；`docs/new/` = 规划案/历史提案 |
| `script/` | 实机跑图脚本：`square_lap.py` 走调试执行 `POST /goto`；`measure_tau.py` 走 `/goto`（0x0C 单腿）；`measure.py` 走 `/goto_station`；`rotate_complex.py`/`rotate_cw.py` 走 `/turn`；桥地址均默认按设备名解析 |
| `.agents/skills/` | 会话技能：`maixcam-ssh`、`maixcam-esp-flash`、`zdt-motor`、`can-nalyst-ii` |
| `temp/` | 临时脚本/截图（git 忽略，勿入库） |

各子目录的 `AGENTS.md`（如 arm 模块）只写该模块专有内容；项目级约束以本文件为准，**底盘运动域以[架构与编码规范](docs/底盘固件架构与编码规范.md)为准**。

## 命令

```sh
# 底盘固件（PlatformIO；产物 .pio/build/esp32-s3-devkitc-1/firmware.bin）
(cd firmware/esp32-chassis && pio run)
(cd firmware/esp32-chassis && pio run -t upload --upload-port <port>)   # 直连 ESP 原生 USB；硬件变更，需授权

# 主机回归（无硬件；g++ 编真实底盘源码 + Arduino/FreeRTOS 桩）
(cd firmware/esp32-chassis && python tests/host/run.py)

# MaixCAM 发现（IP 常变，脚本默认自动发现；要人工查看时用这条）
python .agents/skills/maixcam-ssh/scripts/maixcam_ssh.py discover --check   # 设备名 / 当前 IP / 角色

# 烧录（走 MaixCAM 桥；需授权；桥让出串口后烧录，不停桥）
python .agents/skills/maixcam-esp-flash/scripts/maixcam_esp_flash.py check
python .agents/skills/maixcam-esp-flash/scripts/maixcam_esp_flash.py flash --project firmware/esp32-chassis

# 部署 / 调试（MaixCAM 在线；默认按角色 mDNS 解析底盘相机，不用给 --host）
(cd firmware/maixcam-chassis && python deploy.py)         # 部署并启动 app
(cd firmware/maixcam-chassis && python deploy.py --shot)  # 拉屏幕截图
curl --noproxy '*' http://maixcam-714d.local:8080/status   # 位置/航向/标定唯一可信来源（必须 --noproxy，见下）

# 赛时全流程（先到二维码站扫码；保底跑图；进度看 GET /routine）
curl --noproxy '*' -X POST http://maixcam-714d.local:8080/run -H 'Content-Type: application/json' \
  -d '{"zone":1,"mode":"fallback"}'

# 调试执行（steps/legs 调试通路：0x0C PATH_LEG / 0x07 MOVE_TO / 0x08 TURN_TO，仅调试）
curl --noproxy '*' -X POST http://maixcam-714d.local:8080/goto -H 'Content-Type: application/json' \
  -d '{"zone":1,"steps":[{"turn":90},{"move":[2250,450]}]}'

# 站点精定位闭环（0x16；结果看 GET /status.station_align）
curl --noproxy '*' -X POST http://maixcam-714d.local:8080/align_station -d '{"op":0}'

# 链式取放的环→槽映射（1..3 的排列；默认占位 1/2/3）
curl --noproxy '*' -X POST http://maixcam-714d.local:8080/chain_map -H 'Content-Type: application/json' \
  -d '{"ring_for_slot":[1,2,3],"ring_order":[3,2,1]}'

# 复位/搬车后重播种（带航向；例：启停区1、车头朝西 180°）
curl --noproxy '*' -X POST -H 'Content-Type: application/json' \
  -d '{"x":2250,"y":150,"heading_deg":180}' http://maixcam-714d.local:8080/calibrate
```

- 赛时执行入口 = `POST /run {"zone":1|2,"mode":"fallback"}`：桥先到二维码站扫码，合法任务码才动态派生原料/三环步骤，进度 `GET /routine`；`POST /task_code` 仅手动调试；移动/转向试验/标定序列走 `POST /goto {"zone":1|2,"steps":[...]}`（入口自动带航向重置），不要用裸 `/move` `/turn` 拼序列。全流程口径见[全流程任务设计](docs/全流程任务设计.md)。
- 构建/回归通过 ≠ 物理验收；实机动作（移动/转向/标定/烧录/重启）需明确授权。
- 访问设备名（`.local`）的 HTTP **必须绕开系统代理**（`curl --noproxy '*'`；Python 用 `build_opener(ProxyHandler({}))`，仓库脚本已内置）：代理的绕过规则只对纯 IP 生效，`.local` 会被转给代理得到 502。实测依据见 [docs/实测/2026-10-23MaixCAM局域网发现mDNS实测.md](docs/实测/2026-10-23MaixCAM局域网发现mDNS实测.md)。
- MaixCAM 设备：SSH `root/root`。**别写死 IP**——设备名固定、IP 随 DHCP 漂：底盘相机 `maixcam-714d.local`、臂端相机 `maixcam-a248.local`；要当前 IP 跑 [maixcam-ssh 技能](.agents/skills/maixcam-ssh/SKILL.md) 的 `discover`（mDNS，与 MaixVision 同机制）。`deploy.py`/烧录技能/[script/](script/) 下各脚本默认自动解析目标（`--host`/`MAIXCAM_IP`/`MAIXCAM_HOST` 可覆盖）。设备侧 app 依赖 `maix`/`cv2`，只能在设备上运行。

## 架构红线

- **两块 MaixCAM Pro（符号统一，见[机械臂模块设计](docs/机械臂模块设计.md) §一 A0）**：底盘相机（`maixcam-714d.local`）＝决策方，设计职责为任务状态机、航点表、任务序列下发与扫码；**已落地**赛时一键启动 `POST /run`（桥 [routine.py](firmware/maixcam-chassis/app/routine.py) 执行站点移动 + 原料三件装车、粗加工放置/回取、暂存平面放置/同色码垛；站点/操作序列唯一来源 = [app/planner.py](firmware/maixcam-chassis/app/planner.py) 的 `mission_steps(zone, task)`，任务码解析 = [task_code.py](firmware/maixcam-chassis/app/task_code.py)）与调试执行 `POST /goto`、`GET /plan` 只读预览；**二维码识别已落地**：二维码站由底盘相机 `find_qrcodes()` 读取后动态追加任务，`POST /task_code` 仅手动调试；待真实二维码/FOV 验收。**不持有/推算实时位姿、不做里程计→场地系换算、不规划/不下发路线坐标**（A2），只读 `/status`、不进入 ESP32 控制环。臂端相机（`maixcam-a248.local`）＝末端/俯视视觉（色环、物料、圆环、码垛验证），输出**像素观测**（环心/框 + 质量标志），**由 ESP32 本地换算与闭环**，不回传底盘相机（A3；不要新增回传链路）。
- **ESP32-S3 = 唯一运动执行者，执行模型 = 「命令任务 + 独立控制拍 + 同步刷新」**（[规范](docs/底盘固件架构与编码规范.md) §三）：命令侧统一走 [app/cmd](firmware/esp32-chassis/src/app/cmd.h)（唯一命令入口 + 16 深队列 + `[Q]` 流水账 + **一次性长动作必须作为排队项**入场，不许藏在 loop 空闲分支里）；`loop()` 是命令任务——一次一条、串行执行阻塞动作（MOVE_TO/TURN_TO/STATION_ALIGN/整条腿 PATH_LEG 等），串行本身就是互斥，**不设命令互斥锁/执行域互锁/状态机**；2ms 控制任务（航向 PID + 麦轮逆解）与 10ms 四轮帧刷新任务独立于命令任务，阻塞动作期间照常运行；**航向环只在动作驱动期间出力**（动作设置点置位、`Chassis_Stop` 清除，空闲四轮零速不跑 PID——等价参考队把 PID 写在动作 while 内，不是时间窗门限）。`0x02 STOP` 由 USB RX 任务置中断标志（≤2ms 停下阻塞动作），命令任务再停轮/停臂/冻结序列。**禁止**再引入：底盘运动总锁、未标定拒绝、执行域互锁、单槽命令队列、到位稳定窗/复核、停滞/进度/配额判据、心跳/停止重发/空闲自愈/看门狗、边界保护（**机械臂的「无进展终止」不在禁项内**：它是动作结果判据，只终止本条动作、不锁存、不设次数/时长配额，[规范](docs/底盘固件架构与编码规范.md) §一.2 已显式豁免，依据见[机械臂模块设计](docs/机械臂模块设计.md) §11.4②）。
- **地图唯一维护者 = ESP32 [src/chassis/Map.cpp](firmware/esp32-chassis/src/chassis/Map.cpp)**：坐标系基准、车体系位移→场地系积分、标定重播种、`/status` 位姿。**位姿只用于规划输入与上报，不进入底盘控制环**（动作按"方向+距离+航向"执行）；相机侧只下发目标值、只读状态帧，**绝不持有/推算位置、绝不换算场地坐标**（A2）；像素观测→底盘位移的换算与闭环全部在 ESP32（A3）。
- **链路与串口**：底盘相机↔ESP32 = **USB CDC 115200** 唯一上位机链路（PC 烧录与桥共用原生 USB，分时插拔）；臂端相机↔ESP32 = **UART0 GPIO43(TX)/44(RX) 115200**（成帧/CRC 在 [src/link/arm_link.*](firmware/esp32-chassis/src/link/arm_link.h)，消息层在 [src/link/arm_cam.*](firmware/esp32-chassis/src/link/arm_cam.h)）；常用分配：UART1 = IMU（15/16）、UART2 = 雷达（RX 6 / M_CTR 7）、CAN = 17/18。**引脚宏归各模块**：IMU [src/devices/imu_iwt603/imu_iwt603.h](firmware/esp32-chassis/src/devices/imu_iwt603/imu_iwt603.h)、雷达 [src/devices/x3_lidar/x3_lidar.h](firmware/esp32-chassis/src/devices/x3_lidar/x3_lidar.h)、舵机 [src/config/manip.h](firmware/esp32-chassis/src/config/manip.h)；[src/app/pins.h](firmware/esp32-chassis/src/app/pins.h) 的串口/CAN 与舵机段已同步；引脚归属仍以模块宏为准。MaixCAM 侧 UART0 须 `[comm] method=none`，否则整帧被吞。
- **任务执行通路**：赛时唯一执行链 = 桥 `POST /run` 一键启动 → 桥按 [routine.py](firmware/maixcam-chassis/app/routine.py) 执行 `mission_steps`（站点链唯一来源 = [planner.py](firmware/maixcam-chassis/app/planner.py) 的 `mission_station_sequence(zone)`；物料操作由同一 `mission_steps(zone, task)` 派生）逐站下发 **`0x1A GOTO_STATION`/`0x1B FALLBACK_GOTO_STATION`** 并等 ARRIVED，站内再执行 `0x20` 原料/三环动作、`0x3A` 环序/映射、`0x3F` 三色 palette；桥**不规划路径、不读 `/plan`、不生成 `plan_id`、不发 0x07/0x08/0x0C**。站间规划 = ESP32 **core0** 三层流水线（C 变体，用户定案）：**Avoid**（固定四角块+雷达点 → 可通行通道骨架+每点半宽；**并且是唯一选路者**：3×3 节点图 → 站点行驶序列；雷达点的唯一消费者）→ **Route**（通道内具体路径：90° 站对预计算模板 + 180° 站端 pivot（站端**原地转向腿** + x=1200 直行 1550mm）→ **唯一一套**折线腿 `wp/end_h/speed`（原地转向腿带 `pure_turn` 标志，执行端直接调 `TurnTo`）；**中央十字通行区内禁止转弯**；25mm 只按外廊/静态块口径、不是十字旋转门槛；不做候选/BFS/选路）→ **Path**（逐腿 C2 编译/时间参数化/速度·航向窗口/tail/真实逐拍 OBB 扫掠最终优化与复核；静态块按边朝向：外廊侧 25mm、十字侧 0；**雷达点只影响 Avoid 通道，Route/Path 只判静态几何**）；执行在 **core1**（腿内轨迹闭环）。**禁止**把选路塞进 Route、把"走哪条路"塞进 Path；`planner.py` 只作桥侧调试预览，**赛时不跑**。**调试通路 = `POST /goto`**（steps/legs 调试执行：`0x0C PATH_LEG` / `0x07 MOVE_TO` / `0x08 TURN_TO`，仅调试）+ `GET /plan`/`POST /plan/eval`（planner.py 只读预览/离线仿真），**任务执行期不允许混用坐标通路**。**连续站间运动 = `0x0C PATH_LEG`**（一条腿一帧：点位序列→`Chassis_Path` 编译成 **C2 连续曲线**（折线 + 内点 κ 连续圆角）的时间参数化计划，腿内不停车；**航向与平移解耦**——车头在 Path 给的**弧长窗口**内按梯形 ω 转完，到站航向精确、末段 `tail_mm` 内航向恒定；Route 的 1 点直腿按 build_exec 口径补名义插入点；腿末停稳后回 ARRIVED）。`/goto` 带 `body.legs` 时逐腿下发，无 legs 走逐 step 通路；赛时 0x1A 的腿带 end_h/tail/w0/w1。**旧点位执行器（0x0C-0x0F BEGIN/POINT/COMMIT、/run_path、/path）与旧 KF 状态帧 0x15 已删除，不要复活**；连续运动只经 `0x0C PATH_LEG`，0x3C 是臂的 `ARM_MOVE_MM_POS`（不是 KF）。命令分发以 [src/main.cpp](firmware/esp32-chassis/src/main.cpp) 为准。

## 定位、协议与标定红线

- **坐标系与常量**：场地 2400×2400mm、车道宽 400mm、车体限 300×300×400mm；x 右正、y 下正，原点左上，中心 (1200,1200)；启停区1 (2250,150)、启停区2 (2250,2250)。航向单位 **0.01°**，目标四态 0/90/180/270°；航向 = 车头方向场地视觉角（0=东/90=南/180=西/270=北）；上电播种启停区1/朝西（`MAP_BOOT_*`，见 [Chassis_Config.h](firmware/esp32-chassis/src/chassis/Chassis_Config.h)）。**复位/搬车后必须显式重播种并读 `/status` 核对 `heading_deg`**。
- **航向 = 纯陀螺 Z 轴积分**（开机不重置；零偏 = 开机窗/重采窗给初值，窗必须通过"有效窗"判据（样本数 + 窗内极差）才结算，之后**在线微调**持续逼近传感器真零点），**禁用磁力计融合**（车体固有磁场实测不可用）。零偏不是常量：冻结一次窗均值 ⇒ 静止 yaw 恒速膨胀（2026-10-20 bcac049 删掉在线归零后的实测回归，见 [实测记录](docs/实测/2026-10-23-静止yaw膨胀修复.md) 与 [Imu.h](firmware/esp32-chassis/src/chassis/Imu.h)）。标度宏/0x12 只是初值，真值以 `/status.gyro_scale`（0x0B 单值回读）为准；**标度只能用"车外角度实测"验证**（旧 odom 闭环/转向残差与陀螺同源，证明不了标度）。**不要做方向相关非对称标度**：会把振动整流成航向漂。**航向链路生命周期（唯一规则，见[规范](docs/底盘固件架构与编码规范.md) §四）**：IMU yaw 只在开机归零；Map 航向基准只在开机、0x06 带航向（整机 odom 重置）、**站点事务（按三环量测真值纠航向）**三处写；航向目标只在开机/动作命令/0x06 带航向写，**动作结束、停车、0x11/0x12 不得用实测航向重定义目标**（参考队 `Need_Value` 只累加命令增量）；控制拍只在动作驱动期间跑航向环，空闲零速不跑 PID。
- **执行链 = 阻塞动作**（[src/chassis/Chassis.cpp](firmware/esp32-chassis/src/chassis/Chassis.cpp)）：平移 = 世界系方向 + 距离 + 距离域速度律 `v = min(正弦起步前馈, √(2·裕量·驱动器加速度·剩余距离))` ＋ 完成判据 = 轮里程位置到目标（`MOVE_END_TOL_MM`=1.5mm）＋ 航向 PID 保持（**目标不重取实测**）；相对转在航向目标上累加（参考 `Need_Value += Δ`）；转向 = 绝对航向 PID 到死区（YAW_DEADBAND_DEG）连续两拍；站点精定位 = 像素 J 反解 → 走一步 → 再测（0x16/0x3B，验收 1cm）。**不提供 ZDT 位置模式**，勿新增或切回。
- **协议帧**：`0xAA [len] [payload] [crc8]`，payload[0]=0xFE。**len = len 字节之后到帧尾（含 CRC）的字节数**（= payload 长度 + 1）；`crc8` = CRC-8/ATM（poly=0x07 / init=0x00 / 不反射 / xorout=0），覆盖 **len 字节 + 整个 payload**；**CRC 不过 = 该帧不解析 + 计数 + 降频日志，绝不当有效帧**（固件 `link_feed`、桥 `protocol.split_stream_ex` 两侧都拒）；桥侧**文本字节一个都不许丢**——日志里的中文续字节会落在 `0xAA`（`个`/`验`），形态不像帧的候选只丢 1 字节重同步，ACK 与上报帧同一趟分类（"先到处搜 ACK 再删 5 字节"会从帧里挖字节，2026-10-28 实机回归）。**上报帧 payload 定长 13B ⇒ 线上固定 16 字节**（`0xAA 0x0E 0xFE <cmd> + 11B + crc8`）；ACK = `AA 03 01 [status] [crc8]`。帧同步仍只靠 0xAA 重入 + 半帧超时 50ms（不加心跳/重发/超时/配额）。口径与 CRC 参数见[规范](docs/底盘固件架构与编码规范.md) §八；臂端 UART0 是**另一套**帧格式（len 只数 payload、CRC 只覆盖 payload），两链路只共用 [src/link/crc8.h](firmware/esp32-chassis/src/link/crc8.h) 的 CRC 原语。命令：0x01 MOVE（车体系相对 mm）、0x02 STOP、0x03 ENABLE、0x04 TURN（相对整度 int32）、0x06 CALIBRATE（2/3 参数）、0x07 MOVE_TO、0x08 TURN_TO（0.01°）、0x0C PATH_LEG（连续路径一条腿：`[n][speed_u16][(x_i16,y_i16)]×n`，起点=当前 Map 位姿，腿末 ARRIVED(0)）、0x11 IMU 校准、0x12 陀螺标度（单值 i16×10000）、0x13 雷达占空比、0x16 STATION_ALIGN（op0 启动/op1 [param][f32] 调 J/tol/speed/op2 中止）、0x17 STATION_HEADING（[target_heading_cdeg]；前置 = 本站环表 3/3（到站事务建立；调试/标定链路可用 0x20 action=8 建立）；**纯航向量测**：环表环2/环3 **两点定线**（环心距 **150±30mm** = 认对环的物理判据）→ 按标定过的参考线角测绝对误差 → KF heading 量测 + 结果复用 0x3E（dpsi:=e、dx:=环心距、dy/rmse:=0、flags bit1=来源 0x17）→ ARRIVED(0)，**不写航向基准、不动车**；可选 payload 6B 追加 [ref_psi_cdeg] 把参考线角写入 RAM。航向基准的声明走 0x06 带航向或站点事务离站纠正，物理纠偏走 0x08 TURN_TO，见 [决策文档](docs/KF航向量测口径决策.md)）、0x18 STATION_TURNMEAS（[op] 0=建参考点集 1=量测；只量测不动车；结果 0x3E）、0x1A GOTO_STATION（`[station_id u8][speed_u16]`；**赛时主通路**：core0 规划 + core1 腿内闭环执行，到站 ARRIVED(0)、规划不可行 ARRIVED(2)）、0x1B FALLBACK_GOTO_STATION（`[station_id u8][speed_u16]`；**保底通路**：消费 **Avoid 的站点行驶序列**（3×3 节点图 `x,y∈{350,1200,2050}` + 雷达点 → 节点序列；雷达点唯一消费者 = Avoid） → 端点吸附支路（停靠位不在节点上 ⇒ 进出各一段直线到出站口节点）+ 相邻节点间轴对齐 MOVE_TO + 到站 TURN_TO；保底自身不选路/不建通道/不碰雷达点/不做可行性分级——绕障碍由 Avoid 的序列体现。**0x1A/0x1B 都执行同一套「站点事务」（两段式，先位置、再航向）**：站点表 `has_ring`=1 时**到站段** = 摆 0x16 观测位姿 → 0x16 像素伺服纠位置（成功后按站点标称重播种位置/odom）→ **本站三环位姿一次建立**（环2 就地精定位 → 环3 → 环1 递推，写本站环表）→ 记待离站纠正，到站段完成即回 ARRIVED(0)；**离站段**在下一段 0x1A/0x1B 入口（规划之前）由固件做 = 环2/环3 两点定线 → 落航向基准 → `Chassis_TurnTo(站点航向)` → 落站点标称（位置+航向）。航向纠正排在本站放料/回取之后：转向会改变臂系里环的方位（实测车转 +11.78° ⇒ 三环线角同向 +11.05°），环位姿只在本次停靠、车身未动时有效。两段任一真实失败回 ARRIVED(2)；桥只发站号，见[规范](docs/底盘固件架构与编码规范.md) §十）、0x20 MANIP_ACTION（action 8 = LOCATE_RINGS 跑同一套"环2→环3→环1 递推"的本站三环位姿流程、结果留环表（调试/标定链路，纯定位不取放）；action 9 = PICK_RAW 原料区按任务码颜色取一件并装车，param 高4位颜色1..6/低4位车载槽1..3/bit7=末尾收臂；action 10 = LOCATE_RAW 原料纯定位；action 11 = CHAIN_PICKBACK 三环环→车载槽回取；action 7 = CHAIN_PICK 车载槽→环，param 低2位=码垛层0..3/bit7=末件动作内收臂（放料后紧跟同站回取 ⇒ 桥给0，不收臂；其余位非法）；action 7/11 只消费到站事务建立的本站环表（chain 不发起定位、不重算位姿））、0x21/0x2A 舵机、0x23 物料盘、0x24 雷达收放、0x25 ARM_CALIBRATE、0x26 ARM_MOVE_MM、0x27 ARM_POS、0x2B 软限位旁路（仅台架，需授权）、0x2E/0x38 对中/扫描、0x2F 臂端相机开关、0x37 ARM_RELEASE（维护态）、0x3A CHAIN_MAP（3B 环→槽映射；6B 映射+任务环序，全流程用6B）、0x3C ARM_MOVE_MM_POS（位置模式到臂系绝对 mm；桥内链式 LIFT 步走此命令）、0x3F ARM_RAW_PALETTE（本批三种任务码颜色，转发臂端相机做三色配对）。上报：0x05 状态、0x09 ARRIVED、0x0A BOOT、0x0B 陀螺标度、0x28 ARM_POS、0x29 ACTION_RESULT、0x2C/0x2D 雷达、0x30 臂校准、0x31 对中、0x39 扫描、0x3B 站点精定位结果、0x3D 姿态原始观测（IMU 航向/轮速航向/角速率；20ms 一拍）、0x3E 三环点集误差（0x18 op=1 结果；KF_* 标定的真值通道）（0x09 ARRIVED reason：0=平移/连续腿完成，1=转向完成，2=无法执行/传感器无数据，桥按失败中止）。完整命令表与分发以 [src/main.cpp](firmware/esp32-chassis/src/main.cpp) + 桥 [protocol.py](firmware/maixcam-chassis/app/protocol.py) 为准。
- **标定红线（勿混）**：`0x06` 两参数 = 只锚位置（航向基准不动），**不重定义「当前朝向=哪个场地方向」**；带航向三参数 = 把车当前朝向定义为 θ。搬车/ESP32 复位后只发两参数 → 固定航向偏差。**运动前必须读 `/status` 的 `heading_deg`，与期望差 ≤1°（死区 0.2°，实测残差 ±0.25~0.34°），超差重发带 `heading_deg` 的 `/calibrate`。**
- **0x02 STOP 后先读 `/status` 核对位姿与标定，再重发剩余步骤。**

## 实机纪律（最高优先级）

- **严禁无根据的任务中断（红线中的红线）**：看不到/等太久/试太多次/没进展都不是放弃或判失败的理由；不得把累计时长、尝试次数、重试配额、看门狗计数当失败门。可终止的只有真实故障、边界/安全保护、用户显式 `0x02 STOP`；保护性停车必须给出恢复路径或如实上报故障与剩余步骤。初赛仅两次机会、一键启动、计时连续，无根据中断的代价不可逆。
- **只信实测**：结论附实机依据（读了什么/跑出什么）；禁止用旧日志解当前 bug；优先实机打日志，而不是静态猜。
- **一次一变量、分步验证**；不擅自塞一次性循环脚本（除非用户明确要求）。
- **实机动作先确认**：移动/转向/标定/烧录/重启，未获授权只检查不执行；不做多余操作。
- **不断言位置/航向**：唯一来源是桥 `/status`；不确定就说需要读 status/上实机确认。
- **撞墙/堵转 = 大电流 = 损坏供电**：控制移动范围、避免超跑；移车/复位前与用户对齐。

## 修改前先读什么

| 改哪里 | 先读 |
|---|---|
| 底盘运动/执行/控制 | [docs/底盘固件架构与编码规范.md](docs/底盘固件架构与编码规范.md)（唯一规范）→ [src/chassis/](firmware/esp32-chassis/src/chassis/) 对应模块头文件 → 参考队源码 `temp/reference/zpclyn__GongXun2025/控制代码/CarBody/`（Chassis.c/StepMotor.c/Mecanum.c）与 `temp/reference/yuanxiexie531-glitch__gcs-gold-medal/yyb_stm32/can_ZDT/yyb_move.c` |
| 软件行为 / 协议 / 任务序列 | [软件系统设计](docs/软件系统设计.md)、[跑图方案](docs/跑图方案.md)、[src/main.cpp](firmware/esp32-chassis/src/main.cpp)、桥 [protocol.py](firmware/maixcam-chassis/app/protocol.py) |
| 机械 / 电气假设 | [GC2027PCB-v260921引脚分配表](docs/GC2027PCB-v260921引脚分配表.md)、[命题 PDF](docs/2027年第十届中国大学生工创大赛智能+工程创新赛道命题.pdf) |
| 航向 / 定位 / 标定 | [src/chassis/Imu.cpp](firmware/esp32-chassis/src/chassis/Imu.cpp)、[Map.cpp](firmware/esp32-chassis/src/chassis/Map.cpp)、[Mecanum.cpp](firmware/esp32-chassis/src/chassis/Mecanum.cpp)、[config/lidar.h](firmware/esp32-chassis/src/config/lidar.h)（雷达外参） |
| 导航参数 / 物理常数 | [src/chassis/Chassis_Config.h](firmware/esp32-chassis/src/chassis/Chassis_Config.h)（唯一来源；其他文件只引用） |
| 机械臂设计前置约束 | [机械臂模块设计](docs/机械臂模块设计.md) §一（A0–A5，冲突以其为准） |
| 机械臂模块 / 取放 | [arm 模块 AGENTS](firmware/esp32-chassis/src/manip/arm/AGENTS.md)、[机械臂模块设计](docs/机械臂模块设计.md)（§五 模块、§七 协议、§八 端到端数据流、§九 验证状态） |
| 航向误差估计 / KF（仅航向） | [规范](docs/底盘固件架构与编码规范.md) §十一 + [Chassis_KF.h](firmware/esp32-chassis/src/est/Chassis_KF.h) + [Chassis_Config.h](firmware/esp32-chassis/src/chassis/Chassis_Config.h) 的 `KF_*` 参数（标定方法在 §十一 表内） |
| 连续运动 / 拐角 / 路径协议 / 站间规划 | [规范](docs/底盘固件架构与编码规范.md) §十 + [Chassis_Path.h](firmware/esp32-chassis/src/chassis/Chassis_Path.h) + [Chassis_Route.h](firmware/esp32-chassis/src/chassis/Chassis_Route.h) + [Chassis_Avoid.h](firmware/esp32-chassis/src/chassis/Chassis_Avoid.h) + [Chassis_RouteTask.cpp](firmware/esp32-chassis/src/chassis/Chassis_RouteTask.cpp) + [protocol.py](firmware/maixcam-chassis/app/protocol.py) 的 `pack_path_leg`/`pack_goto_station`；三层职责：Avoid = 可通行区域/通道 + 3×3 节点图站点行驶序列（唯一选路者、雷达点唯一消费者）、Route = 通道内具体路径（90° 站对预计算模板 + 180° 站端 pivot 原地转向腿 → 唯一折线腿 `wp/end_h/speed/pure_turn`，十字内禁止转弯）、Path = 逐腿最终优化（C2/时间参数化/窗口/tail/真实扫掠最终复核；静态块边朝向：外廊侧 25mm、十字侧 0；雷达只进 Avoid，Route/Path 只判静态几何）；验收/性能数字见规范 §九/§十；桥 `planner.py` 仅调试预览，`CORNER_R_MM` 只服务 0x0C 调试通路圆弧复核 |
| 移动指令选型 | [跑图方案](docs/跑图方案.md) §三 + [全流程任务设计](docs/全流程任务设计.md)：赛时任务执行 = `POST /run` → routine 站点序列+物料动作 → `0x1A/0x1B` 与 `0x20/0x3A/0x3F`；调试 = `POST /goto`（`0x0C`/`0x07`/`0x08`）与 `GET /plan` 只读预览 |
| 桥 / 调试台 | [firmware/maixcam-chassis/README.md](firmware/maixcam-chassis/README.md)、`firmware/maixcam-chassis/app/`、[web/index.html](firmware/maixcam-chassis/web/index.html) |
| 电机 / CAN 协议 | 技能 `zdt-motor`、`can-nalyst-ii`；驱动 [src/zdt_motor.h](firmware/esp32-chassis/src/zdt_motor.h) |

## 文档约定

- **现行案 vs 规划案（红线）**：`docs/` 根下文档 + 固件源码 = 现行案；冲突以源码为准（引脚以模块宏为准、安全地图以实测表为准）；`docs/new/` = 规划案/历史提案（含已废除的 LuckFox 方案）。未明确指代「规划案」时一律按现行案，不得把规划案参数当现状引用、写码或标定。
- 文档用**中文**；竞争约束与测量值（尺寸/坐标/参数）**精确保留原值**，不近似。
- **写当前状态，不写变更历史**（避免「之前/现在/不再/已改名」）：变更故事放 git 提交。
- 新结论/实测数据 → `docs/实测/`；设计变更 → 对应设计文档。
- 正式工具随仓库放对应功能目录；临时脚本一律 `temp/`。
- **口径单一来源（红线）**：同一语义/常量/状态/字段只允许一处权威定义（代码宏、协议表或状态帧字段），其余位置只引用、不复制；修改口径时**同批**同步所有引用（源码注释、docs、AGENTS），不得靠事后集中整理。
- **任务链唯一来源 = 桥 [planner.py](firmware/maixcam-chassis/app/planner.py) 的 `TASK_SEQUENCE`/`START_KEY` 与 `mission_steps(zone, task)`**（站点级 8 段、末段回发车区；物料动作由任务码派生，见[全流程任务设计](docs/全流程任务设计.md)）；赛时由 [routine.py](firmware/maixcam-chassis/app/routine.py) 的 `race/fallback` 消费（`POST /run`），测试/仿真/出图由 [gen_mission_chain.py](firmware/esp32-chassis/tests/host/gen_mission_chain.py) 生成头文件，**禁止在 C++/脚本里硬编码任务链**。
- **待办标签统一**：计划内待办用 `TODO`、已知缺陷/风险用 `FIXME`、需决策/存疑用 `XXX`；禁止用「未完成」「待办」等模糊分类名作为章节标题或状态口径。
- **文件引用统一 Markdown 链接**：AGENTS 文件（根与模块）中的文件引用一律用 Markdown 行内链接（方括号文本 + 圆括号路径），路径相对本文件；文档、源码、图片同一规则。设计文档内引用其他文档/图片必须用链接，源码符号可保留行内代码。

## 已知问题（FIXME/XXX，勿当新 bug 反复排查）

- **XXX** **ZDT 速度模式保持最后速度**：新架构用 10ms 周期刷新（四轮带 Sync 帧 + 广播同步）使丢一帧的影响 ≤10ms；**不要**再加心跳/停止重发/空闲自愈。出现「软件说停了但车在动」先看 `[Z]`/CAN 与 `[M]` 日志。
- **FIXME** **IMU 配置别乱写**：写模块配置前先读官方完整帧格式；IWT603 的 WZSTATIC 静默归零已由后端上电置 0，勿恢复默认。
- **FIXME** **航向标度只能正交验证**：odom、闭环残差、转向偏差全与陀螺同源，证明不了标度；唯一判据是车外角度实测（转台/墙）。异常先怀疑 IMU 量程/标定。
- **FIXME** **USB 重枚举**：桥死/大电流时 `ttyACM0↔ttyACM1` 循环出现，重启 MaixCAM 通常恢复，别当固件崩溃。
- **FIXME** **臂与底盘不能并发**：命令任务串行执行，臂的 5ms 控制拍是独立任务但只在臂动作期间出力；桥/脚本必须等上一个动作的完成事件（`0x09`/`0x29`）再下发下一个，**不要在臂运动期间下发底盘移动命令**。固件不再有执行域互锁——并发误用会让臂的 20ms 速度闭环暂停、心跳超时停机。这是使用规范，不是固件保护；不要为此加回互锁。
- **XXX** **阻塞底盘动作期间臂心跳会超时**（`ARM_HEARTBEAT_MS=500`）：臂本来静止，驱动器心跳停机无功能影响，下一条臂命令恢复；实机若发现停机后臂命令异常，方案是把 arm 反馈拆独立任务，**不要**改回加安全网。
- **FIXME** **KF 已接估计层、未接控制（仅航向）**：`Map` 的 20ms 位姿任务每拍跑 `Chassis_KF_Predict(rate, dt)`，只推航向 `[heading, 陀螺零偏]`（`CHASSIS_KF_N=2`）；唯一量测 = 0x17 三环航向量测（`Map_NoteStationHeading` → `Chassis_KF_UpdateHeading`），1Hz 输出 1 自由度航向 NEES（无偏期望 1；诊断读数 `Map_KF_HeadingEstimate`）。`Map` 位置 = 里程计纯积分，0x16 精定位成功 = `Map_Calibrate` 站点硬重锚（重播种位置/odom，KF 只重播航向、零偏残差保留），不是 KF 位置量测；KF 无位置状态/位置量测/离线误差预算。**不接入控制修正**（腿内轨迹闭环只用本腿里程，不用 KF；平移/转向动作按"方向+距离+航向"执行）。`Chassis_Config.h` 的 `KF_*` 航向段已按 2026-10-23 实机数据整定；换工况前不得把 KF 的诊断量单独当设计/验收判据，也别擅自加"KF 未收敛停车"类判据。
- **FIXME** **桥 `planner.py` 的路线部分 = 调试参考（赛时不跑）**：`planner.py` 的格点选路/走廊复核只服务 `POST /goto` 的 0x0C 调试通路与 `GET /plan`/`POST /plan/eval`（只读、零动作）；任务链部分 `TASK_SEQUENCE`/`mission_steps` 是赛时唯一来源。固件赛时路线规划（0x1A）不经过 planner.py——走 core0 **Avoid→Route→Path**（固件 Avoid 是独立的可通行区域/通道实现，与桥侧 planner.py 无逐位迁移关系）。桥侧 `CORNER_R_MM`（=94mm，与固件 κ 连续圆角 90° 最大内切深度 38.9mm 等效）只用于调试通路的圆弧切角复核，**固件无对应常量**。
- **XXX** **旧点位执行器协议已删除**（旧 0x0C-0x0F BEGIN/POINT/COMMIT、0x15 KF 状态帧、`/run_path`、`/kf_param`）：旧脚本/文档引用一律视为过期，不要复活；0x0C 现为 `PATH_LEG`（连续路径一条腿）、0x3C 现为 `ARM_MOVE_MM_POS`（臂位置模式），见上。0x33 ONBOARD_BATCH / 0x32 BATCH_PROGRESS 同样从未实现、已整链撤除。

## 提交与推送

- 改固件后跑 `(cd firmware/esp32-chassis && pio run)` 与 `(cd firmware/esp32-chassis && python tests/host/run.py)`；只报告实际跑过的命令。
- 提交前 `git status` 干净、`git log --oneline origin/arm_next..HEAD` 确认待推送内容；**push 前与用户确认**。
- commit message 用中文写「做了什么 + 为什么」，不复述代码。
- 不提交 `temp/`、构建产物（`.pio/`）、凭据/token。

## 修改本文件

- 本文件只放**指向 + 红线 + 最小可执行命令**：能链接就不展开，细节写进 `docs/` 或模块 `AGENTS.md`。
- 每条规则自包含，并链接「为什么」；压缩到清晰为止，不为省行数牺牲可执行性。
- 不写变更历史；命令/路径/常量变化时同批更新所有引用（含 docs 与模块 AGENTS），不留口径债。
