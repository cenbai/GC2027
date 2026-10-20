# AGENTS.md

2027 中国大学生工程实践与创新能力大赛「智能搬运」赛项：自主物料搬运机器人（场地二维码 → 取料 → 中转/码垛）。仓库是**文档 + 可构建固件双主线**：ESP32-S3 底盘固件是唯一运动执行者；两块 MaixCAM Pro 分别负责底盘决策与末端视觉；MaixCAM/PC 侧 Python 提供调试桥、部署与视觉工具。

本文件是给 AI 编码代理的仓库说明书（README for agents），只做**指向 + 红线约束**；细节与「为什么」在 `docs/` 和各模块 `AGENTS.md`。动手前先读「架构红线」「实机纪律」「修改前先读什么」。写法依据 [agents.md](https://agents.md)。

## 仓库地图

| 路径 | 内容 |
|---|---|
| `firmware/esp32-chassis/` | 底盘固件（PlatformIO / ESP32-S3，env `esp32-s3-devkitc-1`）。[src/main.cpp](firmware/esp32-chassis/src/main.cpp) 命令分发、[src/map.cpp](firmware/esp32-chassis/src/map.cpp) 地图与坐标系、`src/nav/` NAV 速度闭环、[src/mecanum.cpp](firmware/esp32-chassis/src/mecanum.cpp) 里程计/运动学、[src/imu.cpp](firmware/esp32-chassis/src/imu.cpp) + [src/imu_iwt603.cpp](firmware/esp32-chassis/src/imu_iwt603.cpp) 航向、[src/can.cpp](firmware/esp32-chassis/src/can.cpp) + [src/zdt_motor.cpp](firmware/esp32-chassis/src/zdt_motor.cpp) 电机、[src/radar_obst.cpp](firmware/esp32-chassis/src/radar_obst.cpp) 雷达、`src/manip/` 取放域（`arm/` 机械臂含 `task/chain` 三环链式取放，见[模块说明](firmware/esp32-chassis/src/manip/arm/AGENTS.md)；`mast` 雷达收放）、`src/exec/` 双执行域互锁 + 急停、[src/app/pins.h](firmware/esp32-chassis/src/app/pins.h) 串口/CAN 引脚总览（引脚宏见「架构红线」）、[src/chassis_config.h](firmware/esp32-chassis/src/chassis_config.h) + `src/config/*.h` 全部参数宏 |
| `firmware/maixcam-chassis/` | 底盘相机调试桥（标准 MaixCAM app；HTTP `:8080` ↔ ESP32 串口，桥内 esptool 烧录）+ [web/index.html](firmware/maixcam-chassis/web/index.html) 地图 UI（`?host=IP:8080`）+ 维护态回归测试。说明见 [README](firmware/maixcam-chassis/README.md) |
| `firmware/maixcam-detect/` | 臂端相机视觉 app（色环/物料/圆环识别）：输出**像素观测**（环心/框 + 质量标志；臂系 mm 字段当前为 0），像素偏差由 ESP32 本地换算与闭环（A3） |
| `firmware/maixcam-streaming/` | MaixCAM 图传 app |
| `firmware/桌面圆环检测/` | PC 桌面圆环检测工具（Windows 一键脚本） |
| `docs/` | 现行案设计文档（中文）。`docs/new/` = 规划案/历史提案 |
| `script/` | 实机跑图脚本：`square_lap.py` 走 `POST /run`；`rotate_complex.py`/`rotate_cw.py` 走 `/turn` 且地址硬编码（待迁移） |
| `.agents/skills/` | 会话技能：`maixcam-ssh`、`maixcam-esp-flash`、`zdt-motor`、`can-nalyst-ii` |
| `temp/` | 临时脚本/截图（git 忽略，勿入库） |

各子目录的 `AGENTS.md`（如 arm 模块）只写该模块专有内容；项目级约束以本文件为准。

## 命令

```sh
# 底盘固件（PlatformIO；产物 .pio/build/esp32-s3-devkitc-1/firmware.bin）
(cd firmware/esp32-chassis && pio run)
(cd firmware/esp32-chassis && pio run -e esp32-s3-devkitc-1-move)   # 上车运动构建（唯一差异：CHASSIS_MOVE_LOCK=0）
(cd firmware/esp32-chassis && pio run -t upload --upload-port <port>)   # 直连 ESP 原生 USB；硬件变更，需授权

# 烧录（走 MaixCAM 桥；需授权；桥让出串口后烧录，不停桥）
python .agents/skills/maixcam-esp-flash/scripts/maixcam_esp_flash.py --host 192.168.100.104 check
python .agents/skills/maixcam-esp-flash/scripts/maixcam_esp_flash.py --host 192.168.100.104 flash --project firmware/esp32-chassis

# Python 回归（无硬件；退出码 0 = 通过，脚本内已处理 sys.path）
(cd firmware/maixcam-chassis && python tests/test_planner.py)   # 其余 tests/test_*.py 同理
(cd firmware/maixcam-detect && python tools/test_arm_protocol.py)
(cd firmware/maixcam-streaming && python -m unittest app.tests.test_viewer_contract)

# 部署 / 调试（MaixCAM 在线）
(cd firmware/maixcam-chassis && python deploy.py --host 192.168.100.104)         # 部署并启动 app
(cd firmware/maixcam-chassis && python deploy.py --host 192.168.100.104 --shot)  # 拉屏幕截图
curl --noproxy '*' http://192.168.100.104:8080/status   # 位置/航向/标定唯一可信来源

# 标定序列（入口带航向重置；zone=1|2，steps 为 turn/move）
curl --noproxy '*' -X POST http://192.168.100.104:8080/run -H 'Content-Type: application/json' \
  -d '{"zone":1,"steps":[{"turn":90},{"move":[2250,450]}]}'

# 链式取放的环→槽映射（1..3 的排列；默认占位 1/2/3）
curl --noproxy '*' -X POST http://192.168.100.104:8080/chain_map -H 'Content-Type: application/json' \
  -d '{"ring_for_slot":[1,2,3]}'

# 复位/搬车后重播种（带航向；例：启停区1、车头朝西 180°）
curl --noproxy '*' -X POST -H 'Content-Type: application/json' \
  -d '{"x":2250,"y":150,"heading_deg":180}' http://192.168.100.104:8080/calibrate
```

- 移动/转向试验统一走 `POST /run {"zone":1|2,"steps":[...]}`（入口自动带航向重置），不要用裸 `/move` `/turn` 拼序列：锚定基准会随时间漂移，绝对航向命令会整体偏且遥测看不出来。
- 构建/回归通过 ≠ 物理验收；实机动作（移动/转向/标定/烧录/重启）需明确授权。
- `tests/host/` 主机回归只在 `main` 分支（需 `git switch main`）：`(cd firmware/esp32-chassis && python tests/host/run.py --cxx g++)`；当前分支无此目录。
- MaixCAM 设备：SSH `root/root`，地址随热点漂移。`deploy.py` 与 [script/square_lap.py](script/square_lap.py) 用 `--host`/`MAIXCAM_IP`；`script/rotate_*.py` 地址硬编码；SSH/烧录技能用 `MAIXCAM_HOST`。设备侧 app 依赖 `maix`/`cv2`，只能在设备上运行；主机侧跑 Python 回归（C++ host 回归仅 `main` 分支）。

## 架构红线

- **两块 MaixCAM Pro（符号统一，见[机械臂模块设计](docs/机械臂模块设计.md) §一 A0）**：底盘相机（`192.168.100.104`）＝决策方，设计职责为任务状态机、航点表、任务序列下发与扫码；**已落地**桥内航点图/路径规划与 `/run` 序列下发（[app/planner.py](firmware/maixcam-chassis/app/planner.py) + [app/sequence.py](firmware/maixcam-chassis/app/sequence.py)；`GOTO_STATION` 落地前即实际执行通路，web「真实运行」= `GET /plan` → `POST /run`），**未落地**扫码/任务码识别与按任务码推进的完整任务状态机（当前只有示例任务码显示与二维码板静态几何）；**不持有/推算实时位姿、不做里程计→场地系换算**（A2），只读 `/status`、不进入 ESP32 控制环。臂端相机（`192.168.100.105`）＝末端/俯视视觉（色环、物料、圆环、码垛验证），输出**像素观测**（环心/框 + 质量标志；臂系 mm 字段当前为 0），**由 ESP32 本地换算与闭环**，不回传底盘相机（A3；不要新增回传链路）。
- **ESP32-S3 = 唯一运动执行者**：底盘 PID/里程计、SCARA+Z+夹爪、IMU、传感器、本地取放子状态。互锁以 [src/exec/exec.cpp](firmware/esp32-chassis/src/exec/exec.cpp) 为准：运动许可 `exec_nav_allowed()`（臂域空闲）；操纵许可 `exec_manip_allowed()`（nav 与臂域均空闲，NAV_SETTLING 也算忙）。`arm_is_busy()` 覆盖轴在动/转臂、扫描、对中、定位、取放序列。`0x02 STOP` 停轮 + 停臂 + 冻结序列 + 中止定位/扫描/对中，不发 ARRIVED/ACTION_RESULT。轴未确认停止属于 busy：禁止新运动、`0x25` 臂校准与置零。`0x06` 地图标定不查忙门，但会重置 odom/航向基准，轴未停稳时不要发。**台架底盘锁 `CHASSIS_MOVE_LOCK=1`（[src/config/safety.h](firmware/esp32-chassis/src/config/safety.h)）默认开启，未经授权不得解除。**
- **地图唯一维护者 = ESP32 [src/map.cpp](firmware/esp32-chassis/src/map.cpp)**：坐标系基准、odom→场地系换算、位置/航向推算、标定重播种、状态帧。相机侧只下发目标值、只读状态帧，**绝不持有/推算位置、绝不换算场地坐标**（A2）；像素观测→臂系偏差→场地系修正的换算与重播种全部在 ESP32 本地完成（A3）。
- **链路与串口**：底盘相机↔ESP32 = **USB CDC 115200** 唯一上位机链路（PC 烧录与桥共用原生 USB，分时插拔）；臂端相机↔ESP32 = **UART0 GPIO43(TX)/44(RX) 115200**（成帧/CRC 在 `src/link/arm_link.*`，消息层在 `src/link/arm_cam.*`）；常用分配：UART1 = IMU（15/16）、UART2 = 雷达（RX 6 / M_CTR 7）、CAN = 17/18。**引脚宏归各模块**：IMU [src/devices/imu_iwt603/imu_iwt603.h](firmware/esp32-chassis/src/devices/imu_iwt603/imu_iwt603.h)、雷达 [src/devices/x3_lidar/x3_lidar.h](firmware/esp32-chassis/src/devices/x3_lidar/x3_lidar.h)、舵机 [src/config/manip.h](firmware/esp32-chassis/src/config/manip.h)；[src/app/pins.h](firmware/esp32-chassis/src/app/pins.h) 的串口/CAN 与舵机段已同步；引脚归属仍以模块宏为准。MaixCAM 侧 UART0 须 `[comm] method=none`，否则整帧被吞。
- **任务执行通路**：设计约定（公理 A2.1）任务执行只走 `GOTO_STATION(station_id, action)`，场地坐标不出现在任务序列。固件尚未落地该命令；**过渡期实际通路 = 桥 `planner.py` 生成坐标 steps → `POST /run`**（web「真实运行」），带坐标 `MOVE_TO`/`TURN_TO` 同时是长期调试接口（共用同一底层执行）。命令分发以 [src/main.cpp](firmware/esp32-chassis/src/main.cpp) 为准。

## 定位、协议与标定红线

- **坐标系与常量**：场地 2400×2400mm、车道宽 400mm、车体限 300×300×400mm；x 右正、y 下正，原点左上，中心 (1200,1200)；启停区1 (2250,150)、启停区2 (2250,2250)。航向单位 **0.01°**，目标四态 0/90/180/270°；`MAP_HEADING_DEG=180`（上电车头朝西）。**复位默认播种启停区1**：车在启停区2 时 `/status` 报 `x=2250 y=150 calibrated=true` 是假绿，复位/搬车后必须显式重播种并读 `/status` 核对 `heading_deg`。
- **航向 = 纯陀螺 Z 轴积分**（开机不重置）；**禁用磁力计融合**（车体固有磁场实测不可用）；odom 为**世界系累积**。标度宏只是初值，`POST /gyro_scale` 只存 RAM，真值以 `/status.gyro_scale` 为准；调标度一次一变量，并用 `map_turn_scale_selfcheck()`（[src/nav/nav.cpp](firmware/esp32-chassis/src/nav/nav.cpp)，编码器弧长 ÷ 陀螺转角 ≈ `MECANUM_TURN_RADIUS_MM`=216mm）正交验证。**cw/ccw 不要做非对称逐样本标度**：会把振动整流成航向漂。
- **执行链 = NAV 速度闭环**（`src/nav/`；`NAV_POS_KP=1.2`、`NAV_YAW_KP=3.0`，20Hz；位置死区 5mm、航向死区 0.2°、到位稳定 200ms；不设累计耗时失败门）。不再提供 ZDT 位置模式，勿新增或切回。
- **协议帧**：`0xAA [len] 0xFE [cmd] ...`。移动段帧格式见[跑图方案](docs/跑图方案.md) §三，上报帧分散在 `src/app/chassis_events.*`（0x09/0x0A/0x0B/0x29/0x3B/0x3C；0x32 已定义但无调用）、[src/map.cpp](firmware/esp32-chassis/src/map.cpp)（0x05）、[src/radar_obst.cpp](firmware/esp32-chassis/src/radar_obst.cpp)（0x2C/0x2D）、[src/main.cpp](firmware/esp32-chassis/src/main.cpp)（0x30/0x31/0x39）；臂端链路见 [src/link/arm_link.h](firmware/esp32-chassis/src/link/arm_link.h)；协议索引见[软件系统设计](docs/软件系统设计.md) §六。关键命令：`0x02` STOP、`0x06` CALIBRATE、`0x07`/`0x08` 坐标移动/转向、`0x0C`-`0x0F` 点位序列下发/提交/中止（ESP 编译执行序列）、`0x16` STATION_ALIGN 站点精定位闭环（视觉环心→底盘位移，结果 `0x3B`；桥 `POST /align_station`）、`0x20` MANIP_ACTION（action 7 = 三环链式取放）、`0x25` ARM_CALIBRATE、`0x26` ARM_MOVE_MM（臂唯一运动入口）、`0x2B` 台架旁路（软限位+护栏+几何安全；默认关、RAM 复位恢复；仅台架、需授权，实机禁用）、`0x2E`/`0x38` 对中/扫描（回 `0x31`/`0x39`）、`0x2F` 臂端相机开关（A5，默认 STANDBY）、`0x37` ARM_RELEASE（维护态松轴：需支撑与授权，松轴后不得移动）、`0x3A` CHAIN_MAP（环→槽运行时映射，1..3 排列）、`0x33` 三槽批任务（桥端 `/onboard_batch` 入口在，但固件无 `case 0x33`，ACK=0 → 桥返回 403；不要声称可用）。完整命令表与分发以 [src/main.cpp](firmware/esp32-chassis/src/main.cpp) 为准。
- **标定红线（勿混）**：`0x06` 两参数 = 只标位置 + 重置显示基准，**不重定义「当前朝向=哪个场地方向」**；带航向三参数 = 把车当前朝向定义为 θ。搬车/ESP32 复位后只发两参数 → 固定航向偏差。**运动前必须读 `/status` 的 `heading_deg`，与期望差 ≤1°（死区 0.2°，实测残差 ±0.25~0.34°），超差重发带 `heading_deg` 的 `/calibrate`。`0x02 STOP` 后先读 `/status` 核对位姿与标定，再重发剩余步骤。**
- **安全网**：未标定（`/status.calibrated=false`）时 `MOVE_TO`/`TURN_TO` 一律拒绝，桥返回 403 + 明确错误，不得静默放行。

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
| 软件行为 / 协议 / 状态机 | [软件系统设计](docs/软件系统设计.md)（分层/状态机/协议索引）、[跑图方案](docs/跑图方案.md) |
| 机械 / 电气假设 | [GC2027PCB-v260921引脚分配表](docs/GC2027PCB-v260921引脚分配表.md)、[命题 PDF](docs/2027年第十届中国大学生工创大赛智能+工程创新赛道命题.pdf) |
| 航向 / 定位 / 里程计 | [src/imu.cpp](firmware/esp32-chassis/src/imu.cpp)、[src/imu_backend.h](firmware/esp32-chassis/src/imu_backend.h) + [src/imu_iwt603.cpp](firmware/esp32-chassis/src/imu_iwt603.cpp)、[src/mecanum.cpp](firmware/esp32-chassis/src/mecanum.cpp)、[src/map.cpp](firmware/esp32-chassis/src/map.cpp)、`src/nav/` |
| 导航参数 / 常量 | [src/chassis_config.h](firmware/esp32-chassis/src/chassis_config.h)、[src/config/nav.h](firmware/esp32-chassis/src/config/nav.h)、[src/config/mech.h](firmware/esp32-chassis/src/config/mech.h)、[src/config/safety.h](firmware/esp32-chassis/src/config/safety.h) |
| 机械臂设计前置约束 | [机械臂模块设计](docs/机械臂模块设计.md) §一（A0–A5，冲突以其为准） |
| 机械臂模块 / 取放 | [arm 模块 AGENTS](firmware/esp32-chassis/src/manip/arm/AGENTS.md)、[机械臂模块设计](docs/机械臂模块设计.md)（§五 模块、§七 协议、§八 链式流程、§九 验证状态） |
| 移动指令选型 | [跑图方案](docs/跑图方案.md) §三：设计约定任务执行走 `GOTO_STATION`（待落地）；当前过渡期实际通路 = 桥 planner 生成坐标 steps → `POST /run`；`MOVE_TO`/`TURN_TO` 亦为长期调试接口 |
| 桥 / 调试台 | [firmware/maixcam-chassis/README.md](firmware/maixcam-chassis/README.md)、`firmware/maixcam-chassis/app/`、[firmware/maixcam-chassis/web/index.html](firmware/maixcam-chassis/web/index.html) |
| 电机 / CAN 协议 | 技能 `zdt-motor`、`can-nalyst-ii` |

表中 `src/...` 均指 `firmware/esp32-chassis/src/...`。

## 文档约定

- **现行案 vs 规划案（红线）**：`docs/` 根下文档 + 固件源码 = 现行案；冲突以源码为准（引脚以模块宏为准、安全地图以实测表为准）；`docs/new/` = 规划案/历史提案（含已废除的 LuckFox 方案）。未明确指代「规划案」时一律按现行案，不得把规划案参数当现状引用、写码或标定。
- 文档用**中文**；竞争约束与测量值（尺寸/坐标/参数）**精确保留原值**，不近似。
- **写当前状态，不写变更历史**（避免「之前/现在/不再/已改名」）：变更故事放 git 提交。
- 新结论/实测数据 → `docs/实测/`；设计变更 → 对应设计文档。
- 正式工具随仓库放对应功能目录；临时脚本一律 `temp/`。
- **口径单一来源（红线）**：同一语义/常量/状态/字段只允许一处权威定义（代码宏、协议表或状态帧字段），其余位置只引用、不复制；修改口径时**同批**同步所有引用（源码注释、docs、AGENTS），不得靠事后集中整理。
- **待办标签统一**：计划内待办用 `TODO`、已知缺陷/风险用 `FIXME`、需决策/存疑用 `XXX`；禁止用「未完成」「待办」等模糊分类名作为章节标题或状态口径。
- **文件引用统一 Markdown 链接**：AGENTS 文件（根与模块）中的文件引用一律用 Markdown 行内链接（方括号文本 + 圆括号路径），路径相对本文件；文档、源码、图片同一规则。设计文档内引用其他文档/图片必须用链接，源码符号可保留行内代码。

## 已知问题（FIXME/XXX，勿当新 bug 反复排查）

以下均为已知问题，标签口径见「文档约定」。

- **FIXME** **CAN ERR_PASSIVE 偶发 0x36 丢包 → odom 降级**：查总线终端电阻。
- **A3 残留速度（丢停止帧 → 永久巡航）**：ZDT 速度模式保持最后速度；三层防护 L1 心跳 `ZDT_HEARTBEAT_MS=500`、L2 停止帧重发、L3 空闲编码器自愈。出现「软件说停了但车/航向在动」先看 `[M]`/`[Z] A3` 日志，别当陀螺漂移。
- **IMU 配置别乱写**：写模块配置前先读官方完整帧格式；IWT603 的 WZSTATIC 静默归零已由后端上电置 0，勿恢复默认。
- **航向标度只能正交验证**：odom、闭环残差、转向偏差全与陀螺同源，证明不了标度；唯一判据是 `map_turn_scale_selfcheck()`，异常先怀疑 IMU 量程/标定。
- **USB 重枚举**：桥死/大电流时 `ttyACM0↔ttyACM1` 循环出现，重启 MaixCAM 通常恢复，别当固件崩溃。

## 提交与推送

- 改固件后跑 `(cd firmware/esp32-chassis && pio run)`；改桥/相机后跑对应 `tests/test_*.py`；只报告实际跑过的命令。
- 提交前 `git status` 干净、`git log --oneline origin/arm_next..HEAD` 确认待推送内容；**push 前与用户确认**。
- commit message 用中文写「做了什么 + 为什么」，不复述代码。
- 不提交 `temp/`、构建产物（`.pio/`）、凭据/token。

## 修改本文件

- 本文件只放**指向 + 红线 + 最小可执行命令**：能链接就不展开，细节写进 `docs/` 或模块 `AGENTS.md`。
- 每条规则自包含，并链接「为什么」；压缩到清晰为止，不为省行数牺牲可执行性。
- 不写变更历史；命令/路径/常量变化时同批更新所有引用（含 docs 与模块 AGENTS），不留口径债。