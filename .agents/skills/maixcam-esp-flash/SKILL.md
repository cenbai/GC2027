---
name: maixcam-esp-flash
description: 通过 MaixCAM Pro 的 USB Host 为 ESP32-S3 编译、上传和烧录 PlatformIO 固件。用户提到“通过 MaixCAM 烧录 ESP”、“MaixCAM 给 ESP 下载”、“ESP 连在 MaixCAM USB 上”、“/dev/ttyACM0 烧录”、“远程刷 ESP32”或需要检查该下载链路时使用。默认使用 MaixCAM SSH 和远端 esptool；目标 MaixCAM 默认自动解析（角色 mDNS 发现 → 设备名，IP 漂了不用改）；烧录是对硬件状态的外部更改，未获明确授权时只检查、不烧录。
---

# MaixCAM → ESP32-S3 USB 烧录

## 已确认的项目链路

默认**走桥**（底盘调试桥 app 自己让出串口、跑 esptool、收回重连 —— 不停桥、不重启 MaixCAM）：

```text
本机 PlatformIO 构建
  → HTTP POST http://<MaixCAM>:8080/esp/firmware   （上传 firmware.bin）
  → HTTP POST http://<MaixCAM>:8080/esp/flash      （桥让出串口 + python3 -m esptool write-flash）
  → 轮询 GET /esp/state                            （进度/结果：Hash of data verified）
  → GET /status                                    （桥自动重连串口，无需干预）
```

备用链路 `--via ssh`（仅在桥不可用时）：SSH/SFTP 上传 → 远端 esptool 直烧，
该路径要求串口空闲（必要时先 `deploy.py --stop`）。

**为什么不是"直接 SSH 跑 esptool"**：实测串口并非独占（桥持有 ttyACM0 时 esptool
`chip-id` 仍能连上），但 `write-flash` 期间桥的 reader 线程会抢读同端口数据导致失败；
串口必须由单一所有者让出并收回，这件事现在由桥自己做（`firmware/maixcam-chassis/app/flash.py`）。

当前项目的默认设备信息：

| 项目 | 值 |
|---|---|
| MaixCAM SSH | `root@maixcam-714d.local`（设备名，IP 随 DHCP 漂；当前 IP 用 `discover` 查），密码 `root` |
| 桥 HTTP | `http://<MaixCAM>:8080`（`/esp/*` 接口，见桥 README） |
| ESP USB 端口 | `/dev/ttyACM0` |
| 芯片 | ESP32-S3 |
| 默认烧录地址 | `0x10000` |
| 远端 esptool | `python3 -m esptool` |
| 项目固件 | `firmware/esp32-chassis` |
| 构建产物 | `firmware/esp32-chassis/.pio/build/esp32-s3-devkitc-1/firmware.bin` |

> ⚠️ 底盘相机的 IP 会随热点/网络环境变化，**不要写死**。脚本默认按顺序解析目标：`--host` > `MAIXCAM_HOST` > mDNS 自动发现（`maixcam-ssh` 技能 `discover --role chassis`）> 设备名 `maixcam-714d.local`。
> 烧录/桥都在底盘相机上，所以默认找 chassis；连不上时先跑发现确认它在不在线：
>
> ```bash
> python ../maixcam-ssh/scripts/maixcam_ssh.py discover --check
> ```

使用本项目的 `maixcam-ssh` skill 连接 MaixCAM（同一套设备发现与地址解析）。若该 skill 未加载，可通过 Paramiko 使用上表 SSH 参数执行命令。

## 授权边界

烧录会覆盖 ESP32 应用分区并自动复位设备，属于外部且难以撤销的操作。

- 用户明确说“烧录”“刷进去”“下载到 ESP”“升级固件”时，可以执行完整流程。
- 用户只说“检查下载链路”“看能否识别 ESP”时，只检查 USB、esptool 和 chip-id，不上传或写入。
- 只构建或只检查产物时，不触碰 MaixCAM 与 ESP。
- 不要擅自运行烧录后的电机、CAN、UART 或机械动作测试；这需要单独授权。
- **不要把 `POST /move` 当"接口探活"**：未标定时它被拒（403），一旦固件已标定就会**真的开动**
  （实测代价：车被开走并在看门狗超时后停在 (1116,1174)）。探活只用 `GET /status` / `GET /ping`。
- **烧录/复位会清掉航向零点定义**：复位瞬间车头朝向被当作默认零点，但 `calibrated` 可能已是
  `true`（`(2250,150) 180°`）——这是"看似已标定"的默认值，**运动前必须重定义航向零点**：
  `POST /calibrate {"x":2250,"y":150,"heading_deg":180}`（车摆在启停区1、车头朝西），
  然后读 `/status` 确认 `yaw≈180.00` 才能发 `/move` `/turn`。
- **只发 `{"x","y"}` 不解决问题**：两参数 `0x06` 只播位置、不重定义"当前朝向=哪个场地方向"
  （实测：车头朝东时只发两参数 → 后续 `TURN_TO` 整体偏 ~90°、车乱转）。
- **不要把 `/move` 当探活**：未标定它会 403，标定后它会真的开动（实测被开走并在看门狗超时后停下）。

## 执行脚本

技能已附带可复用脚本：

```text
./scripts/maixcam_esp_flash.py
```

### 只检查链路（不上传、不烧录）

```bash
python "./scripts/maixcam_esp_flash.py" check      # --host 可省略，默认自动解析底盘相机
```

脚本会确认桥 HTTP（`/esp/state`）、串口 open/maintenance 状态与 ESP 连接。这是用户只要求检查链路时使用的命令。

### 抓取 ESP32 串口日志（只读，验证启动/运行输出）

```bash
python "./scripts/maixcam_esp_flash.py" log --duration 8
```

- `--duration 8`：抓取 8 秒后自动退出（默认）；`--duration 0` 持续监控，Ctrl+C 停止
- `--baud 115200`：串口波特率（默认 115200）
- 自动上传远端捕获脚本到 MaixCAM `/tmp/esp_log_capture.py` 后流式打印，日志逐行实时显示
- 适用：烧录后确认启动、看 `[X]` 手柄扫描/连接日志、排障 CAN/UART/IMU 输出
- 只读操作：不向 ESP 发送任何命令

### 构建并烧录标准底盘项目（默认走桥）

在项目根目录执行：

```bash
python "./scripts/maixcam_esp_flash.py" flash \
  --project "E:/Project/GC2027/firmware/esp32-chassis"
```

脚本依次执行本地构建、HTTP 上传固件、`POST /esp/flash`、轮询进度并校验
`Hash of data verified`，最后确认桥已重连串口。只有用户明确授权烧录时才运行该命令。

常用可选参数：

```text
--host <设备名|IP>          覆盖目标 MaixCAM（默认自动解析，一般不用给）
--no-build                  使用已有 firmware.bin，不重新构建
--firmware <文件>           指定现成的 firmware.bin
--environment <名称>        指定 PlatformIO 环境
--via bridge|ssh            烧录通路（默认 bridge 走桥；ssh = 备用链路，要求串口空闲）
--port /dev/ttyACM0         指定 MaixCAM 上的 USB 串口节点
--http-port 8080            桥 HTTP 端口
--baud 460800               指定 esptool 烧录波特率
--address 0x10000           指定写入地址
```

## 手工流程

### A. 主链路：走桥（桥端接口，脚本就是这么做的）

1. 本机构建：`pio run -d firmware/esp32-chassis`（构建失败就停，不上传旧产物冒充）；
   产物 `firmware/esp32-chassis/.pio/build/esp32-s3-devkitc-1/firmware.bin`。
2. 上传固件（raw body，就是 firmware.bin 本身）：

```bash
curl -s -X POST --data-binary @firmware/esp32-chassis/.pio/build/esp32-s3-devkitc-1/firmware.bin \
  -H "Content-Type: application/octet-stream" http://<MaixCAM>:8080/esp/firmware
```

3. 起烧（立即返回，桥自己让出串口）：

```bash
curl -s -X POST -H "Content-Type: application/json" \
  -d '{"address":"0x10000","baud":460800}' http://<MaixCAM>:8080/esp/flash
```

4. 轮询状态与进度（`phase` 走 holding → running → done/failed；`progress` 是百分比）：

```bash
curl -s http://<MaixCAM>:8080/esp/state    # 尾部输出 + ok + elapsed_s
curl -s http://<MaixCAM>:8080/esp/log      # 完整 esptool 输出
```

5. 判定成功：`phase=done` 且 `ok=true`（等价于 esptool 报 `Hash of data verified.`）。
   随后 `GET /status` 应看到 `serial.open=true`、`connected=true`（桥自动重连，无需重启）。

### B. 备用链路：SSH 直烧（仅桥不可用时）

只有在脚本不适配特殊项目或排查故障时，才拆开执行以下步骤。
注意：这条路要求串口空闲；桥在跑时先 `python deploy.py --stop`（新版会 SIGTERM→SIGKILL 兜底）。

### B1. 检查 MaixCAM 与 ESP USB 枚举

通过 SSH 在 MaixCAM 上运行：

```sh
ls -l /dev/ttyACM0
python3 -m esptool version
python3 -m esptool --chip esp32s3 --port /dev/ttyACM0 chip-id
```

成功时应看到：

```text
Connected to ESP32-S3 on /dev/ttyACM0
USB mode: USB-Serial/JTAG
MAC: xx:xx:xx:xx:xx:xx
```

常见异常：

| 现象 | 处理 |
|---|---|
| 没有 `/dev/ttyACM0` | 检查 USB 线、ESP 供电与 MaixCAM USB Host 模式；不要猜测串口号。 |
| `Failed to connect` | 检查 ESP 是否正常供电、USB 数据线及端口是否被其他进程占用。 |
| `esptool` 模块不存在 | 使用 `python3 -m esptool` 确认；缺失时报告，不擅自联网安装。 |
| 芯片不是 ESP32-S3 | 停止，不能按本流程继续。 |

### B2. 上传构建产物

上传到 MaixCAM 的临时目录，例如：

```text
/tmp/esp32-chassis-firmware.bin
```

使用 SFTP。上传完成后在远端核对文件存在与大小：

```sh
ls -lh /tmp/esp32-chassis-firmware.bin
```

### B3. 烧录并校验

执行：

```sh
python3 -m esptool --chip esp32s3 --port /dev/ttyACM0 --baud 460800 \
  write-flash 0x10000 /tmp/esp32-chassis-firmware.bin
```

成功标准必须同时包含：

```text
Wrote ... bytes
Hash of data verified.
Hard resetting via RTS pin...
```

只有看到 `Hash of data verified.` 才能报告烧录成功。

### B4. 结果汇报

简洁说明：

- 本地构建是否成功；
- MaixCAM 是否识别 ESP32-S3；
- 写入的地址和固件大小；
- 是否出现 `Hash of data verified.`；
- ESP 是否已经由 RTS 自动复位。

不要声称“程序运行正常”或“电机正常”，除非用户另行授权并已执行相应验证。

## 不做的事

- 不使用 MaixCAM UART 来代替 USB 烧录，除非用户明确要求切换到 UART 下载链路。
- 不擦除整片 Flash；只写入指定的应用分区地址。
- 不在烧录后自动发送 CAN、UART、电机或底盘动作命令。
- 不因为 `/dev/ttyACM0` 存在就假定它必定是 ESP；必须执行 `chip-id` 确认。
