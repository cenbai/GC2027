# maixcam-chassis — MaixCAM 底盘调试桥（标准 MaixCAM app）

MaixCAM Pro ↔ ESP32 底盘的调试/遥控入口（正式链路见 `docs/06-跑图方案.md`）。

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
| `app/bridge.py` | 桥核心：串口发现与重连、状态快照（HTTP 与界面共用的唯一真相） |
| `app/httpd.py` | HTTP API 线程 |
| `app/ui.py` | 屏幕面板：退出按钮 + 调试信息布局 + 截图落盘 |
| `app/__main__.py` | 组装与主循环（信号处理、退出清理） |
| `web/index.html` | 浏览器调试地图（本地打开，`?host=IP:8080` 指定桥地址） |
| `web/path-planning.html` | 路径规划辅助页 |
| `deploy.py` | 部署 / 启动 / 停止 / 拉屏幕截图 |
| `maixcam_vision.py` | 早期视觉决策示例（红色识别 → 串口 FORWARD/STOP），非当前链路，保留备查 |

## 屏幕界面

```
┌────────┬─────────────────────────────────────────────┐
│ 退出    │ 底盘调试桥 v2.0.0            ← 顶栏（按钮只占左侧）
├────────┴─────────────────────────────────────────────┤
│ 串口      /dev/ttyACM0 @115200  ●已连接                │
│ HTTP      192.168.43.8:8080  ●监听中  请求 12          │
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
| POST | `/calibrate` | `{"x":mm,"y":mm[,"heading_deg":deg]}` → 0x06 |
| POST | `/move` | `{"tx":mm,"ty":mm[,"speed":mm_s]}` → 0x07 |
| POST | `/turn` | `{"heading_deg":deg}` → 0x08 |
| POST | `/stop` | 0x02 停机 + 清队列 |
| POST | `/imu_calib` | 0x11 E56 官方陀螺校准（**车必须完全静止**）；ACK 只表示帧已下发，IMU 是否在线看 `/rawlog` 里的 `[I] calib resp cmd=0x70 status=1 OK` |

命令响应四态，**只有收到 ESP32 ACK=1 才回 `ok:true`**：

| 情况 | HTTP |
|---|---|
| ACK=1 执行 | 200 `{"ok":true,...}` |
| ACK=0 被固件拒绝（如未标定） | 403 + `hint` |
| 串口未连接 | 503 |
| 写成功但无 ACK | 504 |

## 部署 / 使用

```bash
python deploy.py                 # 推送 + 注册桌面应用 + 启动（设备 IP 自动探测）
python deploy.py --host 192.168.43.8
python deploy.py --run           # 启动后前台实时跟日志（Ctrl+C 只停跟日志）
python deploy.py --keep          # 启动后不跟日志
python deploy.py --stop          # 停 app + 清 auto_start + 恢复桌面
python deploy.py --full          # 先清空设备端 app 目录再全量推送
python deploy.py --shot          # 拉一张当前屏幕截图到 temp/bridge_ui.png
```

设备 IP 解析顺序：`--host` > 环境变量 `MAIXCAM_IP` > 候选列表探测（SSH 22 端口命中即用）。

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
