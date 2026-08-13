# maixcam-chassis — MaixCAM 侧底盘调试桥

MaixCAM Pro 与 ESP32 底盘之间的通信入口（正式链路，见 `docs/06-跑图方案.md`）。

```
浏览器(本地 index.html) → HTTP :8080 → MaixCAM(server.py) → /dev/ttyACM0 → ESP32 → CAN → ZDT 电机
```

| 文件 | 作用 |
|---|---|
| `web/server.py` | HTTP ↔ ESP32 USB 串口桥（纯透传，无状态）：`GET /status`、`POST /move`、`POST /calibrate` |
| `web/index.html` | 浏览器调试地图：2400×2400 场地、点击发车/标定位置（左上角原点坐标系，与 `esp32-chassis/src/map.cpp` 一致） |
| `deploy.py` | 部署工具：上传代码到 MaixCAM 并注册开机自启动（见下） |
| `maixcam_vision.py` | 视觉决策示例：识别红色 → 串口发 FORWARD/STOP 给 ESP32 |

## 部署（首次 / 改代码后）

```bash
python deploy.py          # upload + register（上传代码、注册自启动，幂等）
python deploy.py verify   # 检查设备上桥是否在跑、API 是否可用
```

设备 IP 默认 `192.168.43.28`，可用环境变量覆盖：`MAIXCAM_IP=192.168.43.xx python deploy.py`。

## 自启动机制

设备上（MaixCAM launcher app 机制）：

- `/maixapp/web/` — 桥代码
- `/maixapp/apps/chassis_bridge/` — 自启动 app（`main.py` 启动器）
- `/maixapp/auto_start.txt` — 注册表（含 `chassis_bridge`）

链路：开机 → launcher 读 `auto_start.txt` → 跑 `chassis_bridge/main.py` → 等 `/dev/ttyACM0`（ESP32 上电可能晚）→ 起 `server.py`（HTTP :8080），异常退出 3 秒自动重启。日志：`/maixapp/web/server.log`。

> 注意：部署后**无需重启设备**（auto_start 只在开机时读）；若手动 kill 了 launcher，重启设备恢复（launcher 不由 init 托管，不会自愈）。
