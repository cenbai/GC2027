# 2026-10-23 MaixCAM 局域网发现（mDNS）实测与 IP 漂移对策

> 起因：两块 MaixCAM 的 IP 由路由器 DHCP 分配，换热点/重启就会变，每次都要人工去路由器后台或 MaixVision 里看。
> 目标：弄清 MaixVision 到底怎么"看见"设备的，并把同一套机制落成仓库里的默认解析路径。
> 实测环境：Windows 11 + 两台 MaixCAM Pro（Buildroot/avahi），PC 网卡同时有 `192.168.100.102`（相机网段）、
> `172.20.165.102`（校园网）与三条 `169.254.x` 链路本地地址。

## 一、结论

1. **MaixVision 不扫网段**，走的是标准 **mDNS/avahi 服务发现**：设备端 avahi 广播 `_ssh._tcp.local`
   服务，实例名 = 设备 hostname（`maixcam-xxxx`）。客户端查 PTR 拿到实例名，再查 A 记录拿 IPv4。
   MaixVision 在断连时每 5s 轮询一次，连续 200 次无结果才重建实例。
2. **设备名固定在设备上，只有 IP 会漂**。本机实测对应关系：

   | 角色 | 设备名（hostname） | 当次 IP | 服务 |
   |---|---|---|---|
   | 底盘相机（决策/桥） | `maixcam-714d` | `192.168.100.101` | `:22` `:8080`（chassis_bridge）`:7899` |
   | 臂端相机（环检测） | `maixcam-a248` | `192.168.100.103` | `:22` `:7899`（无 `:8080`） |

   仓库文档中记的 `192.168.100.104` / `.105` 与本次实测不符（本次分配为 `.101` / `.103`），
   这也是「不写死 IP、按设备名或现查」的直接依据。
3. **Windows 原生就能解析 `.local`**，不需要装 Bonjour：`ping maixcam-714d.local`、
   `curl http://maixcam-714d.local:8080/status` 均直接可用（实测 `/status` 返回正常 JSON，
   `socket.gethostbyname` 也可解析）。

## 二、发现的实现要点（两个网络层坑，都实测过）

| 做法 | 结果 |
|---|---|
| 绑 `0.0.0.0:5353` 再发查询 | **发得出去，0 个响应** |
| 绑临时端口（`bind('', 0)`） | 正常收到两台相机的响应 |
| 只从 `172.20.165.102`（非相机网段）发 | **0 个响应** |
| 从 `192.168.100.102`（相机网段）发 | 两台都返回 |
| 对每条 `169.254.x` 链路本地地址设 `IP_MULTICAST_IF` | `OSError [WinError 10049]`，必须跳过而不是崩 |

因此实现必须：**绑临时端口 + 逐网卡设置 `IP_MULTICAST_IF` 各发一份**，并对 `169.254.x` 容错。

查询 PTR `_ssh._tcp.local` 后按 `maixcam` 前缀过滤实例（MaixVision 同款判据），
再从同一响应包的 A 记录取 IPv4；A 记录缺失时退化为响应源地址。

## 三、第三个坑：系统代理只放行纯 IP

本机开着代理（Clash，`127.0.0.1:7897`）。Windows 的代理绕过规则是**按"是不是纯 IP"判定的**：
`192.168.100.101` 走直连，`maixcam-714d.local` **不在绕过列表里**，于是 Python/curl 都把它转给代理，
拿到 `HTTP 502 Bad Gateway`，而 `ping`、`curl --noproxy '*'`、SSH 都正常——极易误判成"设备名不可用"。

| 访问方式 | 结果 |
|---|---|
| `curl http://maixcam-714d.local:8080/status`（走系统代理） | **502** |
| `curl --noproxy '*' ...` | 200 |
| `urllib.request.urlopen(...)`（读系统代理设置） | **502** |
| `urllib` + `ProxyHandler({})` 显式直连 | 200 |

因此仓库里所有访问桥的脚本一律**显式直连**（`build_opener(ProxyHandler({}))`），
不依赖用户 shell 的 `no_proxy`。

## 四、实测输出

```text
$ python .agents/skills/maixcam-ssh/scripts/maixcam_ssh.py discover --check
设备名              IPv4            角色       .local（推荐）
maixcam-714d     192.168.100.101 chassis  maixcam-714d.local  ssh=True bridge=True
maixcam-a248     192.168.100.103 arm      maixcam-a248.local  ssh=True bridge=False
```

```text
$ curl --noproxy '*' -s http://maixcam-714d.local:8080/status
{"x": 2250, "y": 150, "heading_deg": 175.89, "moving": false, "calibrated": true, ...}
```

耗时：`discover` 默认 3s 窗口，实测 3.1s 内两台都返回（首轮查询即响应）。

## 五、落到仓库里的用法

- 人工查看当前地址：`python .agents/skills/maixcam-ssh/scripts/maixcam_ssh.py discover`
  （`--role chassis|arm` 只取一台、`--name` 输出 `.local`、`--json`、`--check` 验端口）。
- 发现逻辑只有一处实现：maixcam-ssh 技能的 `discover` 子命令。其余工具按需调用它，
  不各自复制一份 mDNS 解析。
- 默认目标「按角色 mDNS 自动发现 → 设备名 `.local`」的入口：两个 `deploy.py`、
  烧录技能、`script/square_lap.py`、`script/rotate_*.py`、`tools/arm_traj.py`、
  `tools/install_watchdog.py`；图传那台没有固定角色，用 `MAIXCAM_STREAM_HOST` 指定设备名
  （`maixcam-streaming/deploy.py`、`桌面圆环检测/pc_ring_detect.py`）。
  `--host` / `MAIXCAM_IP` / `MAIXCAM_HOST` 仍可覆盖。
- HTTP 调试命令统一写 `maixcam-714d.local:8080`，命令行必须带 `--noproxy '*'`。

## 六、边界

- 设备改名或刷机成新 hostname 后，角色映射（`CHASSIS_NAME`/`ARM_NAME`）要同步改；
  名字对不上时 `discover` 会退化为端口特征判定（只有底盘桥监听 `:8080`）。
- mDNS 依赖同一广播域：跨网段/AP 隔离的网络上收不到响应，此时只能回退到 `--host <IP>` 或 USB RNDIS `10.42.0.1`。
- 本次只改了"发现 + 目标地址解析"与相关文档，未改设备端 app 代码或配置。
