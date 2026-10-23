---
name: maixcam-ssh
description: >
  SSH 连接 MaixCAM Pro，推送并运行 Python 代码；并按设备名/mDNS 发现局域网内的相机。
  当用户提到"MaixCAM"、"MaixCAM Pro"、"推到 MaixCAM"、"在 MaixCAM 上跑"、"部署到 MaixCAM"、
  "相机 IP 变了"、"找不到相机"时自动激活。
  提供 discover（mDNS 发现设备与当前 IP）、cmd（执行单条命令）、push（上传文件）、
  run（运行远程脚本）、shell（交互终端）五种模式。
  所有模式均通过 paramiko SSH 直连，无需 IDE 复制粘贴。
---

# MaixCAM Pro SSH 工作流

通过 SSH 直连 MaixCAM Pro，直接推送/执行 Python 代码，省去 IDE 手动操作。

## 连接信息

| 项目 | 值 |
|---|---|
| 设备 | MaixCAM Pro (SG2002, RISC-V 64, Buildroot Linux, Python 3.11) |
| 地址 | **按设备名**（`maixcam-714d.local` 底盘相机 / `maixcam-a248.local` 臂端相机）；IP 随 DHCP 漂，别写死 |
| 发现 | `python scripts/maixcam_ssh.py discover`（mDNS，见下；与 MaixVision 同一机制；下文命令路径均相对本技能目录） |
| USB 网络（兜底） | `10.42.0.1`：MaixCAM USB-C 作 RNDIS 设备，PC 侧 DHCP 拿到 `10.42.0.100`+ |
| SSH | `root` / `root`，端口 22 |
| 代码路径 | `/tmp/maixpy_run/main.py`（默认推送位置） |
| UART | `/dev/ttyS0` ~ `/dev/ttyS3`，推荐用 `uart.list_devices()` 自动发现 |

## 设备发现（IP 老是变，用名字或现查）

两台 MaixCAM 的 IP 由路由器 DHCP 分配，换个热点/重启就可能变。名字是设备上
`hostname` 的输出，**固定不变**，所以优先用名字；需要 IP 时现查。

发现机制与 MaixVision（`D:\MaixIDE`）完全相同：设备端 avahi 广播
`_ssh._tcp.local` 服务，实例名就是主机名；客户端发 PTR 查询再补 A 查询拿到 IPv4。
MaixVision 每 5 秒轮询一次，本脚本按需发一次。纯标准库实现，不需要 Bonjour/zeroconf。

```bash
# 列出所有 MaixCAM：设备名 / 当前 IP / 角色
python scripts/maixcam_ssh.py discover

# 只查某个角色的当前地址（给 --host 用）：默认输出 IP，--name 输出设备名
python scripts/maixcam_ssh.py discover --role chassis        # -> 当前 IP，如 192.168.100.101
python scripts/maixcam_ssh.py discover --role arm --name     # -> maixcam-a248.local

# JSON / 连端口一起验（ssh=22, bridge=8080）/ 看网卡跳过详情
python scripts/maixcam_ssh.py discover --json
python scripts/maixcam_ssh.py discover --check
python scripts/maixcam_ssh.py discover -v --wait 5
```

参数：`--role chassis|arm` 只输出一台的地址、`--name` 输出 `.local`、`--json`、
`--check` 补探 `:22`/`:8080`、`--wait N`（监听秒数，默认 3）、`-v` 打印被跳过的网卡。
退出码：找到返回 0，没找到返回 1 并在 stderr 说明原因。

角色 = 设备名映射（`CHASSIS_NAME` / `ARM_NAME`，可用 `MAIXCAM_CHASSIS_HOST` /
`MAIXCAM_ARM_HOST` 覆盖）；名字对不上时退化为端口探测（只有底盘桥监听 :8080）。

**所有子命令的目标地址解析顺序**（不用每次给 `--host`）：

```
--host  >  MAIXCAM_HOST  >  --role/MAIXCAM_ROLE 的 mDNS 发现  >  设备名 maixcam-714d.local
```

以上都不通时手动指定：`--host 10.42.0.1`（USB RNDIS 直连，见文末「USB 网络」）。

```bash
python scripts/maixcam_ssh.py --role arm cmd "print('hi')"   # 直接按角色连臂端相机
MAIXCAM_ROLE=chassis python scripts/maixcam_ssh.py shell
```

> Windows 自带 mDNS 解析，`ping maixcam-714d.local` 直接可用。
> **用 HTTP 访问设备名时要绕开系统代理**：代理软件（Clash 等）的绕过规则只对纯 IP 生效，
> `.local` 会被转给代理得到 `502`。命令行加 `--noproxy '*'`，Python 用
> `build_opener(ProxyHandler({}))`（仓库脚本已内置），或设 `no_proxy=.local`。
> 解析结果可能优先返回 IPv6，要 IPv4 用 `discover` / `--role`。

发现逻辑只在本脚本里实现一次。仓库其他工具（两个 `deploy.py`、烧录技能、`script/` 下
各脚本、`tools/arm_traj.py`、`tools/install_watchdog.py`）按需 shell 调用这里的
`discover`，默认目标都是「角色 mDNS 发现 → 设备名 `.local`」，不用人工查 IP。
图传那台相机没有固定角色，用 `MAIXCAM_STREAM_HOST` 指定设备名。

## 五种工作模式

### 模式 0：发现设备 `discover`

见上节「设备发现」。设备 IP 变了先跑它，不要靠肉眼看路由器后台。

### 模式 A：单条命令 `cmd`

```python
from maixcam_ssh import connect   # 目标地址自动解析（--host/MAIXCAM_HOST/角色发现/设备名）
c = connect()
_, stdout, _ = c.exec_command('python -c "print(1+1)" 2>&1', timeout=10)
print(stdout.read().decode())
c.close()
```

或用工具脚本：

```bash
python scripts/maixcam_ssh.py cmd "print('hello')"
```

### 模式 B：推送脚本并运行 `push + run`

```python
from maixcam_ssh import connect   # 目标地址自动解析，不用传 IP
c = connect()
# 上传
sftp = c.open_sftp()
with sftp.file('/tmp/maixpy_run/main.py', 'wb') as f:
    f.write(open('local_main.py', 'rb').read())
sftp.close()
# 运行
_, stdout, _ = c.exec_command('python /tmp/maixpy_run/main.py 2>&1', timeout=20)
print(stdout.read().decode())
c.close()
```

或用工具脚本：

```bash
python scripts/maixcam_ssh.py push local_main.py --run
```

### 模式 C：运行已有远程脚本 `run`

```bash
python scripts/maixcam_ssh.py run /tmp/maixpy_run/main.py
```

### 模式 D：交互终端 `shell`

```bash
python scripts/maixcam_ssh.py shell
```

## 关键注意事项

1. **SSH 直连即可使用 maix 模块**——无需 IDE，`from maix import uart, time` 在 SSH 环境下完全可用。
2. **uart.read(n) 要求 n>0 或 n=-1**——MaixPy 不允许 `read(0)`，必须先 `available()` 检查。
3. **每次 exec_command 是独立会话**——UART 会在命令结束时自动 close。如需保持串口打开，把逻辑写进一个脚本再 `push + run`。
4. **别写死 IP**——默认按设备名 `maixcam-714d.local` / `maixcam-a248.local` 解析；临时换链路用 `MAIXCAM_HOST=<IP>`（USB RNDIS `10.42.0.1`），查当前 IP 用 `discover`。
5. **发现的两个实测坑**——(a) 套接字必须绑**临时端口**，绑 5353 会一个响应都收不到；(b) 多网卡时必须逐网卡 `IP_MULTICAST_IF` 发送，只从非相机网段发收不到。`discover -v` 会打印被跳过的网卡（如 `169.254.x` 链路本地地址会报 `WinError 10049`）。
6. **Git Bash 会改写以 `/` 开头的远程路径**——`run /tmp/x.py` 里的 `/tmp`、`/maixapp` 会被 MSYS 翻成 Windows 本机路径（`/tmp` → `%TEMP%`，`/maixapp` → `<Git 安装盘>:\maixapp`），设备上就找不到文件。脚本对 `run`/`push --remote` 的**远程路径**用 `cygpath -u` 反翻译回 POSIX 形式；自己拼命令绕过脚本时，需 `MSYS_NO_PATHCONV=1` 或写 `//tmp/x.py`。
7. **HTTP 访问 `.local` 要绕系统代理**——代理绕过规则只认纯 IP，`.local` 会 502；详见上面「设备发现」末尾的提示（实测记录见 [docs/实测/2026-10-23MaixCAM局域网发现mDNS实测.md](../../../docs/实测/2026-10-23MaixCAM局域网发现mDNS实测.md)）。

## USB 网络（直连兜底链路）

MaixCAM Pro 的 USB‑C 配置为 **device + RNDIS**：插到 PC 即出现 `Remote NDIS based Internet Sharing Device`，PC 由 MaixCAM 的 `udhcpd` 分到 `10.42.0.100+`，直连 `10.42.0.1:22`。

由 `/boot` 下的标志文件驱动，启动脚本 `/etc/init.d/S08usbdev`（建 gadget）与 `/etc/init.d/S30gadget_nic`（起 usb0 + DHCP）读取：

| 文件 | 作用 |
|---|---|
| `/boot/usb.dev` | 切 device 模式（与 `/boot/usb.host` 互斥） |
| `/boot/usb.rndis` | 启用 RNDIS 网卡 |
| `/boot/rndis.ipv4_prefix` | 固定网段，当前 `10.42.0`（MaixCAM = `10.42.0.1`） |
| `/boot/usb.rndis.mac` | 固定 MAC，当前 `02:00:00:00:42:01` |

**回到 host 模式**（例如用 MaixCAM 给 ESP32 烧录）：删除 `/boot/usb.dev`，创建 `/boot/usb.host`，重启。

运行时手动应用：`/etc/init.d/S08usbdev start && /etc/init.d/S30gadget_nic start`。
