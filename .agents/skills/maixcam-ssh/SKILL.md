---
name: maixcam-ssh
description: >
  SSH 连接 MaixCAM Pro，推送并运行 Python 代码。当用户提到"MaixCAM"、"MaixCAM Pro"、
  "推到 MaixCAM"、"在 MaixCAM 上跑"、"部署到 MaixCAM"时自动激活。
  提供 cmd（执行单条命令）、push（上传文件）、run（运行远程脚本）、shell（交互终端）四种模式。
  所有模式均通过 paramiko SSH 直连，无需 IDE 复制粘贴。
---

# MaixCAM Pro SSH 工作流

通过 SSH 直连 MaixCAM Pro，直接推送/执行 Python 代码，省去 IDE 手动操作。

## 连接信息

| 项目 | 值 |
|---|---|
| 设备 | MaixCAM Pro (SG2002, RISC-V 64, Buildroot Linux, Python 3.11) |
| IP | `192.168.43.29` |
| SSH | `root` / `root`，端口 22 |
| 代码路径 | `/tmp/maixpy_run/main.py`（默认推送位置） |
| UART | `/dev/ttyS0` ~ `/dev/ttyS3`，推荐用 `uart.list_devices()` 自动发现 |

## 四种工作模式

### 模式 A：单条命令 `cmd`

```python
import paramiko
c = paramiko.SSHClient()
c.set_missing_host_key_policy(paramiko.AutoAddPolicy())
c.connect('192.168.43.28', username='root', password='root', timeout=5)
_, stdout, _ = c.exec_command('python -c "print(1+1)" 2>&1', timeout=10)
print(stdout.read().decode())
c.close()
```

或用工具脚本：

```bash
python 当前工作目录/.zcode/skills/maixcam-ssh/scripts/maixcam_ssh.py cmd "print('hello')"
```

### 模式 B：推送脚本并运行 `push + run`

```python
import paramiko
c = paramiko.SSHClient()
c.set_missing_host_key_policy(paramiko.AutoAddPolicy())
c.connect('192.168.43.28', username='root', password='root', timeout=5)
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
python 当前工作目录/.zcode/skills/maixcam-ssh/scripts/maixcam_ssh.py push local_main.py --run
```

### 模式 C：运行已有远程脚本 `run`

```bash
python 当前工作目录/.zcode/skills/maixcam-ssh/scripts/maixcam_ssh.py run /tmp/maixpy_run/main.py
```

### 模式 D：交互终端 `shell`

```bash
python 当前工作目录/.zcode/skills/maixcam-ssh/scripts/maixcam_ssh.py shell
```

## 关键注意事项

1. **SSH 直连即可使用 maix 模块**——无需 IDE，`from maix import uart, time` 在 SSH 环境下完全可用。
2. **uart.read(n) 要求 n>0 或 n=-1**——MaixPy 不允许 `read(0)`，必须先 `available()` 检查。
3. **每次 exec_command 是独立会话**——UART 会在命令结束时自动 close。如需保持串口打开，把逻辑写进一个脚本再 `push + run`。
4. **设备 IP 可能变化**——如果连不上，先 ping 一下确认 IP。
