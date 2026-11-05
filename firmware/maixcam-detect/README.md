# maixcam-detect — 臂端 MaixCAM 圆环检测

臂端俯视视觉 app：相机读帧 → 检测圆环与环心数字 → 画框上屏。
现役模型 = **V5-4 单模型**（ring / ball / material，运行时 LAB 定色），已上板运行。
V4 两级（ring/ball/num + 分类器）保留在 `ring_detector_v4.py` 作为回退。
实测见 [上板实测](../../docs/实测/2026-10-28-V5-3融合检测模型上板实测.md) 与
[环靶漏检根因与 V5-4 曝光增广](../../docs/实测/2026-10-28-环靶漏检根因与V5-4曝光增广.md)。

```
camera(320x320) → YOLO 检测器(ring/ball/material) → 裁 ball 数字区 → 分类器读环号(1/2/3)
                → 物料读 LAB 定色 → 抖动滤波 → 画框 + 环号 + 颜色 → 屏幕
                  环 = 绿框 + 圆心红点 + 环号   环心白盘 = 蓝框   物料 = 黄框 + 颜色名
```

## 文件

| 文件 | 作用 |
|---|---|
| `main.py` | MaixVision 部署入口，`runpy` 起 `app` 包 |
| `app/ring_detector_v5.py` | **现役** V5 单模型检测器：ring/ball/material + 二级读号 + 运行时定色 |
| `app/material_color.py` | 定色模块（LAB `get_statistics`，阈值可覆盖） |
| `app/ring_detector_v4.py` | V4 两级检测器（回退用，当前未被 detect_stream 引用） |
| `app/smoother.py` | 极简防抖：就近配对 + EMA 位置平滑（无确认帧/无抑制） |
| `app/detect_stream.py` | DetectOnly 组件：相机 → 检测 → 画框 → 屏幕 |
| `app/params.py` | 全部可调参数（置信度/双缓冲/配对半径等） |
| `models/` | 4 个 cvimodel + .mud（入库，7.8 MB），见 `models/README.md` |
| `deploy.py` | 部署工具：推代码+模型，launcher 启动，实时日志 |
| `fw/` | 与 streaming 同源的组件框架（Channel/Component/Runtime） |

## 输出契约

`RingMaterialDetector.detect(img)` 返回 `(rings, balls, mats, ms)`：

```
rings = [(x, y, w, h, score, ring_no), ...]      # ring_no 为 1/2/3 或 None
balls = [(x, y, w, h, score, None), ...]         # 环心白盘，无环号
mats  = [(x, y, w, h, score, color), ...]        # color 为颜色名或 None
```

`x/y/w/h` 是**外接框**（YOLO 原样输出，不做圆形拟合），中心 = `(x+w/2, y+h/2)`。

⚠ **`ball` 是环心白盘，不是物料**（名字继承自更早的 Steel_ball 项目）。
物料是 `material` 类。`ball` 的用途是圈出数字所在处，供二级分类器读环号。

绘制在 `detect_stream.draw_result()`：环 = **绿框 + 圆心红点 + 右侧环号**，
环心白盘 = **蓝框**，物料 = **黄框 + 颜色名**。

三者是否过 `SimpleSmoother` 防抖由 `params.DET_SMOOTH_ENABLE` 控制（默认开）。
它只做"与上一帧就近配对 + EMA 位置平滑"：新目标立即出现、模型报什么画什么、
环号直接取当前帧读数。`DET_SMOOTH_ALPHA` 控制平滑强度（0.5 约 1 帧收敛）。

## 部署

模型随仓库入库，克隆下来可直接部署。缺文件时 deploy 会直接报错而不是推一半。

```bash
python deploy.py --full --keep   # 全量推送 + 启动 + 保持运行
python deploy.py --run           # 推送 + 启动 + 前台实时日志
python deploy.py --stop          # 停止 + 清 auto_start + 回桌面
python deploy.py --host <IP>
```

目标设备默认按角色 mDNS 自动发现（`maixcam-ssh` 技能的 `discover --role arm`），
失败则退到设备名 `maixcam-a248.local`；`--host` / `MAIXCAM_IP` 可覆盖。
app 装在 `/maixapp/apps/ring-detect/`，
经 `/maixapp/auto_start.txt` 注册，日志在 `/maixapp/tmp/last_run.log`。

## 实测（LicheeRv Nano / SG2002, MaixPy 4.12.5, 320×320）

| 项 | 值 |
|---|---|
| 检测器 `dual_buff=False` | 13.5 ms/帧 |
| 分类器 | 4.0 ms/裁剪 |
| 两级合计（同步） | 21.3 ms/帧 → 46.9 fps |
| 两级合计（流水线 `dual_buff=True`） | 16.1 ms/帧 → 62 fps（滞后一帧） |
| 实机 app 整帧（含相机读帧+画框+上屏） | 15–24 ms/帧 |
| 模型加载 | 0.36 s |
| 内存 | 128 MB 总量，运行中约 58 MB 可用 |

板端结果与 PC fp32 一致：坐标差 ≤4px、置信度差 ≤0.03；数字 1/2/3 全部读对。

## 五条设备端约定（都是实机踩出来的，改代码前先读）

1. **分类器必须是"去掉图尾 Softmax"的版本**（`v4-2-cls-ls`）。MaixPy 约定模型
   输出原始 logits、由它自己 softmax；带 Softmax 的模型会二次 softmax，把
   `[0,0,1]` 压成 `[0.212,0.212,0.576]`，环号全错。
2. **不要用 `nn.Classifier`** 跑这个分类器：实测它返回错误的 top-1
   （原始输出 `[-7.84,13.5,-6.41]` 却报 class 0）。用 `nn.NN` +
   `forward_image` + argmax。
3. **`.cvimodel` 上板必须配 `.mud`**，否则报 `model_type key not found`。
   `.mud` 里的 `model =` 相对 `.mud` 所在目录解析。
4. **`nn.YOLOv8(dual_buff=True)` 的 `detect()` 返回上一帧结果**，首次调用必然
   0 个目标。连续相机循环可用（+25% 帧率），单帧语义必须 `False`。
5. ⛔ **`nn.YOLOv8(dual_buff=True)` 会持续泄漏内存，必须保持关闭**
   （2026-10-16 实机 A/B 定案）。在 `192.168.100.105` 上改生产 app 参数、
   一次一变量、各测 120 s：

   | 臂 | 配置 | RSS 斜率 |
   |---|---|---|
   | A | 检测开 + 上屏开 + `dual_buff=True` | **+2.10 kB/s**（VmPeak +1.93）|
   | B | 检测关 + 上屏开 | **+0.00 kB/s**（排除相机/绘制/上屏）|
   | C | 检测开 + 上屏关 | +1.73 kB/s（排除显示路径）|
   | D | 检测开 + 上屏开 + `dual_buff=False` | **+0.00 kB/s** |
   | E | A 的重复 | +1.23 kB/s（可复现）|

   ⇒ 增长 100% 来自 dual_buff 流水线（≈46 B/帧）。128 MB 的板子上它会导致内核
   OOM 强杀（历史现场 6.94 h / 7.0 h）。`params.DET_DUAL_BUFF` **必须为 `False`**。
   附带好处：dual_buff=True 会让 `detect()` 返回**上一帧**结果，在视觉伺服闭环里
   等于白送一帧时延——关掉它同时消除了这个时延源。

另：**检测器只报「画面内可见范围」，绝不改写框形**（`_clip_box`）。框裁到图像边界后
`x,y >= 0` 且 `x+w <= W, y+h <= H`，框心必然落在画面内 —— 这是比任何「只往上挪」的偏方
更强的安全保证（ESP32 的 `align_core` 对 `cu/cv` 没有画面边界检查）。

⛔ **禁止把环框钳成正方形（如 `h = min(h, w)`）**：ESP32 的 `ARM_VIS_BOX_ASPECT_MAX`(1.15)
是唯一可靠的截断/碎片防线（`align_core.cpp`：「半环是长方形(≈2:1)被宽高比门拦下」）。
实测 v3.mp4 1953 个环框：长宽比 >1.6 的垃圾框原本 100% 被该门拒，钳成正方形后只剩
10.6% 被拒（89.4% 的碎片被洗成「合格环」）；全部环框里能被形状门拒的比例从 37.4% 掉到
6.1%。同时框心中位偏移 2.2 px、P90 20.8 px（框宽中位 134 px），直接进纵向对中闭环。

协议里 `w/h` 自 2026-11-06 起是 **u16 原样像素**（每项 20 字节）：画面 320 也能如实上报，
不再有"压进 255、又无饱和标记"的歧义。此前 u8 时代靠 `fit_wh_u8` 以框心为不动点等比
缩放，尺寸被低估最多 20%，ESP32 分不清"255 是真值"还是"被压过的 323"，"框太大=离太近"
这唯一的安全事实被丢掉（实机因此把下降排他压到 170mm 深度上限）。

另：屏幕中文（"退出"）需 `image.load_font` 加载
`/maixapp/share/font/SourceHanSansCN-Regular.otf`，内置字体只有 ASCII，
不加载时中文画成 `?????`。字体缺失不影响检测，代码里已降级。

## 尚未做

- **定色未接任务码**：`params.DET_EXPECTED_COLORS` 现在是空列表（单物料独立判色 93.8%）。
  填上本批 3 个颜色名后走排列配对，赛题场景实测 100%。等任务码解析做完就填。
- **定色阈值未接 `/params`**：阈值在 `material_color.DEFAULT_TH`，可用
  `ColorAssigner(th=...)` / `set_thresholds()` 覆盖，但还没有桥侧调参入口。
  命题明示现场物料有色差，这些阈值不能烧死。
- 全视频回归只在 PC 上做过（48 帧手标基准 83.3%），没在板上重跑。