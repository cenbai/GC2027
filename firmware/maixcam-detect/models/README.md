# models/ — 设备端模型

本目录的 `.cvimodel` / `.mud` **随仓库入库**，这样克隆下来
`python deploy.py` 就能直接部署，不需要先跑一遍 t5 训练→转换链路。
重新训练后把新文件覆盖进来即可。

## 文件

| 文件 | 大小 | 说明 |
|---|---|---|
| `v4-2_int8.cvimodel` | 3.23 MB | 检测器（yolov8n, 320x320, 3 类 ring/ball/num）INT8 |
| `v4-2.mud` | 223 B | 检测器元数据（`model_type = yolov8`） |
| `v4-2-cls-ls_int8.cvimodel` | 1.54 MB | 环号分类器（yolov8n-cls, 64x64, 类 1/2/3）INT8 |
| `v4-2-cls-ls.mud` | 207 B | 分类器元数据（`model_type = classifier`） |
| `v5-3_int8.cvimodel` | 3.36 MB | 检测器（yolov8n, 320x320, **3 类 ring/ball/material**）INT8 |
| `v5-3.mud` | 228 B | 检测器元数据（`model_type = yolov8`，`labels = ring, ball, material`） |

模型参数来源：

- `temp/models/v4-2/weights/best.pt`（v4-2 检测器，mAP50 0.9860）
- `temp/models/v4-2-cls/weights/best.pt`（v4-2 环号分类器，top1 1.0000）
- `temp/models/v5-3/best.pt`（v5-3 检测器，mAP50 0.9812 / mAP50-95 0.9093）

### v4-2 与 v5-3 的语义差异（换模型前必读）

| | `v4-2`（现役） | `v5-3`（已验证上板，未接入 app） |
|---|---|---|
| 类 | ring / ball / num | ring / ball / material |
| `ball` 是什么 | **环心白盘**（数字裁切源） | **环心白盘**（同义） |
| 数字来源 | 独立的 `num` 框 + 二级分类器 | `ball` 框 + 二级分类器（见 `V5-3_RESULTS.md` §4.3/§7） |
| 物料 | 无（原本就没做） | `material` 类，**颜色不进模型** |
| 定色 | — | 运行时 LAB 判据（`temp/material_color.py`） |

v5-3 的详细实测见 `temp/dataset/V5-3_RESULTS.md`。接入 app 前必须先解决
`ARM_CAM_IF_IS_BALL` 的标志语义冲突（该文档 §9.1）。

## 重新生成（重训后）

完整流程与量化保真度数据见 `temp/quant/README.md`。简版：

```bash
# 1. Windows 侧导出 ONNX（用 yolo_train 环境）
cd temp/quant
python export_onnx.py           ../../models/v4-2/weights/best.pt     320 v4-2.onnx
python export_cls_nosoftmax.py  ../../models/v4-2-cls/weights/best.pt  64 v4-2-cls-ls.onnx

# 2. WSL Ubuntu-22.04 里转 INT8 cvimodel（tpu-mlir）
./run_all.sh

# 3. 覆盖本目录
cp v4-2_int8.cvimodel v4-2.mud v4-2-cls-ls_int8.cvimodel v4-2-cls-ls.mud \
   ../../firmware/maixcam-detect/models/
```

### v5-3 的转换命令（与 v4-2 的三处差异）

完整脚本见 `temp/quant/v5-3/convert_wsl.sh`。相对于 v4-2：

1. `labels` 从 `ring, ball, num` 改为 `ring, ball, material`（`.mud` 手写即可）
2. 检测器输出层名字**不变**（仍是 `/model.22/dfl/conv/Conv_output_0` 与
   `/model.22/Sigmoid_output_0`），3 类与 4 类不影响这两层命名
3. 标定集必须换成含**物料**的真实帧。`temp/quant/v5-3/calib/` 共 100 张：
   臂端相机圆环帧 60 + 手机实拍物料帧 30 + gc2027 帧 10（`temp/_prep_quant.py`）。
   不能只用圆环帧 —— 物料是新增类，标定集缺它会把该类的量化区间标偏

## 两条不能踩的坑

1. **分类器必须是"去掉图尾 Softmax"的版本**（`v4-2-cls-ls`）。MaixPy 约定
   模型输出原始 logits、由它自己做 softmax；带 Softmax 的模型会二次 softmax，
   把 `[0,0,1]` 压成 `[0.212,0.212,0.576]`，环号全错。
   导出用 `export_cls_nosoftmax.py`，不要用普通 `export_cls.py`。
2. **`.mud` 里的 `model =` 相对 `.mud` 所在目录解析**（实机已验证），
   所以两者必须放同一目录 —— 本目录即设备端对应目录。
