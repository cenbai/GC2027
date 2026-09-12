# models/ — 设备端 V4 模型

本目录的 `.cvimodel` / `.mud` **随仓库入库**（共 4.6 MB），这样克隆下来
`python deploy.py` 就能直接部署，不需要先跑一遍 t5 训练→转换链路。
重新训练后把新文件覆盖进来即可。

## 文件

| 文件 | 大小 | 说明 |
|---|---|---|
| `v4-2_int8.cvimodel` | 3.23 MB | 检测器（yolov8n, 320x320, 3 类 ring/ball/num）INT8 |
| `v4-2.mud` | 223 B | 检测器元数据（`model_type = yolov8`） |
| `v4-2-cls-ls_int8.cvimodel` | 1.54 MB | 环号分类器（yolov8n-cls, 64x64, 类 1/2/3）INT8 |
| `v4-2-cls-ls.mud` | 207 B | 分类器元数据（`model_type = classifier`） |

模型参数来源：`temp/models/v4-2/weights/best.pt`（检测器，mAP50 0.9860）与
`temp/models/v4-2-cls/weights/best.pt`（分类器，top1 1.0000）。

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

## 两条不能踩的坑

1. **分类器必须是"去掉图尾 Softmax"的版本**（`v4-2-cls-ls`）。MaixPy 约定
   模型输出原始 logits、由它自己做 softmax；带 Softmax 的模型会二次 softmax，
   把 `[0,0,1]` 压成 `[0.212,0.212,0.576]`，环号全错。
   导出用 `export_cls_nosoftmax.py`，不要用普通 `export_cls.py`。
2. **`.mud` 里的 `model =` 相对 `.mud` 所在目录解析**（实机已验证），
   所以两者必须放同一目录 —— 本目录即设备端对应目录。
