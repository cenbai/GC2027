"""app - 臂端 MaixCAM 圆环检测应用，跑在 fw 上。

DetectOnly 自己开相机读帧 -> V4 两级检测（YOLO ring/ball/num + 分类器读环号）
-> 画框上屏。无推流、无 UART 上行。
"""
