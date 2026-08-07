"""app - WebSocket+JPEG 软件图传应用，跑在 fw 上。

CamWsStream 自己开相机读帧 -> to_jpeg 压缩 -> WebSocket 推 JPEG。
无检测、无 UART 上行，和钢珠检测 app 物理分离。
"""
