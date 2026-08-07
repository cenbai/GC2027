' 桌面圆环检测 - 无控制台窗口启动（安静运行，日志不可见）
' 依赖：Python 3 + opencv-python + numpy + websockets + pillow
Set fso = CreateObject("Scripting.FileSystemObject")
dir = fso.GetParentFolderName(WScript.ScriptFullName)
Set ws = CreateObject("Wscript.Shell")
ws.CurrentDirectory = dir
' 第 2 个参数 0 = 隐藏窗口
ws.Run "python pc_ring_detect.py --seconds 0", 0, False
