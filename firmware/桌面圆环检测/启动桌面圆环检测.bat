@echo off
rem 桌面圆环检测 - 双击启动入口
rem 依赖：Python 3 + opencv-python + numpy + websockets + pillow
cd /d "%~dp0"

where python >nul 2>nul
if %errorlevel%==0 (
    python pc_ring_detect.py --seconds 0
    goto :end
)
where py >nul 2>nul
if %errorlevel%==0 (
    py pc_ring_detect.py --seconds 0
    goto :end
)
echo [错误] 未找到 Python，请安装 Python 3 并勾选 "Add to PATH"。
:end
pause
