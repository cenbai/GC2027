"""
main.py — MaixCAM 部署入口。

MaixVision 需要根目录的 main.py 才能推送和运行。
实际逻辑在 app/ 包中。用 runpy.run_module 执行 app/__main__.py，
确保 app/ 内的相对导入（from . import params 等）能正确解析。
"""
import sys, os, runpy

# 将 CAM 根加入 sys.path，使 import app / fw / protocol 可解析
_root = os.path.dirname(os.path.abspath(__file__))
if _root not in sys.path:
    sys.path.insert(0, _root)

if __name__ == "__main__":
    runpy.run_module("app", run_name="__main__", alter_sys=True)
