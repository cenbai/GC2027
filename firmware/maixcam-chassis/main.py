"""
main.py — MaixCAM 部署入口（launcher / MaixVision 都从这里启动）。

实际逻辑在 app/ 包中，用 runpy 执行 app/__main__.py，保证包内相对导入可解析。
"""
import os
import runpy
import sys

_root = os.path.dirname(os.path.abspath(__file__))
if _root not in sys.path:
    sys.path.insert(0, _root)

if __name__ == "__main__":
    runpy.run_module("app", run_name="__main__", alter_sys=True)
