"""Compile and run visual recovery regressions against the real controller.
Usage: python firmware/esp32-chassis/tests/host/run.py --cxx <g++>
No hardware access; binaries live under ignored temp/.
"""
import argparse
import os
from pathlib import Path
import shutil
import subprocess

parser = argparse.ArgumentParser()
parser.add_argument("--cxx", default="g++")
args = parser.parse_args()
cxx = shutil.which(args.cxx) or args.cxx
host = Path(__file__).resolve().parent
project = host.parent.parent
root = project.parent.parent
out = root / "temp" / "visual_recovery"
out.mkdir(parents=True, exist_ok=True)
env = dict(os.environ)
env["PATH"] = str(Path(cxx).resolve().parent) + os.pathsep + env.get("PATH", "")
for name in ("visual_recovery", "arm_can_fault", "can_recovery", "task_continuation", "nav_continuation", "scan_observe", "scan_machine", "getring_flow", "exec_interlock", "safe_geometry"):
    exe = out / (name + (".exe" if os.name == "nt" else ""))
    subprocess.run([cxx, "-std=c++17", "-static", "-I" + str(host),
                    "-I" + str(project / "src"), str(host / (name + ".cpp")),
                    "-o", str(exe)], check=True, env=env)
    subprocess.run([str(exe)], check=True, env=env)
