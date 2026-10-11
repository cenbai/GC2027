"""MaixCAM Pro 板载B3补光灯：启动开启、数据模式切换/退出不熄灭。"""
import os
from pathlib import Path


def ensure_on():
    # B3为官方gpio_board_led_light示例补光口；A14是状态灯，不能混用。
    from maix import sys, pinmap, err
    device = sys.device_id()
    if device not in ("maixcam_pro", "maixcam"):
        raise RuntimeError("本应用补光引脚仅核验MaixCAM/Pro，当前设备=" + device)
    err.check_raise(pinmap.set_pin_function("B3", "GPIOB3"), "illumination B3 pinmap")
    # GPIOB3=chip1 offset3。通过实际sysfs父设备找base，不能假定所有固件都编号451。
    dev = os.stat("/dev/gpiochip1").st_rdev
    chip = Path("/sys/dev/char/%d:%d" % (os.major(dev), os.minor(dev))).resolve()
    candidates = [p for p in Path("/sys/class/gpio").glob("gpiochip*")
                  if chip in p.resolve().parents or chip.parent in p.resolve().parents]
    if len(candidates) != 1:
        raise RuntimeError("补光GPIO芯片base不唯一")
    base = int((candidates[0] / "base").read_text())
    if int((candidates[0] / "ngpio").read_text()) <= 3:
        raise RuntimeError("GPIOB3不存在")
    number = base + 3
    root = Path("/sys/class/gpio/gpio%d" % number)
    if not root.exists():
        Path("/sys/class/gpio/export").write_text(str(number))
    (root / "direction").write_text("out")
    (root / "value").write_text("1")
    if (root / "value").read_text().strip() != "1":
        raise RuntimeError("补光开启回读失败")
    print("[light] 常亮 B3/GPIOB3 gpio%d=1（含STANDBY；退出保持）" % number, flush=True)
    return number
