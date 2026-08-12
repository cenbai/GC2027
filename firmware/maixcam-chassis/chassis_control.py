"""
底盘多电机控制
==============
基于 ZDT 电机协议，封装差速/麦克纳姆底盘运动控制。

物理假设（按项目方案）：
  - 4 台 ZDT 闭环步进电机，ID=1~4
  - 麦克纳姆轮底盘：300×300mm 以内
  - 每个电机 3200 pulse/rev @ 16 细分

用法:
  from chassis_control import Chassis
  chassis = Chassis(ser)          # ser = 已打开的 UART
  chassis.enable_all()            # 全部使能
  chassis.forward(500)            # 500 RPM 前进
  chassis.stop_all()              # 急停
"""

import time
from motor_protocol import MotorProtocol, DIR_CW, DIR_CCW


# ============================================================
#  默认电机 ID 分配（按底盘布局）
# ============================================================
#  麦克纳姆轮典型布局（俯视）：
#    前方 ↑
#   ┌──────────┐
#   │ M1   M2  │    M1=左前, M2=右前
#   │          │    M3=左后, M4=右后
#   │ M3   M4  │
#   └──────────┘
#
#  差速布局(2轮)：
#    M1=左轮, M2=右轮
# ============================================================

DEFAULT_MOTOR_IDS = [1, 2, 3, 4]   # 四个电机 ID


class Chassis:
    """底盘控制器"""

    def __init__(self, serial, motor_ids=None):
        """
        serial    : maix.uart.UART — 已打开的串口
        motor_ids : 电机地址列表，默认 [1,2,3,4]
        """
        ids = motor_ids or DEFAULT_MOTOR_IDS
        self.motors = [MotorProtocol(serial, addr) for addr in ids]
        self._num = len(self.motors)
        self._serial = serial

    # ==================== 基础控制 ====================

    def enable_all(self):
        """全部使能"""
        for m in self.motors:
            m.enable(True)
            time.sleep_ms(2)

    def disable_all(self):
        """全部失能"""
        for m in self.motors:
            m.enable(False)
            time.sleep_ms(2)

    def stop_all(self):
        """全部急停"""
        for m in self.motors:
            m.stop()

    def sync_trigger_all(self):
        """广播触发所有电机同步运动"""
        self.motors[0].sync_trigger()   # addr=0 广播

    # ==================== 差速驱动（2 轮）====================

    def diff_drive(self, left_rpm: int, right_rpm: int):
        """
        差速驱动：左右轮各自速度
        left_rpm  > 0 → 左轮前进 (CW)
        right_rpm > 0 → 右轮前进 (CCW, 因为右侧电机与左侧镜像安装)
        """
        if self._num < 2:
            return
        lm, rm = self.motors[0], self.motors[1]
        lm.set_velocity(abs(left_rpm),
                        DIR_CW if left_rpm > 0 else DIR_CCW)
        rm.set_velocity(abs(right_rpm),
                        DIR_CCW if right_rpm > 0 else DIR_CW)  # 右轮方向镜像

    # ==================== 麦克纳姆轮（4 轮）====================

    def mecanum(
        self,
        vx: int = 0,      # 前后速度 (RPM), +前
        vy: int = 0,      # 左右速度 (RPM), +右
        vw: int = 0,      # 旋转速度 (RPM), +逆时针
    ):
        """
        麦克纳姆轮运动学解算。
        vx: X 方向速度 → 前进 +
        vy: Y 方向速度 → 右移 +
        vw: 旋转速度   → 逆时针 +
        """
        if self._num < 4:
            # 退化为差速
            self.diff_drive(vx - vw, vx + vw)
            return

        # 麦克纳姆轮速度分配矩阵：
        #   M1(左前) = +vx + vy + vw
        #   M2(右前) = +vx - vy - vw
        #   M3(左后) = +vx - vy + vw
        #   M4(右后) = +vx + vy - vw
        speeds = [
            +vx + vy + vw,   # M1 左前
            +vx - vy - vw,   # M2 右前
            +vx - vy + vw,   # M3 左后
            +vx + vy - vw,   # M4 右后
        ]

        dirs = [DIR_CW if s > 0 else DIR_CCW for s in speeds]
        rpms = [min(abs(s), 3000) for s in speeds]

        for m, rpm, d in zip(self.motors, rpms, dirs):
            if rpm > 0:
                m.set_velocity(rpm, d)

    def forward(self, rpm: int = 500):
        """前进"""
        self.mecanum(vx=rpm)

    def backward(self, rpm: int = 500):
        """后退"""
        self.mecanum(vx=-rpm)

    def turn_left(self, rpm: int = 300):
        """逆时针自转"""
        self.mecanum(vw=rpm)

    def turn_right(self, rpm: int = 300):
        """顺时针自转"""
        self.mecanum(vw=-rpm)

    def strafe_left(self, rpm: int = 300):
        """左平移"""
        self.mecanum(vy=-rpm)

    def strafe_right(self, rpm: int = 300):
        """右平移"""
        self.mecanum(vy=rpm)

    # ==================== 位置模式（里程计用）====================

    def move_distance(self, distance_mm: float, rpm: int = 500):
        """
        前进指定距离 (mm)
        需要知道轮径和减速比才能精确换算，此处用脉冲数占位。
        默认以 3200 pulse/rev 发送。
        """
        # TODO: 根据实际轮径和减速比换算
        # 假设：轮径 D mm，减速比 R
        # pulses = distance_mm / (π * D) * R * 3200
        pulses = int(distance_mm)  # 占位：1mm = 1 pulse
        for m in self.motors:
            m.set_position(pulses, rpm=rpm, mode=0x01)  # 相对运动

    # ==================== 状态查询 ====================

    def request_all_positions(self):
        """请求所有电机当前位置"""
        for m in self.motors:
            m.request_position()
            time.sleep_ms(2)

    def request_all_status(self):
        """请求所有电机状态"""
        for m in self.motors:
            m.request_status()
            time.sleep_ms(2)

    # ==================== 参数配置 ====================

    def set_all_closed_loop(self):
        """所有电机切闭环模式"""
        for m in self.motors:
            m.set_ctrl_mode(0x01, save=False)  # FOC
            time.sleep_ms(5)

    def clear_all_stalls(self):
        """解除所有电机堵转保护"""
        for m in self.motors:
            m.clear_stall()
            time.sleep_ms(5)

    def reset_all_positions(self):
        """所有电机位置清零"""
        for m in self.motors:
            m.reset_position()
            time.sleep_ms(5)


# ============================================================
#  简易 CLI 测试（在 MaixCAM 上直接跑）
# ============================================================
if __name__ == "__main__":
    from motor_protocol import open_motor_uart

    print("[chassis_control] 底盘控制测试")
    ser = open_motor_uart()
    chassis = Chassis(ser, motor_ids=[1, 2, 3, 4])

    print("使能所有电机...")
    chassis.enable_all()

    print("前进 2 秒 @ 300 RPM...")
    chassis.forward(300)
    time.sleep(2)

    print("停止...")
    chassis.stop_all()

    print("后退 2 秒 @ 300 RPM...")
    chassis.backward(300)
    time.sleep(2)

    print("停止...")
    chassis.stop_all()

    print("失能...")
    chassis.disable_all()

    print("[chassis_control] 测试完成")
