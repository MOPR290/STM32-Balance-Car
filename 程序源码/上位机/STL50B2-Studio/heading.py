"""航向角 PD 控制器：以目标角度和激光雷达真实角度为输入，输出 Z 轴角速度指令（rad/s，逆时针为正）。

用途：STM32 自身的转向环以陀螺仪偏航角速度作反馈，零偏会随温度和时间漂移；
激光雷达 SLAM 解算出的车头朝向相对地图不漂移，因此在上位机用 PD 闭环
把车头航向拉向路径目标角度，再把角速度指令经 LC 转向轴下发给 STM32。
"""
import math

HEADING_KP = 4.0        # 比例增益：rad/s 每 rad 角度误差（12-24 由 2.0 翻倍）
HEADING_KD = 0.8       # 微分增益：抑制角度误差变化过快（12-24 由 0.40 翻倍）
HEADING_LIMIT = math.radians(200.0)   # 输出限幅 ±200.0°/s（12-24 由 ±1.0 rad/s 提高，与 STM32 满杆 ±200°/s 对齐）


def wrap(angle):
    """把角度折算到 (-pi, pi]。"""
    return (angle + math.pi) % (2 * math.pi) - math.pi


class HeadingPD:
    def __init__(self, kp=HEADING_KP, kd=HEADING_KD, limit=HEADING_LIMIT):
        if kp < 0 or kd < 0 or limit <= 0:
            raise ValueError('PD 参数无效')
        self.kp, self.kd, self.limit = kp, kd, limit
        self.reset()

    def reset(self):
        self.prev = None
        self.error = 0.
        self.rate = 0.
        self.output = 0.

    def update(self, target, actual, dt):
        """target/actual 为弧度，dt 为两次更新的时间间隔（秒）；返回限幅后的角速度指令。"""
        error = wrap(target - actual)
        rate = 0.
        if self.prev is not None and .02 <= dt <= .5:
            # 误差跨 ±pi 时先做差分环绕，避免边界处产生尖峰
            rate = wrap(error - self.prev) / dt
        self.prev = error
        w = self.kp * error + self.kd * rate
        self.error, self.rate = error, rate
        self.output = max(-self.limit, min(self.limit, w))
        return self.output
