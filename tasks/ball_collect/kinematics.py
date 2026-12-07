"""按实测转角比例修正运动学，直行和横移不受影响。"""


class TurnScaledMecanum:
    """包装运动学模型，只缩放转向分量。

    `scale` 是实测转角与模型估计角度的比值：实测转得比估计多时大于 1。
    逆解时把目标角速度除以它，估计时把算出的角速度乘以它，两侧保持自洽，
    这样里程计既不会高估也不会低估实际转角。
    """

    def __init__(self, model, scale):
        if not scale > 0:
            raise ValueError("turn_scale 须为正数")
        self.model = model
        self.scale = scale

    def inverse(self, velocity, limit):
        vx, vy, wz = velocity
        return self.model.inverse((vx, vy, wz / self.scale), limit)

    def forward(self, angles):
        vx, vy, wz = self.model.forward(angles)
        return (vx, vy, wz * self.scale)
