"""开发诊断路线，与冻结评测路径独立编号。"""

from dataclasses import replace
from math import cos, radians, sin

from holdout1_paths import LINEAR_50, Leg


PATH_SET = "dev_diag"
NAME = "dev_diag_zupt_A"
WIGGLE_DEG_S = 25.0
STROKE_MM = 150.0
HOLD_S = 3.0

_heading = radians(LINEAR_50.start.heading)
_end = replace(LINEAR_50.start, x=STROKE_MM * cos(_heading), y=STROKE_MM * sin(_heading))
SPEC = replace(
    LINEAR_50,
    description="慢速起停 A：S 点沿左目光轴往返 150 mm，10/30 mm/s 去程各三次，50 mm/s 回程",
    legs=tuple(
        leg
        for i, speed in enumerate((10, 30) * 3, 1)
        for leg in (
            Leg(_end, f"out_{i:02d}_{speed}mm_s", speed_mm_s=speed, hold_s=HOLD_S),
            Leg(LINEAR_50.start, f"return_{i:02d}", speed_mm_s=50.0, hold_s=HOLD_S),
        )
    ),
    hold_before_s=HOLD_S,
    hold_after_s=HOLD_S,
    board="本次无需额外带板录像",
)
