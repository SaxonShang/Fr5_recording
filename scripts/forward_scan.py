"""从 S 点起步，沿左目初始光轴连续前进、倒车和扫视，再回到 S 点。"""

import math
from dataclasses import dataclass, replace

import numpy as np

import fr5_motion as fm
import holdout1_paths as hp

NAME = "forward_scan"
WIGGLE_SIDE = -1
RAMP_S = 0.5
FORWARD_MM_S = 100.0
REVERSE_MM_S = 90.0


@dataclass(frozen=True)
class Phase:
    name: str
    points: tuple[tuple[float, float], ...]  # 相对 S 点的纵向位置 mm、偏航 °（左正）
    speed_mm_s: float = 0.0
    turn_s: float = 0.0

    @property
    def duration_s(self) -> float:
        return abs(self.points[-1][0] - self.points[0][0]) / self.speed_mm_s + RAMP_S if self.speed_mm_s else self.turn_s

    def motion_at(self, t: float) -> tuple[float, float]:
        duration = self.duration_s
        t = min(max(t, 0.0), duration)
        if not self.speed_mm_s:
            (s, y0), (_, y1) = self.points
            return s, y0 + (y1 - y0) * _smooth(t / duration)

        s0, _ = self.points[0]
        end = self.points[-1][0]
        direction = math.copysign(1.0, end - s0)
        ramp_t = min(t, duration - t)
        if ramp_t < RAMP_S:
            travel = self.speed_mm_s / 2.0 * (ramp_t - RAMP_S / math.pi * math.sin(math.pi * ramp_t / RAMP_S))
            s = s0 + direction * travel if t < RAMP_S else end - direction * travel
        else:
            s = s0 + direction * self.speed_mm_s * (t - RAMP_S / 2.0)

        for (a, y0), (b, y1) in zip(self.points[:-1], self.points[1:]):
            if direction * (s - b) <= 1e-9:
                return s, y0 + (y1 - y0) * _smooth((s - a) / (b - a))
        return self.points[-1]


def _smooth(u: float) -> float:
    return u**3 * (10.0 - 15.0 * u + 6.0 * u**2)


PHASES = (
    Phase("approach", ((0.0, 0.0), (120.0, -16.0), (280.0, 16.0), (420.0, 0.0)), FORWARD_MM_S),
    Phase("reverse_far", ((420.0, 0.0), (290.0, 15.0), (35.0, -20.0), (-180.0, -20.0)), REVERSE_MM_S),
    Phase("crossing_pass", ((-180.0, -20.0), (0.0, -8.0), (210.0, 18.0), (380.0, 0.0)), FORWARD_MM_S),
    Phase("back_off", ((380.0, 0.0), (230.0, -16.0), (100.0, -12.0)), REVERSE_MM_S),
    Phase("stationary_scan", ((100.0, -12.0), (100.0, 15.0)), turn_s=2.0),
    Phase("reapproach", ((100.0, 15.0), (240.0, -12.0), (360.0, 0.0)), FORWARD_MM_S),
    Phase("return_to_start", ((360.0, 0.0), (230.0, 15.0), (0.0, 0.0)), REVERSE_MM_S),
)

# 内部距离门槛留出换向端的跟踪余量，按路线顺序和行进方向触发。
MILESTONES = (
    fm.ProgressMark("approach_scan", 60.0, +1),
    fm.ProgressMark("reverse_far", 320.0, -1),
    fm.ProgressMark("crossing_go", -60.0, +1),
    fm.ProgressMark("crossing_leave", 330.0, +1),
    fm.ProgressMark("back_off", 280.0, -1),
    fm.ProgressMark("reapproach", 135.0, +1),
    fm.ProgressMark("return_to_start", 290.0, -1),
)

_PHASE_BOUNDARIES = np.r_[0.0, np.cumsum([phase.duration_s for phase in PHASES])]
DURATION_S = float(_PHASE_BOUNDARIES[-1])
TRAVEL_MM = sum(abs(phase.points[-1][0] - phase.points[0][0]) for phase in PHASES)
MIN_FORWARD_MM = min(s for phase in PHASES for s, _ in phase.points)
MAX_FORWARD_MM = max(s for phase in PHASES for s, _ in phase.points)
SPEC = replace(hp.S_PATH, description="S 点起步，前进和倒车各三段，中间一次停车扫视，最后回到 S 点",
               legs=(hp.Leg(hp.S_PATH.start, "scan_end", speed_mm_s=FORWARD_MM_S),), correction_key=None,
               board="板面朝向 S 点光轴，固定后检查最近、最远和左右最大摆角时均可见")


def motion_at(t: float) -> tuple[float, float]:
    i = min(max(int(np.searchsorted(_PHASE_BOUNDARIES, t, side="right")) - 1, 0), len(PHASES) - 1)
    return PHASES[i].motion_at(t - _PHASE_BOUNDARIES[i])


def plan(f_t_c: np.ndarray, cfg: fm.MotionConfig) -> list[fm.Segment]:
    segs = fm.plan_waypoints(SPEC, f_t_c, cfg, WIGGLE_SIDE)
    body = next(s for s in segs if s.name == "leg_1")
    origin = segs[0].camera
    c_t_f = np.linalg.inv(f_t_c)
    ts = np.linspace(0.0, DURATION_S, math.ceil(DURATION_S / 0.05) + 1)
    flanges = []
    yaws = []
    for t in ts:
        distance, yaw = motion_at(t)
        camera = fm.yaw_about_vertical(origin, yaw)
        camera[:3, 3] += origin[:3, 2] * (distance / 1000.0)
        flanges.append(camera @ c_t_f)
        yaws.append(yaw)
    flanges = np.asarray(flanges)
    interval = ts[1] - ts[0]
    body.motion = "J"
    body.servo_path = fm.ServoPath(flanges, DURATION_S, MILESTONES)
    body.f_t_c = f_t_c
    body.speed_mm_s = float(np.linalg.norm(np.diff(flanges[:, :3, 3], axis=0), axis=1).max() * 1000.0 / interval)
    body.max_rate_deg_s = float(np.abs(np.diff(yaws)).max() / interval)
    body.log["forward_scan"] = {
        "design_duration_s": DURATION_S,
        "longitudinal_travel_mm": TRAVEL_MM,
        "forward_range_mm": [MIN_FORWARD_MM, MAX_FORWARD_MM],
        "phases": [{"name": phase.name, "design_start_s": float(start), "design_end_s": float(end),
                    "camera_cruise_mm_s": phase.speed_mm_s,
                    "poses": [{"forward_mm": s, "yaw_deg": yaw} for s, yaw in phase.points]}
                   for phase, start, end in zip(PHASES, _PHASE_BOUNDARIES[:-1], _PHASE_BOUNDARIES[1:])],
    }
    return segs
