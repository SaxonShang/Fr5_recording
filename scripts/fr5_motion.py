"""相机保持水平的直线平移、绕光心的单轴旋转和同步摆动：规划、逆解检查、执行。由 run_session.py 调用，本文件没有可调参数。
每条录制的两端（平移的起止位姿、旋转的起点、转轴和转角）由 fr5_limits 按拖动标记算好后传进来。

坐标约定：位姿都在 FR5 基坐标系下；camera = base_T_camera（ZED 左目光学系：x 右、y 下、z 前）；
flange = camera · (flange_T_camera)⁻¹。FR5 位姿 [x, y, z mm, rx, ry, rz °]，R = Rz·Ry·Rx，工具 0、工件 0。

速度：MoveL / MoveC 用百分比速度模式（velAccParamMode=0）。物理速度模式（mm/s）被这台控制器拒绝（182/183）。
百分比和实际速度的换算受 WebApp 速度百分比影响，由 run_session.py speed-test 实测（SpeedModel）。
指令非阻塞下发，再由 20004 状态判断到位，这样运动中随时可以发 StopMotion。MoveC 在这台控制器上
即使 blendR=0 也要走完才返回（10-12 实测），所以放到后台线程里调用，主线程照常监视；
运动中实时检查法兰线速度和角速度，超过预期就中止（标定失效或 WebApp 速度改过时的保护）。

旋转：MoveL 让法兰走直线、姿态匀速插值，绕光心转时光心会在半路鼓出去（30° 约 4 mm）。
所以旋转段用 MoveC：经过中间姿态的圆弧，法兰绕旋转轴走圆，光心不动；运动中光心偏离超过 MAX_PIVOT_DEV_MM 就中止。
"""

from __future__ import annotations

import math
import threading
import time
import xmlrpc.client
from collections import deque
from dataclasses import dataclass, field

import numpy as np

import fr5_groundtruth as gt

FX_1080 = 734.46            # ZED X HD1080 校正后 fx（像素），估算运动模糊用
WORLD_UP = np.array([0.0, 0.0, 1.0])
IMAGE_1080 = (1920, 1080, 736.23, 987.72, 555.14)   # 宽、高、f、cx、cy（s003 重标的校正后左目内参），判断玻璃是否入画用
PATH_STEP_MM = 10.0          # 逆解检查的路径采样间隔
PATH_STEP_DEG = 2.0
REFINE_PARTS = 16            # 一步关节变化超过上限时，把这一步细分成这么多份重算（区分连续变化得快和真的换了逆解分支）
ARRIVE_POS_MM = 0.5          # 判定到位的位置/姿态误差
ARRIVE_ROT_DEG = 0.05
MIN_PERCENT = 0.1            # MoveL 速度百分比的下限（0 会被控制器拒绝，错误码 172）
DEFAULT_RAMP_S = 0.5         # 没有标定时，估算时长用的加减速时间
SPEED_WINDOW_S = 0.05        # 实时速度和巡航速度都按跨 50 ms 的差分算
OVERSPEED_FACTOR = 1.5       # 实测线速度超过 预期 × 1.5 + 5 mm/s（角速度 + 2 °/s）就中止
OVERSPEED_MARGIN_MM_S = 5.0
OVERSPEED_MARGIN_DEG_S = 2.0
COMBINED_OVERSPEED_ROT_FACTOR = 2.0   # 组合段（同时平移和转动）角速度留 2 倍余量：实际时间律要上机才知道，阈值上机调定
MAX_PIVOT_DEV_MM = 6.0       # MoveC 旋转时光心偏离旋转中心超过这么多就中止。用来发现圆弧没有绕光心转（当成直线走时
                             # 30° 鼓出约 4 mm、54° 约 15 mm）。10-14 偏航演练：匀速段 ≤ 0.3 mm，起停瞬态随速度变大
                             # （10 °/s 0.8、25 °/s 1.5 mm，50 °/s 估约 3 mm），原来的 2 mm 全速时会误停
STALL_S = 5.0                # 没到位、又连续这么久没有移动，就中止
STALL_MM, STALL_DEG = 0.05, 0.02
STATE_LOST_S = 2.0           # 运动中超过这么久没有新的状态包（20004 断开），就中止
CALL_RETURN_S = 3.0          # 阻塞式指令（MoveC）到位后最多再等这么久让调用返回
FRESH_S = 0.1                # 发运动指令前，最新状态包必须是这么久之内到达的（正常每 10 ms 一包）
SERVO_PERIOD_S = 0.008       # FAIRINO ServoJ 的默认周期
SERVO_LATE_GAP_S = 4 * SERVO_PERIOD_S
SERVO_ABORT_GAP_S = 6 * SERVO_PERIOD_S
SERVO_MAX_LATE_PER_S = 3     # 放行孤立调度抖动，持续抖动仍中止
SERVO_RPC_TIMEOUT_S = 0.15   # 伺服调用中断时，主线程转入应急停止
SERVO_LINE_TOL_MM = 8.0      # 实际光心偏离规划直线超过此值就中止
ONSET_MM, ONSET_DEG = 0.1, 0.05   # 实测用时：从离开起点这么远开始算
DAY_MS = 86_400_000


# ------------------------------------------------------------------ 位姿换算
def fr5_to_matrix(p) -> np.ndarray:
    t = np.eye(4)
    t[:3, :3] = gt.euler_to_matrix(p[3], p[4], p[5])
    t[:3, 3] = np.asarray(p[:3], dtype=float) / 1000.0
    return t


def matrix_to_fr5(t: np.ndarray) -> list[float]:
    r = t[:3, :3]
    ry = -math.asin(max(-1.0, min(1.0, r[2, 0])))
    rx = math.atan2(r[2, 1], r[2, 2])
    rz = math.atan2(r[1, 0], r[0, 0])
    return [*(t[:3, 3] * 1000.0).tolist(), math.degrees(rx), math.degrees(ry), math.degrees(rz)]


def level_camera(camera: np.ndarray) -> np.ndarray:
    """同一光心，光轴取当前光轴的水平投影，图像 y 竖直向下（相机水平、无横滚）。"""
    z = camera[:3, 2].copy()
    z[2] = 0.0
    z /= np.linalg.norm(z)
    y = -WORLD_UP
    out = np.eye(4)
    out[:3, :3] = np.c_[np.cross(y, z), y, z]
    out[:3, 3] = camera[:3, 3]
    return out


def axis_angle(axis, deg: float) -> np.ndarray:
    """绕单位向量 axis 转 deg（右手定则）的旋转矩阵（Rodrigues）。"""
    k = np.asarray(axis, dtype=float)
    k = k / np.linalg.norm(k)
    kx = np.array([[0.0, -k[2], k[1]], [k[2], 0.0, -k[0]], [-k[1], k[0], 0.0]])
    a = math.radians(deg)
    return np.eye(3) + math.sin(a) * kx + (1.0 - math.cos(a)) * (kx @ kx)


def rotate_about(camera: np.ndarray, axis, deg: float) -> np.ndarray:
    """绕过光心、方向为 axis（基坐标系）的轴转动相机，光心不动。"""
    out = camera.copy()
    out[:3, :3] = axis_angle(axis, deg) @ camera[:3, :3]
    return out


def yaw_about_vertical(camera: np.ndarray, deg: float) -> np.ndarray:
    """绕过光心的竖直轴转动相机（相机保持水平）。"""
    return rotate_about(camera, WORLD_UP, deg)


def camera_up(camera: np.ndarray) -> np.ndarray:
    """相机自身的“上”方向（-y 轴，基坐标系）。相机水平时就是竖直向上。"""
    return -camera[:3, 1]


def rotation_deg(a: np.ndarray, b: np.ndarray) -> float:
    qa, qb = gt.matrix_to_quat(a[:3, :3]), gt.matrix_to_quat(b[:3, :3])
    return math.degrees(float(gt.rotation_angle_between(qa, qb)))


def start_offsets(start: np.ndarray, point) -> np.ndarray:
    """点（基坐标系 m）相对起点光心、沿水平起点相机的（前, 左, 上）方向的偏移 mm。"""
    d = (np.asarray(point, dtype=float) - start[:3, 3]) * 1000.0
    return np.array([d @ start[:3, 2], -(d @ start[:3, 0]), d @ WORLD_UP])


def orientation_angles(r_rel: np.ndarray) -> tuple[float, float, float]:
    """相机姿态 r_rel（相机系 → 水平起点相机系的旋转）的光轴方位角、仰角和画面横滚（°；正 = 向左 / 向上 / 顶部向右）。"""
    z, x = r_rel[:, 2], r_rel[:, 0]
    horiz = np.cross(z, [0.0, -1.0, 0.0])                     # 光轴的水平右方向（z × 上）
    horiz /= np.linalg.norm(horiz)
    roll = math.degrees(math.atan2(np.cross(horiz, x) @ z, horiz @ x))
    return math.degrees(math.atan2(-z[0], z[2])), math.degrees(math.asin(max(-1.0, min(1.0, -z[1])))), roll


def blur_px(speed_mps: float, exposure_us: float, depth_m: float) -> float:
    """横向平移在 depth_m 处造成的运动模糊（1080p 像素）。前后平移在画面左右边缘约为它的 1.3 倍。"""
    return FX_1080 * speed_mps * exposure_us * 1e-6 / depth_m


def rotation_blur_px(rate_deg_s: float, exposure_us: float) -> float:
    """绕光心转动在画面中心造成的运动模糊（1080p 像素），和景深无关。"""
    return FX_1080 * math.radians(rate_deg_s) * exposure_us * 1e-6


# ------------------------------------------------------------------ 规划
@dataclass(frozen=True)
class ProgressMark:
    name: str
    forward_mm: float
    direction: int

    def crossed(self, previous_mm: float, current_mm: float) -> bool:
        return self.direction * (previous_mm - self.forward_mm) < 0.0 <= self.direction * (current_mm - self.forward_mm)


@dataclass
class ServoPath:
    flanges: np.ndarray          # 等时间采样的规划法兰位姿，包含首尾
    duration_s: float
    milestones: tuple[ProgressMark, ...] = ()   # 按经过顺序记录指定位置的 Box 时刻
    joints: list | None = None   # 控制器沿同一构型求解的关节轨迹


@dataclass
class Segment:
    name: str
    kind: str                     # "hold" 或 "move"
    recorded: bool = True         # False：录制开始前的移动（到起点）
    duration_s: float = 0.0       # hold 的时长；move 的预计时长（apply_speed 填，0 表示未知）
    camera: np.ndarray | None = None
    flange: list | None = None
    joints: list | None = None
    speed_mm_s: float = 0.0       # 设计线速度（平移、移到起点）
    rate_deg_s: float = 0.0       # 设计角速度（同步摆动、旋转）；非 0 时按摆动换算速度百分比
    fixed_percent: float | None = None  # speed-test 用：固定的速度百分比
    distance_mm: float = 0.0      # 法兰行程（MoveC 为弧长）、姿态变化（fill_geometry 填）
    angle_deg: float = 0.0
    percent: float | None = None  # 速度百分比（apply_speed 填）
    expect_mm_s: float | None = None    # 预计法兰线速度；speed_known=False 时是上限
    expect_deg_s: float | None = None
    speed_known: bool = False     # True：按速度标定算出的预计值
    motion: str = "L"             # L: MoveL，C: MoveC，J: 连续 ServoJ
    arc_axis: np.ndarray | None = None  # MoveC：旋转轴（基坐标系单位向量）和转角（右手定则，°）
    arc_deg: float = 0.0
    via_flange: list | None = None      # MoveC 的中间点（转一半）
    via_joints: list | None = None      # check_plan 填
    pivot: np.ndarray | None = None     # 绕光心转的段：旋转中心（光心，基坐标系 m），运动中记录光心偏离
    f_t_c: np.ndarray | None = None     # 有 pivot 时用来由法兰位姿算光心
    joint_rate: float | None = None     # 路径上关节变化最快处：每 mm（平移）或每 °（以转动为主的段）几度（check_plan 填）
    joint_rates: list | None = None     # 每个采样间隔 [(间隔中点的进度 0–1, 每 mm / 每 ° 几度)]（check_plan 填）
    max_rate_deg_s: float = 0.0   # MoveL 组合段（同时平移和转动）：转动不超过这个角速度，apply_speed 按它和 speed_mm_s 定用时
    log: dict = field(default_factory=dict)
    servo_path: ServoPath | None = None


@dataclass
class MotionConfig:
    speed_mps: float
    hold_start_s: float
    hold_mid_s: float
    hold_end_s: float
    wiggle_deg: float
    wiggle_deg_s: float
    wiggle_cycles: int
    reposition_mps: float
    rot_deg_s: float = 5.0        # 旋转角速度
    translation_wiggle_side: int = 0  # 平移录制的同步摆动：0 两边摆；+1 只往左摆；-1 只往右摆


@dataclass
class SpeedModel:
    """MoveL 速度百分比 1% 对应的实际速度（已包含 WebApp 速度百分比的影响）。
    mm_s_per_pct：纯平移时的法兰线速度；wiggle_deg_s_per_pct：同步摆动（绕光心竖直轴转）时相机的角速度。
    calibrated=False 是没标定时的保守假设：1% = 默认速度的 1%（WebApp 速度百分比不起作用时最快）。"""
    mm_s_per_pct: float
    wiggle_deg_s_per_pct: float | None = None
    ramp_s: float = DEFAULT_RAMP_S
    calibrated: bool = False
    accel_mm_s2: float | None = None      # speed-test 实测的平移加速度、摆动角加速度（关节速度检查按梯形曲线用）
    accel_deg_s2: float | None = None


def _move(name, camera, f_t_c, speed_mm_s=0.0, rate_deg_s=0.0, recorded=True, fixed_percent=None,
          pivot=False) -> Segment:
    """MoveL 到 camera。pivot=True：这段是绕光心的转动，运动中记录光心偏离（不中止）。"""
    seg = Segment(name, "move", recorded, camera=camera,
                  flange=matrix_to_fr5(camera @ np.linalg.inv(f_t_c)),
                  speed_mm_s=speed_mm_s, rate_deg_s=rate_deg_s, fixed_percent=fixed_percent)
    if pivot:
        seg.pivot, seg.f_t_c = camera[:3, 3].copy(), f_t_c
    return seg


def _arc(name, start, axis, deg, f_t_c, rate_deg_s, fixed_percent=None) -> Segment:
    """MoveC：从 start 绕过光心的 axis 轴转 deg，经过转一半的姿态，光心不动。"""
    seg = _move(name, rotate_about(start, axis, deg), f_t_c, rate_deg_s=rate_deg_s,
                fixed_percent=fixed_percent, pivot=True)
    seg.motion = "C"
    seg.arc_axis = np.asarray(axis, dtype=float) / np.linalg.norm(axis)
    seg.arc_deg = float(deg)
    seg.via_flange = matrix_to_fr5(rotate_about(start, axis, deg / 2.0) @ np.linalg.inv(f_t_c))
    return seg


def _wiggle(prefix, camera, f_t_c, cfg: MotionConfig, side: int = 0, axis=None) -> list[Segment]:
    """绕过光心的轴 axis（默认相机自身竖直轴 -y）+θ、-θ 来回 cycles 次，最后回到原姿态。
    side=±1：只往一侧摆（按 axis 的右手定则，正 = 正转），θ、0 来回 cycles 次——真值只用角速度大小，
    单侧一样能对时间。旋转录制用它绕本条的转轴往范围内侧摆，摆动不会让画面扫出旋转本身的范围。
    MoveL，光心中途会偏离约 1–2 mm（只记录）。"""
    axis = camera_up(camera) if axis is None else axis
    targets = []
    for _ in range(cfg.wiggle_cycles):
        targets += [cfg.wiggle_deg, -cfg.wiggle_deg] if side == 0 else [side * cfg.wiggle_deg, 0.0]
    if side == 0:
        targets.append(0.0)
    return [_move(f"{prefix}_{i + 1}", rotate_about(camera, axis, deg), f_t_c, rate_deg_s=cfg.wiggle_deg_s, pivot=True)
            for i, deg in enumerate(targets)]


def plan_rotation(start: np.ndarray, axis, deg: float, f_t_c: np.ndarray, cfg: MotionConfig) -> list[Segment]:
    """绕光心单轴旋转：从相机位姿 start 绕过光心的 axis 轴（基坐标系，右手定则）转 deg，前后各一次同步摆动；
    旋转段用 MoveC。同步摆动绕同一根转轴、往旋转范围内侧摆（开头顺着旋转方向，结尾逆着），姿态不超出旋转本身的范围
    （摆动幅度大于总转角时会从另一头多出 wiggle_deg − 总转角）。"""
    axis = np.asarray(axis, dtype=float) / np.linalg.norm(axis)
    rotate = _arc("rotate", start, axis, deg, f_t_c, cfg.rot_deg_s)
    return ([_move("goto_start", start, f_t_c, cfg.reposition_mps * 1000.0, recorded=False),
             Segment("hold_start", "hold", duration_s=cfg.hold_start_s)]
            + _wiggle("wiggle_start", start, f_t_c, cfg, +1, axis)
            + [Segment("hold_before", "hold", duration_s=cfg.hold_mid_s),
               rotate,
               Segment("hold_after", "hold", duration_s=cfg.hold_mid_s)]
            + _wiggle("wiggle_end", rotate.camera, f_t_c, cfg, -1, axis)
            + [Segment("hold_end", "hold", duration_s=cfg.hold_end_s)])


def plan_translation(start: np.ndarray, end: np.ndarray, f_t_c: np.ndarray, cfg: MotionConfig) -> list[Segment]:
    """直线平移：从相机位姿 start 移到 end（姿态相同），前后各一次同步摆动（绕相机竖直轴，按 translation_wiggle_side）。
    开头的 goto_start 从机械臂当前位姿直接移过去（不录制）。"""
    side = cfg.translation_wiggle_side
    return ([_move("goto_start", start, f_t_c, cfg.reposition_mps * 1000.0, recorded=False),
             Segment("hold_start", "hold", duration_s=cfg.hold_start_s)]
            + _wiggle("wiggle_start", start, f_t_c, cfg, side)
            + [Segment("hold_before", "hold", duration_s=cfg.hold_mid_s),
               _move("translate", end, f_t_c, cfg.speed_mps * 1000.0),
               Segment("hold_after", "hold", duration_s=cfg.hold_mid_s)]
            + _wiggle("wiggle_end", end, f_t_c, cfg, side)
            + [Segment("hold_end", "hold", duration_s=cfg.hold_end_s)])


def level_facing_x(centre_m) -> np.ndarray:
    """光心在 centre_m（基坐标系 m）、水平朝基坐标 +X 的相机位姿。"""
    z, y = np.array([1.0, 0.0, 0.0]), -WORLD_UP
    out = np.eye(4)
    out[:3, :3] = np.c_[np.cross(y, z), y, z]
    out[:3, 3] = centre_m
    return out


def waypoint_pose(reference_m, pose, frame_yaw_deg: float = 0.0) -> np.ndarray:
    """路径点的相机位姿（基坐标系）。reference_m：本条参考位置；pose：holdout1_paths.Pose（依次俯仰、横滚、朝向），
    都在路径坐标系里；frame_yaw_deg：路径坐标系相对基坐标系绕 z 转的角度。"""
    c = level_facing_x(np.asarray(reference_m, dtype=float) + np.array([pose.x, pose.y, pose.z]) / 1000.0)
    c = rotate_about(c, c[:3, 0], pose.pitch)
    c = rotate_about(c, c[:3, 2], pose.roll)
    c = yaw_about_vertical(c, pose.heading)
    rz = axis_angle(WORLD_UP, frame_yaw_deg)
    out = np.eye(4)
    out[:3, :3], out[:3, 3] = rz @ c[:3, :3], rz @ c[:3, 3]
    return out


def relative_rotation(a: np.ndarray, b: np.ndarray) -> tuple[np.ndarray, float]:
    """相机 a 到 b 的转动：(基坐标系单位轴, 转角 °)，转角在 [0, 180]。"""
    v = gt.quat_to_rotvec(gt.matrix_to_quat(b[:3, :3] @ a[:3, :3].T))
    deg = math.degrees(float(np.linalg.norm(v)))
    return (v / np.linalg.norm(v) if deg > 1e-9 else WORLD_UP.copy()), deg


def plan_waypoints(spec, f_t_c: np.ndarray, cfg: MotionConfig, side: int) -> list[Segment]:
    """多段路径（spec：holdout1_paths.WaypointPath）：移到起点（不录）→ 静止 → 同步摆动 → 静止 → leg_1、wp_1、…、leg_N → 静止
    → 同步摆动 → 静止。side：同步摆动往哪边（+1 / -1）。到位后停住，段与段之间不过渡（blendR=0）。"""
    reference = np.asarray(spec.reference_mm, dtype=float) / 1000.0
    yaw = spec.frame_yaw_deg
    poses = [waypoint_pose(reference, spec.start, yaw)] + [waypoint_pose(reference, leg.target, yaw) for leg in spec.legs]
    axis_of = (lambda camera: camera[:3, 2].copy()) if spec.wiggle_axis == "optical" else (lambda camera: None)
    body = []
    for k, leg in enumerate(spec.legs, 1):
        a, b = poses[k - 1], poses[k]
        if leg.motion == "C":
            axis, deg = relative_rotation(a, b)
            seg = _arc(f"leg_{k}", a, axis, deg, f_t_c, leg.rate_deg_s)
        else:
            seg = _move(f"leg_{k}", b, f_t_c, speed_mm_s=leg.speed_mm_s)
            seg.max_rate_deg_s = leg.max_rate_deg_s
        body.append(seg)
        if k < len(spec.legs):
            body.append(Segment(f"wp_{k}", "hold", duration_s=leg.hold_s))
    return ([_move("goto_start", poses[0], f_t_c, cfg.reposition_mps * 1000.0, recorded=False),
             Segment("hold_start", "hold", duration_s=cfg.hold_start_s)]
            + _wiggle("wiggle_start", poses[0], f_t_c, cfg, side, axis_of(poses[0]))
            + [Segment("hold_before", "hold", duration_s=spec.hold_before_s)]
            + body
            + [Segment("hold_after", "hold", duration_s=spec.hold_after_s)]
            + _wiggle("wiggle_end", poses[-1], f_t_c, cfg, side, axis_of(poses[-1]))
            + [Segment("hold_end", "hold", duration_s=cfg.hold_end_s)])


def plan_speed_test(centre: np.ndarray, f_t_c: np.ndarray, cfg: MotionConfig,
                    travel_mm: float, test_percent: float) -> list[Segment]:
    """速度标定：在 centre 竖直上移 travel_mm 再回来，绕光心竖直轴转 wiggle_deg 再回来。
    去程用固定百分比 test_percent；回程的百分比由 run_session 按去程实测换算到录制速度 / 摆动角速度。"""
    up = centre.copy()
    up[:3, 3] += WORLD_UP * travel_mm / 1000.0
    yaw = yaw_about_vertical(centre, cfg.wiggle_deg)
    return [_move("goto_start", centre, f_t_c, cfg.reposition_mps * 1000.0, recorded=False),
            _move("test_up", up, f_t_c, fixed_percent=test_percent),
            _move("test_down", centre, f_t_c, cfg.speed_mps * 1000.0),
            _move("test_yaw", yaw, f_t_c, rate_deg_s=cfg.wiggle_deg_s, fixed_percent=test_percent),
            _move("test_yaw_back", centre, f_t_c, rate_deg_s=cfg.wiggle_deg_s)]


def fill_geometry(segments: list[Segment], current_flange: np.ndarray) -> None:
    """填每段 move 的法兰行程和姿态变化（相对上一段的终点）。MoveC 的行程是弧长。"""
    prev = current_flange
    for seg in segments:
        if seg.kind != "move":
            continue
        target = fr5_to_matrix(seg.flange)
        if seg.servo_path is not None:
            flanges = seg.servo_path.flanges
            seg.distance_mm = float(np.linalg.norm(np.diff(flanges[:, :3, 3], axis=0), axis=1).sum() * 1000.0)
            seg.angle_deg = sum(rotation_deg(a, b) for a, b in zip(flanges[:-1], flanges[1:]))
            prev = target
            continue
        chord = float(np.linalg.norm(target[:3, 3] - prev[:3, 3]) * 1000.0)
        seg.angle_deg = rotation_deg(prev, target)
        half = math.radians(seg.angle_deg) / 2.0
        # 法兰绕旋转轴走圆，转角就是圆心角：弧长 = 弦长 × (θ/2) / sin(θ/2)
        seg.distance_mm = chord * half / math.sin(half) if seg.motion == "C" and half > 1e-9 else chord
        prev = target


def apply_speed(segments: list[Segment], model: SpeedModel | None, scale: float) -> list[str]:
    """按速度模型给每段 move 算速度百分比、预计速度和时长（先 fill_geometry）。
    model=None：只按设计速度估时长，不算百分比（plan 在没标定时用）。返回问题列表。"""
    problems = []
    for seg in segments:
        if seg.kind != "move":
            continue
        if seg.servo_path is not None:
            seg.duration_s = seg.servo_path.duration_s / scale
            interval = seg.duration_s / (len(seg.servo_path.flanges) - 1)
            seg.expect_mm_s = seg.speed_mm_s * scale
            seg.expect_deg_s = seg.max_rate_deg_s * scale
            seg.speed_known = True
            if seg.servo_path.joints is not None:
                seg.joint_rate = float(np.abs(np.diff(seg.servo_path.joints, axis=0)).max() / interval)
            continue
        k_lin = model.mm_s_per_pct if model else None
        k_rot = model.wiggle_deg_s_per_pct if model else None
        p = lin = rot = t = None
        if seg.max_rate_deg_s > 0:                # 组合段：线速度、角速度都不超目标，短段不追目标线速度
            t = max(seg.distance_mm / (seg.speed_mm_s * scale), seg.angle_deg / (seg.max_rate_deg_s * scale))
            lin, rot = seg.distance_mm / t, seg.angle_deg / t
            p = max(lin / k_lin, rot / k_rot) if k_lin and k_rot else None
        elif seg.rate_deg_s > 0:                  # 同步摆动：按摆动标定换算
            p = seg.fixed_percent or (seg.rate_deg_s * scale / k_rot if k_rot else None)
            if model is None:
                rot = seg.rate_deg_s * scale
            elif k_rot and p:
                rot = k_rot * p
            t = seg.angle_deg / rot if rot else None
            lin = seg.distance_mm / t if t else (k_lin * p if k_lin and p else None)
        else:                                     # 平移（含移到起点）；姿态变化的快慢由控制器另外限制，不预估
            p = seg.fixed_percent or (seg.speed_mm_s * scale / k_lin if k_lin else None)
            lin = k_lin * p if k_lin and p else seg.speed_mm_s * scale
            t = seg.distance_mm / lin if lin else None
        seg.percent, seg.expect_mm_s, seg.expect_deg_s = p, lin, rot
        seg.speed_known = model is not None and model.calibrated and t is not None
        seg.duration_s = t + (model.ramp_s if model else DEFAULT_RAMP_S) if t is not None else 0.0
        if p is not None and not MIN_PERCENT <= p <= 100.0:
            problems.append(f"{seg.name}: 需要速度百分比 {p:.2f}%，超出 [{MIN_PERCENT}, 100]"
                            + ("（WebApp 速度百分比太低？调高后重跑 speed-test）" if p > 100 else ""))
    return problems


# ------------------------------------------------------------------ 逆解检查（只读，不动机械臂）
def path_flange(seg: Segment, prev: np.ndarray, target: np.ndarray, u: float, f_t_c: np.ndarray) -> np.ndarray:
    """这段运动走到 u（0–1）时的法兰位姿。MoveL：位置直线、姿态 slerp；MoveC：从上一段终点的相机姿态
    绕过光心的 arc_axis 转 u·arc_deg（法兰绕轴走圆，和控制器经过 via 的圆弧一致）。"""
    if seg.motion == "C":
        return rotate_about(prev @ f_t_c, seg.arc_axis, u * seg.arc_deg) @ np.linalg.inv(f_t_c)
    q0, q1 = gt.matrix_to_quat(prev[:3, :3]), gt.matrix_to_quat(target[:3, :3])
    sample = np.eye(4)
    sample[:3, 3] = prev[:3, 3] + u * (target[:3, 3] - prev[:3, 3])
    sample[:3, :3] = gt.quat_to_matrix(gt.slerp(q0, q1, np.array(u)))
    return sample


def inverse_kin(rpc, flange: np.ndarray, ref) -> tuple[int, list | None]:
    """控制器逆解（只读）：法兰位姿 flange（4×4）离参考关节角 ref 最近的一组解。返回 (错误码, 关节角或 None)。"""
    ret = rpc.GetInverseKinRef(0, matrix_to_fr5(flange), list(map(float, ref)))
    err, q = (ret[0], ret[1]) if isinstance(ret, tuple) else (ret, None)
    return (err, None) if err != 0 or q is None else (0, list(map(float, q)))


def _excess(q, joint_min, joint_max) -> np.ndarray:
    """每个关节超出允许范围多少度（在范围内为 0）。"""
    q = np.asarray(q, dtype=float)
    return np.maximum(np.maximum(np.asarray(joint_min) - q, q - np.asarray(joint_max)), 0.0)


def _refine_step(rpc, seg: Segment, prev: np.ndarray, target: np.ndarray, u0: float, u1: float, ref, f_t_c,
                 limit: float, parts: int = REFINE_PARTS) -> tuple[list | None, float]:
    """u0 → u1 这一步关节变化超过 limit 时细分成 parts 份逐份逆解（从 ref 起推）：每份都不超过 limit，说明只是
    连续地变化得快（例如手臂快伸直的地方），返回 (u1 处的关节角, 最大的一份)；仍有一份超过 limit，就是真的跳到了
    另一组逆解（或逆解失败），返回 (None, 那一份)。"""
    q_prev, worst = list(ref), 0.0
    for i in range(1, parts + 1):
        u = u0 + (u1 - u0) * i / parts
        err, q = inverse_kin(rpc, path_flange(seg, prev, target, u, f_t_c), q_prev)
        if q is None:
            return None, math.inf
        step = max(abs(a - b) for a, b in zip(q, q_prev))
        worst = max(worst, step)
        if step > limit:
            return None, step
        q_prev = q
    return q_prev, worst


def _config(q) -> tuple[int, int]:
    """构型：肘部 J3、腕部 J5 的正负（和 fr5_limits.config_of 相同）。"""
    return int(np.sign(q[2])), int(np.sign(q[4]))


def check_plan(rpc, segments: list[Segment], current_flange: np.ndarray, current_joints, f_t_c,
               joint_min, joint_max, max_joint_step_deg: float, min_camera_z_m: float,
               singular_margin_deg: float | None = None) -> list[str]:
    """沿实际路径（MoveL 直线 / MoveC 圆弧）采样，用控制器逆解检查：有解、关节在范围内、不跳支、相机不低于下限。
    机械臂当前就在范围外时（例如上次停在别的朝向），不录制的移动段（移到起点）可以往回走：
    超出的量只能变小，终点必须回到范围内；录制段一律严格检查。
    同时填好每段的行程、姿态变化和目标关节角（MoveC 还有中间点的关节角）。返回问题列表（空表示通过）。
    singular_margin_deg：多段路径用。全程不换构型，录制段（和移到起点的终点）J3、J5 离 0 至少这么多 °，
    每段的关节范围写进 seg.log["joint_range"]。按拖动标记定的路径由 fr5_limits 查这两项，这里不传。"""
    fill_geometry(segments, current_flange)
    problems = []
    ref = list(map(float, current_joints))
    strict = singular_margin_deg is not None
    config0 = _config(ref)
    prev = current_flange
    slack = _excess(ref, joint_min, joint_max)                      # 允许的越界量，只减不增
    z_slack = max(0.0, min_camera_z_m - float((current_flange @ f_t_c)[2, 3]))
    for seg in segments:
        if seg.kind != "move":
            continue
        target = fr5_to_matrix(seg.flange)
        n = max(1, math.ceil(seg.distance_mm / PATH_STEP_MM), math.ceil(seg.angle_deg / PATH_STEP_DEG))
        servo = seg.servo_path
        if servo is not None:
            servo.joints = None
            if (np.linalg.norm(prev[:3, 3] - servo.flanges[0, :3, 3]) * 1000.0 > ARRIVE_POS_MM
                    or rotation_deg(prev, servo.flanges[0]) > ARRIVE_ROT_DEG):
                problems.append(f"{seg.name}: 伺服首点与上一段终点不一致")
                prev = target
                continue
            n = len(servo.flanges) - 1
        if seg.motion == "C":
            n += n % 2                                # 偶数：中间点正好是一个采样点
            end = path_flange(seg, prev, target, 1.0, f_t_c)
            if (np.linalg.norm(end[:3, 3] - target[:3, 3]) * 1000.0 > 0.01 or rotation_deg(end, target) > 0.001):
                problems.append(f"{seg.name}: MoveC 的起点不是规划时的姿态（上一段终点不对）")
                prev = target
                continue
        # 每个采样间隔走过的路程（mm）或转角（°），用来把关节变化换算成关节速度
        per_step = (seg.angle_deg if seg.rate_deg_s > 0 else seg.distance_mm) / n
        seg.joint_rate, seg.joint_rates = 0.0, []
        seen = [list(ref)]
        for k in range(1, n + 1):
            u = k / n
            returning = not seg.recorded and k < n                    # 移到起点途中可以从范围外往回走
            sample = servo.flanges[k] if servo is not None else path_flange(seg, prev, target, u, f_t_c)
            cam_z = float((sample @ f_t_c)[2, 3])
            deficit = max(0.0, min_camera_z_m - cam_z)
            if deficit > (z_slack if returning else 0.0) + 1e-6:
                problems.append(f"{seg.name}: 相机光心高度 {cam_z:.3f} m 低于下限 {min_camera_z_m} m")
                break
            z_slack = min(z_slack, deficit)
            err, q = inverse_kin(rpc, sample, ref)
            if q is None:
                problems.append(f"{seg.name}: 路径 {u:.0%} 处控制器逆解失败（错误码 {err}）")
                break
            excess = _excess(q, joint_min, joint_max)
            out = [i + 1 for i in range(6) if excess[i] > (slack[i] if returning else 0.0) + 1e-6]
            if out:
                problems.append(f"{seg.name}: 路径 {u:.0%} 处关节 J{out} 超出允许范围：{np.round(q, 1).tolist()}")
                break
            slack = np.minimum(slack, excess)
            step = max(abs(a - b) for a, b in zip(q, ref))
            rate_step = step                                  # 换算关节速度用：每个采样间隔的关节变化
            if step > max_joint_step_deg:                     # 先细分重算：连续变化得快就放行，真的跳了才算问题
                if servo is not None:
                    problems.append(f"{seg.name}: 路径 {u:.0%} 处关节一步变化 {step:.1f}°，可能跳支")
                    break
                q_fine, worst = _refine_step(rpc, seg, prev, target, (k - 1) / n, u, ref, f_t_c, max_joint_step_deg)
                if q_fine is None:
                    problems.append(f"{seg.name}: 路径 {u:.0%} 处关节一步变化 {step:.1f}°（细分后仍有一步 "
                                    f"{worst:.1f}°），可能跳到另一组逆解")
                    break
                q = q_fine
                rate_step = worst * REFINE_PARTS              # 细分后最快那一份换回整步，关节速度按它算（偏保守）
            if strict or servo is not None:
                if _config(q) != config0:
                    problems.append(f"{seg.name}: 路径 {u:.0%} 处构型变了（J3、J5 变号）：{np.round(q, 1).tolist()}")
                    break
                near = [f"J{j + 1} {q[j]:+.1f}°" for j in (2, 4)
                        if singular_margin_deg is not None and abs(q[j]) < singular_margin_deg]
                if near and (seg.recorded or k == n):
                    problems.append(f"{seg.name}: 路径 {u:.0%} 处离奇异位形不到 {singular_margin_deg:g}°：{'、'.join(near)}")
                    break
                seen.append(list(q))
            if per_step > 1e-9:
                seg.joint_rate = max(seg.joint_rate, rate_step / per_step)
                seg.joint_rates.append(((k - 0.5) / n, rate_step / per_step))
            ref = q
            if seg.motion == "C" and 2 * k == n:
                seg.via_joints = q
        seg.joints = ref
        if servo is not None and len(seen) == n + 1:
            servo.joints = seen
        if strict or servo is not None:
            arr = np.asarray(seen, dtype=float)
            seg.log["joint_range"] = {"min": arr.min(axis=0).tolist(), "max": arr.max(axis=0).tolist(),
                                      "min_abs": np.abs(arr).min(axis=0).tolist()}
        prev = target
    return problems


def joint_speed_problems(segments: list[Segment], max_deg_s: float, model: SpeedModel | None = None) -> list[str]:
    """录制段按预计速度走时，关节最快多少 °/s（先 check_plan 和 apply_speed）；超过 max_deg_s 就是问题。
    model 有实测加速度时按梯形速度曲线算每一处的速度（行程两端在加减速，比匀速慢）；没有时按全程匀速，偏保守。
    结果也写进每段的 log（max_joint_speed_deg_s）。"""
    problems = []
    for seg in segments:
        if seg.kind != "move" or not seg.recorded or seg.joint_rate is None:
            continue
        rot = seg.rate_deg_s > 0
        speed = seg.expect_deg_s if rot else seg.expect_mm_s
        if not speed:
            continue
        accel = (model.accel_deg_s2 if rot else model.accel_mm_s2) if model else None
        if accel and seg.max_rate_deg_s > 0 and seg.expect_deg_s and model.accel_deg_s2:   # 组合段：线、角按同一时间律，加速时间取长的
            accel = speed / max(speed / accel, seg.expect_deg_s / model.accel_deg_s2)
        length = seg.angle_deg if rot else seg.distance_mm
        if seg.servo_path is not None:
            w = seg.joint_rate
        elif accel and seg.joint_rates and length > 0:
            w = max(r * min(speed, math.sqrt(2.0 * accel * u * length), math.sqrt(2.0 * accel * (1.0 - u) * length))
                    for u, r in seg.joint_rates)
        else:
            w = seg.joint_rate * speed
        seg.log["max_joint_speed_deg_s"] = w
        if w > max_deg_s:
            problems.append(f"{seg.name}: 预计关节最快 {w:.0f} °/s，超过上限 {max_deg_s:g} °/s")
    return problems


# ------------------------------------------------------------------ 玻璃窗是否入画
def view_direction(az_deg, el_deg) -> np.ndarray:
    """起点水平相机系（x 右、y 下、z 前）里方位角 az（正 = 向左）、仰角 el（正 = 向上）的单位向量，可广播。"""
    a, e = np.radians(az_deg), np.radians(el_deg)
    return np.stack([-np.sin(a) * np.cos(e), -np.sin(e), np.cos(a) * np.cos(e)], axis=-1)


def region_outline(region, step_deg: float = 0.2) -> np.ndarray:
    """区域 (方位角起, 方位角止, 仰角下, 仰角上)（°）边界上的点（起点相机系单位向量）。
    画面没碰到区域时，区域里离画面最近的点一定在边界上，所以只取边界。"""
    az0, az1, el0, el1 = region
    az = np.linspace(az0, az1, max(2, math.ceil((az1 - az0) / step_deg) + 1))
    el = np.linspace(el0, el1, max(2, math.ceil((el1 - el0) / step_deg) + 1))
    pts = np.concatenate([np.c_[az, np.full(len(az), el0)], np.c_[az, np.full(len(az), el1)],
                          np.c_[np.full(len(el), az0), el], np.c_[np.full(len(el), az1), el]])
    return view_direction(pts[:, 0], pts[:, 1])


def frustum_normals(image=IMAGE_1080) -> np.ndarray:
    """画面四条边各对应一个过光心的平面，返回它们的外法向（相机系单位向量）：方向在画面内 ⇔ 和四个法向的点积都 ≤ 0。"""
    w, h, f, cx, cy = image
    n = np.array([[1.0, 0.0, -(w - cx) / f], [-1.0, 0.0, -cx / f], [0.0, 1.0, -(h - cy) / f], [0.0, -1.0, -cy / f]])
    return n / np.linalg.norm(n, axis=1, keepdims=True)


def glass_clearance_deg(r_rel: np.ndarray, regions, outlines, normals) -> float:
    """相机姿态 r_rel（相机系 → 起点水平相机系的旋转）下，画面离各玻璃区域最近的角距离（°），≤ 0 表示拍到。
    每个点取到四个边平面的带符号角距离的最大值：画面角落外它比真实距离小，结果偏保守。"""
    z = r_rel[:, 2]
    az, el = math.degrees(math.atan2(-z[0], z[2])), math.degrees(math.asin(max(-1.0, min(1.0, -z[1]))))
    best = math.inf
    for (az0, az1, el0, el1), pts in zip(regions, outlines):
        if az0 <= az <= az1 and el0 <= el <= el1:
            return -90.0                                          # 光轴就在区域里（画面可能整个落在区域内）
        s = np.clip((pts @ r_rel) @ normals.T, -1.0, 1.0)         # pts @ r_rel：每个点换到相机系
        best = min(best, float(np.degrees(np.arcsin(s.max(axis=1))).min()))
    return best


class GlassCheck:
    """相机位姿下画面离玻璃区域最近的角距离（°，≤ 0 表示拍到）。
    regions：[(方位角起, 方位角止, 仰角下, 仰角上)]（°），从 start_camera（水平起点）的光心看、相对它的朝向。
    distance_m=None：只看朝向。给了距离：区域边界当作离起点光心这么远的点，光心不在起点时按视差重算方向；
    距离取玻璃可能的最近距离，结果偏保守。"""

    def __init__(self, start_camera: np.ndarray, regions, image=IMAGE_1080, distance_m: float | None = None):
        self.regions, self.distance_m = regions, distance_m
        self.outlines = [region_outline(r) for r in regions]
        self.normals = frustum_normals(image)
        self.r0, self.c0 = start_camera[:3, :3], start_camera[:3, 3]

    def __call__(self, camera: np.ndarray) -> float:
        pts = self.outlines
        if self.distance_m is not None:                   # 起点相机系里，从当前光心看玻璃边界点的方向
            shift = self.r0.T @ (camera[:3, 3] - self.c0)
            pts = [o * self.distance_m - shift for o in self.outlines]
            pts = [v / np.linalg.norm(v, axis=1, keepdims=True) for v in pts]
        return glass_clearance_deg(self.r0.T @ camera[:3, :3], self.regions, pts, self.normals)


def glass_clearance(segments: list[Segment], start_camera: np.ndarray, f_t_c: np.ndarray, regions,
                    image=IMAGE_1080, step_deg: float = 0.5, distance_m: float | None = None,
                    step_mm: float = 20.0) -> tuple[float, str]:
    """沿各录制段（不录制的移动只看终点）每 step_deg / step_mm 采样相机位姿，返回 (画面离玻璃区域最近的角距离 °, 在哪一段)。
    regions、distance_m 见 GlassCheck；distance_m=None 只看朝向（光心不动的旋转录制）。"""
    check = GlassCheck(start_camera, regions, image, distance_m)
    best, where, prev = math.inf, "", None
    for seg in segments:
        if seg.kind != "move":
            continue
        target = fr5_to_matrix(seg.flange)
        n = 0
        if prev is not None and seg.recorded:
            n = math.ceil(rotation_deg(prev, target) / step_deg)
            if distance_m is not None:
                n = max(n, math.ceil(np.linalg.norm((target @ f_t_c)[:3, 3] - (prev @ f_t_c)[:3, 3]) * 1000.0 / step_mm))
        flanges = (seg.servo_path.flanges if seg.servo_path is not None else
                   [path_flange(seg, prev, target, k / n, f_t_c) for k in range(1, n)] + [target])
        for flange in flanges:
            c = check(flange @ f_t_c)
            if c < best:
                best, where = c, seg.name
        prev = target
    return best, where


def pose_span(segments: list[Segment], start_camera: np.ndarray, f_t_c: np.ndarray) -> dict:
    """录制各段终点（含 MoveC 中间点）的光轴方位角、仰角和画面横滚范围（°，相对水平起点；正 = 向左 / 向上 / 顶部向右）。"""
    r0 = start_camera[:3, :3]
    vals = []
    for seg in segments:
        if seg.kind != "move" or not (seg.recorded or seg.name == "goto_start"):
            continue
        flanges = (seg.servo_path.flanges if seg.servo_path is not None else
                   [fr5_to_matrix(f) for f in (seg.flange, seg.via_flange) if f is not None])
        for flange in flanges:
            vals.append(orientation_angles(r0.T @ (flange @ f_t_c)[:3, :3]))
    lo, hi = np.min(vals, axis=0), np.max(vals, axis=0)
    return {k: (float(lo[i]), float(hi[i])) for i, k in enumerate(("heading", "pitch", "roll"))}


# ------------------------------------------------------------------ 实测速度
def cruise_rate(t_s, progress, window_s: float = SPEED_WINDOW_S) -> dict | None:
    """巡航段速度：只看总进度 20%–80% 之间，按跨 window_s 的中心差分。progress 是累计路程或转角。"""
    t, s = np.asarray(t_s, dtype=float), np.asarray(progress, dtype=float)
    keep = np.r_[True, np.diff(t) > 0]
    t, s = t[keep], s[keep]
    if len(t) < 10 or s[-1] <= 0:
        return None
    h = window_s / 2.0
    tc = t[(s > 0.2 * s[-1]) & (s < 0.8 * s[-1])]
    tc = tc[(tc - h >= t[0]) & (tc + h <= t[-1])]
    if len(tc) < 3:
        return None
    v = (np.interp(tc + h, t, s) - np.interp(tc - h, t, s)) / window_s
    return {"mean": float(v.mean()), "min": float(v.min()), "max": float(v.max()),
            "ripple": float(v.std() / v.mean()) if v.mean() > 0 else None}


def _window(samples, j: int) -> tuple[int, float]:
    """samples 末尾跨至少 SPEED_WINDOW_S 的窗口：返回窗口起点和窗口长度（s）。"""
    def age(i: int) -> float:
        return ((samples[-1][0] - samples[i][0]) % DAY_MS) / 1000.0
    while j + 1 < len(samples) and age(j + 1) >= SPEED_WINDOW_S:
        j += 1
    return j, age(j)


def recent_speed(samples, j: int) -> tuple[int, float | None]:
    """samples 末尾跨至少 SPEED_WINDOW_S 的法兰线速度（mm/s）。j 是上次的窗口起点，返回新的 j 和速度。"""
    j, span = _window(samples, j)
    if span < SPEED_WINDOW_S:
        return j, None
    return j, float(np.linalg.norm(np.subtract(samples[-1][1][:3], samples[j][1][:3]))) / span


def recent_angular_speed(samples, j: int) -> tuple[int, float | None]:
    """同 recent_speed，但是法兰姿态的角速度（°/s）。"""
    j, span = _window(samples, j)
    if span < SPEED_WINDOW_S:
        return j, None
    return j, rotation_deg(fr5_to_matrix(samples[-1][1]), fr5_to_matrix(samples[j][1])) / span


def angles_to(rots: np.ndarray, ref: np.ndarray) -> np.ndarray:
    """每个旋转矩阵 rots[i]（N×3×3）相对 ref 的转角（°），向量化。"""
    d = np.einsum("ji,njk->nik", ref, rots)                      # refᵀ · rots[i]
    cos = (np.trace(d, axis1=1, axis2=2) - 1.0) / 2.0
    sin = np.linalg.norm(np.stack([d[:, 2, 1] - d[:, 1, 2], d[:, 0, 2] - d[:, 2, 0],
                                   d[:, 1, 0] - d[:, 0, 1]], axis=1), axis=1) / 2.0
    return np.degrees(np.arctan2(sin, cos))


def motion_stats(samples) -> dict:
    """一段运动的实测。samples = [(控制器时间 ms, 法兰位姿 6 个数), ...]，含运动前后的静止样本。
    全部向量化：2000 个样本也只要几毫秒。逐个样本算会占住 Python 约 1 s，接收线程读不过来，控制器就断开 20004。"""
    ms = np.array([s[0] for s in samples], dtype=np.int64)
    t = ((ms - ms[0]) % DAY_MS) / 1000.0
    arr = np.array([s[1] for s in samples], dtype=float)
    xyz = arr[:, :3]
    rots = gt.euler_to_matrix(arr[:, 3], arr[:, 4], arr[:, 5])
    path = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(xyz, axis=0), axis=1))]
    angle = angles_to(rots, rots[0])
    out = {"samples": len(samples), "path_mm": float(path[-1]), "angle_deg": float(angle[-1]),
           "max_gap_s": float(np.diff(t).max()) if len(t) > 1 else None,   # 状态包最大间隔（断线时变大）
           "linear_mm_s": cruise_rate(t, path) if path[-1] > 2.0 else None,
           "angular_deg_s": cruise_rate(t, angle) if angle[-1] > 0.5 else None,
           "duration_s": None, "ramp_s": None}
    # 用时：从离开起点 onset 算到离终点不到 onset（用到起点/终点的距离，不受静止时位置噪声累积的影响）
    if out["linear_mm_s"]:
        main, onset = out["linear_mm_s"], ONSET_MM
        from_start, to_end = np.linalg.norm(xyz - xyz[0], axis=1), np.linalg.norm(xyz - xyz[-1], axis=1)
    elif out["angular_deg_s"]:
        main, onset = out["angular_deg_s"], ONSET_DEG
        from_start, to_end = angle, angles_to(rots, rots[-1])
    else:
        return out
    on = np.nonzero(from_start > onset)[0]
    off = np.nonzero((to_end < onset) & (np.arange(len(t)) > (on[0] if len(on) else len(t))))[0]
    if len(on) and len(off) and main["mean"] > 0:
        out["duration_s"] = float(t[off[0]] - t[on[0]])
        # 匀速走完同样距离所需时间之外多出来的部分，约等于加速（或减速）用时 v/a
        ideal = (from_start[-1] - 2.0 * onset) / main["mean"]
        out["ramp_s"] = max(0.0, out["duration_s"] - ideal)
    return out


# ------------------------------------------------------------------ 执行
class MotionAborted(RuntimeError):
    pass


def emergency_stop(ip: str) -> None:
    """用新的 XML-RPC 连接发 StopMotion，不受主连接状态影响。"""
    try:
        xmlrpc.client.ServerProxy(f"http://{ip}:20003").StopMotion()
    except Exception as exc:  # noqa: BLE001 - 尽力而为，调用方还会提示人工急停
        print(f"[motion] 发送 StopMotion 失败：{exc}，请立即按急停！")


def state_problem(pkg) -> str | None:
    if pkg is None:
        return "还没收到机械臂状态"
    if pkg.EmergencyStop:
        return "急停已按下"
    if pkg.main_code or pkg.sub_code:
        return f"机械臂报警 main_code={pkg.main_code} sub_code={pkg.sub_code}"
    if pkg.safety_stop0_state or pkg.safety_stop1_state:
        return "安全停止信号有效"
    if pkg.rbtEnableState != 1:
        return f"机械臂未使能（rbtEnableState={pkg.rbtEnableState}）"
    if (pkg.tool, pkg.user) != (0, 0):
        return f"工具号/工件号不是 0（{pkg.tool}/{pkg.user}）"
    return None


def ctrl_ms(pkg) -> int:
    """状态包里的控制器本地时间（当天的毫秒数）。"""
    return ((pkg.hour * 60 + pkg.minute) * 60 + pkg.second) * 1000 + pkg.millisecond


class BlockingCall:
    """在后台线程里执行会阻塞到运动结束的指令（MoveC），主线程照常监视状态。
    中止时由调用方另开连接发 StopMotion，控制器停下后这个调用也会返回（线程是 daemon，不会拖住退出）。"""

    def __init__(self, fn):
        self.result, self.exc, self.returned_ns = None, None, None
        self._thread = threading.Thread(target=self._run, args=(fn,), name="blocking-call", daemon=True)
        self._thread.start()

    def _run(self, fn):
        try:
            self.result = fn()
        except BaseException as exc:  # noqa: BLE001 - 交给主线程处理
            self.exc = exc
        self.returned_ns = time.time_ns()

    def done(self, timeout: float = 0.0) -> bool:
        self._thread.join(timeout)
        return not self._thread.is_alive()

    def problem(self) -> str | None:
        """已返回且出错时给出原因，否则 None。"""
        if not self.done():
            return None
        if self.exc is not None:
            return f"调用出错：{type(self.exc).__name__}: {self.exc}"
        return None if self.result == 0 else f"返回错误码 {self.result}"


class _ServoTransport(xmlrpc.client.Transport):
    """伺服命令超时即退出。SDK 和默认 XML-RPC Transport 都可能重发已送达的请求。"""

    def make_connection(self, host):
        conn = super().make_connection(host)
        conn.timeout = SERVO_RPC_TIMEOUT_S
        return conn

    def request(self, host, handler, request_body, verbose=False):
        return self.single_request(host, handler, request_body, verbose)


class MotionRunner:
    """逐段执行：hold 只监视状态；move 发 MoveL / MoveC 后由状态判断到位，运动中做各项保护并记录实测。
    recorder 需提供 wait_state() 和 latest_monotonic（StateRecorder）。"""

    def __init__(self, recorder, rpc, accel_percent: float):
        self.rec, self.rpc, self.accel_percent = recorder, rpc, accel_percent
        self._count = -1

    def latest(self, timeout: float = 0.5):
        """最新的状态包；超时没有新包时返回上一个（state_age() 会变大）。"""
        self._count, pkg = self.rec.wait_state(self._count, timeout)
        return pkg

    def state_age(self) -> float:
        """最新状态包到达至今多久（s），按录制器记下的到达时刻算：
        断线前已到达、但本对象还没取过的包，计数是新的，内容却可能已经过时。"""
        arrived = self.rec.latest_monotonic
        return math.inf if arrived is None else time.monotonic() - arrived

    def fresh(self, what: str):
        """等一个 FRESH_S 内到达的状态包；STATE_LOST_S 内等不到就中止（还没发运动指令）。"""
        end = time.monotonic() + STATE_LOST_S
        while time.monotonic() < end:
            pkg = self.latest(0.2)
            if self.state_age() < FRESH_S:
                return pkg
        raise MotionAborted(f"{what}: {STATE_LOST_S:.0f} s 没收到新的机械臂状态（20004 断开？），没有发运动指令")

    def precheck(self) -> None:
        pkg = self.fresh("开始前")
        problem = state_problem(pkg)
        if problem is None and pkg.robot_state != 1:
            problem = f"机械臂不在停止状态（robot_state={pkg.robot_state}）"
        if problem:
            raise MotionAborted(problem + "，请在 WebApp 处理后再运行")

    def run(self, seg: Segment, on_milestone=None) -> None:
        seg.log["start_box_ns"] = time.time_ns()
        if seg.kind == "hold":
            self._hold(seg)
        else:
            self._move(seg, on_milestone)
        seg.log["end_box_ns"] = time.time_ns()

    def _hold(self, seg: Segment) -> None:
        end = time.monotonic() + seg.duration_s
        while time.monotonic() < end:
            problem = state_problem(self.latest())
            if problem:
                raise MotionAborted(f"{seg.name}: {problem}")

    def _servo_commands(self, rpc, seg: Segment, cancel: threading.Event, heartbeat: list[float]) -> int:
        """按单调时钟发 ServoJ，拒绝超期的指令流，也不跳过轨迹点追赶时间。"""
        path_joints = np.asarray(seg.servo_path.joints)
        steps = math.ceil(seg.duration_s / SERVO_PERIOD_S)
        progress = np.linspace(0.0, len(path_joints) - 1, steps + 1)
        commands = np.column_stack([np.interp(progress, np.arange(len(path_joints)), axis)
                                    for axis in path_joints.T]).tolist()
        commands.extend([commands[-1]] * math.ceil(0.1 / SERVO_PERIOD_S))
        if cancel.is_set():
            raise MotionAborted("伺服已取消")
        err = rpc.ServoMoveStart()
        if err != 0:
            raise MotionAborted(f"ServoMoveStart 返回错误码 {err}")
        started = due = time.monotonic()
        max_gap = 0.0
        sent = late_count = 0
        recent_late = deque()
        try:
            for i, joints in enumerate(commands):
                if cancel.wait(max(0.0, due - time.monotonic())) or self.state_age() >= FRESH_S:
                    raise MotionAborted("伺服已取消或机械臂状态过期")
                now = time.monotonic()
                gap = now - heartbeat[0] if i else 0.0
                max_gap = max(max_gap, gap)
                if gap > SERVO_ABORT_GAP_S:
                    raise MotionAborted(f"ServoJ 指令超期（间隔 {gap * 1000:.1f} ms）")
                if gap > SERVO_LATE_GAP_S:
                    late_count += 1
                    while recent_late and now - recent_late[0] >= 1.0:
                        recent_late.popleft()
                    recent_late.append(now)
                    if len(recent_late) > SERVO_MAX_LATE_PER_S:
                        raise MotionAborted(f"ServoJ 延迟过密（1 s 内 {len(recent_late)} 次大于 {SERVO_LATE_GAP_S * 1000:.0f} ms）")
                if now - started > i * SERVO_PERIOD_S * 1.15 + 0.1:
                    raise MotionAborted("ServoJ 发令总时长超过允许的调度延迟")
                heartbeat[0] = now
                # 与 Box 的 FAIRINO Python SDK V2.2.1 相同的控制器调用参数，最后一个参数为 id。
                err = rpc.ServoJ(joints, [0.0] * 4, 0.0, 0.0, SERVO_PERIOD_S, 0.0, 0.0, 0)
                if err != 0:
                    raise MotionAborted(f"ServoJ 第 {i + 1} 点返回错误码 {err}")
                sent += 1
                # 以实际发送时刻重新安排下一个周期，延迟后仍逐点走完。
                due = now + SERVO_PERIOD_S
        finally:
            finished = time.monotonic()
            seg.log["servoj"].update(sent=sent, planned_commands=len(commands), late_gaps=late_count,
                                     max_gap_ms=max_gap * 1000.0, stream_s=finished - started)
            heartbeat[0] = finished
            end_error = rpc.ServoMoveEnd()
        return end_error

    def _move(self, seg: Segment, on_milestone=None) -> None:
        servo = seg.servo_path
        if servo is None and (seg.percent is None or not MIN_PERCENT <= seg.percent <= 100.0):
            raise MotionAborted(f"{seg.name}: 速度百分比无效（{seg.percent}）")
        target = fr5_to_matrix(seg.flange)
        start_pkg = self.fresh(seg.name)
        start_pos = np.array(start_pkg.flange_cur_pos[:3])
        samples = [(ctrl_ms(start_pkg), list(start_pkg.flange_cur_pos))]
        call = None
        cancel = threading.Event() if servo is not None else None
        if servo is not None:
            if servo.joints is None or not seg.duration_s or seg.f_t_c is None:
                raise MotionAborted(f"{seg.name}: 伺服轨迹未完成逆解与速度检查")
            if np.max(np.abs(np.asarray(start_pkg.jt_cur_pos) - servo.joints[0])) > 0.5:
                raise MotionAborted(f"{seg.name}: 当前关节角和伺服首点不一致")
            camera_path = servo.flanges @ seg.f_t_c
            line_start = camera_path[0, :3, 3]
            line_axis = camera_path[0, :3, 2]
            planned_mm = (camera_path[:, :3, 3] - line_start) @ line_axis * 1000.0
            min_mm, max_mm = float(planned_mm.min()), float(planned_mm.max())
            measured_min_mm = measured_max_mm = 0.0
            previous_mm = 0.0
            servo_dev_mm = 0.0
            pending = iter(servo.milestones)
            mark = next(pending, None)
            seg.log["milestones"] = []
            heartbeat = [time.monotonic()]
            seg.log["servoj"] = {"cycle_s": SERVO_PERIOD_S}

            def drive_servo():
                with xmlrpc.client.ServerProxy(f"http://{self.rec.ip}:20003", transport=_ServoTransport()) as rpc:
                    return self._servo_commands(rpc, seg, cancel, heartbeat)

            call = BlockingCall(drive_servo)
            cmd, err = "ServoJ", 0
        elif seg.motion == "C":
            if seg.via_flange is None or seg.via_joints is None or seg.joints is None:
                raise MotionAborted(f"{seg.name}: MoveC 缺中间点或关节角（没做 check_plan？）")
            rpc, percent, oacc = self.rpc, seg.percent, self.accel_percent
            call = BlockingCall(lambda: rpc.MoveC(desc_pos_p=seg.via_flange, tool_p=0, user_p=0,
                                                  desc_pos_t=seg.flange, tool_t=0, user_t=0,
                                                  joint_pos_p=seg.via_joints, joint_pos_t=seg.joints,
                                                  vel_p=percent, vel_t=percent, ovl=100.0, blendR=0.0,
                                                  oacc=oacc, velAccParamMode=0))
            cmd, err = "MoveC", 0
        else:
            err = self.rpc.MoveL(desc_pos=seg.flange, tool=0, user=0, joint_pos=seg.joints,
                                 vel=seg.percent, ovl=100.0, blendR=0.0, oacc=self.accel_percent,
                                 velAccParamMode=0)
            cmd = "MoveL"
        seg.log["cmd_box_ns"] = time.time_ns()
        if servo is None:
            seg.log[cmd.lower()] = {"vel_percent": seg.percent, "ovl": 100.0, "oacc": self.accel_percent}
        if err != 0:
            raise MotionAborted(f"{seg.name}: {cmd} 返回错误码 {err}")
        # 超时只兜底；没到位又不动由 STALL_S 发现
        timeout = time.monotonic() + (2.0 * seg.duration_s + 60.0 if seg.speed_known else 300.0)
        # 以转动为主的段（旋转、同步摆动）只查角速度：控制器起步时先平移约 1 mm、腕部随后才转
        # （10-12 实测，50 ms 内 8–13 mm/s，预计只有 3.5 mm/s），线速度会误报；标定失效时角速度一样超
        # 组合段线速度和角速度都查，角速度余量更大
        combined = seg.max_rate_deg_s > 0
        limit = (seg.expect_mm_s * OVERSPEED_FACTOR + OVERSPEED_MARGIN_MM_S
                 if seg.expect_mm_s and (combined or not seg.expect_deg_s) else None)
        limit_rot = (seg.expect_deg_s * (COMBINED_OVERSPEED_ROT_FACTOR if combined else OVERSPEED_FACTOR)
                     + OVERSPEED_MARGIN_DEG_S) if seg.expect_deg_s else None
        peak_v, peak_w = 0.0, 0.0                 # 组合段记录实时速度的最大值，上机调阈值用
        moving_seen = False
        mark_pose, mark_time = fr5_to_matrix(samples[0][1]), time.monotonic()
        j = 0                                     # 实时速度窗口的起点
        pivot_max = 0.0                           # 光心离旋转中心的最大偏离 mm
        try:
            while True:
                pkg = self.latest(0.02) if servo is not None else self.latest()
                problem = state_problem(pkg)
                if problem:
                    raise MotionAborted(f"{seg.name}: {problem}")
                if self.state_age() > STATE_LOST_S:
                    raise MotionAborted(f"{seg.name}: 超过 {STATE_LOST_S:.0f} s 没收到机械臂状态（20004 断开？），已中止")
                if servo is not None and (self.state_age() >= FRESH_S or
                                         (not call.done() and time.monotonic() - heartbeat[0] > SERVO_RPC_TIMEOUT_S)):
                    raise MotionAborted(f"{seg.name}: 伺服指令或机械臂状态超时")
                if call is not None and call.problem():
                    raise MotionAborted(f"{seg.name}: {cmd} {call.problem()}")
                pose6 = list(pkg.flange_cur_pos)
                now_ms = ctrl_ms(pkg)
                if (now_ms - samples[-1][0]) % DAY_MS != 0:
                    samples.append((now_ms, pose6))
                pos = np.array(pose6[:3])
                if not moving_seen and (pkg.robot_state == 2 or np.linalg.norm(pos - start_pos) > 0.3):
                    moving_seen = True
                    seg.log["moving_box_ns"] = time.time_ns()
                j, v = recent_speed(samples, j)
                peak_v = max(peak_v, v or 0.0)
                if limit is not None and v is not None and v > limit:
                    raise MotionAborted(f"{seg.name}: 实测法兰线速度 {v:.1f} mm/s 超过上限 {limit:.1f} mm/s，"
                                        "已中止（WebApp 速度百分比改过？重跑 speed-test）")
                if limit_rot is not None:
                    _, w = recent_angular_speed(samples, j)
                    peak_w = max(peak_w, w or 0.0)
                    if w is not None and w > limit_rot:
                        raise MotionAborted(f"{seg.name}: 实测角速度 {w:.1f} °/s 超过上限 {limit_rot:.1f} °/s，"
                                            "已中止（WebApp 速度百分比改过？重跑 speed-test）")
                current = fr5_to_matrix(pose6)
                if servo is not None:
                    delta = (current @ seg.f_t_c)[:3, 3] - line_start
                    forward_m = float(delta @ line_axis)
                    forward_mm = forward_m * 1000.0
                    measured_min_mm = min(measured_min_mm, forward_mm)
                    measured_max_mm = max(measured_max_mm, forward_mm)
                    dev_mm = float(np.linalg.norm(delta - forward_m * line_axis) * 1000.0)
                    servo_dev_mm = max(servo_dev_mm, dev_mm)
                    if dev_mm > SERVO_LINE_TOL_MM:
                        raise MotionAborted(f"{seg.name}: 光心偏离直线 {dev_mm:.1f} mm，超过 {SERVO_LINE_TOL_MM:g} mm")
                    if not min_mm - SERVO_LINE_TOL_MM <= forward_mm <= max_mm + SERVO_LINE_TOL_MM:
                        raise MotionAborted(f"{seg.name}: 光心纵向位置 {forward_mm:.1f} mm 超出规划行程")
                    while mark is not None and mark.crossed(previous_mm, forward_mm):
                        event = {"name": mark.name, "target_forward_mm": mark.forward_mm, "forward_mm": forward_mm,
                                 "direction": mark.direction, "box_realtime_ns": time.time_ns()}
                        seg.log["milestones"].append(event)
                        if on_milestone is not None:
                            on_milestone(event)
                        mark = next(pending, None)
                    previous_mm = forward_mm
                if seg.pivot is not None:
                    dev = float(np.linalg.norm((current @ seg.f_t_c)[:3, 3] - seg.pivot) * 1000.0)
                    pivot_max = max(pivot_max, dev)
                    if seg.motion == "C" and dev > MAX_PIVOT_DEV_MM:
                        raise MotionAborted(f"{seg.name}: 光心偏离旋转中心 {dev:.1f} mm，超过 {MAX_PIVOT_DEV_MM} mm，"
                                            "已中止（MoveC 的路径和预期不符）")
                arrived = (np.linalg.norm(current[:3, 3] - target[:3, 3]) * 1000.0 < ARRIVE_POS_MM
                           and rotation_deg(current, target) < ARRIVE_ROT_DEG)
                if arrived and pkg.robot_state == 1 and (servo is None or (moving_seen and call.done())):
                    if servo is not None and mark is not None:
                        raise MotionAborted(f"{seg.name}: 已返回终点但没有通过路线标记 {mark.name}")
                    seg.log["arrived_box_ns"] = time.time_ns()
                    if call is not None:
                        if not call.done(CALL_RETURN_S):
                            raise MotionAborted(f"{seg.name}: 到位 {CALL_RETURN_S:.0f} s 后 {cmd} 还没返回")
                        seg.log[cmd.lower()]["returned_box_ns"] = call.returned_ns
                        if call.problem():
                            raise MotionAborted(f"{seg.name}: {cmd} {call.problem()}")
                    return
                if (np.linalg.norm(current[:3, 3] - mark_pose[:3, 3]) * 1000.0 > STALL_MM
                        or rotation_deg(current, mark_pose) > STALL_DEG):
                    mark_pose, mark_time = current, time.monotonic()
                elif time.monotonic() - mark_time > STALL_S:
                    raise MotionAborted(f"{seg.name}: {STALL_S:.0f} s 没有移动，也没到位（robot_state={pkg.robot_state}）")
                if time.monotonic() > timeout:
                    raise MotionAborted(f"{seg.name}: 超时没有到位（robot_state={pkg.robot_state}）")
        finally:
            if servo is not None:
                cancel.set()
                seg.log["servoj"]["line_dev_max_mm"] = servo_dev_mm
                seg.log["servoj"]["forward_range_mm"] = [measured_min_mm, measured_max_mm]
            if len(samples) > 1:
                seg.log["measured"] = motion_stats(samples)
            if seg.pivot is not None:
                seg.log["pivot_dev_max_mm"] = pivot_max
            if combined:
                seg.log["overspeed"] = {"limit_mm_s": limit, "limit_deg_s": limit_rot, "peak_mm_s": peak_v, "peak_deg_s": peak_w}
