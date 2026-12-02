"""Shared data contracts across Windows (CAD/Math/Blender 5.3) and Linux (ROS2 Humble/MuJoCo).

Strictly compatible with Python >= 3.10 (Ubuntu 22.04 ROS2 Humble).
Unit convention:
- 2D raw extraction layer (`StrokePoint2D`, `RawStroke2D`, `RawArtwork2D`): millimeters (`mm`).
- From `StrokePlan` onward (3D waypoints, kinematics, dynamics, bundles): SI (`m`, `rad`, `s`, `kg`, `kg*m^2`).
"""

from __future__ import annotations

from dataclasses import dataclass, field
from enum import Enum
from typing import Any, Literal
import numpy as np

JOINT_NAMES_4DOF: tuple[str, str, str, str] = (
    "joint_1",
    "joint_2",
    "joint_3",
    "joint_4",
)


class ArtMode(str, Enum):
    CALLIGRAPHY = "calligraphy"
    PORTRAIT = "portrait"


class StrokeKind(str, Enum):
    CALLIGRAPHY = "calligraphy"
    CONTOUR = "contour"
    HATCHING = "hatching"


class OrderProvenance(str, Enum):
    CURATED_SVG = "curated_svg"
    LIVE_HANDWRITING = "live_handwriting"
    ESTIMATED_TTF = "estimated_ttf"
    TSP_OPTIMIZED = "tsp_optimized"


class InterpolationMode(str, Enum):
    CARTESIAN = "cartesian"
    JOINT = "joint"


@dataclass(frozen=True)
class StrokePoint2D:
    s_mm: float
    x_mm: float
    y_mm: float
    width_mm: float


@dataclass(frozen=True)
class RawStroke2D:
    stroke_id: int
    kind: StrokeKind
    points: tuple[StrokePoint2D, ...]
    lock_direction: bool


@dataclass(frozen=True)
class RawArtwork2D:
    mode: ArtMode
    width_mm: float
    height_mm: float
    strokes: tuple[RawStroke2D, ...]
    provenance: OrderProvenance
    lock_stroke_order: bool
    metadata: dict[str, Any] = field(default_factory=dict)


@dataclass(frozen=True)
class InertialSpec:
    mass_kg: float
    com_xyz_m: tuple[float, float, float]
    ixx_iyy_izz_ixy_ixz_iyz: tuple[float, float, float, float, float, float]

    def __post_init__(self) -> None:
        if self.mass_kg <= 0.0:
            raise ValueError(f"mass_kg must be positive, got {self.mass_kg}")
        if len(self.com_xyz_m) != 3:
            raise ValueError("com_xyz_m must have 3 elements (x, y, z) in meters")
        if len(self.ixx_iyy_izz_ixy_ixz_iyz) != 6:
            raise ValueError(
                "ixx_iyy_izz_ixy_ixz_iyz must have 6 elements (ixx, iyy, izz, ixy, ixz, iyz)"
            )


@dataclass(frozen=True)
class MeshSpec:
    rel_path: str
    scale_xyz: tuple[float, float, float] = (0.001, 0.001, 0.001)
    sha256: str = ""
    bbox_min_mm: tuple[float, float, float] = (0.0, 0.0, 0.0)
    bbox_max_mm: tuple[float, float, float] = (0.0, 0.0, 0.0)


@dataclass(frozen=True)
class DHLink4R:
    joint_name: str
    d_m: float
    theta_offset_rad: float
    a_m: float
    alpha_rad: float
    q_min_rad: float
    q_max_rad: float
    dq_max_radps: float
    ddq_max_radps2: float
    inertial: InertialSpec
    mesh: MeshSpec

    def __post_init__(self) -> None:
        if self.q_min_rad >= self.q_max_rad:
            raise ValueError(
                f"Invalid joint limits for {self.joint_name}: [{self.q_min_rad}, {self.q_max_rad}]"
            )
        if self.dq_max_radps <= 0.0 or self.ddq_max_radps2 <= 0.0:
            raise ValueError(f"Velocity/acceleration limits for {self.joint_name} must be > 0")


@dataclass(frozen=True)
class RobotConfig4R:
    """Authoritative 4-DOF 4R robot specification.

    Important anti-double-counting invariant:
    - `links[3].a_m` is strictly the wrist-to-flange length (`0.055 m`).
    - `flange_to_tcp_x_m` (`+0.055 m`) is applied ONCE after Link 4 flange to reach the brush tip.
    """

    name: str
    base_mesh: MeshSpec
    base_inertial: InertialSpec
    links: tuple[DHLink4R, DHLink4R, DHLink4R, DHLink4R]
    flange_to_tcp_x_m: float
    q_home_rad: np.ndarray
    pos_tol_m: float = 5e-5
    pitch_tol_rad: float = 1e-3
    sing_sigma_min: float = 0.015

    def __post_init__(self) -> None:
        if len(self.links) != 4:
            raise ValueError(f"RobotConfig4R requires exactly 4 links, got {len(self.links)}")
        q_arr = np.asarray(self.q_home_rad, dtype=np.float64)
        if q_arr.shape != (4,):
            raise ValueError(f"q_home_rad must have shape (4,), got {q_arr.shape}")
        object.__setattr__(self, "q_home_rad", q_arr)

    @property
    def dof(self) -> int:
        return 4

    @property
    def joint_names(self) -> tuple[str, str, str, str]:
        return (
            self.links[0].joint_name,
            self.links[1].joint_name,
            self.links[2].joint_name,
            self.links[3].joint_name,
        )

    @property
    def wrist_to_tcp_total_m(self) -> float:
        return float(self.links[3].a_m + self.flange_to_tcp_x_m)


RobotConfig = RobotConfig4R


@dataclass(frozen=True)
class WaypointPaper3D:
    """Waypoint in {Paper} frame (`z_m <= 0`: brush bristle compression; `z_m > 0`: lifted)."""

    x_m: float
    y_m: float
    z_m: float
    pitch_offset_rad: float = 0.0
    width_target_m: float = 0.001
    v_cap_mps: float = 0.05
    is_contact: bool = True


@dataclass(frozen=True)
class Stroke3D:
    stroke_id: int
    kind: StrokeKind
    waypoints: tuple[WaypointPaper3D, ...]


@dataclass(frozen=True)
class StrokePlan:
    plan_id: str
    mode: ArtMode
    provenance: OrderProvenance
    canvas_size_m: tuple[float, float]
    safe_z_m: float
    strokes: tuple[Stroke3D, ...]
    metadata: dict[str, Any] = field(default_factory=dict)


@dataclass(frozen=True)
class PaperFrameCalibration:
    p0_base_m: np.ndarray
    px_base_m: np.ndarray
    py_base_m: np.ndarray
    T_base_paper: np.ndarray

    def __post_init__(self) -> None:
        p0 = np.asarray(self.p0_base_m, dtype=np.float64)
        px = np.asarray(self.px_base_m, dtype=np.float64)
        py = np.asarray(self.py_base_m, dtype=np.float64)
        T = np.asarray(self.T_base_paper, dtype=np.float64)
        if p0.shape != (3,) or px.shape != (3,) or py.shape != (3,):
            raise ValueError("Calibration points p0_base_m, px_base_m, py_base_m must have shape (3,)")
        if T.shape != (4, 4):
            raise ValueError(f"T_base_paper must have shape (4, 4), got {T.shape}")
        object.__setattr__(self, "p0_base_m", p0)
        object.__setattr__(self, "px_base_m", px)
        object.__setattr__(self, "py_base_m", py)
        object.__setattr__(self, "T_base_paper", T)


@dataclass(frozen=True)
class BrushConfig:
    min_width_m: float = 0.0008
    max_width_m: float = 0.0065
    max_penetration_m: float = 0.0040
    stiffness_k: float = 0.001425
    exponent_gamma: float = 0.85
    safe_z_m: float = 0.015
    entry_lead_m: float = 0.0030
    exit_flick_m: float = 0.0040
    draw_speed_mps: float = 0.045
    air_speed_mps: float = 0.120
    max_lat_accel_mps2: float = 0.35


@dataclass(frozen=True)
class PenConfig:
    line_width_m: float = 0.0005
    contact_depth_m: float = 0.0003
    safe_z_m: float = 0.012
    draw_speed_mps: float = 0.065
    air_speed_mps: float = 0.150
    max_lat_accel_mps2: float = 0.45
    rdp_epsilon_mm: float = 0.30
    min_stroke_length_mm: float = 2.0


@dataclass(frozen=True)
class PortraitConfig:
    detail_preset: Literal["fast", "balanced", "detailed"] = "balanced"
    max_strokes: int = 600
    bilateral_d: int = 7
    bilateral_sigma_color: float = 50.0
    bilateral_sigma_space: float = 50.0
    clahe_clip_limit: float = 2.0
    canny_low: int = 45
    canny_high: int = 125
    hatch_levels: tuple[int, ...] = (155, 110, 65)
    hatch_angles_deg: tuple[float, ...] = (45.0, -45.0, 0.0)
    hatch_spacings_mm: tuple[float, ...] = (3.2, 2.4, 1.8)
    margin_mm: float = 18.0


@dataclass(frozen=True)
class TrajectorySegmentMeta:
    stroke_id: int | None
    is_air_travel: bool
    start_idx: int
    end_idx: int
    time_stretch_factor: float = 1.0


@dataclass(frozen=True)
class JointTrajectory:
    joint_names: tuple[str, str, str, str]
    dt_s: float
    t_s: np.ndarray
    q_rad: np.ndarray
    dq_radps: np.ndarray
    ddq_radps2: np.ndarray
    p_ref_base_m: np.ndarray
    pitch_ref_rad: np.ndarray
    width_ref_m: np.ndarray
    is_contact_ref: np.ndarray
    segments: tuple[TrajectorySegmentMeta, ...] = ()

    def __post_init__(self) -> None:
        if len(self.joint_names) != 4:
            raise ValueError(f"joint_names must have 4 names, got {self.joint_names}")
        if self.dt_s <= 0.0:
            raise ValueError(f"dt_s must be positive, got {self.dt_s}")
        t_arr = np.asarray(self.t_s, dtype=np.float64)
        q_arr = np.asarray(self.q_rad, dtype=np.float64)
        dq_arr = np.asarray(self.dq_radps, dtype=np.float64)
        ddq_arr = np.asarray(self.ddq_radps2, dtype=np.float64)
        p_arr = np.asarray(self.p_ref_base_m, dtype=np.float64)
        pitch_arr = np.asarray(self.pitch_ref_rad, dtype=np.float64)
        w_arr = np.asarray(self.width_ref_m, dtype=np.float64)
        c_arr = np.asarray(self.is_contact_ref, dtype=np.bool_)

        if t_arr.ndim != 1 or t_arr.size == 0:
            raise ValueError("t_s must be a non-empty 1D array")
        k = t_arr.shape[0]
        if k > 1 and not np.all(np.diff(t_arr) > 0.0):
            raise ValueError("t_s must be strictly increasing")
        if q_arr.shape != (k, 4) or dq_arr.shape != (k, 4) or ddq_arr.shape != (k, 4):
            raise ValueError(f"q/dq/ddq must all have shape ({k}, 4)")
        if p_arr.shape != (k, 3):
            raise ValueError(f"p_ref_base_m must have shape ({k}, 3), got {p_arr.shape}")
        if pitch_arr.shape != (k,) or w_arr.shape != (k,) or c_arr.shape != (k,):
            raise ValueError(f"pitch_ref_rad, width_ref_m, is_contact_ref must have shape ({k},)")

        object.__setattr__(self, "t_s", t_arr)
        object.__setattr__(self, "q_rad", q_arr)
        object.__setattr__(self, "dq_radps", dq_arr)
        object.__setattr__(self, "ddq_radps2", ddq_arr)
        object.__setattr__(self, "p_ref_base_m", p_arr)
        object.__setattr__(self, "pitch_ref_rad", pitch_arr)
        object.__setattr__(self, "width_ref_m", w_arr)
        object.__setattr__(self, "is_contact_ref", c_arr)


class IKPlanningError(Exception):
    """Structured planning error raised before simulation if any waypoint is infeasible."""

    def __init__(
        self,
        stroke_id: int | None,
        waypoint_idx: int,
        target_xyz_phi: np.ndarray,
        pos_err_m: float,
        pitch_err_rad: float,
        reason: str,
    ) -> None:
        self.stroke_id = stroke_id
        self.waypoint_idx = waypoint_idx
        self.target_xyz_phi = np.asarray(target_xyz_phi, dtype=np.float64)
        self.pos_err_m = float(pos_err_m)
        self.pitch_err_rad = float(pitch_err_rad)
        self.reason = reason
        super().__init__(
            f"IKPlanningError(stroke_id={stroke_id}, waypoint_idx={waypoint_idx}, "
            f"pos_err_m={pos_err_m:.6f}, pitch_err_rad={pitch_err_rad:.6f}, reason={reason!r})"
        )


@dataclass(frozen=True)
class CanvasFeasibilityReport:
    is_fully_reachable: bool
    grid_uv_m: np.ndarray
    reachable_mask: np.ndarray
    min_sigma_map: np.ndarray
    manipulability_map: np.ndarray
    failed_points_reason: tuple[str, ...] = ()


@dataclass(frozen=True)
class ClearanceAuditReport:
    is_collision_free: bool
    min_clearance_mm: float
    worst_pair: tuple[str, str]
    worst_time_s: float
    pair_min_clearances_mm: dict[str, float] = field(default_factory=dict)


@dataclass(frozen=True)
class SimStepSample:
    step_idx: int
    t_s: float
    q_act_rad: np.ndarray
    dq_act_radps: np.ndarray
    p_act_base_m: np.ndarray
    p_act_paper_m: np.ndarray
    pitch_act_rad: float
    is_contact_act: bool
    stroke_width_act_m: float


@dataclass(frozen=True)
class PreviewFrameSnapshot:
    ink_version: int
    sim_time_s: float
    progress_ratio: float
    q_act_rad: np.ndarray
    preview_rgb_u8: np.ndarray
    latest_rmse_mm: float


@dataclass(frozen=True)
class ExecutionReport:
    plan_id: str
    mode: ArtMode
    total_duration_s: float
    num_strokes: int
    pen_down_count: int
    air_travel_distance_m: float
    draw_distance_m: float
    tsp_reduction_pct: float
    tracking_rmse_mm: float
    tracking_max_err_mm: float
    stroke_iou: float | None = None
    metadata: dict[str, Any] = field(default_factory=dict)
