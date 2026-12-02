"""Quantitative execution metrics (tracking RMSE, max error, travel distances, IoU)."""

from __future__ import annotations

from typing import Sequence
import numpy as np
from PIL import Image, ImageDraw

from robo_artist.contracts import (
    ArtMode,
    BrushConfig,
    ExecutionReport,
    JointTrajectory,
    PaperFrameCalibration,
    PenConfig,
    RawArtwork2D,
    RobotConfig4R,
    SimStepSample,
)
from robo_artist.robotics.dh_model import forward_kinematics
from robo_artist.simulation.virtual_canvas import VirtualInkCanvas


def _count_rising_contact_runs(is_contact: np.ndarray) -> int:
    c = np.asarray(is_contact, dtype=bool).reshape(-1)
    if c.size == 0:
        return 0
    padded = np.concatenate(([False], c))
    return int(np.sum((~padded[:-1]) & padded[1:]))


def render_reference_artwork_mask(
    artwork: RawArtwork2D,
    pixels_per_m: int = 10000,
) -> np.ndarray:
    """Rasterize 2D `RawArtwork2D` strokes onto a white-paper `uint8` canvas (`255` = paper, `0` = ink)."""
    w_px = max(1, int(round(artwork.width_mm * 1e-3 * pixels_per_m)))
    h_px = max(1, int(round(artwork.height_mm * 1e-3 * pixels_per_m)))
    canvas = Image.new("L", (w_px, h_px), color=255)
    draw = ImageDraw.Draw(canvas)
    mm_to_px = 1e-3 * float(pixels_per_m)

    for stroke in artwork.strokes:
        pts = stroke.points
        if not pts:
            continue
        if len(pts) == 1:
            p = pts[0]
            cx = p.x_mm * mm_to_px
            cy = (artwork.height_mm - p.y_mm) * mm_to_px
            r = max(0.5, 0.5 * p.width_mm * mm_to_px)
            draw.ellipse((cx - r, cy - r, cx + r, cy + r), fill=0)
            continue
        for p0, p1 in zip(pts[:-1], pts[1:]):
            x0, y0 = p0.x_mm * mm_to_px, (artwork.height_mm - p0.y_mm) * mm_to_px
            x1, y1 = p1.x_mm * mm_to_px, (artwork.height_mm - p1.y_mm) * mm_to_px
            w_mean_px = max(1, int(round(0.5 * (p0.width_mm + p1.width_mm) * mm_to_px)))
            draw.line((x0, y0, x1, y1), fill=0, width=w_mean_px)
            r = 0.5 * w_mean_px
            draw.ellipse((x0 - r, y0 - r, x0 + r, y0 + r), fill=0)
            draw.ellipse((x1 - r, y1 - r, x1 + r, y1 + r), fill=0)

    return np.asarray(canvas, dtype=np.uint8)


def compute_stroke_iou(
    master_ink_u8: np.ndarray,
    target_mask_u8: np.ndarray,
    threshold: int = 127,
) -> float:
    """Compute Intersection-over-Union between `VirtualInkCanvas.master` and a target mask.

    `master_ink_u8` follows `VirtualInkCanvas` convention (`255` = white paper, `0` = ink).
    `target_mask_u8` supports either white-paper convention (`>50%` bright pixels -> `<= threshold` is ink)
    or binary foreground mask convention (`> threshold` is ink).
    """
    master = np.asarray(master_ink_u8, dtype=np.uint8)
    target = np.asarray(target_mask_u8, dtype=np.uint8)
    if master.ndim != 2 or target.ndim != 2:
        raise ValueError("master_ink_u8 and target_mask_u8 must be 2D grayscale arrays")

    if target.shape != master.shape:
        resized = Image.fromarray(target).resize(
            (master.shape[1], master.shape[0]),
            Image.Resampling.NEAREST,
        )
        target = np.asarray(resized, dtype=np.uint8)

    ink_pred = master <= threshold
    if float(np.mean(target > threshold)) > 0.5:
        ink_true = target <= threshold
    else:
        ink_true = target > threshold

    inter = int(np.count_nonzero(ink_pred & ink_true))
    union = int(np.count_nonzero(ink_pred | ink_true))
    if union == 0:
        return 1.0
    return float(inter / union)


def simulate_kinematic_execution(
    traj: JointTrajectory,
    paper_cal: PaperFrameCalibration,
    robot_cfg: RobotConfig4R,
    tool_cfg: BrushConfig | PenConfig,
    canvas_size_m: tuple[float, float] = (0.210, 0.297),
    pixels_per_m: int = 10000,
) -> tuple[list[SimStepSample], VirtualInkCanvas]:
    """Run ideal forward-kinematic playback on Windows to produce `SimStepSample` logs and `VirtualInkCanvas`."""
    canvas = VirtualInkCanvas(canvas_size_m=canvas_size_m, pixels_per_m=pixels_per_m)
    R_bp = paper_cal.T_base_paper[:3, :3]
    p0 = paper_cal.T_base_paper[:3, 3]
    samples: list[SimStepSample] = []

    for step_idx in range(len(traj.t_s)):
        q = traj.q_rad[step_idx]
        dq = traj.dq_radps[step_idx]
        _, tcp, phi, _ = forward_kinematics(q, robot_cfg)
        p_base = tcp[:3, 3].copy()
        p_paper = R_bp.T @ (p_base - p0)

        # Enforce exact paper gate from planned contact if numeric residual is ~1e-12 m
        z_eff = float(p_paper[2])
        if not bool(traj.is_contact_ref[step_idx]) and z_eff <= 0.0:
            p_paper = p_paper.copy()
            p_paper[2] = 1e-6
        elif bool(traj.is_contact_ref[step_idx]) and z_eff > 0.0 and z_eff < 5e-5:
            p_paper = p_paper.copy()
            p_paper[2] = 0.0

        canvas.step_deposit(step_idx, traj.dt_s, p_paper, tool_cfg)
        is_contact_act = bool(p_paper[2] <= 0.0)
        if not is_contact_act:
            w_act = 0.0
        elif isinstance(tool_cfg, PenConfig):
            w_act = float(tool_cfg.line_width_m)
        else:
            depth = min(max(0.0, -float(p_paper[2])), tool_cfg.max_penetration_m)
            w_act = float(
                np.clip(
                    tool_cfg.min_width_m + tool_cfg.stiffness_k * (depth ** tool_cfg.exponent_gamma),
                    tool_cfg.min_width_m,
                    tool_cfg.max_width_m,
                )
            )

        samples.append(
            SimStepSample(
                step_idx=step_idx,
                t_s=float(traj.t_s[step_idx]),
                q_act_rad=q.copy(),
                dq_act_radps=dq.copy(),
                p_act_base_m=p_base,
                p_act_paper_m=p_paper,
                pitch_act_rad=float(phi),
                is_contact_act=is_contact_act,
                stroke_width_act_m=w_act,
            )
        )
    return samples, canvas


def compute_execution_metrics(
    traj: JointTrajectory,
    sim_log: Sequence[SimStepSample],
    master_ink_u8: np.ndarray,
    target_mask_u8: np.ndarray | None = None,
    *,
    plan_id: str = "trajectory_plan",
    mode: ArtMode = ArtMode.CALLIGRAPHY,
    tsp_reduction_pct: float = 0.0,
) -> ExecutionReport:
    """Compute unified trajectory & simulation metrics for Windows/Blender and Linux/MuJoCo runs."""
    t_ref = traj.t_s
    p_ref = traj.p_ref_base_m
    c_ref = traj.is_contact_ref

    total_duration_s = float(t_ref[-1] - t_ref[0]) if len(t_ref) > 1 else 0.0
    pen_down_count = _count_rising_contact_runs(c_ref)
    seg_stroke_ids = {seg.stroke_id for seg in traj.segments if seg.stroke_id is not None}
    num_strokes = len(seg_stroke_ids) if seg_stroke_ids else pen_down_count

    if len(p_ref) > 1:
        step_dists = np.linalg.norm(np.diff(p_ref, axis=0), axis=1)
        contact_steps = c_ref[:-1] & c_ref[1:]
        draw_distance_m = float(np.sum(step_dists[contact_steps]))
        air_travel_distance_m = float(np.sum(step_dists[~contact_steps]))
    else:
        draw_distance_m = 0.0
        air_travel_distance_m = 0.0

    if sim_log:
        log_t = np.array([float(s.t_s) for s in sim_log], dtype=np.float64)
        log_p = np.array([np.asarray(s.p_act_base_m, dtype=np.float64) for s in sim_log], dtype=np.float64)
        ref_interp = np.column_stack(
            [np.interp(log_t, t_ref, p_ref[:, axis]) for axis in range(3)]
        )
        err_mm = np.linalg.norm(log_p - ref_interp, axis=1) * 1000.0
        tracking_rmse_mm = float(np.sqrt(np.mean(err_mm ** 2)))
        tracking_max_err_mm = float(np.max(err_mm))

        contact_mask = np.array([bool(s.is_contact_act) for s in sim_log], dtype=bool)
        contact_rmse_mm = (
            float(np.sqrt(np.mean(err_mm[contact_mask] ** 2)))
            if np.any(contact_mask)
            else tracking_rmse_mm
        )
    else:
        tracking_rmse_mm = 0.0
        tracking_max_err_mm = 0.0
        contact_rmse_mm = 0.0

    iou = (
        compute_stroke_iou(master_ink_u8, target_mask_u8)
        if target_mask_u8 is not None
        else None
    )
    ink_coverage_pct = float(100.0 * np.mean(np.asarray(master_ink_u8, dtype=np.uint8) <= 127))

    return ExecutionReport(
        plan_id=plan_id,
        mode=mode,
        total_duration_s=total_duration_s,
        num_strokes=num_strokes,
        pen_down_count=pen_down_count,
        air_travel_distance_m=air_travel_distance_m,
        draw_distance_m=draw_distance_m,
        tsp_reduction_pct=float(tsp_reduction_pct),
        tracking_rmse_mm=tracking_rmse_mm,
        tracking_max_err_mm=tracking_max_err_mm,
        stroke_iou=iou,
        metadata={
            "contact_rmse_mm": contact_rmse_mm,
            "ink_coverage_pct": ink_coverage_pct,
            "num_trajectory_samples": int(len(t_ref)),
            "num_sim_samples": int(len(sim_log)),
        },
    )
