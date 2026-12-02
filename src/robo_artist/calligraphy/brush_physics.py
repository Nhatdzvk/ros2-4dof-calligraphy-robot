"""Conical elastic brush model and 4-phase calligraphy trajectory waypoint synthesizer."""

from __future__ import annotations

import math
import numpy as np

from robo_artist.contracts import (
    ArtMode,
    BrushConfig,
    RawArtwork2D,
    Stroke3D,
    StrokePlan,
    WaypointPaper3D,
)


def width_to_penetration_m(width_m: np.ndarray | float, brush_cfg: BrushConfig) -> np.ndarray:
    """Map target stroke width `w` (m) to bristle compression depth `Delta_z >= 0` (m)."""
    w_arr = np.asarray(width_m, dtype=np.float64)
    w_clamped = np.clip(w_arr, brush_cfg.min_width_m, brush_cfg.max_width_m)
    delta_w = np.maximum(0.0, w_clamped - brush_cfg.min_width_m)
    dz = np.power(delta_w / max(brush_cfg.stiffness_k, 1e-9), 1.0 / brush_cfg.exponent_gamma)
    return np.clip(dz, 0.0, brush_cfg.max_penetration_m)


def penetration_to_width_m(
    penetration_m: float | np.ndarray, brush_cfg: BrushConfig
) -> float | np.ndarray:
    """Map bristle compression `Delta_z = -z_paper_m` to ink contact width `w` (m).

    Returns `0.0` when `penetration_m < 0.0` (brush lifted above paper).
    """
    is_scalar = np.ndim(penetration_m) == 0
    dz_arr = np.asarray(penetration_m, dtype=np.float64)
    dz_pos = np.clip(dz_arr, 0.0, brush_cfg.max_penetration_m)
    w_contact = np.clip(
        brush_cfg.min_width_m + brush_cfg.stiffness_k * np.power(dz_pos, brush_cfg.exponent_gamma),
        brush_cfg.min_width_m,
        brush_cfg.max_width_m,
    )
    out = np.where(dz_arr >= 0.0, w_contact, 0.0)
    if is_scalar:
        return float(out)
    return out


def _estimate_point_curvatures(xy_m: np.ndarray) -> np.ndarray:
    n = len(xy_m)
    kappa = np.zeros(n, dtype=np.float64)
    if n < 3:
        return kappa
    for i in range(1, n - 1):
        v1 = xy_m[i] - xy_m[i - 1]
        v2 = xy_m[i + 1] - xy_m[i]
        l1 = float(np.linalg.norm(v1))
        l2 = float(np.linalg.norm(v2))
        if l1 < 1e-7 or l2 < 1e-7:
            continue
        cross_z = abs(float(v1[0] * v2[1] - v1[1] * v2[0]))
        chord = float(np.linalg.norm(xy_m[i + 1] - xy_m[i - 1]))
        if chord > 1e-7:
            kappa[i] = 2.0 * cross_z / max(l1 * l2 * chord, 1e-12)
    return kappa


def build_calligraphy_stroke_plan(
    artwork: RawArtwork2D,
    brush_cfg: BrushConfig,
    plan_id: str | None = None,
) -> StrokePlan:
    """Synthesize 3D {Paper}-frame calligraphy strokes with 4-phase brushwork:
    1. Entry (`Khoi but`): smooth angled approach from `+safe_z_m` into initial press `-dz_0`.
    2. Glide (`Hanh but`): continuous `(x, y, -dz(s))` width modulation.
    3. Corner Transition (`Chuyen but`): curvature-adaptive velocity cap `v_cap_mps`.
    4. Exit Flick (`Thu / Vay but`): tapered lift along exit tangent back to `+safe_z_m`.
    """
    if artwork.mode != ArtMode.CALLIGRAPHY:
        raise ValueError(f"Expected ArtMode.CALLIGRAPHY, got {artwork.mode}")

    canvas_w_m = artwork.width_mm * 1e-3
    canvas_h_m = artwork.height_mm * 1e-3
    strokes_3d: list[Stroke3D] = []

    for raw_st in artwork.strokes:
        if len(raw_st.points) < 2:
            continue

        xy_m = np.array([[p.x_mm * 1e-3, p.y_mm * 1e-3] for p in raw_st.points], dtype=np.float64)
        w_m = np.array([p.width_mm * 1e-3 for p in raw_st.points], dtype=np.float64)
        w_m = np.clip(w_m, brush_cfg.min_width_m, brush_cfg.max_width_m)
        dz_m = width_to_penetration_m(w_m, brush_cfg)
        kappa = _estimate_point_curvatures(xy_m)

        # Entry & exit unit tangents, clamped to stay strictly inside the A4 canvas bounds
        d_start = xy_m[1] - xy_m[0]
        n_start = float(np.linalg.norm(d_start))
        u_start = d_start / max(n_start, 1e-9)

        d_end = xy_m[-1] - xy_m[-2]
        n_end = float(np.linalg.norm(d_end))
        u_end = d_end / max(n_end, 1e-9)

        def clamp_xy(pt_xy: np.ndarray) -> tuple[float, float]:
            return (
                float(np.clip(pt_xy[0], 0.002, canvas_w_m - 0.002)),
                float(np.clip(pt_xy[1], 0.002, canvas_h_m - 0.002)),
            )

        lead_xy = clamp_xy(xy_m[0] - brush_cfg.entry_lead_m * u_start)
        pre_xy = clamp_xy(xy_m[0] - 0.35 * brush_cfg.entry_lead_m * u_start)
        flick_touch_xy = clamp_xy(xy_m[-1] + 0.55 * brush_cfg.exit_flick_m * u_end)
        retract_xy = clamp_xy(xy_m[-1] + brush_cfg.exit_flick_m * u_end)

        wps: list[WaypointPaper3D] = [
            # Phase 1: Approach & Entry (Khoi but)
            WaypointPaper3D(
                x_m=lead_xy[0],
                y_m=lead_xy[1],
                z_m=brush_cfg.safe_z_m,
                pitch_offset_rad=0.0,
                width_target_m=0.0,
                v_cap_mps=brush_cfg.air_speed_mps,
                is_contact=False,
            ),
            WaypointPaper3D(
                x_m=pre_xy[0],
                y_m=pre_xy[1],
                z_m=min(0.0015, 0.25 * brush_cfg.safe_z_m),
                pitch_offset_rad=0.0,
                width_target_m=0.0,
                v_cap_mps=0.5 * brush_cfg.draw_speed_mps,
                is_contact=False,
            ),
            WaypointPaper3D(
                x_m=float(xy_m[0, 0]),
                y_m=float(xy_m[0, 1]),
                z_m=0.0,
                pitch_offset_rad=0.0,
                width_target_m=brush_cfg.min_width_m,
                v_cap_mps=0.45 * brush_cfg.draw_speed_mps,
                is_contact=True,
            ),
        ]

        # Phase 2 & 3: Glide & Corner Slowdown (Hanh but & Chuyen but)
        for idx in range(len(xy_m)):
            v_curve = math.sqrt(brush_cfg.max_lat_accel_mps2 / (float(kappa[idx]) + 1e-3))
            v_cap = float(np.clip(min(brush_cfg.draw_speed_mps, v_curve), 0.008, brush_cfg.draw_speed_mps))
            wps.append(
                WaypointPaper3D(
                    x_m=float(xy_m[idx, 0]),
                    y_m=float(xy_m[idx, 1]),
                    z_m=-float(dz_m[idx]),
                    pitch_offset_rad=0.0,
                    width_target_m=float(w_m[idx]),
                    v_cap_mps=v_cap,
                    is_contact=True,
                )
            )

        # Phase 4: Tapered Exit Flick & Retract (Thu / Vay but)
        wps.append(
            WaypointPaper3D(
                x_m=flick_touch_xy[0],
                y_m=flick_touch_xy[1],
                z_m=0.0,
                pitch_offset_rad=0.0,
                width_target_m=brush_cfg.min_width_m,
                v_cap_mps=min(1.15 * brush_cfg.draw_speed_mps, brush_cfg.air_speed_mps),
                is_contact=True,
            )
        )
        wps.append(
            WaypointPaper3D(
                x_m=retract_xy[0],
                y_m=retract_xy[1],
                z_m=brush_cfg.safe_z_m,
                pitch_offset_rad=0.0,
                width_target_m=0.0,
                v_cap_mps=brush_cfg.air_speed_mps,
                is_contact=False,
            )
        )

        strokes_3d.append(
            Stroke3D(
                stroke_id=raw_st.stroke_id,
                kind=raw_st.kind,
                waypoints=tuple(wps),
            )
        )

    resolved_id = plan_id or str(artwork.metadata.get("text", "calligraphy_plan"))
    return StrokePlan(
        plan_id=resolved_id,
        mode=ArtMode.CALLIGRAPHY,
        provenance=artwork.provenance,
        canvas_size_m=(canvas_w_m, canvas_h_m),
        safe_z_m=brush_cfg.safe_z_m,
        strokes=tuple(strokes_3d),
        metadata=dict(artwork.metadata),
    )
