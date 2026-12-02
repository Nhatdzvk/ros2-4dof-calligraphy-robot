"""Multi-layer tonal cross-hatching stroke generator for portrait shading."""

from __future__ import annotations

import math
import numpy as np
from scipy.ndimage import binary_closing

from robo_artist.contracts import PortraitConfig, RawStroke2D, StrokeKind, StrokePoint2D


def extract_hatching_strokes(
    gray_u8: np.ndarray,
    fg_mask_u8: np.ndarray,
    cfg: PortraitConfig,
    pixel_pitch_mm: float = 0.42,
    offset_xy_mm: tuple[float, float] = (0.0, 0.0),
    line_width_mm: float = 0.45,
    min_length_mm: float = 2.4,
    spacing_scale: float = 1.0,
) -> list[RawStroke2D]:
    """Generate directional cross-hatching strokes across quantized dark tonal layers."""
    h, w = gray_u8.shape
    cx, cy = 0.5 * (w - 1), 0.5 * (h - 1)
    diag = 0.5 * math.hypot(w, h) + 2.0
    ox_mm, oy_mm = float(offset_xy_mm[0]), float(offset_xy_mm[1])

    strokes: list[RawStroke2D] = []
    sid = 0
    fg_bool = fg_mask_u8 > 0

    for thresh, ang_deg, base_spacing_mm in zip(
        cfg.hatch_levels, cfg.hatch_angles_deg, cfg.hatch_spacings_mm
    ):
        tonal_mask = fg_bool & (gray_u8 < int(thresh))
        if not np.any(tonal_mask):
            continue
        tonal_mask = binary_closing(tonal_mask, structure=np.ones((3, 3), dtype=bool))

        eff_spacing_mm = max(float(base_spacing_mm) * float(spacing_scale), 1.0)
        spacing_px = max(eff_spacing_mm / max(pixel_pitch_mm, 1e-6), 2.0)

        theta = math.radians(float(ang_deg))
        dx, dy = math.cos(theta), -math.sin(theta)  # Image Y is downward
        nx, ny = -dy, dx

        v_offsets = np.arange(-diag, diag + 1e-6, spacing_px)
        u_samples = np.arange(-diag, diag + 1e-6, 1.0)

        for v_idx, v in enumerate(v_offsets):
            xs = cx + v * nx + u_samples * dx
            ys = cy + v * ny + u_samples * dy
            xi = np.rint(xs).astype(np.int32)
            yi = np.rint(ys).astype(np.int32)

            in_bounds = (xi >= 0) & (xi < w) & (yi >= 0) & (yi < h)
            if not np.any(in_bounds):
                continue

            active = np.zeros(len(u_samples), dtype=bool)
            valid_idx = np.nonzero(in_bounds)[0]
            active[valid_idx] = tonal_mask[yi[valid_idx], xi[valid_idx]]
            if not np.any(active):
                continue

            # Bridge tiny 1-2 px gaps along the scanline so pen doesn't chatter unnecessarily
            padded = np.concatenate(([False], active, [False]))
            starts = np.nonzero(padded[1:] & ~padded[:-1])[0]
            ends = np.nonzero(~padded[1:] & padded[:-1])[0] - 1

            merged_runs: list[tuple[int, int]] = []
            for s_i, e_i in zip(starts.tolist(), ends.tolist()):
                if merged_runs and (s_i - merged_runs[-1][1]) <= 2:
                    merged_runs[-1] = (merged_runs[-1][0], e_i)
                else:
                    merged_runs.append((s_i, e_i))

            for s_i, e_i in merged_runs:
                x0_mm = ox_mm + float(xs[s_i]) * pixel_pitch_mm
                y0_mm = oy_mm + (float(h - 1) - float(ys[s_i])) * pixel_pitch_mm
                x1_mm = ox_mm + float(xs[e_i]) * pixel_pitch_mm
                y1_mm = oy_mm + (float(h - 1) - float(ys[e_i])) * pixel_pitch_mm
                seg_len_mm = math.hypot(x1_mm - x0_mm, y1_mm - y0_mm)
                if seg_len_mm < min_length_mm:
                    continue

                # Alternate initial scan direction on odd lines (boustrophedon seed before TSP)
                if v_idx % 2 == 1:
                    x0_mm, y0_mm, x1_mm, y1_mm = x1_mm, y1_mm, x0_mm, y0_mm

                n_mid = max(2, min(12, int(math.ceil(seg_len_mm / 8.0)) + 1))
                u_frac = np.linspace(0.0, 1.0, n_mid)
                pts = tuple(
                    StrokePoint2D(
                        s_mm=float(frac * seg_len_mm),
                        x_mm=float(x0_mm + frac * (x1_mm - x0_mm)),
                        y_mm=float(y0_mm + frac * (y1_mm - y0_mm)),
                        width_mm=float(line_width_mm),
                    )
                    for frac in u_frac
                )
                strokes.append(
                    RawStroke2D(
                        stroke_id=sid,
                        kind=StrokeKind.HATCHING,
                        points=pts,
                        lock_direction=False,
                    )
                )
                sid += 1

    return strokes
