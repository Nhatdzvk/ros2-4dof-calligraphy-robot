"""End-to-end Portrait-to-RawArtwork2D orchestrator with configurable stroke budgets."""

from __future__ import annotations

import numpy as np

from robo_artist.contracts import (
    ArtMode,
    OrderProvenance,
    PortraitConfig,
    RawArtwork2D,
    RawStroke2D,
)
from robo_artist.portrait.edge_contour import extract_contour_strokes
from robo_artist.portrait.hatching import extract_hatching_strokes
from robo_artist.portrait.preprocess import preprocess_portrait


def build_portrait_artwork(
    img_bgr: np.ndarray,
    canvas_size_mm: tuple[float, float],
    cfg: PortraitConfig,
) -> RawArtwork2D:
    """Convert an input portrait image into a bounded, upright 2D stroke set on the target canvas."""
    gray_u8, fg_mask_u8 = preprocess_portrait(img_bgr, cfg)
    h, w = gray_u8.shape

    W_mm, H_mm = float(canvas_size_mm[0]), float(canvas_size_mm[1])
    usable_w = max(20.0, W_mm - 2.0 * float(cfg.margin_mm))
    usable_h = max(20.0, H_mm - 2.0 * float(cfg.margin_mm))
    pixel_pitch_mm = min(usable_w / float(max(w - 1, 1)), usable_h / float(max(h - 1, 1)))

    placed_w_mm = (w - 1) * pixel_pitch_mm
    placed_h_mm = (h - 1) * pixel_pitch_mm
    ox_mm = 0.5 * (W_mm - placed_w_mm)
    oy_mm = 0.5 * (H_mm - placed_h_mm)

    preset_spacing_scale = {
        "fast": 1.30,
        "balanced": 1.00,
        "detailed": 0.80,
    }.get(cfg.detail_preset, 1.00)

    contours = extract_contour_strokes(
        gray_u8,
        fg_mask_u8,
        cfg,
        pixel_pitch_mm=pixel_pitch_mm,
        offset_xy_mm=(ox_mm, oy_mm),
    )
    hatchings = extract_hatching_strokes(
        gray_u8,
        fg_mask_u8,
        cfg,
        pixel_pitch_mm=pixel_pitch_mm,
        offset_xy_mm=(ox_mm, oy_mm),
        spacing_scale=preset_spacing_scale,
    )

    budget = max(10, int(cfg.max_strokes))
    max_contours = max(1, int(0.65 * budget))
    selected_contours = contours[:max_contours]
    remaining_budget = max(0, budget - len(selected_contours))

    if len(hatchings) <= remaining_budget:
        selected_hatchings = hatchings
    elif remaining_budget > 0:
        # Subsample evenly across all hatching layers to preserve light, mid, and dark tones
        pick_idx = np.linspace(0, len(hatchings) - 1, remaining_budget).round().astype(int)
        pick_idx = np.unique(pick_idx)
        selected_hatchings = [hatchings[i] for i in pick_idx.tolist()]
    else:
        selected_hatchings = []

    combined = selected_contours + selected_hatchings
    reindexed = tuple(
        RawStroke2D(
            stroke_id=idx,
            kind=st.kind,
            points=st.points,
            lock_direction=False,
        )
        for idx, st in enumerate(combined)
    )

    return RawArtwork2D(
        mode=ArtMode.PORTRAIT,
        width_mm=W_mm,
        height_mm=H_mm,
        strokes=reindexed,
        provenance=OrderProvenance.TSP_OPTIMIZED,
        lock_stroke_order=False,
        metadata={
            "detail_preset": cfg.detail_preset,
            "num_contour_strokes": len(selected_contours),
            "num_hatching_strokes": len(selected_hatchings),
            "working_shape_hw": [int(h), int(w)],
        },
    )
