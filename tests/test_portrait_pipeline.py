"""Unit tests for T04: Portrait preprocessing, XDoG/Canny contours, and cross-hatching."""

from __future__ import annotations

from pathlib import Path
import cv2
import numpy as np
import pytest

from robo_artist.config_loader import load_portrait_config
from robo_artist.contracts import ArtMode, OrderProvenance, StrokeKind
from robo_artist.portrait import (
    build_portrait_artwork,
    extract_contour_strokes,
    extract_hatching_strokes,
    preprocess_portrait,
)

REPO_ROOT = Path(__file__).resolve().parents[1]
SAMPLE_PORTRAIT = REPO_ROOT / "assets" / "samples" / "sample_portrait.png"
PORTRAIT_YAML = REPO_ROOT / "configs" / "portrait_pipeline.yaml"


def test_preprocess_suppresses_border_clutter_and_preserves_subject() -> None:
    img_bgr = cv2.imread(str(SAMPLE_PORTRAIT), cv2.IMREAD_COLOR)
    assert img_bgr is not None

    cfg = load_portrait_config(PORTRAIT_YAML, preset="balanced")
    gray_u8, fg_mask_u8 = preprocess_portrait(img_bgr, cfg)

    assert gray_u8.shape == fg_mask_u8.shape
    assert gray_u8.dtype == np.uint8 and fg_mask_u8.dtype == np.uint8
    # Central face/bust region is kept in foreground
    h, w = fg_mask_u8.shape
    assert fg_mask_u8[h // 2, w // 2] == 255
    # Background pixels outside fg_mask are whitened to 255
    outside = fg_mask_u8 == 0
    assert np.any(outside)
    assert np.all(gray_u8[outside] == 255)


def test_contour_and_multilayer_cross_hatching_extraction() -> None:
    img_bgr = cv2.imread(str(SAMPLE_PORTRAIT), cv2.IMREAD_COLOR)
    assert img_bgr is not None

    cfg = load_portrait_config(PORTRAIT_YAML, preset="balanced")
    gray_u8, fg_mask_u8 = preprocess_portrait(img_bgr, cfg)

    contours = extract_contour_strokes(gray_u8, fg_mask_u8, cfg)
    hatchings = extract_hatching_strokes(gray_u8, fg_mask_u8, cfg)

    assert len(contours) >= 8
    assert len(hatchings) >= 20
    assert all(st.kind == StrokeKind.CONTOUR and st.lock_direction is False for st in contours)
    assert all(st.kind == StrokeKind.HATCHING and st.lock_direction is False for st in hatchings)
    # No tiny micro-chatter fragments below 2.0 mm
    assert all(st.points[-1].s_mm >= 2.0 for st in contours)
    assert all(st.points[-1].s_mm >= 2.0 for st in hatchings)


def test_portrait_pipeline_presets_and_canvas_bounds() -> None:
    img_bgr = cv2.imread(str(SAMPLE_PORTRAIT), cv2.IMREAD_COLOR)
    assert img_bgr is not None

    cfg_fast = load_portrait_config(PORTRAIT_YAML, preset="fast")
    cfg_bal = load_portrait_config(PORTRAIT_YAML, preset="balanced")
    cfg_det = load_portrait_config(PORTRAIT_YAML, preset="detailed")

    art_fast = build_portrait_artwork(img_bgr, (210.0, 297.0), cfg_fast)
    art_bal = build_portrait_artwork(img_bgr, (210.0, 297.0), cfg_bal)
    art_det = build_portrait_artwork(img_bgr, (210.0, 297.0), cfg_det)

    assert art_bal.mode == ArtMode.PORTRAIT
    assert art_bal.provenance == OrderProvenance.TSP_OPTIMIZED
    assert art_bal.lock_stroke_order is False

    assert len(art_fast.strokes) <= cfg_fast.max_strokes
    assert len(art_bal.strokes) <= cfg_bal.max_strokes
    assert len(art_det.strokes) <= cfg_det.max_strokes
    assert len(art_fast.strokes) < len(art_det.strokes)

    # Both contour and shading strokes are present inside A4 margins
    kinds = {st.kind for st in art_bal.strokes}
    assert StrokeKind.CONTOUR in kinds
    assert StrokeKind.HATCHING in kinds

    for st in art_bal.strokes:
        assert st.lock_direction is False
        for pt in st.points:
            assert cfg_bal.margin_mm - 1.0 <= pt.x_mm <= 210.0 - cfg_bal.margin_mm + 1.0
            assert cfg_bal.margin_mm - 1.0 <= pt.y_mm <= 297.0 - cfg_bal.margin_mm + 1.0
