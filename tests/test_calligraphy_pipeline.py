"""Unit tests for T03: Calligraphy extraction (SVG, Handwriting, TTF) & 4-phase brush physics."""

from __future__ import annotations

from pathlib import Path
import numpy as np
import pytest

from robo_artist.calligraphy import (
    build_calligraphy_stroke_plan,
    extract_from_curated_svg,
    extract_from_handwriting,
    extract_from_ttf_fallback,
    penetration_to_width_m,
    width_to_penetration_m,
)
from robo_artist.config_loader import load_brush_and_pen_config
from robo_artist.contracts import OrderProvenance

REPO_ROOT = Path(__file__).resolve().parents[1]
SVG_DIR = REPO_ROOT / "assets" / "calligraphy_svg"
TTF_PATH = REPO_ROOT / "assets" / "fonts" / "robo_calligraphy_fallback.ttf"
BRUSH_YAML = REPO_ROOT / "configs" / "brush_and_pen.yaml"


def test_curated_svg_crossing_and_diacritic_stroke_order_t_and_d() -> None:
    """DoD-3 mandatory audit on 't' (crossing strokes) and 'đ' (Vietnamese crossbar)."""
    art_t = extract_from_curated_svg("t", SVG_DIR, (210.0, 297.0))
    assert art_t.provenance == OrderProvenance.CURATED_SVG
    assert art_t.lock_stroke_order is True
    assert len(art_t.strokes) == 2
    assert all(st.lock_direction is True for st in art_t.strokes)

    # Stroke 0 of 't': vertical stem written TOP-to-BOTTOM (start y_mm > end y_mm in Paper +Y)
    s0 = art_t.strokes[0].points
    assert s0[0].y_mm > s0[-1].y_mm + 50.0
    # Stroke 1 of 't': horizontal crossbar written LEFT-to-RIGHT (start x_mm < end x_mm)
    s1 = art_t.strokes[1].points
    assert s1[0].x_mm + 40.0 < s1[-1].x_mm

    art_d = extract_from_curated_svg("đ", SVG_DIR, (210.0, 297.0))
    assert art_d.provenance == OrderProvenance.CURATED_SVG
    assert len(art_d.strokes) == 3
    # Stroke 0 = bowl, Stroke 1 = tall stem (top-to-bottom), Stroke 2 = upper crossbar (left-to-right)
    d_bowl, d_stem, d_bar = art_d.strokes
    assert d_stem.points[0].y_mm > d_bowl.points[0].y_mm
    assert d_stem.points[0].y_mm > d_stem.points[-1].y_mm + 60.0
    assert d_bar.points[0].x_mm < d_bar.points[-1].x_mm
    assert d_bar.points[0].y_mm > d_bowl.points[0].y_mm

    # Multi-character Vietnamese calligraphy word "Tâm"
    art_tam = extract_from_curated_svg("Tâm", SVG_DIR, (210.0, 297.0))
    assert len(art_tam.strokes) == 2 + 4 + 3


def test_live_handwriting_preserves_exact_order_and_endpoints() -> None:
    st1 = np.array([[40.0, 220.0, 0.0, 0.2], [40.0, 120.0, 0.4, 0.9], [52.0, 115.0, 0.6, 0.1]])
    st2 = np.array([[25.0, 185.0, 0.8, 0.3], [65.0, 188.0, 1.1, 0.7]])

    art = extract_from_handwriting([st1, st2], (210.0, 297.0))
    assert art.provenance == OrderProvenance.LIVE_HANDWRITING
    assert art.lock_stroke_order is True
    assert len(art.strokes) == 2

    p0_start, p0_end = art.strokes[0].points[0], art.strokes[0].points[-1]
    assert (p0_start.x_mm, p0_start.y_mm) == pytest.approx((40.0, 220.0))
    assert (p0_end.x_mm, p0_end.y_mm) == pytest.approx((52.0, 115.0))
    # Middle point had higher pressure (0.9) than start (0.2) and flick end (0.1)
    assert art.strokes[0].points[1].width_mm > p0_start.width_mm
    assert art.strokes[0].points[1].width_mm > p0_end.width_mm


def test_ttf_fallback_estimates_shape_and_marks_provenance() -> None:
    art = extract_from_ttf_fallback("tx", TTF_PATH, (210.0, 297.0))
    assert art.provenance == OrderProvenance.ESTIMATED_TTF
    assert art.lock_stroke_order is True
    assert art.metadata.get("stroke_order_estimated") is True
    assert len(art.strokes) >= 3
    for st in art.strokes:
        assert st.lock_direction is True
        for pt in st.points:
            assert 0.0 <= pt.x_mm <= 210.0
            assert 0.0 <= pt.y_mm <= 297.0
            assert 0.8 <= pt.width_mm <= 6.5


def test_brush_physics_roundtrip_and_4phase_stroke_plan() -> None:
    brush_cfg, _ = load_brush_and_pen_config(BRUSH_YAML)
    test_widths = np.linspace(brush_cfg.min_width_m, brush_cfg.max_width_m, 25)
    dz = width_to_penetration_m(test_widths, brush_cfg)
    assert np.all(dz >= 0.0) and np.all(dz <= brush_cfg.max_penetration_m + 1e-12)
    recovered_w = penetration_to_width_m(dz, brush_cfg)
    assert np.allclose(recovered_w, test_widths, atol=1e-6)
    assert penetration_to_width_m(-0.005, brush_cfg) == 0.0

    art = extract_from_curated_svg("心", SVG_DIR, (210.0, 297.0))
    plan = build_calligraphy_stroke_plan(art, brush_cfg, plan_id="han_tam")
    assert plan.provenance == OrderProvenance.CURATED_SVG
    assert plan.canvas_size_m == pytest.approx((0.210, 0.297))
    assert len(plan.strokes) == 4

    for st in plan.strokes:
        wps = st.waypoints
        # Approach starts at +safe_z_m (non-contact) and retract ends at +safe_z_m (non-contact)
        assert wps[0].z_m == pytest.approx(brush_cfg.safe_z_m)
        assert wps[0].is_contact is False
        assert wps[-1].z_m == pytest.approx(brush_cfg.safe_z_m)
        assert wps[-1].is_contact is False

        contact_wps = [w for w in wps if w.is_contact]
        assert len(contact_wps) >= 8
        assert all(w.z_m <= 0.0 for w in contact_wps)
        # Dynamic stroke width variation (thanh - dam): max press deeper than min press
        z_vals = [w.z_m for w in contact_wps]
        assert min(z_vals) < -0.0012
        assert max(z_vals) == pytest.approx(0.0)
