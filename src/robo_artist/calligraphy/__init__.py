"""Calligraphy extraction and 3D conical brush physics pipeline."""

from __future__ import annotations

from robo_artist.calligraphy.brush_physics import (
    build_calligraphy_stroke_plan,
    penetration_to_width_m,
    width_to_penetration_m,
)
from robo_artist.calligraphy.glyph_extractor import (
    extract_from_curated_svg,
    extract_from_handwriting,
    extract_from_ttf_fallback,
)

__all__ = [
    "build_calligraphy_stroke_plan",
    "extract_from_curated_svg",
    "extract_from_handwriting",
    "extract_from_ttf_fallback",
    "penetration_to_width_m",
    "width_to_penetration_m",
]
