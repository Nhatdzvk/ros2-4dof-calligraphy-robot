"""Portrait preprocessing, contour tracing, and multi-layer cross-hatching pipeline."""

from __future__ import annotations

from robo_artist.portrait.edge_contour import extract_contour_strokes
from robo_artist.portrait.hatching import extract_hatching_strokes
from robo_artist.portrait.pipeline import build_portrait_artwork
from robo_artist.portrait.preprocess import preprocess_portrait

__all__ = [
    "build_portrait_artwork",
    "extract_contour_strokes",
    "extract_hatching_strokes",
    "preprocess_portrait",
]
