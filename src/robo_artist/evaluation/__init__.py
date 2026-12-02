"""Quantitative trajectory evaluation metrics and publication-quality report plotters."""

from __future__ import annotations

from robo_artist.evaluation.metrics import (
    compute_execution_metrics,
    compute_stroke_iou,
    render_reference_artwork_mask,
    simulate_kinematic_execution,
)
from robo_artist.evaluation.report_plots import generate_all_report_figures

__all__ = [
    "compute_execution_metrics",
    "compute_stroke_iou",
    "generate_all_report_figures",
    "render_reference_artwork_mask",
    "simulate_kinematic_execution",
]
