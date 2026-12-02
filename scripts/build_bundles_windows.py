"""Build verified trajectory bundles (`assets/bundles_verified/`) and report figures on Windows.

Generates:
1. `assets/bundles_verified/calligraphy_tam.{npz,json}` (Curated SVG "Tâm", 250 Hz, clearance-audited)
2. `assets/bundles_verified/portrait_demo.{npz,json}` (`sample_portrait.png`, TSP+2-Opt, 250 Hz, clearance-audited)
3. `assets/bundles_verified/verification_summary.json` (Quantitative clearance, TSP, RMSE, IoU metrics)
4. `outputs/report_figures/*.{png,pdf}` (Academic figures for course report, gitignored)
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path
import sys
from typing import Any
import cv2
import numpy as np

REPO_ROOT = Path(__file__).resolve().parents[1]
if str(REPO_ROOT / "src") not in sys.path:
    sys.path.insert(0, str(REPO_ROOT / "src"))

from robo_artist.bundle_io import load_trajectory_bundle, save_trajectory_bundle
from robo_artist.calligraphy.brush_physics import build_calligraphy_stroke_plan
from robo_artist.calligraphy.glyph_extractor import extract_from_curated_svg
from robo_artist.config_loader import (
    load_brush_and_pen_config,
    load_paper_workspace_spec,
    load_portrait_config,
    load_robot_config,
)
from robo_artist.contracts import InterpolationMode, StrokePlan
from robo_artist.evaluation.metrics import (
    compute_execution_metrics,
    render_reference_artwork_mask,
    simulate_kinematic_execution,
)
from robo_artist.evaluation.report_plots import generate_all_report_figures
from robo_artist.planning.stroke_optimizer import (
    build_portrait_stroke_plan,
    optimize_stroke_order_tsp,
    simplify_stroke_rdp,
)
from robo_artist.planning.trajectory_gen import plan_joint_trajectory
from robo_artist.portrait.pipeline import build_portrait_artwork
from robo_artist.robotics.clearance import audit_trajectory_clearance
from robo_artist.robotics.ik_solver import validate_canvas_feasibility
from robo_artist.robotics.transforms import calibrate_paper_frame


def build_verified_bundles_and_plots(
    repo_root: Path = REPO_ROOT,
    portrait_preset: str = "fast",
    export_plots: bool = True,
) -> dict[str, Any]:
    robot_cfg = load_robot_config(repo_root / "configs" / "robot_4dof_dh.yaml")
    brush_cfg, pen_cfg = load_brush_and_pen_config(repo_root / "configs" / "brush_and_pen.yaml")
    portrait_cfg = load_portrait_config(repo_root / "configs" / "portrait_pipeline.yaml", preset=portrait_preset)

    p0_f, px_f, py_f, canvas_size_m, _ = load_paper_workspace_spec(
        repo_root / "configs" / "paper_workspace.yaml",
        preset="flat_0deg",
    )
    paper_flat = calibrate_paper_frame(p0_f, px_f, py_f)

    p0_t, px_t, py_t, _, _ = load_paper_workspace_spec(
        repo_root / "configs" / "paper_workspace.yaml",
        preset="tilted_20deg",
    )
    paper_tilted = calibrate_paper_frame(p0_t, px_t, py_t)

    canvas_mm = (canvas_size_m[0] * 1000.0, canvas_size_m[1] * 1000.0)
    bundles_dir = repo_root / "assets" / "bundles_verified"
    bundles_dir.mkdir(parents=True, exist_ok=True)
    mesh_dir = repo_root / "assets" / "meshes"

    # 1. Workspace feasibility on both 0-deg flat and 20-deg tilted A4 easels
    z_levels = (-brush_cfg.max_penetration_m, 0.0, brush_cfg.safe_z_m)
    feas_flat = validate_canvas_feasibility(paper_flat, canvas_size_m, z_levels, robot_cfg, grid_step_m=0.015)
    feas_tilted = validate_canvas_feasibility(paper_tilted, canvas_size_m, z_levels, robot_cfg, grid_step_m=0.015)
    if not (feas_flat.is_fully_reachable and feas_tilted.is_fully_reachable):
        raise RuntimeError("A4 canvas failed full reachability gate on 0-deg or 20-deg workspace")

    # 2. Calligraphy bundle: "Tâm" from curated stroke-ordered SVGs
    cal_raw = extract_from_curated_svg("Tâm", repo_root / "assets" / "calligraphy_svg", canvas_mm)
    cal_plan = build_calligraphy_stroke_plan(cal_raw, brush_cfg, plan_id="calligraphy_tam")
    cal_traj = plan_joint_trajectory(
        cal_plan,
        paper_flat,
        robot_cfg,
        dt_s=0.004,
        interp_mode=InterpolationMode.CARTESIAN,
        ik_method="analytical",
    )
    cal_clearance = audit_trajectory_clearance(
        cal_traj,
        robot_cfg,
        mesh_dir=mesh_dir,
        table_z_m=0.0,
        paper_cal=paper_flat,
    )
    if not cal_clearance.is_collision_free:
        raise RuntimeError(f"Calligraphy trajectory failed clearance audit: {cal_clearance}")

    cal_npz = save_trajectory_bundle(bundles_dir, "calligraphy_tam", cal_plan, paper_flat, cal_traj)
    # Verify roundtrip reload (`allow_pickle=False`)
    load_trajectory_bundle(cal_npz)

    cal_sim_log, cal_canvas = simulate_kinematic_execution(
        cal_traj, paper_flat, robot_cfg, brush_cfg, canvas_size_m=canvas_size_m
    )
    cal_target_mask = render_reference_artwork_mask(cal_raw, pixels_per_m=10000)
    cal_exec = compute_execution_metrics(
        cal_traj,
        cal_sim_log,
        cal_canvas.master,
        cal_target_mask,
        plan_id=cal_plan.plan_id,
        mode=cal_plan.mode,
        tsp_reduction_pct=0.0,
    )

    # 3. Portrait bundle: `sample_portrait.png` -> CLAHE + Canny + Cross-hatching + Bidirectional TSP/2-Opt
    sample_img = cv2.imread(str(repo_root / "assets" / "samples" / "sample_portrait.png"), cv2.IMREAD_COLOR)
    if sample_img is None:
        raise FileNotFoundError("Missing assets/samples/sample_portrait.png")

    por_raw_unordered = build_portrait_artwork(sample_img, canvas_mm, portrait_cfg)
    por_plan = build_portrait_stroke_plan(por_raw_unordered, pen_cfg, plan_id="portrait_demo")
    por_traj = plan_joint_trajectory(
        por_plan,
        paper_flat,
        robot_cfg,
        dt_s=0.004,
        interp_mode=InterpolationMode.CARTESIAN,
        ik_method="analytical",
    )
    por_clearance = audit_trajectory_clearance(
        por_traj,
        robot_cfg,
        mesh_dir=mesh_dir,
        table_z_m=0.0,
        paper_cal=paper_flat,
    )
    if not por_clearance.is_collision_free:
        raise RuntimeError(f"Portrait trajectory failed clearance audit: {por_clearance}")

    por_npz = save_trajectory_bundle(bundles_dir, "portrait_demo", por_plan, paper_flat, por_traj)
    load_trajectory_bundle(por_npz)

    por_sim_log, por_canvas = simulate_kinematic_execution(
        por_traj, paper_flat, robot_cfg, pen_cfg, canvas_size_m=canvas_size_m
    )
    tsp_pct = float(por_plan.metadata.get("tsp_reduction_pct", 0.0))
    por_exec = compute_execution_metrics(
        por_traj,
        por_sim_log,
        por_canvas.master,
        None,
        plan_id=por_plan.plan_id,
        mode=por_plan.mode,
        tsp_reduction_pct=tsp_pct,
    )

    figure_paths: list[str] = []
    if export_plots:
        # Build comparison trajectories on first stroke of "Tâm" for Joint vs Cartesian & Analytical vs DLS
        one_stroke_plan = StrokePlan(
            plan_id="calligraphy_tam_stroke0",
            mode=cal_plan.mode,
            provenance=cal_plan.provenance,
            canvas_size_m=cal_plan.canvas_size_m,
            safe_z_m=cal_plan.safe_z_m,
            strokes=cal_plan.strokes[:2],
            metadata=cal_plan.metadata,
        )
        joint_traj = plan_joint_trajectory(
            one_stroke_plan,
            paper_flat,
            robot_cfg,
            dt_s=0.004,
            interp_mode=InterpolationMode.JOINT,
            ik_method="analytical",
        )
        cart_sub_traj = plan_joint_trajectory(
            one_stroke_plan,
            paper_flat,
            robot_cfg,
            dt_s=0.004,
            interp_mode=InterpolationMode.CARTESIAN,
            ik_method="analytical",
        )
        dls_sub_traj = plan_joint_trajectory(
            one_stroke_plan,
            paper_flat,
            robot_cfg,
            dt_s=0.004,
            interp_mode=InterpolationMode.CARTESIAN,
            ik_method="dls",
        )

        simplified_strokes = tuple(
            simplify_stroke_rdp(s, pen_cfg.rdp_epsilon_mm)
            for s in por_raw_unordered.strokes
            if s.points and s.points[-1].s_mm - s.points[0].s_mm >= pen_cfg.min_stroke_length_mm
        )
        from dataclasses import replace

        raw_before = replace(por_raw_unordered, strokes=simplified_strokes)
        raw_after = optimize_stroke_order_tsp(raw_before)

        out_fig_dir = repo_root / "outputs" / "report_figures"
        figs_cal = generate_all_report_figures(
            cal_exec,
            feas_flat,
            out_fig_dir / "calligraphy",
            traj=cart_sub_traj,
            robot_cfg=robot_cfg,
            master_ink_u8=cal_canvas.master,
            tilted_feas_report=feas_tilted,
            raw_before_tsp=raw_before,
            raw_after_tsp=raw_after,
            joint_interp_traj=joint_traj,
            dls_ik_traj=dls_sub_traj,
        )
        figs_por = generate_all_report_figures(
            por_exec,
            feas_flat,
            out_fig_dir / "portrait",
            traj=por_traj,
            robot_cfg=robot_cfg,
            master_ink_u8=por_canvas.master,
            tilted_feas_report=feas_tilted,
            raw_before_tsp=raw_before,
            raw_after_tsp=raw_after,
        )
        figure_paths = [str(p.relative_to(repo_root)) for p in (figs_cal + figs_por)]

    summary: dict[str, Any] = {
        "workspace_a4": {
            "flat_0deg_reachable": feas_flat.is_fully_reachable,
            "flat_0deg_min_sigma": float(np.min(feas_flat.min_sigma_map)),
            "tilted_20deg_reachable": feas_tilted.is_fully_reachable,
            "tilted_20deg_min_sigma": float(np.min(feas_tilted.min_sigma_map)),
        },
        "calligraphy_tam": {
            "bundle_npz": "assets/bundles_verified/calligraphy_tam.npz",
            "bundle_json": "assets/bundles_verified/calligraphy_tam.json",
            "num_strokes": cal_exec.num_strokes,
            "duration_s": cal_exec.total_duration_s,
            "draw_distance_m": cal_exec.draw_distance_m,
            "air_travel_distance_m": cal_exec.air_travel_distance_m,
            "kinematic_rmse_mm": cal_exec.tracking_rmse_mm,
            "stroke_iou": cal_exec.stroke_iou,
            "is_collision_free": cal_clearance.is_collision_free,
            "min_clearance_mm": cal_clearance.min_clearance_mm,
            "worst_pair": list(cal_clearance.worst_pair),
            "worst_time_s": cal_clearance.worst_time_s,
        },
        "portrait_demo": {
            "bundle_npz": "assets/bundles_verified/portrait_demo.npz",
            "bundle_json": "assets/bundles_verified/portrait_demo.json",
            "detail_preset": portrait_preset,
            "num_strokes": por_exec.num_strokes,
            "duration_s": por_exec.total_duration_s,
            "draw_distance_m": por_exec.draw_distance_m,
            "air_travel_distance_m": por_exec.air_travel_distance_m,
            "tsp_reduction_pct": por_exec.tsp_reduction_pct,
            "kinematic_rmse_mm": por_exec.tracking_rmse_mm,
            "is_collision_free": por_clearance.is_collision_free,
            "min_clearance_mm": por_clearance.min_clearance_mm,
            "worst_pair": list(por_clearance.worst_pair),
            "worst_time_s": por_clearance.worst_time_s,
        },
        "report_figures_count": len(figure_paths),
    }
    summary_path = bundles_dir / "verification_summary.json"
    summary_path.write_text(json.dumps(summary, indent=2, ensure_ascii=False), encoding="utf-8")
    return summary


def main() -> None:
    parser = argparse.ArgumentParser(description="Build verified Windows demo bundles and report plots.")
    parser.add_argument("--portrait-preset", default="fast", choices=("fast", "balanced", "detailed"))
    parser.add_argument("--no-plots", action="store_true", help="Skip Matplotlib PDF/PNG generation")
    args = parser.parse_args()

    summary = build_verified_bundles_and_plots(
        repo_root=REPO_ROOT,
        portrait_preset=args.portrait_preset,
        export_plots=not args.no_plots,
    )
    print(json.dumps(summary, indent=2, ensure_ascii=False))


if __name__ == "__main__":
    main()
