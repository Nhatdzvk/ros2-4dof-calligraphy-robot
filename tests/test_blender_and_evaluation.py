"""Unit and integration tests for T06: Evaluation metrics, Report plots, Verified Bundles & Blender 5.3."""

from __future__ import annotations

from pathlib import Path
import numpy as np
import pytest

from robo_artist.blender_sim.rig_builder import load_robot_yaml_minimal
from robo_artist.bundle_io import load_trajectory_bundle, load_trajectory_bundle_arrays
from robo_artist.config_loader import (
    load_brush_and_pen_config,
    load_paper_workspace_spec,
    load_robot_config,
    load_yaml_dict,
)
from robo_artist.contracts import ArtMode, SimStepSample
from robo_artist.evaluation import (
    compute_execution_metrics,
    compute_stroke_iou,
    generate_all_report_figures,
    simulate_kinematic_execution,
)
from robo_artist.robotics.ik_solver import validate_canvas_feasibility
from robo_artist.robotics.transforms import calibrate_paper_frame

REPO_ROOT = Path(__file__).resolve().parents[1]


def test_minimal_yaml_loader_matches_pyyaml() -> None:
    yaml_path = REPO_ROOT / "configs" / "robot_4dof_dh.yaml"
    expected = load_yaml_dict(yaml_path)
    # Test pure-stdlib fallback parser directly by masking yaml import inside rig_builder helper
    import sys

    saved_yaml = sys.modules.get("yaml")
    sys.modules["yaml"] = None  # type: ignore[assignment]
    try:
        parsed = load_robot_yaml_minimal(yaml_path)
    finally:
        if saved_yaml is not None:
            sys.modules["yaml"] = saved_yaml
        else:
            sys.modules.pop("yaml", None)

    assert parsed["name"] == expected["name"]
    assert float(parsed["flange_to_tcp_x_m"]) == pytest.approx(float(expected["flange_to_tcp_x_m"]))
    assert len(parsed["links"]) == 4
    for i in range(4):
        assert parsed["links"][i]["joint_name"] == expected["links"][i]["joint_name"]
        assert parsed["links"][i]["mesh"]["sha256"] == expected["links"][i]["mesh"]["sha256"]


def test_verified_bundles_and_metrics_and_plots(tmp_path: Path) -> None:
    cal_npz = REPO_ROOT / "assets" / "bundles_verified" / "calligraphy_tam.npz"
    por_npz = REPO_ROOT / "assets" / "bundles_verified" / "portrait_demo.npz"
    assert cal_npz.is_file(), "Missing verified calligraphy bundle; run scripts/build_bundles_windows.py"
    assert por_npz.is_file(), "Missing verified portrait bundle; run scripts/build_bundles_windows.py"

    # Strict `allow_pickle=False` check
    cal_arrays = load_trajectory_bundle_arrays(cal_npz)
    assert cal_arrays["q_rad"].ndim == 2 and cal_arrays["q_rad"].shape[1] == 4
    plan, paper_cal, traj = load_trajectory_bundle(cal_npz)
    assert plan.mode == ArtMode.CALLIGRAPHY
    assert len(plan.strokes) == 9

    robot_cfg = load_robot_config(REPO_ROOT / "configs" / "robot_4dof_dh.yaml")
    brush_cfg, _ = load_brush_and_pen_config(REPO_ROOT / "configs" / "brush_and_pen.yaml")

    sim_log, canvas = simulate_kinematic_execution(
        traj, paper_cal, robot_cfg, brush_cfg, canvas_size_m=plan.canvas_size_m, pixels_per_m=4000
    )
    assert len(sim_log) == len(traj.t_s)
    assert np.count_nonzero(canvas.master == 0) > 500

    # Synthetic 0.2 mm X-offset in sim_log should yield ~0.200 mm RMSE
    perturbed_log = [
        SimStepSample(
            step_idx=s.step_idx,
            t_s=s.t_s,
            q_act_rad=s.q_act_rad,
            dq_act_radps=s.dq_act_radps,
            p_act_base_m=s.p_act_base_m + np.array([2e-4, 0.0, 0.0]),
            p_act_paper_m=s.p_act_paper_m,
            pitch_act_rad=s.pitch_act_rad,
            is_contact_act=s.is_contact_act,
            stroke_width_act_m=s.stroke_width_act_m,
        )
        for s in sim_log
    ]
    exec_rep = compute_execution_metrics(
        traj,
        perturbed_log,
        canvas.master,
        canvas.master.copy(),
        plan_id=plan.plan_id,
        mode=plan.mode,
    )
    assert exec_rep.tracking_rmse_mm == pytest.approx(0.2, abs=0.02)
    assert exec_rep.stroke_iou == pytest.approx(1.0)
    assert compute_stroke_iou(canvas.master, (canvas.master == 0).astype(np.uint8) * 255) == pytest.approx(1.0)

    p0, px, py, canvas_size_m, _ = load_paper_workspace_spec(REPO_ROOT / "configs" / "paper_workspace.yaml")
    feas = validate_canvas_feasibility(
        calibrate_paper_frame(p0, px, py),
        canvas_size_m,
        (-0.004, 0.0, 0.015),
        robot_cfg,
        grid_step_m=0.05,
    )
    figs = generate_all_report_figures(
        exec_rep,
        feas,
        tmp_path / "figs",
        traj=traj,
        robot_cfg=robot_cfg,
        master_ink_u8=canvas.master,
    )
    assert len(figs) >= 8
    assert any(p.suffix == ".pdf" and p.stat().st_size > 1000 for p in figs)
    assert any(p.suffix == ".png" and p.stat().st_size > 1000 for p in figs)


def test_blender_53_headless_external_cwd_gate(tmp_path: Path) -> None:
    import importlib.util

    spec = importlib.util.spec_from_file_location(
        "run_blender_sim", REPO_ROOT / "scripts" / "run_blender_sim.py"
    )
    assert spec is not None and spec.loader is not None
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)

    exe = mod.find_blender_executable()
    if exe is None:
        pytest.skip("Blender 5.3 executable not installed on this machine")

    try:
        report = mod.run_blender_audit_from_host(
            repo_root=REPO_ROOT,
            blender_bin=exe,
            json_out_path=tmp_path / "audit.json",
        )
    except PermissionError as exc:
        pytest.skip(f"Restricted sandbox blocked launching external Blender binary {exe}: {exc}")

    assert report["outside_repo_cwd"] is True
    assert report["leaked_external_modules"] == []
    assert report["fk_50pose_max_err_mm"] < 0.01
    assert report["calligraphy_progressive_curve"]["frame1_verts"] == 0
    assert report["calligraphy_progressive_curve"]["frameend_verts"] > 100
    assert report["portrait_progressive_texture"]["frame1_ink_px"] == 0
    assert report["portrait_progressive_texture"]["frameend_ink_px"] > 500
    assert report["benchmark_1200_strokes"]["microdot_and_non_bridging_passed"] is True
