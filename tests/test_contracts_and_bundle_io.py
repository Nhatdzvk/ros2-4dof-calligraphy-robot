"""Unit tests for T01: contracts, YAML config loaders, and pickle-free bundle IO."""

from __future__ import annotations

from pathlib import Path
import numpy as np
import pytest
import yaml

from robo_artist.bundle_io import (
    load_trajectory_bundle,
    load_trajectory_bundle_arrays,
    save_trajectory_bundle,
)
from robo_artist.config_loader import (
    load_brush_and_pen_config,
    load_paper_workspace_spec,
    load_portrait_config,
    load_robot_config,
)
from robo_artist.contracts import (
    JOINT_NAMES_4DOF,
    ArtMode,
    IKPlanningError,
    JointTrajectory,
    OrderProvenance,
    PaperFrameCalibration,
    Stroke3D,
    StrokeKind,
    StrokePlan,
    TrajectorySegmentMeta,
    WaypointPaper3D,
)


def _sample_robot_yaml_dict() -> dict:
    def mk_link(jname: str, d_m: float, a_m: float, alpha_deg: float, qmin: float, qmax: float, stl: str) -> dict:
        return {
            "joint_name": jname,
            "d_m": d_m,
            "theta_offset_deg": 0.0,
            "a_m": a_m,
            "alpha_deg": alpha_deg,
            "q_min_deg": qmin,
            "q_max_deg": qmax,
            "dq_max_radps": 2.5,
            "ddq_max_radps2": 8.0,
            "inertial": {
                "mass_kg": 1.2,
                "com_xyz_m": [0.5 * a_m, 0.0, 0.0],
                "ixx_iyy_izz_ixy_ixz_iyz": [0.002, 0.008, 0.008, 0.0, 0.0, 0.0],
            },
            "mesh": {
                "rel_path": f"assets/meshes/{stl}",
                "scale_xyz": [0.001, 0.001, 0.001],
                "sha256": "deadbeef",
                "bbox_min_mm": [-30.0, -30.0, -30.0],
                "bbox_max_mm": [250.0, 80.0, 30.0],
            },
        }

    return {
        "name": "cobot_4dof_ur5_style",
        "flange_to_tcp_x_m": 0.055,
        "q_home_deg": [0.0, 45.0, -90.0, -45.0],
        "base_mesh": {"rel_path": "assets/meshes/base_link.stl"},
        "base_inertial": {
            "mass_kg": 2.5,
            "com_xyz_m": [0.0, 0.0, 0.035],
            "ixx": 0.005,
            "iyy": 0.005,
            "izz": 0.007,
        },
        "links": [
            mk_link("joint_1", 0.120, 0.000, 90.0, -165.0, 165.0, "link1_shoulder.stl"),
            mk_link("joint_2", 0.000, 0.250, 0.0, -15.0, 135.0, "link2_upper_arm.stl"),
            mk_link("joint_3", 0.000, 0.220, 0.0, -155.0, -10.0, "link3_forearm.stl"),
            mk_link("joint_4", 0.000, 0.055, 0.0, -120.0, 120.0, "link4_wrist_brush.stl"),
        ],
    }


def test_robot_config_anti_double_count_and_yaml_loader(tmp_path: Path) -> None:
    yaml_path = tmp_path / "robot_4dof_dh.yaml"
    yaml_path.write_text(yaml.safe_dump(_sample_robot_yaml_dict()), encoding="utf-8")

    cfg = load_robot_config(yaml_path)
    assert cfg.dof == 4
    assert cfg.joint_names == JOINT_NAMES_4DOF
    assert cfg.links[3].a_m == pytest.approx(0.055)
    assert cfg.flange_to_tcp_x_m == pytest.approx(0.055)
    assert cfg.wrist_to_tcp_total_m == pytest.approx(0.110)
    assert np.allclose(cfg.q_home_rad, np.deg2rad([0.0, 45.0, -90.0, -45.0]))


def test_workspace_brush_and_portrait_loaders(tmp_path: Path) -> None:
    ws_path = tmp_path / "paper_workspace.yaml"
    ws_path.write_text(
        yaml.safe_dump(
            {
                "canvas_size_m": [0.210, 0.297],
                "safe_z_m": 0.015,
                "presets": {
                    "flat_0deg": {
                        "p0_base_m": [0.175, -0.1485, 0.0],
                        "px_base_m": [0.385, -0.1485, 0.0],
                        "py_base_m": [0.175, 0.1485, 0.0],
                    }
                },
            }
        ),
        encoding="utf-8",
    )
    p0, px, py, csize, safe_z = load_paper_workspace_spec(ws_path, preset="flat_0deg")
    assert csize == pytest.approx((0.210, 0.297))
    assert safe_z == pytest.approx(0.015)
    assert np.allclose(px - p0, [0.210, 0.0, 0.0])
    assert np.allclose(py - p0, [0.0, 0.297, 0.0])

    bp_path = tmp_path / "brush_and_pen.yaml"
    bp_path.write_text(
        yaml.safe_dump({"brush": {"min_width_m": 0.001}, "pen": {"rdp_epsilon_mm": 0.25}}),
        encoding="utf-8",
    )
    brush_cfg, pen_cfg = load_brush_and_pen_config(bp_path)
    assert brush_cfg.min_width_m == pytest.approx(0.001)
    assert pen_cfg.rdp_epsilon_mm == pytest.approx(0.25)

    pt_path = tmp_path / "portrait_pipeline.yaml"
    pt_path.write_text(
        yaml.safe_dump(
            {
                "defaults": {"max_strokes": 500},
                "presets": {"fast": {"detail_preset": "fast", "max_strokes": 220}},
            }
        ),
        encoding="utf-8",
    )
    pt_cfg = load_portrait_config(pt_path, preset="fast")
    assert pt_cfg.detail_preset == "fast"
    assert pt_cfg.max_strokes == 220


def test_bundle_roundtrip_and_pickle_free_enforcement(tmp_path: Path) -> None:
    plan = StrokePlan(
        plan_id="demo_tam",
        mode=ArtMode.CALLIGRAPHY,
        provenance=OrderProvenance.CURATED_SVG,
        canvas_size_m=(0.210, 0.297),
        safe_z_m=0.015,
        strokes=(
            Stroke3D(
                stroke_id=0,
                kind=StrokeKind.CALLIGRAPHY,
                waypoints=(
                    WaypointPaper3D(0.05, 0.10, 0.015, 0.0, 0.0008, 0.10, False),
                    WaypointPaper3D(0.05, 0.10, -0.002, 0.0, 0.0035, 0.04, True),
                    WaypointPaper3D(0.12, 0.10, -0.001, 0.0, 0.0020, 0.04, True),
                ),
            ),
        ),
        metadata={"character": "Tâm"},
    )
    T_paper = np.eye(4, dtype=np.float64)
    T_paper[:3, 3] = [0.175, -0.1485, 0.0]
    paper_cal = PaperFrameCalibration(
        p0_base_m=np.array([0.175, -0.1485, 0.0]),
        px_base_m=np.array([0.385, -0.1485, 0.0]),
        py_base_m=np.array([0.175, 0.1485, 0.0]),
        T_base_paper=T_paper,
    )

    k = 10
    t_s = np.arange(k, dtype=np.float64) * 0.004
    q_rad = np.tile(np.array([0.0, 0.8, -1.8, -0.57]), (k, 1))
    dq_radps = np.zeros((k, 4), dtype=np.float64)
    ddq_radps2 = np.zeros((k, 4), dtype=np.float64)
    p_ref = np.tile(np.array([0.28, 0.0, 0.0]), (k, 1))
    pitch_ref = np.full(k, -0.5 * np.pi, dtype=np.float64)
    width_ref = np.full(k, 0.0025, dtype=np.float64)
    contact_ref = np.array([False, False] + [True] * 7 + [False])

    traj = JointTrajectory(
        joint_names=JOINT_NAMES_4DOF,
        dt_s=0.004,
        t_s=t_s,
        q_rad=q_rad,
        dq_radps=dq_radps,
        ddq_radps2=ddq_radps2,
        p_ref_base_m=p_ref,
        pitch_ref_rad=pitch_ref,
        width_ref_m=width_ref,
        is_contact_ref=contact_ref,
        segments=(TrajectorySegmentMeta(stroke_id=0, is_air_travel=False, start_idx=2, end_idx=8),),
    )

    npz_path = save_trajectory_bundle(tmp_path, "bundle_tam", plan, paper_cal, traj)
    assert npz_path.exists()
    assert npz_path.with_suffix(".json").exists()

    # Verify pickle-free loading (Blender 5.3 contract)
    arrays = load_trajectory_bundle_arrays(npz_path)
    assert arrays["q_rad"].shape == (k, 4)
    assert arrays["is_contact_ref"].dtype == np.bool_

    # Verify object-array rejection under allow_pickle=False
    bad_npz = tmp_path / "bad_object.npz"
    np.savez(bad_npz, bad=np.array([{"x": 1}], dtype=object))
    with pytest.raises(ValueError, match="Object arrays cannot be loaded"):
        load_trajectory_bundle_arrays(bad_npz)

    plan2, cal2, traj2 = load_trajectory_bundle(npz_path)
    assert plan2.plan_id == "demo_tam"
    assert plan2.provenance == OrderProvenance.CURATED_SVG
    assert np.allclose(cal2.T_base_paper, T_paper)
    assert np.allclose(traj2.q_rad, q_rad)
    assert traj2.segments[0].stroke_id == 0


def test_trajectory_monotonicity_and_ik_error_validation() -> None:
    with pytest.raises(ValueError, match="strictly increasing"):
        JointTrajectory(
            joint_names=JOINT_NAMES_4DOF,
            dt_s=0.004,
            t_s=np.array([0.0, 0.004, 0.004]),
            q_rad=np.zeros((3, 4)),
            dq_radps=np.zeros((3, 4)),
            ddq_radps2=np.zeros((3, 4)),
            p_ref_base_m=np.zeros((3, 3)),
            pitch_ref_rad=np.zeros(3),
            width_ref_m=np.zeros(3),
            is_contact_ref=np.zeros(3, dtype=bool),
        )

    err = IKPlanningError(
        stroke_id=3,
        waypoint_idx=12,
        target_xyz_phi=np.array([0.65, 0.0, 0.0, -1.57]),
        pos_err_m=0.18,
        pitch_err_rad=0.0,
        reason="out_of_reach",
    )
    assert err.stroke_id == 3
    assert err.waypoint_idx == 12
    assert "out_of_reach" in str(err)
