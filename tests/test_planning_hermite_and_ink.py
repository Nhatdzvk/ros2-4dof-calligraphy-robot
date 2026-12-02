import csv
from dataclasses import replace
from pathlib import Path

import numpy as np
import pytest

from robo_artist.config_loader import load_robot_config, load_paper_workspace_spec
from robo_artist.contracts import (
    ArtMode,
    BrushConfig,
    IKPlanningError,
    InterpolationMode,
    JointTrajectory,
    OrderProvenance,
    PenConfig,
    RawArtwork2D,
    RawStroke2D,
    Stroke3D,
    StrokeKind,
    StrokePlan,
    StrokePoint2D,
    WaypointPaper3D,
)
from robo_artist.planning.profiles import sample_quintic_hermite
from robo_artist.planning.stroke_optimizer import (
    build_portrait_stroke_plan,
    optimize_stroke_order_tsp,
    rdp,
)
from robo_artist.planning.trajectory_gen import plan_joint_trajectory
from robo_artist.robotics.clearance import audit_trajectory_clearance
from robo_artist.robotics.dh_model import forward_kinematics
from robo_artist.robotics.transforms import calibrate_paper_frame
from robo_artist.simulation.hardware_export import export_csv, export_gcode
from robo_artist.simulation.virtual_canvas import VirtualInkCanvas

ROOT = Path(__file__).resolve().parents[1]
CFG = load_robot_config(ROOT / "configs/robot_4dof_dh.yaml")
CAL = calibrate_paper_frame(
    *load_paper_workspace_spec(ROOT / "configs/paper_workspace.yaml")[:3]
)


def sample_plan(mode=ArtMode.CALLIGRAPHY):
    kind = StrokeKind.HATCHING if mode == ArtMode.PORTRAIT else StrokeKind.CALLIGRAPHY

    def stroke(i, xy):
        return Stroke3D(
            i, kind, tuple(WaypointPaper3D(x, y, -0.001, v_cap_mps=0.5) for x, y in xy)
        )

    return StrokePlan(
        "test",
        mode,
        OrderProvenance.CURATED_SVG,
        (0.21, 0.297),
        0.015,
        (
            stroke(10, [(0.08, 0.14), (0.085, 0.149), (0.08, 0.15)]),
            stroke(20, [(0.09, 0.15)]),
        ),
    )


@pytest.mark.parametrize("method", ["analytical", "dls"])
@pytest.mark.parametrize("mode", list(InterpolationMode))
def test_planner_limits_and_lifts(mode, method):
    plan = sample_plan()
    cfg = replace(
        CFG,
        links=tuple(
            replace(link, dq_max_radps=0.65, ddq_max_radps2=2.0) for link in CFG.links
        ),
    )
    traj = plan_joint_trajectory(plan, CAL, cfg, interp_mode=mode, ik_method=method)
    assert np.allclose(np.diff(traj.t_s), 0.004)
    assert not traj.is_contact_ref[[0, -1]].any()
    transfer = next(s for s in traj.segments if s.stroke_id is None)
    assert not traj.is_contact_ref[transfer.start_idx : transfer.end_idx + 1].any()
    assert traj.is_contact_ref.any()
    assert max(s.time_stretch_factor for s in traj.segments) > 1.05
    qs, vs, acc = sample_quintic_hermite(traj, np.arange(0, traj.t_s[-1], 0.002))
    assert np.max(np.abs(vs)) <= 0.65001 and np.max(np.abs(acc)) <= 2.00001
    for q, p in zip(traj.q_rad[::30], traj.p_ref_base_m[::30]):
        assert np.linalg.norm(forward_kinematics(q, CFG)[1][:3, 3] - p) < 1e-7


@pytest.mark.parametrize("mode", list(ArtMode))
def test_representative_drawing_and_air_clearance(mode):
    traj = plan_joint_trajectory(sample_plan(mode), CAL, CFG)
    report = audit_trajectory_clearance(
        traj, CFG, ROOT / "assets/meshes", paper_cal=CAL
    )
    assert report.is_collision_free, report
    assert report.pair_min_clearances_mm and report.min_clearance_mm > 0


def test_unreachable_waypoint_identified():
    plan = sample_plan()
    bad = replace(plan.strokes[0], waypoints=(WaypointPaper3D(2.0, 0.0, 0.0),))
    with pytest.raises(IKPlanningError) as exc:
        plan_joint_trajectory(replace(plan, strokes=(bad,)), CAL, CFG)
    assert (exc.value.stroke_id, exc.value.waypoint_idx) == (10, 0)


def test_hermite_reproduces_known_polynomial_and_holds():
    t = np.array([0.0, 0.004, 0.008])

    def poly(t):
        u = np.asarray(t)[:, None] / 0.004
        scale = np.array([0.02, 0.04, 0.001, 0.015])
        return u**5 * scale, 5 * u**4 * scale / 0.004, 20 * u**3 * scale / 0.004**2

    traj = JointTrajectory(
        CFG.joint_names,
        0.004,
        t,
        *poly(t),
        np.zeros((3, 3)),
        np.zeros(3),
        np.zeros(3),
        np.zeros(3, bool),
    )
    query = [0.001, 0.002, 0.004, 0.006]
    for actual, expected in zip(sample_quintic_hermite(traj, query), poly(query)):
        assert np.allclose(actual, expected)
    for actual, expected in zip(
        sample_quintic_hermite(traj, 0.008), (traj.q_rad[-1], 0, 0)
    ):
        assert np.allclose(actual, expected)


def test_rdp_and_directional_open_tour():
    assert rdp([[0, 0], [0, 0], [1, 0.1], [2, 0]], 0.2).tolist() == [0, 3]
    assert rdp([[0, 0], [2, 0], [1, 0]], 0.1).tolist() == [0, 1, 2]

    def stroke(i, x0, x1, lock):
        points = (StrokePoint2D(0, x0, 0, 1), StrokePoint2D(abs(x0 - x1), x1, 0, 2))
        return RawStroke2D(i, StrokeKind.CONTOUR, points, lock)

    a = RawArtwork2D(
        ArtMode.PORTRAIT,
        210,
        297,
        (stroke(0, 100, 105, True), stroke(1, 8, 2, False), stroke(2, 90, 95, False)),
        OrderProvenance.ESTIMATED_TTF,
        False,
    )
    b = optimize_stroke_order_tsp(a)
    assert b.strokes[0].points[0].x_mm == 2
    assert b.strokes[0].points[0].s_mm == 0 and b.strokes[0].points[-1].s_mm == 6
    assert next(s for s in b.strokes if s.stroke_id == 0) == a.strokes[0]
    assert b.metadata["tsp_reduction_pct"] >= 45
    locked = replace(a, lock_stroke_order=True)
    assert optimize_stroke_order_tsp(locked) is locked
    pen = PenConfig()
    prepared = build_portrait_stroke_plan(a, pen)
    assert prepared.canvas_size_m == pytest.approx((0.210, 0.297))
    wp = prepared.strokes[0].waypoints[0]
    assert (wp.x_m, wp.z_m, wp.width_target_m) == pytest.approx(
        (0.002, -pen.contact_depth_m, pen.line_width_m)
    )


def test_ink_invariant_to_preview_and_pen_lifts():
    c1, c2 = VirtualInkCanvas(), VirtualInkCanvas()
    cfg = BrushConfig(stiffness_k=0.62)
    for i, point in enumerate(
        (
            (0.04, 0.12, -0.001),
            (0.045, 0.12, -0.003),
            (0.045, 0.12, 0.01),
            (0.10, 0.12, -0.001),
        )
    ):
        for canvas in (c1, c2):
            canvas.step_deposit(i, 0.002, point, cfg)
        c1.preview_rgb()
    assert np.array_equal(c1.master, c2.master)
    assert c1.master.shape == (2970, 2100)
    assert c2.preview_rgb().shape == (724, 512, 3)
    assert c1.master[1770, 450] == 0 and c1.master[1770, 700] == 255
    assert not c1.step_deposit(3, 0.002, (0.105, 0.12, -0.001), cfg)


def test_export_formats(tmp_path):
    traj = plan_joint_trajectory(sample_plan(), CAL, CFG)
    with export_csv(traj, tmp_path / "arm.csv").open() as f:
        rows = list(csv.DictReader(f))
    assert len(rows) == len(traj.t_s)
    assert float(rows[-1]["time_s"]) == traj.t_s[-1]
    code = export_gcode(traj, CAL, tmp_path / "draw.ngc").read_text()
    assert "G21 G90 G94" in code and "G0 X80.00000 Y140.00000" in code
    assert "Z-1.00000" in code and code.endswith("M2\n")
