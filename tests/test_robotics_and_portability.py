from dataclasses import replace
from pathlib import Path
from xml.etree import ElementTree as ET

import numpy as np
import pytest

from robo_artist.config_loader import load_paper_workspace_spec, load_robot_config
from robo_artist.contracts import JointTrajectory
from robo_artist.portability import (
    generate_urdf_and_mjcf,
    read_stl_triangles,
    validate_repo_portability,
)
from robo_artist.robotics.clearance import audit_trajectory_clearance
from robo_artist.robotics.dh_model import forward_kinematics, mesh_frames
from robo_artist.robotics.ik_solver import (
    solve_ik_analytical_4r,
    solve_ik_dls_4r,
    validate_canvas_feasibility,
)
from robo_artist.robotics.jacobian import task4d_jacobian
from robo_artist.robotics.transforms import calibrate_paper_frame

ROOT = Path(__file__).resolve().parents[1]
CFG = load_robot_config(ROOT / "configs/robot_4dof_dh.yaml")
URDF = ROOT / "assets/urdf/arm_4dof_calligraphy.urdf"
MJCF = ROOT / "assets/mjcf/arm_4dof_calligraphy.xml"


def task(q):
    _, tip, phi, _ = forward_kinematics(q, CFG)
    return np.r_[tip[:3, 3], phi]


@pytest.mark.parametrize("preset", ["flat_0deg", "tilted_20deg"])
def test_complete_a4(preset):
    p0, px, py, size, safe = load_paper_workspace_spec(
        ROOT / "configs/paper_workspace.yaml", preset
    )
    cal = calibrate_paper_frame(p0, px, py)
    report = validate_canvas_feasibility(cal, size, [-0.004, 0, safe], CFG)
    assert report.is_fully_reachable, report.failed_points_reason
    assert report.min_sigma_map.min() > 0
    assert np.allclose(report.grid_uv_m[-1, -1], size)
    assert not validate_canvas_feasibility(
        cal, (1.0, 0.3), [0], CFG, 0.1
    ).is_fully_reachable
    with pytest.raises(ValueError):
        calibrate_paper_frame(p0, px, px)


def test_mesh_tip_axes_jacobian_and_ik():
    verts = (
        read_stl_triangles(ROOT / CFG.links[-1].mesh.rel_path).reshape(-1, 3) * 0.001
    )
    # The STL ends in a 0.4 mm radius disk. Each rim vertex is off-axis.
    face = np.unique(verts[verts[:, 0] == verts[:, 0].max()], axis=0)
    pt = face.mean(axis=0)
    rng = np.random.default_rng(12)
    for q in rng.uniform([-0.7, 0.4, -2.2, -1.1], [0.7, 1.2, -1.1, -0.2], size=(40, 4)):
        flange, tcp, phi, frames = forward_kinematics(q, CFG)
        mesh = mesh_frames(q, CFG)[-1]
        assert np.linalg.norm((mesh @ np.r_[pt, 1]) - tcp[:, 3]) < 1e-5
        assert np.allclose(flange[:3, 3] + 0.055 * tcp[:3, 0], tcp[:3, 3])
        eps = 1e-6 * np.eye(4)
        numeric = np.column_stack([(task(q + e) - task(q - e)) / 2e-6 for e in eps])
        assert np.allclose(task4d_jacobian(q, CFG), numeric, atol=1e-8)
        assert any(
            np.allclose(q, s) for s in solve_ik_analytical_4r(tcp[:3, 3], phi, CFG)
        )
        result, ok, pos, pitch = solve_ik_dls_4r(tcp[:3, 3], phi, q + 0.08, CFG)
        assert ok and pos <= CFG.pos_tol_m and pitch <= CFG.pitch_tol_rad
    assert not solve_ik_analytical_4r([2, 0, 0], 0, CFG)
    assert not solve_ik_dls_4r([2, 0, 0], 0, q, CFG, max_iter=3)[1]


def test_model_generation_and_independent_urdf_chain(tmp_path):
    p0, px, py, *_ = load_paper_workspace_spec(ROOT / "configs/paper_workspace.yaml")
    paths = (tmp_path / "robot.urdf", tmp_path / "robot.xml")
    generate_urdf_and_mjcf(CFG, calibrate_paper_frame(p0, px, py), *paths)
    for generated, tracked in zip(paths, (URDF, MJCF)):
        assert ET.tostring(ET.parse(generated).getroot()) == ET.tostring(
            ET.parse(tracked).getroot()
        )
    assert validate_repo_portability(ROOT, CFG, URDF, MJCF) == []
    bad = replace(
        CFG, base_mesh=replace(CFG.base_mesh, rel_path=CFG.base_mesh.rel_path.upper())
    )
    assert validate_repo_portability(ROOT, bad, URDF, MJCF)
    corrupted = replace(
        CFG,
        base_mesh=replace(CFG.base_mesh, sha256="0" * 64, bbox_max_mm=(1.0, 2.0, 3.0)),
    )
    messages = validate_repo_portability(ROOT, corrupted, URDF, MJCF)
    assert any("SHA-256" in msg for msg in messages)
    assert any("Bounding box" in msg for msg in messages)
    xml = ET.parse(MJCF)
    for link in ET.parse(URDF).findall("link[inertial]"):
        ur = link.find("inertial")
        mj = xml.find(f".//body[@name='{link.get('name')}']/inertial")
        assert float(mj.get("mass")) == float(ur.find("mass").get("value"))
        assert np.allclose(
            np.fromstring(mj.get("pos"), sep=" "),
            np.fromstring(ur.find("origin").get("xyz"), sep=" "),
        )
        inertia = ur.find("inertia")
        tensor = [
            float(inertia.get(k)) for k in ("ixx", "iyy", "izz", "ixy", "ixz", "iyz")
        ]
        assert np.allclose(np.fromstring(mj.get("fullinertia"), sep=" "), tensor)
    q = np.array([0.4, 1.1, -1.4, -0.8])
    frame = np.eye(4)
    for i, j in enumerate(ET.parse(URDF).getroot().findall("joint")):
        transform = np.eye(4)
        transform[:3, 3] = np.fromstring(j.find("origin").get("xyz"), sep=" ")
        if i < 4:
            axis = np.fromstring(j.find("axis").get("xyz"), sep=" ")
            x, y, z = axis
            skew = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
            transform[:3, :3] = (
                np.eye(3) + np.sin(q[i]) * skew + (1 - np.cos(q[i])) * skew @ skew
            )
        frame = frame @ transform
    tcp = forward_kinematics(q, CFG)[1]
    assert np.allclose(frame[:3, [0, 3]], tcp[:3, [0, 3]])


def test_clearance_checks_intermediate_motion_and_housing():
    q = np.tile(CFG.q_home_rad, (2, 1))
    zero = np.zeros_like(q)
    traj = JointTrajectory(
        CFG.joint_names,
        1.0,
        np.array([0.0, 1.0]),
        q,
        zero,
        zero,
        np.zeros((2, 3)),
        np.zeros(2),
        np.zeros(2),
        np.zeros(2, bool),
    )
    meshes = ROOT / "assets/meshes"
    report = audit_trajectory_clearance(traj, CFG, meshes)
    assert report.is_collision_free and report.min_clearance_mm > 0
    assert not audit_trajectory_clearance(
        traj, CFG, meshes, table_z_m=0.25
    ).is_collision_free
    # Both endpoints are safe; opposite endpoint velocities dip the arm in between.
    vel = zero.copy()
    vel[:, 1] = [-2.0, 2.0]
    dipped = audit_trajectory_clearance(replace(traj, dq_radps=vel), CFG, meshes)
    assert not dipped.is_collision_free
