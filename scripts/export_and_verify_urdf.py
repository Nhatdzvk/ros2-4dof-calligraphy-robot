#!/usr/bin/env python3
"""Export and verify 4-DOF URDF from AutoCAD 2D / Fusion 360 3D STL meshes & D-H spec.

Stage 1 pipeline:
  AutoCAD 2D (.dxf) + Fusion 360 3D (.f3d / .step)
    -> 5 proximal-frame .STL meshes (`assets/meshes/*.stl`) + `configs/robot_4dof_dh.yaml`
    -> `assets/urdf/arm_4dof_calligraphy.urdf` (for ROS 2 `robot_state_publisher` & `RViz2`).
"""

from __future__ import annotations

import argparse
import hashlib
import json
import math
from pathlib import Path
import struct
from xml.etree import ElementTree as ET

import numpy as np
import yaml

REPO_ROOT = Path(__file__).resolve().parents[1]

LINK_MATERIALS: dict[str, tuple[str, str]] = {
    "base_link": ("mat_base_slate", "0.18 0.20 0.23 1.0"),
    "link1_shoulder": ("mat_shoulder_blue", "0.20 0.52 0.78 1.0"),
    "link2_upper_arm": ("mat_upper_silver", "0.78 0.80 0.84 1.0"),
    "link3_forearm": ("mat_forearm_silver", "0.74 0.77 0.81 1.0"),
    "link4_wrist_brush": ("mat_wrist_walnut", "0.22 0.17 0.14 1.0"),
}


def read_stl_triangles(path: Path) -> np.ndarray:
    """Read binary STL triangles (`(N, 3, 3)` in CAD millimeters)."""
    data = Path(path).read_bytes()
    if len(data) < 84:
        raise ValueError(f"Invalid binary STL (too short): {path}")
    count = struct.unpack_from("<I", data, 80)[0]
    if count == 0 or len(data) != 84 + 50 * count:
        raise ValueError(f"Invalid triangle count in binary STL: {path}")
    record = np.dtype(
        [("normal", "<f4", 3), ("vertices", "<f4", (3, 3)), ("attribute", "<u2")]
    )
    points = np.frombuffer(data, dtype=record, offset=84)["vertices"].astype(np.float64)
    if not np.isfinite(points).all():
        raise ValueError(f"Non-finite vertex coordinates in STL: {path}")
    return points


def _fmt_numbers(values) -> str:
    return " ".join(format(float(v), ".14g") for v in values)


def _angle_rad(mapping: dict, rad_key: str, deg_key: str, default: float = 0.0) -> float:
    if rad_key in mapping:
        return float(mapping[rad_key])
    if deg_key in mapping:
        return math.radians(float(mapping[deg_key]))
    return default


def verify_stl_meshes(repo_root: Path, cfg: dict) -> dict[str, dict]:
    """Verify SHA-256 and bounding boxes of all 5 Fusion 360 `.STL` meshes."""
    specs = [("base_link", cfg["base_mesh"])] + [
        (Path(lk["mesh"]["rel_path"]).stem, lk["mesh"]) for lk in cfg["links"]
    ]
    summary: dict[str, dict] = {}
    for link_name, mesh_spec in specs:
        rel_path = mesh_spec["rel_path"]
        stl_path = repo_root / rel_path
        if not stl_path.is_file():
            raise FileNotFoundError(f"Missing STL mesh: {stl_path}")
        digest = hashlib.sha256(stl_path.read_bytes()).hexdigest()
        if mesh_spec.get("sha256") and digest != mesh_spec["sha256"]:
            raise ValueError(
                f"SHA-256 mismatch on {rel_path}: expected {mesh_spec['sha256']}, got {digest}"
            )
        tris = read_stl_triangles(stl_path)
        verts = tris.reshape(-1, 3)
        vmin, vmax = verts.min(axis=0), verts.max(axis=0)
        if "bbox_min_mm" in mesh_spec and "bbox_max_mm" in mesh_spec:
            if not (
                np.allclose(vmin, mesh_spec["bbox_min_mm"], atol=1e-4, rtol=0.0)
                and np.allclose(vmax, mesh_spec["bbox_max_mm"], atol=1e-4, rtol=0.0)
            ):
                raise ValueError(
                    f"Bounding box mismatch on {rel_path}: got [{vmin.tolist()}, {vmax.tolist()}]"
                )
        summary[link_name] = {
            "triangles": int(len(tris)),
            "bbox_min_mm": [round(float(x), 4) for x in vmin],
            "bbox_max_mm": [round(float(x), 4) for x in vmax],
        }
    return summary


def build_urdf_element(cfg: dict, package_name: str = "robo_artist_ros2") -> ET.Element:
    """Build `<robot>` URDF XML tree from `configs/robot_4dof_dh.yaml`."""
    robot = ET.Element("robot", name=str(cfg["name"]))
    for mat_name, rgba in LINK_MATERIALS.values():
        mat_el = ET.SubElement(robot, "material", name=mat_name)
        ET.SubElement(mat_el, "color", rgba=rgba)

    links_cfg = cfg["links"]
    specs = [(cfg["base_mesh"], cfg["base_inertial"])] + [
        (lk["mesh"], lk["inertial"]) for lk in links_cfg
    ]

    parent_name: str | None = None
    for idx, (mesh_spec, inertial_spec) in enumerate(specs):
        mesh_file = Path(mesh_spec["rel_path"]).name
        link_name = Path(mesh_file).stem
        scale_str = _fmt_numbers(mesh_spec.get("scale_xyz", [0.001, 0.001, 0.001]))
        uri = f"package://{package_name}/meshes/{mesh_file}"

        link_el = ET.SubElement(robot, "link", name=link_name)
        inertial_el = ET.SubElement(link_el, "inertial")
        ET.SubElement(inertial_el, "origin", xyz=_fmt_numbers(inertial_spec["com_xyz_m"]))
        ET.SubElement(inertial_el, "mass", value=str(float(inertial_spec["mass_kg"])))
        t6 = inertial_spec["ixx_iyy_izz_ixy_ixz_iyz"]
        ET.SubElement(
            inertial_el,
            "inertia",
            **dict(zip(("ixx", "iyy", "izz", "ixy", "ixz", "iyz"), (str(float(v)) for v in t6))),
        )

        visual_el = ET.SubElement(link_el, "visual")
        v_geo = ET.SubElement(visual_el, "geometry")
        ET.SubElement(v_geo, "mesh", filename=uri, scale=scale_str)
        if link_name in LINK_MATERIALS:
            ET.SubElement(visual_el, "material", name=LINK_MATERIALS[link_name][0])

        collision_el = ET.SubElement(link_el, "collision")
        c_geo = ET.SubElement(collision_el, "geometry")
        ET.SubElement(c_geo, "mesh", filename=uri, scale=scale_str)

        if idx > 0:
            lk = links_cfg[idx - 1]
            theta_off = _angle_rad(lk, "theta_offset_rad", "theta_offset_deg", 0.0)
            q_min = _angle_rad(lk, "q_min_rad", "q_min_deg")
            q_max = _angle_rad(lk, "q_max_rad", "q_max_deg")
            axis = "0 0 1" if idx == 1 else "0 -1 0"
            origin_xyz = [0.0, 0.0, float(lk["d_m"])] if idx == 1 else [float(links_cfg[idx - 2]["a_m"]), 0.0, 0.0]
            origin_rpy = [0.0, 0.0, theta_off] if idx == 1 else [0.0, -theta_off, 0.0]

            joint_el = ET.SubElement(robot, "joint", name=str(lk["joint_name"]), type="revolute")
            ET.SubElement(joint_el, "parent", link=str(parent_name))
            ET.SubElement(joint_el, "child", link=link_name)
            ET.SubElement(joint_el, "origin", xyz=_fmt_numbers(origin_xyz), rpy=_fmt_numbers(origin_rpy))
            ET.SubElement(joint_el, "axis", xyz=axis)
            ET.SubElement(
                joint_el,
                "limit",
                lower=str(q_min),
                upper=str(q_max),
                velocity=str(float(lk["dq_max_radps"])),
                effort="100",
            )
        parent_name = link_name

    # Fixed TCP frame at brush tip (`a4_m + flange_to_tcp_x_m = 0.055 + 0.055 = 0.110 m`)
    tcp_x_m = float(links_cfg[-1]["a_m"]) + float(cfg["flange_to_tcp_x_m"])
    ET.SubElement(robot, "link", name="brush_tip")
    tcp_joint = ET.SubElement(robot, "joint", name="fixed_tcp", type="fixed")
    ET.SubElement(tcp_joint, "parent", link=str(parent_name))
    ET.SubElement(tcp_joint, "child", link="brush_tip")
    ET.SubElement(tcp_joint, "origin", xyz=_fmt_numbers([tcp_x_m, 0.0, 0.0]))
    return robot


def dh_forward_kinematics_tcp(q_rad: np.ndarray, cfg: dict) -> np.ndarray:
    """Standard D-H forward kinematics `T_base_tcp` (4x4) for independent verification."""
    T = np.eye(4, dtype=np.float64)
    for angle, lk in zip(q_rad, cfg["links"]):
        th = float(angle) + _angle_rad(lk, "theta_offset_rad", "theta_offset_deg", 0.0)
        al = _angle_rad(lk, "alpha_rad", "alpha_deg", 0.0)
        a_m = float(lk["a_m"])
        d_m = float(lk["d_m"])
        c, s = math.cos(th), math.sin(th)
        ca, sa = math.cos(al), math.sin(al)
        T = T @ np.array(
            [
                [c, -s * ca, s * sa, a_m * c],
                [s, c * ca, -c * sa, a_m * s],
                [0.0, sa, ca, d_m],
                [0.0, 0.0, 0.0, 1.0],
            ],
            dtype=np.float64,
        )
    tcp = T.copy()
    tcp[:3, 3] += float(cfg["flange_to_tcp_x_m"]) * T[:3, 0]
    return tcp


def urdf_chain_forward_kinematics(urdf_root: ET.Element, q_rad: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Evaluate `(T_base_link4, T_base_brush_tip)` directly from URDF `<joint>` elements."""
    T = np.eye(4, dtype=np.float64)
    T_link4 = np.eye(4, dtype=np.float64)
    rev_idx = 0
    for joint_el in urdf_root.findall("joint"):
        origin_el = joint_el.find("origin")
        xyz = np.fromstring(origin_el.get("xyz", "0 0 0"), sep=" ")
        rpy = np.fromstring(origin_el.get("rpy", "0 0 0"), sep=" ")
        cr, sr = math.cos(rpy[0]), math.sin(rpy[0])
        cp, sp = math.cos(rpy[1]), math.sin(rpy[1])
        cy, sy = math.cos(rpy[2]), math.sin(rpy[2])
        R_rpy = np.array(
            [
                [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                [-sp, cp * sr, cp * cr],
            ],
            dtype=np.float64,
        )
        J = np.eye(4, dtype=np.float64)
        J[:3, :3] = R_rpy
        J[:3, 3] = xyz
        T = T @ J

        if joint_el.get("type") == "revolute":
            axis = np.fromstring(joint_el.find("axis").get("xyz", "0 0 1"), sep=" ")
            axis = axis / np.linalg.norm(axis)
            ax, ay, az = axis
            K = np.array([[0.0, -az, ay], [az, 0.0, -ax], [-ay, ax, 0.0]], dtype=np.float64)
            ang = float(q_rad[rev_idx])
            rev_idx += 1
            R_rot = np.eye(3) + math.sin(ang) * K + (1.0 - math.cos(ang)) * (K @ K)
            M_rot = np.eye(4, dtype=np.float64)
            M_rot[:3, :3] = R_rot
            T = T @ M_rot

        child_name = joint_el.find("child").get("link")
        if child_name == "link4_wrist_brush":
            T_link4 = T.copy()
    return T_link4, T


def export_and_verify(repo_root: Path = REPO_ROOT, check_only: bool = False) -> dict:
    cfg_path = repo_root / "configs" / "robot_4dof_dh.yaml"
    urdf_path = repo_root / "assets" / "urdf" / "arm_4dof_calligraphy.urdf"
    cfg = yaml.safe_load(cfg_path.read_text(encoding="utf-8"))

    mesh_report = verify_stl_meshes(repo_root, cfg)
    urdf_root = build_urdf_element(cfg)
    ET.indent(urdf_root)

    if not check_only:
        urdf_path.parent.mkdir(parents=True, exist_ok=True)
        ET.ElementTree(urdf_root).write(urdf_path, encoding="utf-8", xml_declaration=True)

    disk_root = ET.parse(urdf_path).getroot()

    # Verify 40 random joint poses: URDF chain vs D-H FK vs physical STL brush-tip cap centroid
    wrist_stl = repo_root / cfg["links"][-1]["mesh"]["rel_path"]
    wrist_verts_m = read_stl_triangles(wrist_stl).reshape(-1, 3) * 0.001
    tip_face = np.unique(wrist_verts_m[wrist_verts_m[:, 0] == wrist_verts_m[:, 0].max()], axis=0)
    tip_centroid_local = tip_face.mean(axis=0)

    rng = np.random.default_rng(42)
    lows = [_angle_rad(lk, "q_min_rad", "q_min_deg") for lk in cfg["links"]]
    highs = [_angle_rad(lk, "q_max_rad", "q_max_deg") for lk in cfg["links"]]
    max_urdf_fk_err_mm = 0.0
    max_stl_tip_err_mm = 0.0
    for q in rng.uniform(lows, highs, size=(40, 4)):
        T_dh = dh_forward_kinematics_tcp(q, cfg)
        T_link4, T_urdf_tcp = urdf_chain_forward_kinematics(disk_root, q)
        err_urdf = float(np.linalg.norm(T_urdf_tcp[:3, 3] - T_dh[:3, 3])) * 1000.0
        stl_tip_world = (T_link4 @ np.r_[tip_centroid_local, 1.0])[:3]
        err_stl = float(np.linalg.norm(stl_tip_world - T_dh[:3, 3])) * 1000.0
        max_urdf_fk_err_mm = max(max_urdf_fk_err_mm, err_urdf)
        max_stl_tip_err_mm = max(max_stl_tip_err_mm, err_stl)

    if max_urdf_fk_err_mm > 1e-6 or max_stl_tip_err_mm > 0.01:
        raise RuntimeError(
            f"FK mismatch: urdf_err={max_urdf_fk_err_mm:.6g} mm, stl_tip_err={max_stl_tip_err_mm:.6g} mm"
        )

    return {
        "urdf_path": str(urdf_path.relative_to(repo_root)),
        "meshes_verified": len(mesh_report),
        "max_urdf_vs_dh_fk_err_mm": max_urdf_fk_err_mm,
        "max_stl_tip_vs_dh_fk_err_mm": max_stl_tip_err_mm,
        "meshes": mesh_report,
    }


def main() -> None:
    parser = argparse.ArgumentParser(description="Export and verify 4-DOF URDF from CAD STL meshes.")
    parser.add_argument("--check-only", action="store_true", help="Verify existing URDF without writing")
    args = parser.parse_args()
    report = export_and_verify(REPO_ROOT, check_only=args.check_only)
    print(json.dumps(report, indent=2))


if __name__ == "__main__":
    main()
