#!/usr/bin/env python3
"""Convert Stage 1 URDF (`assets/urdf/arm_4dof_calligraphy.urdf`) to MJCF (`assets/mjcf/arm_4dof_calligraphy.xml`)
and cross-verify kinematics, link inertias, and static gravity torques in MuJoCo 3.3+.

Zero extra dependencies outside `~/mujoco-env` (uses only Python stdlib + `numpy` + `mujoco`).
"""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
from xml.etree import ElementTree as ET

import mujoco as mj
import numpy as np

REPO_ROOT = Path(__file__).resolve().parents[1]

SERVO_GAINS: dict[str, tuple[float, float]] = {
    "joint_1": (220.0, 22.0),
    "joint_2": (280.0, 28.0),
    "joint_3": (200.0, 20.0),
    "joint_4": (90.0, 9.0),
}


def _fmt(values) -> str:
    return " ".join(format(float(v), ".14g") for v in values)


def _rpy_matrix(rpy: np.ndarray) -> np.ndarray:
    cr, sr = math.cos(rpy[0]), math.sin(rpy[0])
    cp, sp = math.cos(rpy[1]), math.sin(rpy[1])
    cy, sy = math.cos(rpy[2]), math.sin(rpy[2])
    return np.array(
        [
            [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr],
        ],
        dtype=np.float64,
    )


def _quat_matrix(quat: np.ndarray) -> np.ndarray:
    mat = np.empty(9, dtype=np.float64)
    mj.mju_quat2Mat(mat, np.asarray(quat, dtype=np.float64))
    return mat.reshape(3, 3)


def build_mjcf_from_urdf(urdf_path: Path, mjcf_out_path: Path) -> ET.Element:
    """Translate `arm_4dof_calligraphy.urdf` into a clean, self-contained MJCF scene XML."""
    urdf_root = ET.parse(urdf_path).getroot()
    model_name = urdf_root.attrib.get("name", "cobot_4dof_ur5_style")

    # Collect URDF materials, links, and joints
    urdf_materials: dict[str, str] = {}
    for mat_el in urdf_root.findall("material"):
        color_el = mat_el.find("color")
        if color_el is not None and "rgba" in color_el.attrib:
            urdf_materials[mat_el.attrib["name"]] = color_el.attrib["rgba"]

    links_by_name = {lk.attrib["name"]: lk for lk in urdf_root.findall("link")}
    joints = urdf_root.findall("joint")
    child_to_joint = {j.find("child").attrib["link"]: j for j in joints}
    parent_to_children: dict[str, list[str]] = {}
    for j in joints:
        p_name = j.find("parent").attrib["link"]
        c_name = j.find("child").attrib["link"]
        parent_to_children.setdefault(p_name, []).append(c_name)

    root_links = [name for name in links_by_name if name not in child_to_joint]
    if len(root_links) != 1:
        raise ValueError(f"Expected 1 root link in URDF, got {root_links}")
    root_link_name = root_links[0]

    # Top-level MJCF structure ordered per MuJoCo standards
    mj_root = ET.Element("mujoco", model=model_name)
    ET.SubElement(
        mj_root,
        "compiler",
        angle="radian",
        inertiafromgeom="false",
        autolimits="true",
    )
    ET.SubElement(
        mj_root,
        "option",
        timestep="0.002",
        integrator="implicitfast",
        gravity="0 0 -9.81",
    )
    ET.SubElement(mj_root, "statistic", center="0.18 0 0.16", extent="0.62")

    vis_block = ET.SubElement(mj_root, "visual")
    ET.SubElement(
        vis_block,
        "headlight",
        diffuse="0.6 0.6 0.6",
        ambient="0.32 0.32 0.35",
        specular="0.2 0.2 0.2",
    )
    ET.SubElement(vis_block, "rgba", haze="0.18 0.22 0.28 1")
    ET.SubElement(vis_block, "global", azimuth="135", elevation="-24")

    # Default classes: separate visual (group 2, zero mass) and collision (group 3, semi-transparent)
    defaults = ET.SubElement(mj_root, "default")
    cobot_def = ET.SubElement(defaults, "default", **{"class": "cobot_4dof"})
    ET.SubElement(
        cobot_def,
        "joint",
        type="hinge",
        damping="0.8",
        armature="0.015",
        frictionloss="0.02",
    )
    vis_def = ET.SubElement(cobot_def, "default", **{"class": "visual"})
    ET.SubElement(
        vis_def,
        "geom",
        group="2",
        type="mesh",
        contype="0",
        conaffinity="0",
        density="0",
        mass="0",
    )
    col_def = ET.SubElement(cobot_def, "default", **{"class": "collision"})
    ET.SubElement(
        col_def,
        "geom",
        group="3",
        type="mesh",
        contype="1",
        conaffinity="1",
        condim="4",
        friction="0.7 0.01 0.002",
        rgba="0.20 0.75 0.35 0.45",
    )

    # Assets: environment textures, link materials, and CAD STL meshes
    assets = ET.SubElement(mj_root, "asset")
    ET.SubElement(
        assets,
        "texture",
        type="skybox",
        builtin="gradient",
        rgb1="0.26 0.30 0.36",
        rgb2="0.10 0.12 0.15",
        width="512",
        height="3072",
    )
    ET.SubElement(
        assets,
        "texture",
        name="tex_table_grid",
        type="2d",
        builtin="checker",
        rgb1="0.23 0.25 0.28",
        rgb2="0.19 0.21 0.24",
        mark="edge",
        markrgb="0.34 0.37 0.42",
        width="512",
        height="512",
    )
    ET.SubElement(
        assets,
        "material",
        name="mat_table_grid",
        texture="tex_table_grid",
        texuniform="true",
        texrepeat="5 5",
        reflectance="0.05",
    )
    ET.SubElement(
        assets,
        "material",
        name="mat_a4_paper",
        rgba="0.96 0.95 0.91 1.0",
        specular="0.1",
        shininess="0.1",
    )
    for mat_name, rgba in urdf_materials.items():
        ET.SubElement(
            assets,
            "material",
            name=mat_name,
            rgba=rgba,
            specular="0.45",
            shininess="0.35",
        )

    # Worldbody: lights, workbench plane, A4 canvas sheet, and 4-DOF kinematic chain
    world = ET.SubElement(mj_root, "worldbody")
    ET.SubElement(
        world,
        "light",
        name="key_light",
        pos="0.55 -0.45 0.95",
        dir="-0.45 0.35 -0.82",
        directional="true",
        diffuse="0.75 0.75 0.75",
        specular="0.25 0.25 0.25",
    )
    ET.SubElement(
        world,
        "light",
        name="fill_light",
        pos="-0.35 0.55 0.75",
        dir="0.35 -0.45 -0.82",
        directional="true",
        diffuse="0.35 0.38 0.42",
        specular="0.08 0.08 0.08",
    )
    ET.SubElement(
        world,
        "geom",
        name="table_floor",
        type="plane",
        size="0.8 0.8 0.01",
        material="mat_table_grid",
    )
    ET.SubElement(
        world,
        "geom",
        name="a4_paper_sheet",
        type="box",
        pos="0.280 0.0 0.0004",
        size="0.105 0.1485 0.0004",
        material="mat_a4_paper",
        contype="0",
        conaffinity="0",
    )
    ET.SubElement(
        world,
        "site",
        name="paper_origin_site",
        group="4",
        type="sphere",
        pos="0.175 -0.1485 0.0008",
        size="0.004",
        rgba="0.15 0.80 0.85 0.45",
    )

    actuators = ET.SubElement(mj_root, "actuator")
    registered_meshes: set[str] = set()
    revolute_joints_order: list[str] = []

    def add_link_recursive(parent_xml: ET.Element, link_name: str, incoming_joint: ET.Element | None) -> None:
        link_el = links_by_name[link_name]

        # Fixed tool tip link without mass/visual becomes an affordance `<site>` on parent body
        if (
            incoming_joint is not None
            and incoming_joint.attrib.get("type") == "fixed"
            and link_el.find("inertial") is None
            and link_el.find("visual") is None
        ):
            origin_el = incoming_joint.find("origin")
            xyz = origin_el.attrib.get("xyz", "0 0 0") if origin_el is not None else "0 0 0"
            ET.SubElement(
                parent_xml,
                "site",
                name=link_name,
                group="4",
                type="sphere",
                pos=xyz,
                size="0.0035",
                rgba="0.95 0.25 0.25 0.45",
            )
            return

        body_attrs: dict[str, str] = {"name": link_name}
        if incoming_joint is None:
            # Root body: strictly zero transform (`pos="0 0 0"`) and `childclass`
            body_attrs["childclass"] = "cobot_4dof"
        else:
            origin_el = incoming_joint.find("origin")
            if origin_el is not None:
                body_attrs["pos"] = origin_el.attrib.get("xyz", "0 0 0")
                rpy_vals = np.fromstring(origin_el.attrib.get("rpy", "0 0 0"), sep=" ")
                if np.linalg.norm(rpy_vals) > 1e-12:
                    body_attrs["euler"] = _fmt(rpy_vals)

        body_el = ET.SubElement(parent_xml, "body", **body_attrs)

        if incoming_joint is not None and incoming_joint.attrib.get("type") == "revolute":
            j_name = incoming_joint.attrib["name"]
            revolute_joints_order.append(j_name)
            axis_str = incoming_joint.find("axis").attrib.get("xyz", "0 0 1")
            limit_el = incoming_joint.find("limit")
            lo = float(limit_el.attrib["lower"])
            hi = float(limit_el.attrib["upper"])
            effort = float(limit_el.attrib.get("effort", "100"))

            ET.SubElement(
                body_el,
                "joint",
                name=j_name,
                axis=axis_str,
                range=_fmt([lo, hi]),
            )
            kp, kv = SERVO_GAINS.get(j_name, (150.0, 15.0))
            ET.SubElement(
                actuators,
                "position",
                name=f"{j_name}_servo",
                joint=j_name,
                kp=format(kp, ".6g"),
                kv=format(kv, ".6g"),
                inheritrange="1",
                forcerange=_fmt([-effort, effort]),
            )

        inertial_u = link_el.find("inertial")
        if inertial_u is not None:
            orig_u = inertial_u.find("origin")
            com_str = orig_u.attrib.get("xyz", "0 0 0") if orig_u is not None else "0 0 0"
            mass_str = inertial_u.find("mass").attrib["value"]
            iner_u = inertial_u.find("inertia")
            full_iner = _fmt(
                [float(iner_u.attrib[k]) for k in ("ixx", "iyy", "izz", "ixy", "ixz", "iyz")]
            )
            ET.SubElement(
                body_el,
                "inertial",
                pos=com_str,
                mass=mass_str,
                fullinertia=full_iner,
            )

        visual_u = link_el.find("visual")
        if visual_u is not None:
            mesh_u = visual_u.find("geometry/mesh")
            if mesh_u is not None:
                uri = mesh_u.attrib["filename"]
                stl_filename = Path(uri.replace("package://", "")).name
                rel_stl = f"../meshes/{stl_filename}"
                resolved_stl = (mjcf_out_path.parent / rel_stl).resolve()
                if not resolved_stl.is_file():
                    raise FileNotFoundError(f"Missing STL mesh referenced by URDF: {resolved_stl}")
                scale_str = mesh_u.attrib.get("scale", "0.001 0.001 0.001")
                if link_name not in registered_meshes:
                    ET.SubElement(assets, "mesh", name=link_name, file=rel_stl, scale=scale_str)
                    registered_meshes.add(link_name)

                v_attrs = {
                    "name": f"{link_name}_visual",
                    "class": "visual",
                    "mesh": link_name,
                }
                mat_u = visual_u.find("material")
                if mat_u is not None and "name" in mat_u.attrib:
                    v_attrs["material"] = mat_u.attrib["name"]
                ET.SubElement(body_el, "geom", **v_attrs)
                ET.SubElement(
                    body_el,
                    "geom",
                    name=f"{link_name}_collision",
                    **{"class": "collision"},
                    mesh=link_name,
                )

        for child_name in parent_to_children.get(link_name, []):
            add_link_recursive(body_el, child_name, child_to_joint[child_name])

    add_link_recursive(world, root_link_name, None)

    sensors = ET.SubElement(mj_root, "sensor")
    ET.SubElement(sensors, "framepos", name="brush_tip_pos", objtype="site", objname="brush_tip")
    ET.SubElement(sensors, "subtreecom", name="robot_subtree_com", body=root_link_name)

    # Canonical upright Cobot home keyframe `[0, +45, -90, -45] deg`
    q_home_rad = [0.0, math.pi / 4.0, -math.pi / 2.0, -math.pi / 4.0]
    if len(revolute_joints_order) == 4:
        keyframes = ET.SubElement(mj_root, "keyframe")
        home_str = _fmt(q_home_rad)
        ET.SubElement(keyframes, "key", name="home", qpos=home_str, ctrl=home_str)

    return mj_root


def _urdf_kinematics_and_gravity(urdf_root: ET.Element, q_rad: np.ndarray, gravity: np.ndarray):
    """Compute URDF link frames, `brush_tip` pose, and static gravity torques at `q_rad`."""
    links_by_name = {lk.attrib["name"]: lk for lk in urdf_root.findall("link")}
    T = np.eye(4, dtype=np.float64)
    rev_frames: list[tuple[np.ndarray, np.ndarray]] = []
    link_frames: dict[str, np.ndarray] = {"base_link": T.copy()}

    rev_idx = 0
    for joint_el in urdf_root.findall("joint"):
        origin_el = joint_el.find("origin")
        xyz = np.fromstring(origin_el.get("xyz", "0 0 0"), sep=" ")
        rpy = np.fromstring(origin_el.get("rpy", "0 0 0"), sep=" ")
        J = np.eye(4, dtype=np.float64)
        J[:3, :3] = _rpy_matrix(rpy)
        J[:3, 3] = xyz
        T = T @ J

        if joint_el.get("type") == "revolute":
            axis_local = np.fromstring(joint_el.find("axis").get("xyz", "0 0 1"), sep=" ")
            axis_local = axis_local / np.linalg.norm(axis_local)
            axis_world = T[:3, :3] @ axis_local
            pivot_world = T[:3, 3].copy()
            rev_frames.append((pivot_world, axis_world))

            ax, ay, az = axis_local
            K = np.array([[0.0, -az, ay], [az, 0.0, -ax], [-ay, ax, 0.0]], dtype=np.float64)
            ang = float(q_rad[rev_idx])
            rev_idx += 1
            M_rot = np.eye(4, dtype=np.float64)
            M_rot[:3, :3] = np.eye(3) + math.sin(ang) * K + (1.0 - math.cos(ang)) * (K @ K)
            T = T @ M_rot

        child_name = joint_el.find("child").attrib["link"]
        link_frames[child_name] = T.copy()

    # Analytical static gravity holding torque: tau_j = sum_{i >= j} axis_j . ((com_i - pivot_j) x (-m_i * g))
    rev_link_names = ["link1_shoulder", "link2_upper_arm", "link3_forearm", "link4_wrist_brush"]
    tau_gravity = np.zeros(4, dtype=np.float64)
    for i, lname in enumerate(rev_link_names):
        iner_el = links_by_name[lname].find("inertial")
        mass = float(iner_el.find("mass").attrib["value"])
        com_local = np.fromstring(iner_el.find("origin").attrib.get("xyz", "0 0 0"), sep=" ")
        frame_i = link_frames[lname]
        com_world = frame_i[:3, :3] @ com_local + frame_i[:3, 3]
        support_force = -mass * gravity
        for j in range(i + 1):
            pivot_j, axis_j = rev_frames[j]
            tau_gravity[j] += float(axis_j @ np.cross(com_world - pivot_j, support_force))

    return link_frames["brush_tip"], tau_gravity


def verify_mjcf_against_urdf(urdf_path: Path, mjcf_path: Path) -> dict[str, float]:
    """Compile MJCF in MuJoCo and audit mass, CoM, inertia tensor, FK, and static gravity across 50 poses."""
    urdf_root = ET.parse(urdf_path).getroot()
    model = mj.MjModel.from_xml_path(str(mjcf_path))
    data = mj.MjData(model)

    errors = {
        "max_mass_err_kg": 0.0,
        "max_com_err_m": 0.0,
        "max_inertia_err_kgm2": 0.0,
        "max_tcp_pos_err_mm": 0.0,
        "max_tcp_axis_err": 0.0,
        "max_gravity_torque_err_nm": 0.0,
    }

    for link_el in urdf_root.findall("link"):
        iner_el = link_el.find("inertial")
        if iner_el is None:
            continue
        lname = link_el.attrib["name"]
        body = model.body(lname)

        u_mass = float(iner_el.find("mass").attrib["value"])
        u_com = np.fromstring(iner_el.find("origin").attrib.get("xyz", "0 0 0"), sep=" ")
        in_tag = iner_el.find("inertia")
        xx, yy, zz, xy, xz, yz = [
            float(in_tag.attrib[k]) for k in ("ixx", "iyy", "izz", "ixy", "ixz", "iyz")
        ]
        u_tensor = np.array([[xx, xy, xz], [xy, yy, yz], [xz, yz, zz]], dtype=np.float64)

        r_iquat = _quat_matrix(body.iquat)
        mj_tensor = r_iquat @ np.diag(body.inertia) @ r_iquat.T

        errors["max_mass_err_kg"] = max(errors["max_mass_err_kg"], abs(float(body.mass[0]) - u_mass))
        errors["max_com_err_m"] = max(errors["max_com_err_m"], float(np.max(np.abs(body.ipos - u_com))))
        errors["max_inertia_err_kgm2"] = max(
            errors["max_inertia_err_kgm2"], float(np.max(np.abs(mj_tensor - u_tensor)))
        )

    joint_names = ["joint_1", "joint_2", "joint_3", "joint_4"]
    mj_joints = [model.joint(n) for n in joint_names]
    lows = np.array([float(j.range[0]) for j in mj_joints], dtype=np.float64)
    highs = np.array([float(j.range[1]) for j in mj_joints], dtype=np.float64)

    rng = np.random.default_rng(2026)
    test_poses = np.vstack(
        [
            np.zeros(4),
            np.array([0.0, math.pi / 4.0, -math.pi / 2.0, -math.pi / 4.0]),
            rng.uniform(lows, highs, size=(48, 4)),
        ]
    )

    for q in test_poses:
        data.qvel[:] = 0.0
        for j_obj, angle in zip(mj_joints, q):
            data.qpos[int(j_obj.qposadr[0])] = float(angle)
        mj.mj_forward(model, data)

        T_urdf_tip, tau_urdf = _urdf_kinematics_and_gravity(urdf_root, q, model.opt.gravity)
        site = data.site("brush_tip")
        pos_err_mm = float(np.linalg.norm(site.xpos - T_urdf_tip[:3, 3])) * 1000.0
        axis_err = float(np.linalg.norm(site.xmat.reshape(3, 3)[:, 0] - T_urdf_tip[:3, 0]))
        mj_bias = np.array([float(data.qfrc_bias[int(j_obj.dofadr[0])]) for j_obj in mj_joints])
        grav_err = float(np.max(np.abs(mj_bias - tau_urdf)))

        errors["max_tcp_pos_err_mm"] = max(errors["max_tcp_pos_err_mm"], pos_err_mm)
        errors["max_tcp_axis_err"] = max(errors["max_tcp_axis_err"], axis_err)
        errors["max_gravity_torque_err_nm"] = max(errors["max_gravity_torque_err_nm"], grav_err)

    limits = {
        "max_mass_err_kg": 1e-8,
        "max_com_err_m": 1e-8,
        "max_inertia_err_kgm2": 1e-8,
        "max_tcp_pos_err_mm": 1e-2,
        "max_tcp_axis_err": 1e-6,
        "max_gravity_torque_err_nm": 1e-6,
    }
    for k, lim in limits.items():
        if errors[k] > lim:
            raise RuntimeError(f"MJCF vs URDF verification failed: {k}={errors[k]:g} > {lim:g}")

    return errors


def convert_and_verify(repo_root: Path = REPO_ROOT, check_only: bool = False) -> dict:
    urdf_path = repo_root / "assets" / "urdf" / "arm_4dof_calligraphy.urdf"
    mjcf_path = repo_root / "assets" / "mjcf" / "arm_4dof_calligraphy.xml"
    if not urdf_path.is_file():
        raise FileNotFoundError(f"Missing source URDF: {urdf_path}")

    mj_elem = build_mjcf_from_urdf(urdf_path, mjcf_path)
    ET.indent(mj_elem)
    if not check_only:
        mjcf_path.parent.mkdir(parents=True, exist_ok=True)
        ET.ElementTree(mj_elem).write(mjcf_path, encoding="utf-8", xml_declaration=True)

    audit = verify_mjcf_against_urdf(urdf_path, mjcf_path)
    return {
        "mujoco_version": mj.__version__,
        "source_urdf": str(urdf_path.relative_to(repo_root)),
        "output_mjcf": str(mjcf_path.relative_to(repo_root)),
        "poses_audited": 50,
        "audit_errors": audit,
    }


def main() -> None:
    parser = argparse.ArgumentParser(description="Convert Stage 1 URDF to MuJoCo MJCF and verify physics.")
    parser.add_argument("--check-only", action="store_true", help="Verify existing MJCF without overwriting")
    args = parser.parse_args()
    report = convert_and_verify(REPO_ROOT, check_only=args.check_only)
    print(json.dumps(report, indent=2))


if __name__ == "__main__":
    main()
