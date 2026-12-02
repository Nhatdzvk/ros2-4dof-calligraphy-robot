"""Generate both model descriptions in proximal CAD frames, and audit repo resources."""

import hashlib
import os
import struct
from pathlib import Path
from xml.etree import ElementTree as ET

import numpy as np


def read_stl_triangles(path):
    data = Path(path).read_bytes()
    if len(data) < 84:
        raise ValueError(f"Invalid binary STL: {path}")
    count = struct.unpack_from("<I", data, 80)[0]
    if count == 0 or len(data) != 84 + 50 * count:
        raise ValueError(f"Invalid triangle count: {path}")
    record = np.dtype(
        [("normal", "<f4", 3), ("vertices", "<f4", (3, 3)), ("attribute", "<u2")]
    )
    points = np.frombuffer(data, dtype=record, offset=84)["vertices"].astype(float)
    if not np.isfinite(points).all():
        raise ValueError(f"Nonfinite STL coordinates: {path}")
    return points


def _numbers(values):
    return " ".join(format(float(value), ".14g") for value in values)


def _save_xml(root, path):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    ET.indent(root)
    ET.ElementTree(root).write(path, encoding="utf-8", xml_declaration=True)


def generate_urdf_and_mjcf(robot_cfg, paper_cal, urdf_out, mjcf_out):
    urdf = ET.Element("robot", name=robot_cfg.name)
    mj = ET.Element("mujoco", model=robot_cfg.name)
    ET.SubElement(mj, "compiler", angle="radian", inertiafromgeom="false")
    opt = ET.SubElement(mj, "option", timestep="0.002", gravity="0 0 -9.81")
    ET.SubElement(opt, "flag", filterparent="disable")
    assets = ET.SubElement(mj, "asset")
    world = ET.SubElement(mj, "worldbody")
    ET.SubElement(world, "geom", name="table", type="plane", size="1 1 0.01")
    frame = paper_cal.T_base_paper
    ET.SubElement(
        world,
        "site",
        name="paper_frame",
        pos=_numbers(frame[:3, 3]),
        xyaxes=_numbers(frame[:3, :2].T.ravel()),
        size="0.001",
    )
    actuators = ET.SubElement(mj, "actuator")
    specs = [(robot_cfg.base_mesh, robot_cfg.base_inertial)] + [
        (link.mesh, link.inertial) for link in robot_cfg.links
    ]
    parent, parent_name = world, None
    for i, (mesh, inertia) in enumerate(specs):
        mesh_path = Path(mesh.rel_path)
        name = mesh_path.stem
        rel = "../meshes/" + mesh_path.name
        scale = _numbers(mesh.scale_xyz)
        link = ET.SubElement(urdf, "link", name=name)
        com = _numbers(inertia.com_xyz_m)
        mass = str(inertia.mass_kg)
        tensor = inertia.ixx_iyy_izz_ixy_ixz_iyz
        ui = ET.SubElement(link, "inertial")
        ET.SubElement(ui, "origin", xyz=com)
        ET.SubElement(ui, "mass", value=mass)
        ET.SubElement(
            ui,
            "inertia",
            **dict(zip(("ixx", "iyy", "izz", "ixy", "ixz", "iyz"), map(str, tensor))),
        )
        for tag in ("visual", "collision"):
            geo = ET.SubElement(ET.SubElement(link, tag), "geometry")
            # RViz receives robot_description as text, without a source directory.
            uri = f"package://robo_artist_ros2/meshes/{mesh_path.name}"
            ET.SubElement(geo, "mesh", filename=uri, scale=scale)
        ET.SubElement(assets, "mesh", name=name, file=rel, scale=scale)
        body = ET.SubElement(parent, "body", name=name)
        if i:
            spec = robot_cfg.links[i - 1]
            axis = "0 0 1" if i == 1 else "0 -1 0"
            origin = [0, 0, spec.d_m] if i == 1 else [robot_cfg.links[i - 2].a_m, 0, 0]
            rpy = (
                [0, 0, spec.theta_offset_rad]
                if i == 1
                else [0, -spec.theta_offset_rad, 0]
            )
            body.set("pos", _numbers(origin))
            body.set("axisangle", axis + " " + str(spec.theta_offset_rad))
            uj = ET.SubElement(urdf, "joint", name=spec.joint_name, type="revolute")
            ET.SubElement(uj, "parent", link=parent_name)
            ET.SubElement(uj, "child", link=name)
            ET.SubElement(uj, "origin", xyz=_numbers(origin), rpy=_numbers(rpy))
            ET.SubElement(uj, "axis", xyz=axis)
            ET.SubElement(
                uj,
                "limit",
                lower=str(spec.q_min_rad),
                upper=str(spec.q_max_rad),
                velocity=str(spec.dq_max_radps),
                effort="100",
            )
            ET.SubElement(
                body,
                "joint",
                name=spec.joint_name,
                axis=axis,
                limited="true",
                range=_numbers([spec.q_min_rad, spec.q_max_rad]),
            )
            ET.SubElement(
                actuators,
                "motor",
                name=spec.joint_name + "_motor",
                joint=spec.joint_name,
                ctrllimited="true",
                ctrlrange="-100 100",
            )
        ET.SubElement(
            body, "inertial", pos=com, mass=mass, fullinertia=_numbers(tensor)
        )
        ET.SubElement(body, "geom", type="mesh", mesh=name)
        parent, parent_name = body, name
    tcp = _numbers([robot_cfg.wrist_to_tcp_total_m, 0, 0])
    ET.SubElement(parent, "site", name="brush_tip", pos=tcp, size="0.001")
    ET.SubElement(urdf, "link", name="brush_tip")
    joint = ET.SubElement(urdf, "joint", name="fixed_tcp", type="fixed")
    ET.SubElement(joint, "parent", link=parent_name)
    ET.SubElement(joint, "child", link="brush_tip")
    ET.SubElement(joint, "origin", xyz=tcp)
    _save_xml(urdf, urdf_out)
    _save_xml(mj, mjcf_out)


def _exact_file(root, path):
    # abspath removes '..' lexically without silently correcting case on Windows.
    relative = Path(os.path.abspath(path)).relative_to(root)
    current = root
    for name in relative.parts:
        if name not in os.listdir(current):
            raise ValueError(f"Missing or incorrect path case: {relative}")
        current = current / name
    if not current.is_file():
        raise ValueError(f"Expected file: {relative}")
    return current


def validate_repo_portability(repo_root, robot_cfg, urdf_path, mjcf_path):
    root = Path(repo_root).resolve()
    errors = []
    specs = [robot_cfg.base_mesh, *(link.mesh for link in robot_cfg.links)]
    for mesh in specs:
        try:
            path = _exact_file(root, root / mesh.rel_path)
            if hashlib.sha256(path.read_bytes()).hexdigest() != mesh.sha256:
                errors.append(f"SHA-256 mismatch: {mesh.rel_path}")
            pts = read_stl_triangles(path).reshape(-1, 3)
            if not np.allclose(
                [pts.min(0), pts.max(0)],
                [mesh.bbox_min_mm, mesh.bbox_max_mm],
                atol=1e-4,
                rtol=0,
            ):
                errors.append(f"Bounding box mismatch: {mesh.rel_path}")
        except (ValueError, OSError) as exc:
            errors.append(str(exc))
    expected = {os.path.abspath(root / m.rel_path): m for m in specs}
    for path, tag, attr in (
        (urdf_path, "robot", "filename"),
        (mjcf_path, "mujoco", "file"),
    ):
        try:
            path = _exact_file(root, root / Path(path))
            model = ET.parse(path).getroot()
            if model.tag != tag:
                raise ValueError(f"Expected <{tag}> in {path.name}")
            seen = set()
            for mesh in model.iter("mesh"):
                ref = mesh.attrib[attr]
                if tag == "robot" and ref.startswith("package://robo_artist_ros2/"):
                    # T07 installs assets/meshes into share/robo_artist_ros2/meshes.
                    candidate = (
                        root
                        / "assets"
                        / ref.removeprefix("package://robo_artist_ros2/")
                    )
                else:
                    candidate = path.parent / ref
                resource = str(_exact_file(root, candidate))
                if resource not in expected or not np.allclose(
                    list(map(float, mesh.attrib["scale"].split())),
                    expected[resource].scale_xyz,
                ):
                    raise ValueError(
                        f"Unexpected mesh or scale in {path.name}: {resource}"
                    )
                seen.add(resource)
            if seen != set(expected):
                errors.append(f"Mesh set incomplete in {path.name}")
        except (ValueError, KeyError, OSError, ET.ParseError) as exc:
            errors.append(str(exc))
    return errors
