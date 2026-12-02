"""Import the 5 proximal CAD .STL meshes into Blender 5.3, build the 4R hierarchy, and audit FK.

Zero external dependency guarantee:
- Uses ONLY Python stdlib + `numpy` + `bpy` + `mathutils` so it executes inside Blender 5.3's
  embedded Python from any working directory without `scipy`, `opencv`, or `PyYAML`.
"""

from __future__ import annotations

import math
from pathlib import Path
from typing import Any
import numpy as np


def _parse_scalar(token: str) -> Any:
    s = token.strip()
    if not s:
        return ""
    if (s.startswith('"') and s.endswith('"')) or (s.startswith("'") and s.endswith("'")):
        return s[1:-1]
    low = s.lower()
    if low == "true":
        return True
    if low == "false":
        return False
    if s.startswith("[") and s.endswith("]"):
        inner = s[1:-1].strip()
        if not inner:
            return []
        return [_parse_scalar(part) for part in inner.split(",")]
    try:
        if "." in s or "e" in low:
            return float(s)
        return int(s)
    except ValueError:
        return s


def load_robot_yaml_minimal(yaml_path: Path | str) -> dict[str, Any]:
    """Load `configs/robot_4dof_dh.yaml` using `PyYAML` if installed, or pure-stdlib block parser in Blender."""
    p = Path(yaml_path)
    try:
        import yaml  # type: ignore

        with p.open("r", encoding="utf-8") as fh:
            data = yaml.safe_load(fh)
        if isinstance(data, dict):
            return data
    except ImportError:
        pass

    raw_lines: list[tuple[int, str]] = []
    for raw in p.read_text(encoding="utf-8").splitlines():
        stripped_comment = raw.split("#", 1)[0].rstrip()
        if not stripped_comment.strip():
            continue
        indent = len(stripped_comment) - len(stripped_comment.lstrip(" "))
        raw_lines.append((indent, stripped_comment.lstrip(" ")))

    def parse_block(idx: int, base_indent: int) -> tuple[Any, int]:
        if idx >= len(raw_lines):
            return {}, idx
        first_indent, first_text = raw_lines[idx]
        if first_indent < base_indent:
            return {}, idx

        if first_text.startswith("- "):
            items: list[Any] = []
            while idx < len(raw_lines):
                ind, txt = raw_lines[idx]
                if ind < first_indent or (ind == first_indent and not txt.startswith("- ")):
                    break
                if ind > first_indent:
                    break
                rest = txt[2:].strip()
                idx += 1
                if ":" in rest:
                    k, v = rest.split(":", 1)
                    entry: dict[str, Any] = {}
                    if v.strip():
                        entry[k.strip()] = _parse_scalar(v)
                    else:
                        sub, idx = parse_block(idx, first_indent + 1)
                        entry[k.strip()] = sub
                    while idx < len(raw_lines) and raw_lines[idx][0] > first_indent:
                        sub_ind, sub_txt = raw_lines[idx]
                        sk, sv = sub_txt.split(":", 1)
                        idx += 1
                        if sv.strip():
                            entry[sk.strip()] = _parse_scalar(sv)
                        else:
                            sub_val, idx = parse_block(idx, sub_ind)
                            entry[sk.strip()] = sub_val
                    items.append(entry)
                else:
                    items.append(_parse_scalar(rest))
            return items, idx

        mapping: dict[str, Any] = {}
        while idx < len(raw_lines):
            ind, txt = raw_lines[idx]
            if ind < first_indent:
                break
            if ind > first_indent or txt.startswith("- "):
                break
            k, v = txt.split(":", 1)
            key = k.strip()
            idx += 1
            if v.strip():
                mapping[key] = _parse_scalar(v)
            else:
                if idx < len(raw_lines) and raw_lines[idx][0] >= first_indent:
                    next_ind, next_txt = raw_lines[idx]
                    if next_ind > first_indent or next_txt.startswith("- "):
                        sub_val, idx = parse_block(idx, next_ind)
                        mapping[key] = sub_val
                    else:
                        mapping[key] = {}
                else:
                    mapping[key] = {}
        return mapping, idx

    parsed, _ = parse_block(0, 0)
    if not isinstance(parsed, dict):
        raise ValueError(f"Failed to parse robot YAML mapping from {p}")
    return parsed


def _angle_rad(mapping: dict[str, Any], rad_key: str, deg_key: str, default: float = 0.0) -> float:
    if rad_key in mapping:
        return float(mapping[rad_key])
    if deg_key in mapping:
        return math.radians(float(mapping[deg_key]))
    return float(default)


def _create_material(name: str, base_rgba: tuple[float, float, float, float], metallic: float = 0.25, roughness: float = 0.38):
    import bpy  # type: ignore

    mat = bpy.data.materials.get(name) or bpy.data.materials.new(name=name)
    mat.diffuse_color = base_rgba
    mat.metallic = metallic
    mat.roughness = roughness
    mat.use_nodes = True
    bsdf = mat.node_tree.nodes.get("Principled BSDF")
    if bsdf is not None:
        bsdf.inputs["Base Color"].default_value = base_rgba
        if "Metallic" in bsdf.inputs:
            bsdf.inputs["Metallic"].default_value = metallic
        if "Roughness" in bsdf.inputs:
            bsdf.inputs["Roughness"].default_value = roughness
    return mat


def _import_stl_mesh_si(stl_path: Path, obj_name: str, scale_xyz: tuple[float, float, float]):
    import bpy  # type: ignore
    from mathutils import Matrix  # type: ignore

    if not stl_path.is_file():
        raise FileNotFoundError(f"Missing STL mesh for Blender rig: {stl_path}")

    before = set(bpy.data.objects)
    bpy.ops.wm.stl_import(
        filepath=str(stl_path),
        global_scale=1.0,
        forward_axis="Y",
        up_axis="Z",
    )
    created = [o for o in bpy.data.objects if o not in before]
    obj = created[0] if created else bpy.context.active_object
    if obj is None or obj.type != "MESH":
        raise RuntimeError(f"Blender stl_import failed to create mesh object for {stl_path}")

    obj.name = obj_name
    obj.data.name = f"{obj_name}_mesh"
    obj.location = (0.0, 0.0, 0.0)
    obj.rotation_mode = "XYZ"
    obj.rotation_euler = (0.0, 0.0, 0.0)
    obj.scale = (1.0, 1.0, 1.0)

    # Bake SI scale directly into mesh vertices so every rig link keeps clean unit scale (1, 1, 1)
    sx, sy, sz = float(scale_xyz[0]), float(scale_xyz[1]), float(scale_xyz[2])
    obj.data.transform(Matrix.Diagonal((sx, sy, sz, 1.0)))
    obj.data.update()
    return obj


def _mesh_vertices_np(mesh_obj) -> np.ndarray:
    n_verts = len(mesh_obj.data.vertices)
    buf = np.empty(n_verts * 3, dtype=np.float64)
    mesh_obj.data.vertices.foreach_get("co", buf)
    return buf.reshape(-1, 3)


def build_blender_4dof_rig(
    mesh_dir: Path | str,
    robot_yaml_data: dict[str, Any],
) -> dict[str, Any]:
    """Build the 4-DOF Cobot rig in Blender 5.3 from the 5 local-frame `.STL` files.

    Verifies imported SI bounding boxes against `bbox_min_mm` / `bbox_max_mm` in `robot_yaml_data`,
    and extracts the independent brush tip vertex cap (`argmax_x` face centroid) directly from
    `link4_wrist_brush.stl`.
    """
    import bpy  # type: ignore

    mesh_folder = Path(mesh_dir)
    # Remove default Blender factory-startup placeholder Cube if present at (0, 0, 0)
    default_cube = bpy.data.objects.get("Cube")
    if default_cube is not None and default_cube.type == "MESH":
        bpy.data.objects.remove(default_cube, do_unlink=True)

    collection_name = "RoboArtist_4DOF_Rig"
    rig_col = bpy.data.collections.get(collection_name)
    if rig_col is not None:
        for old_obj in list(rig_col.objects):
            bpy.data.objects.remove(old_obj, do_unlink=True)
    else:
        rig_col = bpy.data.collections.new(collection_name)
        bpy.context.scene.collection.children.link(rig_col)

    def move_to_rig_collection(obj) -> None:
        for col in list(obj.users_collection):
            col.objects.unlink(obj)
        rig_col.objects.link(obj)

    palette = [
        _create_material("Mat_Base_DarkSlate", (0.14, 0.16, 0.19, 1.0), metallic=0.55, roughness=0.35),
        _create_material("Mat_Link1_URBlue", (0.20, 0.48, 0.72, 1.0), metallic=0.35, roughness=0.32),
        _create_material("Mat_Link2_Silver", (0.78, 0.80, 0.83, 1.0), metallic=0.65, roughness=0.28),
        _create_material("Mat_Link3_Silver", (0.76, 0.78, 0.82, 1.0), metallic=0.65, roughness=0.28),
        _create_material("Mat_Link4_Brush", (0.18, 0.14, 0.12, 1.0), metallic=0.20, roughness=0.42),
    ]

    base_spec = robot_yaml_data["base_mesh"]
    links_raw = robot_yaml_data["links"]
    if len(links_raw) != 4:
        raise ValueError(f"Expected 4 links in robot_yaml_data, got {len(links_raw)}")

    all_mesh_specs = [("base_link", base_spec)] + [
        (Path(str(lk["mesh"]["rel_path"])).stem, lk["mesh"]) for lk in links_raw
    ]

    link_objects: list[Any] = []
    bbox_checks_m: dict[str, tuple[np.ndarray, np.ndarray]] = {}

    for idx, (link_name, m_spec) in enumerate(all_mesh_specs):
        stl_name = Path(str(m_spec["rel_path"])).name
        scale_raw = m_spec.get("scale_xyz", [0.001, 0.001, 0.001])
        scale_xyz = (float(scale_raw[0]), float(scale_raw[1]), float(scale_raw[2]))
        obj = _import_stl_mesh_si(mesh_folder / stl_name, link_name, scale_xyz)
        move_to_rig_collection(obj)
        if obj.data.materials:
            obj.data.materials[0] = palette[idx]
        else:
            obj.data.materials.append(palette[idx])

        verts_m = _mesh_vertices_np(obj)
        vmin_m, vmax_m = verts_m.min(axis=0), verts_m.max(axis=0)
        bbox_checks_m[link_name] = (vmin_m, vmax_m)

        if "bbox_min_mm" in m_spec and "bbox_max_mm" in m_spec:
            exp_min_m = np.asarray(m_spec["bbox_min_mm"], dtype=np.float64) * scale_xyz
            exp_max_m = np.asarray(m_spec["bbox_max_mm"], dtype=np.float64) * scale_xyz
            if not (
                np.allclose(vmin_m, exp_min_m, atol=1e-5, rtol=0.0)
                and np.allclose(vmax_m, exp_max_m, atol=1e-5, rtol=0.0)
            ):
                raise ValueError(
                    f"Imported STL axis/scale mismatch on {link_name}: "
                    f"got [{vmin_m}, {vmax_m}] m vs expected [{exp_min_m}, {exp_max_m}] m"
                )
        link_objects.append(obj)

    base_obj, l1_obj, l2_obj, l3_obj, l4_obj = link_objects
    d1_m = float(links_raw[0]["d_m"])
    a1_m = float(links_raw[0]["a_m"])
    a2_m = float(links_raw[1]["a_m"])
    a3_m = float(links_raw[2]["a_m"])
    a4_m = float(links_raw[3]["a_m"])
    flange_to_tcp_m = float(robot_yaml_data["flange_to_tcp_x_m"])
    theta_offsets_rad = np.array(
        [_angle_rad(lk, "theta_offset_rad", "theta_offset_deg", 0.0) for lk in links_raw],
        dtype=np.float64,
    )

    # Assemble parent-child proximal joint chain identical to URDF & MJCF:
    # J1 at (0, 0, d1) rotating around +Z; J2..J4 at (a_{i-1}, 0, 0) rotating around -Y.
    base_obj.location = (0.0, 0.0, 0.0)

    l1_obj.parent = base_obj
    l1_obj.location = (0.0, 0.0, d1_m)

    l2_obj.parent = l1_obj
    l2_obj.location = (a1_m, 0.0, 0.0)

    l3_obj.parent = l2_obj
    l3_obj.location = (a2_m, 0.0, 0.0)

    l4_obj.parent = l3_obj
    l4_obj.location = (a3_m, 0.0, 0.0)

    # Extract independent CAD tip point directly from `link4_wrist_brush.stl` vertices:
    # The brush tip ends in a 0.4 mm radius circular cap at max X (~0.110 m).
    l4_verts = _mesh_vertices_np(l4_obj)
    max_x_m = float(l4_verts[:, 0].max())
    cap_mask = l4_verts[:, 0] >= (max_x_m - 1e-4)
    cap_indices = np.flatnonzero(cap_mask)
    if cap_indices.size == 0:
        raise RuntimeError("Failed to locate brush tip cap vertices on link4_wrist_brush.stl")

    if "q_home_rad" in robot_yaml_data:
        q_home = np.asarray(robot_yaml_data["q_home_rad"], dtype=np.float64)
    elif "q_home_deg" in robot_yaml_data:
        q_home = np.deg2rad(np.asarray(robot_yaml_data["q_home_deg"], dtype=np.float64))
    else:
        q_home = np.zeros(4, dtype=np.float64)

    rig_handles: dict[str, Any] = {
        "collection": rig_col,
        "base_obj": base_obj,
        "joint_objects": (l1_obj, l2_obj, l3_obj, l4_obj),
        "joint_names": tuple(str(lk.get("joint_name", f"joint_{i + 1}")) for i, lk in enumerate(links_raw)),
        "theta_offsets_rad": theta_offsets_rad,
        "tip_cap_vertex_indices": cap_indices,
        "a4_m": a4_m,
        "flange_to_tcp_x_m": flange_to_tcp_m,
        "wrist_to_tcp_total_m": a4_m + flange_to_tcp_m,
        "q_home_rad": q_home,
        "bbox_checks_m": bbox_checks_m,
    }
    set_blender_joint_angles(rig_handles, q_home)
    return rig_handles


def set_blender_joint_angles(rig_handles: dict[str, Any], q_rad: np.ndarray | list[float]) -> None:
    """Apply 4R joint angles `q_rad` (`joint_1` around `+Z`, `joint_2..4` around `-Y`)."""
    q = np.asarray(q_rad, dtype=np.float64).reshape(4)
    offsets = np.asarray(rig_handles["theta_offsets_rad"], dtype=np.float64).reshape(4)
    ang = q + offsets
    l1_obj, l2_obj, l3_obj, l4_obj = rig_handles["joint_objects"]

    l1_obj.rotation_euler = (0.0, 0.0, float(ang[0]))
    l2_obj.rotation_euler = (0.0, -float(ang[1]), 0.0)
    l3_obj.rotation_euler = (0.0, -float(ang[2]), 0.0)
    l4_obj.rotation_euler = (0.0, -float(ang[3]), 0.0)


def _read_evaluated_mesh_tip_and_axis(rig_handles: dict[str, Any]) -> tuple[np.ndarray, np.ndarray]:
    """Evaluate `link4_wrist_brush` through Blender's `depsgraph` and compute CAD cap centroid & +X axis."""
    import bpy  # type: ignore
    from mathutils import Vector  # type: ignore

    bpy.context.view_layer.update()
    depsgraph = bpy.context.evaluated_depsgraph_get()
    l4_obj = rig_handles["joint_objects"][3]
    l4_eval = l4_obj.evaluated_get(depsgraph)
    mw = l4_eval.matrix_world

    cap_indices: np.ndarray = rig_handles["tip_cap_vertex_indices"]
    verts_local = np.array(
        [tuple(l4_eval.data.vertices[int(idx)].co) for idx in cap_indices],
        dtype=np.float64,
    )
    unique_cap_local = np.unique(np.round(verts_local, 9), axis=0)
    cap_world = np.array(
        [tuple(mw @ Vector((float(v[0]), float(v[1]), float(v[2])))) for v in unique_cap_local],
        dtype=np.float64,
    )
    tip_world_m = cap_world.mean(axis=0)

    axis_vec = mw.to_3x3() @ Vector((1.0, 0.0, 0.0))
    axis_vec.normalize()
    axis_world = np.array([float(axis_vec.x), float(axis_vec.y), float(axis_vec.z)], dtype=np.float64)
    return tip_world_m, axis_world


def verify_blender_mesh_tip_fk(
    rig_handles: dict[str, Any],
    test_q_rad: np.ndarray,
    expected_tip_xyz_m: np.ndarray,
    expected_axis_xyz: np.ndarray,
    tol_pos_m: float = 1e-5,
    tol_axis: float = 1e-5,
) -> float:
    """Audit Blender's evaluated STL brush-tip vertices against Python `forward_kinematics(q)`.

    Raises `AssertionError` if position error `>= tol_pos_m` (`0.01 mm`) or tool-axis error `>= tol_axis`.
    Returns maximum Euclidean tip position error in meters across all `N` test poses.
    """
    qs = np.asarray(test_q_rad, dtype=np.float64)
    tips_exp = np.asarray(expected_tip_xyz_m, dtype=np.float64)
    axes_exp = np.asarray(expected_axis_xyz, dtype=np.float64)

    if qs.ndim == 1:
        qs = qs[None, :]
        tips_exp = tips_exp[None, :]
        axes_exp = axes_exp[None, :]

    if qs.shape[1] != 4 or tips_exp.shape != ( len(qs), 3 ) or axes_exp.shape != ( len(qs), 3 ):
        raise ValueError("Mismatched shapes for test_q_rad, expected_tip_xyz_m, expected_axis_xyz")

    max_pos_err_m = 0.0
    max_axis_err = 0.0

    for idx in range(len(qs)):
        set_blender_joint_angles(rig_handles, qs[idx])
        tip_bld, axis_bld = _read_evaluated_mesh_tip_and_axis(rig_handles)

        pos_err = float(np.linalg.norm(tip_bld - tips_exp[idx]))
        exp_unit = axes_exp[idx] / max(float(np.linalg.norm(axes_exp[idx])), 1e-12)
        axis_err = float(np.linalg.norm(axis_bld - exp_unit))

        max_pos_err_m = max(max_pos_err_m, pos_err)
        max_axis_err = max(max_axis_err, axis_err)

        if pos_err >= tol_pos_m or axis_err >= tol_axis:
            raise AssertionError(
                f"Blender 5.3 FK mismatch at pose {idx} q={qs[idx].tolist()}: "
                f"pos_err={pos_err * 1000.0:.6f} mm (tol={tol_pos_m * 1000.0:.3f} mm), "
                f"axis_err={axis_err:.6e} (tip_bld={tip_bld.tolist()} vs exp={tips_exp[idx].tolist()})"
            )

    return max_pos_err_m
