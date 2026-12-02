"""Animate 4-DOF trajectories and progressively reveal 250 Hz ink in Blender 5.3.

Supports two specialized progressive-reveal modes (Option A confirmed in `DEBATE.md`):
- `"progressive_curve"` (Calligraphy): Single 3D `Curve` object with 1 `POLY` spline per contact
  stroke (`radius = 0.5 * width_ref_m`, `tilt = t_contact_s`) driven by a Geometry Nodes modifier
  that deletes future points (`t_contact > t_frame`) so future strokes NEVER leak and close-up 3D
  camera shots show variable brush width `w(Delta_z)`.
- `"progressive_texture"` (Portrait ~240-1,200 strokes): Accumulates all `250 Hz` contact samples
  onto a high-resolution A4 timestamp texture (`first_ink_time_s`), strictly breaking strokes on
  every pen lift (`~is_contact_ref`) and capturing even short micro-dots wholly between two `60 FPS`
  frames, shaded dynamically on the A4 Paper mesh via an animated `u_sim_time_s` shader node.
"""

from __future__ import annotations

import math
from pathlib import Path
import time
from typing import Any, Literal
import numpy as np


def _sample_quintic_hermite_np(
    t_knots: np.ndarray,
    q_knots: np.ndarray,
    dq_knots: np.ndarray,
    ddq_knots: np.ndarray,
    query_t_s: np.ndarray,
) -> np.ndarray:
    """Self-contained Quintic Hermite sampler (pure NumPy, safe inside Blender's embedded Python)."""
    t = np.asarray(query_t_s, dtype=np.float64).reshape(-1)
    if len(t_knots) == 1:
        return np.broadcast_to(q_knots[0], (len(t), 4)).copy()

    idx = np.clip(np.searchsorted(t_knots, t, side="right") - 1, 0, len(t_knots) - 2)
    h = np.diff(t_knots)[idx, None]
    u = np.clip((t - t_knots[idx])[:, None] / h, 0.0, 1.0)

    q0, q1 = q_knots[idx], q_knots[idx + 1]
    v0, v1 = h * dq_knots[idx], h * dq_knots[idx + 1]
    a0, a1 = (h * h) * ddq_knots[idx], (h * h) * ddq_knots[idx + 1]

    delta = q1 - q0
    b3 = 10.0 * delta - 6.0 * v0 - 4.0 * v1 - 1.5 * a0 + 0.5 * a1
    b4 = -15.0 * delta + 8.0 * v0 + 7.0 * v1 + 1.5 * a0 - a1
    b5 = 6.0 * delta - 3.0 * (v0 + v1) - 0.5 * (a0 - a1)

    q = q0 + u * (v0 + u * (0.5 * a0 + u * (b3 + u * (b4 + u * b5))))
    q[t < t_knots[0]] = q_knots[0]
    q[t >= t_knots[-1]] = q_knots[-1]
    return q


def _find_or_create_fcurve(anim_holder: Any, data_path: str, array_index: int | None = None):
    """Compatible with both Blender 5.0+/5.3 Slotted Action `Channelbag` and legacy `Action.fcurves`."""
    if array_index is None:
        anim_holder.keyframe_insert(data_path=data_path, frame=1)
        lookup_idx = 0
    else:
        anim_holder.keyframe_insert(data_path=data_path, index=array_index, frame=1)
        lookup_idx = array_index

    ad = anim_holder.animation_data
    act = ad.action
    if hasattr(act, "fcurves"):
        return act.fcurves.find(data_path, index=lookup_idx)

    slot = getattr(ad, "action_slot", None) or (act.slots[0] if len(act.slots) > 0 else None)
    if slot is None:
        raise RuntimeError(f"No ActionSlot created on {anim_holder} for {data_path}")
    cbag = act.layers[0].strips[0].channelbag(slot)
    fc = cbag.fcurves.find(data_path, index=lookup_idx)
    if fc is None:
        raise RuntimeError(f"Failed to locate FCurve {data_path}[{lookup_idx}] in Blender 5.3 Channelbag")
    return fc


def _bulk_set_fcurve_linear(
    anim_holder: Any,
    data_path: str,
    array_index: int | None,
    frames_f64: np.ndarray,
    values_f64: np.ndarray,
) -> None:
    lookup_idx = 0 if array_index is None else array_index
    if anim_holder.animation_data is not None and anim_holder.animation_data.action is not None:
        # Clear any stale curve for this channel if re-running on the same rig
        ad = anim_holder.animation_data
        act = ad.action
        if hasattr(act, "fcurves"):
            old = act.fcurves.find(data_path, index=lookup_idx)
            if old is not None:
                act.fcurves.remove(old)
        elif len(act.layers) > 0 and len(act.slots) > 0:
            slot = getattr(ad, "action_slot", None) or act.slots[0]
            cbag = act.layers[0].strips[0].channelbag(slot)
            if cbag is not None:
                old = cbag.fcurves.find(data_path, index=lookup_idx)
                if old is not None:
                    cbag.fcurves.remove(old)

    fc = _find_or_create_fcurve(anim_holder, data_path, array_index)
    n = len(frames_f64)
    cur_len = len(fc.keyframe_points)
    if cur_len < n:
        fc.keyframe_points.add(n - cur_len)

    co_flat = np.empty(2 * n, dtype=np.float32)
    co_flat[0::2] = frames_f64.astype(np.float32)
    co_flat[1::2] = values_f64.astype(np.float32)
    fc.keyframe_points.foreach_set("co", co_flat)
    for kp in fc.keyframe_points:
        kp.interpolation = "LINEAR"
    fc.update()


def _contiguous_contact_runs(is_contact: np.ndarray) -> list[tuple[int, int]]:
    c = np.asarray(is_contact, dtype=bool).reshape(-1)
    if c.size == 0:
        return []
    padded = np.concatenate(([False], c, [False]))
    starts = np.flatnonzero((~padded[:-1]) & padded[1:])
    ends = np.flatnonzero(padded[:-1] & (~padded[1:]))
    return [(int(s), int(e)) for s, e in zip(starts, ends)]


def _ensure_a4_paper_and_table(
    rig_col,
    T_base_paper: np.ndarray,
    canvas_size_m: tuple[float, float],
):
    import bpy  # type: ignore
    from mathutils import Matrix  # type: ignore

    for old_name in ("A4_Paper_Sheet", "Workbench_Table", "Calligraphy_Ink_Curve"):
        existing = bpy.data.objects.get(old_name)
        if existing is not None:
            bpy.data.objects.remove(existing, do_unlink=True)

    # Workbench plane at Z = -0.002 m so paper sits cleanly on top
    tbl_mesh = bpy.data.meshes.new("Workbench_Table_Mesh")
    tbl_mesh.from_pydata(
        [(-0.20, -0.35, -0.002), (0.60, -0.35, -0.002), (0.60, 0.35, -0.002), (-0.20, 0.35, -0.002)],
        [],
        [(0, 1, 2, 3)],
    )
    tbl_mesh.update()
    tbl_obj = bpy.data.objects.new("Workbench_Table", tbl_mesh)
    rig_col.objects.link(tbl_obj)
    tbl_mat = bpy.data.materials.get("Mat_Workbench") or bpy.data.materials.new("Mat_Workbench")
    tbl_mat.diffuse_color = (0.24, 0.22, 0.20, 1.0)
    tbl_mat.use_nodes = True
    bsdf = tbl_mat.node_tree.nodes.get("Principled BSDF")
    if bsdf is not None:
        bsdf.inputs["Base Color"].default_value = (0.24, 0.22, 0.20, 1.0)
        bsdf.inputs["Roughness"].default_value = 0.65
    tbl_obj.data.materials.append(tbl_mat)

    # Calibrated A4 Paper Sheet in {Paper} local coordinates with UV (0..1, 0..1)
    W_m, H_m = float(canvas_size_m[0]), float(canvas_size_m[1])
    paper_mesh = bpy.data.meshes.new("A4_Paper_Sheet_Mesh")
    paper_mesh.from_pydata(
        [(0.0, 0.0, 0.0), (W_m, 0.0, 0.0), (W_m, H_m, 0.0), (0.0, H_m, 0.0)],
        [],
        [(0, 1, 2, 3)],
    )
    uv_layer = paper_mesh.uv_layers.new(name="UVMap")
    uv_coords = [(0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0)]
    for loop_idx, uv in enumerate(uv_coords):
        uv_layer.data[loop_idx].uv = uv
    paper_mesh.update()

    paper_obj = bpy.data.objects.new("A4_Paper_Sheet", paper_mesh)
    paper_obj.matrix_world = Matrix(T_base_paper.tolist())
    rig_col.objects.link(paper_obj)
    return paper_obj, tbl_obj


def _build_progressive_curve_ink(
    rig_col,
    paper_obj,
    t_s: np.ndarray,
    p_ref_base_m: np.ndarray,
    width_ref_m: np.ndarray,
    is_contact_ref: np.ndarray,
    T_base_paper: np.ndarray,
    fps: int,
) -> tuple[Any, int, int, int]:
    """Create 1 multi-spline 3D Curve + Geometry Nodes time-gate modifier for Calligraphy."""
    import bpy  # type: ignore

    paper_mat = bpy.data.materials.new("Mat_A4_XuanPaper")
    paper_mat.diffuse_color = (0.96, 0.94, 0.89, 1.0)
    paper_mat.use_nodes = True
    p_bsdf = paper_mat.node_tree.nodes.get("Principled BSDF")
    if p_bsdf is not None:
        p_bsdf.inputs["Base Color"].default_value = (0.96, 0.94, 0.89, 1.0)
        p_bsdf.inputs["Roughness"].default_value = 0.82
    paper_obj.data.materials.clear()
    paper_obj.data.materials.append(paper_mat)

    ink_mat = bpy.data.materials.get("Mat_SumiInk_3D") or bpy.data.materials.new("Mat_SumiInk_3D")
    ink_mat.diffuse_color = (0.03, 0.03, 0.04, 1.0)
    ink_mat.use_nodes = True
    i_bsdf = ink_mat.node_tree.nodes.get("Principled BSDF")
    if i_bsdf is not None:
        i_bsdf.inputs["Base Color"].default_value = (0.03, 0.03, 0.04, 1.0)
        i_bsdf.inputs["Roughness"].default_value = 0.28

    R_bp = T_base_paper[:3, :3]
    p0_bp = T_base_paper[:3, 3]
    p_paper_all = (p_ref_base_m - p0_bp) @ R_bp

    runs = _contiguous_contact_runs(is_contact_ref)
    curve_data = bpy.data.curves.new("Calligraphy_Ink_Curve_Data", type="CURVE")
    curve_data.dimensions = "3D"
    curve_data.resolution_u = 2

    total_points = 0
    for s0, s1 in runs:
        pts_p = p_paper_all[s0:s1].copy()
        # Lift centerline slightly (+0.25 mm) along paper normal so 3D brush bead rests cleanly on paper
        pts_p[:, 2] = 0.00025
        pts_w = pts_p @ R_bp.T + p0_bp
        radii = np.maximum(0.5 * width_ref_m[s0:s1], 0.0002)
        times = t_s[s0:s1].copy()

        if len(pts_w) == 1:
            # Ensure single-sample micro-dots have 2 points so CurveToMesh caps them into a 3D bead
            offset_w = R_bp @ np.array([2e-5, 0.0, 0.0], dtype=np.float64)
            pts_w = np.vstack([pts_w[0], pts_w[0] + offset_w])
            radii = np.array([radii[0], radii[0]], dtype=np.float64)
            times = np.array([times[0], times[0]], dtype=np.float64)

        n_pts = len(pts_w)
        total_points += n_pts
        spline = curve_data.splines.new(type="POLY")
        spline.points.add(n_pts - 1)

        co4 = np.ones((n_pts, 4), dtype=np.float32)
        co4[:, :3] = pts_w.astype(np.float32)
        spline.points.foreach_set("co", co4.ravel())
        spline.points.foreach_set("radius", radii.astype(np.float32))
        spline.points.foreach_set("tilt", times.astype(np.float32))

    curve_obj = bpy.data.objects.new("Calligraphy_Ink_Curve", curve_data)
    rig_col.objects.link(curve_obj)

    # Geometry Nodes progressive reveal: keep ONLY control points with `t_contact <= (Frame - 1) / fps`
    old_ng = bpy.data.node_groups.get("ProgressiveInkCurveGN")
    if old_ng is not None:
        bpy.data.node_groups.remove(old_ng)
    ng = bpy.data.node_groups.new(name="ProgressiveInkCurveGN", type="GeometryNodeTree")
    ng.interface.new_socket(name="Geometry", in_out="INPUT", socket_type="NodeSocketGeometry")
    ng.interface.new_socket(name="Geometry", in_out="OUTPUT", socket_type="NodeSocketGeometry")

    n_in = ng.nodes.new("NodeGroupInput")
    n_out = ng.nodes.new("NodeGroupOutput")
    n_time = ng.nodes.new("GeometryNodeInputSceneTime")

    n_sub = ng.nodes.new("ShaderNodeMath")
    n_sub.operation = "SUBTRACT"
    n_sub.inputs[1].default_value = 1.0

    n_div = ng.nodes.new("ShaderNodeMath")
    n_div.operation = "DIVIDE"
    n_div.inputs[1].default_value = float(fps)

    n_eps = ng.nodes.new("ShaderNodeMath")
    n_eps.operation = "ADD"
    n_eps.inputs[1].default_value = 1e-7

    n_tilt = ng.nodes.new("GeometryNodeInputCurveTilt")
    n_cmp = ng.nodes.new("FunctionNodeCompare")
    n_cmp.data_type = "FLOAT"
    n_cmp.operation = "GREATER_THAN"

    n_del = ng.nodes.new("GeometryNodeDeleteGeometry")
    n_del.domain = "POINT"

    n_zero_tilt = ng.nodes.new("GeometryNodeSetCurveTilt")
    n_rad = ng.nodes.new("GeometryNodeInputRadius")
    n_circle = ng.nodes.new("GeometryNodeCurvePrimitiveCircle")
    n_circle.inputs["Resolution"].default_value = 8
    n_circle.inputs["Radius"].default_value = 1.0

    n_c2m = ng.nodes.new("GeometryNodeCurveToMesh")
    n_c2m.inputs["Fill Caps"].default_value = True

    n_mat = ng.nodes.new("GeometryNodeSetMaterial")
    n_mat.inputs["Material"].default_value = ink_mat

    ng.links.new(n_time.outputs["Frame"], n_sub.inputs[0])
    ng.links.new(n_sub.outputs["Value"], n_div.inputs[0])
    ng.links.new(n_div.outputs["Value"], n_eps.inputs[0])
    ng.links.new(n_tilt.outputs["Tilt"], n_cmp.inputs["A"])
    ng.links.new(n_eps.outputs["Value"], n_cmp.inputs["B"])

    ng.links.new(n_in.outputs["Geometry"], n_del.inputs["Geometry"])
    ng.links.new(n_cmp.outputs["Result"], n_del.inputs["Selection"])
    ng.links.new(n_del.outputs["Geometry"], n_zero_tilt.inputs["Curve"])
    ng.links.new(n_zero_tilt.outputs["Curve"], n_c2m.inputs["Curve"])
    ng.links.new(n_circle.outputs["Curve"], n_c2m.inputs["Profile Curve"])
    if "Scale" in n_c2m.inputs:
        ng.links.new(n_rad.outputs["Radius"], n_c2m.inputs["Scale"])
    ng.links.new(n_c2m.outputs["Mesh"], n_mat.inputs["Geometry"])
    ng.links.new(n_mat.outputs["Geometry"], n_out.inputs["Geometry"])

    mod = curve_obj.modifiers.new(name="ProgressiveInkGN", type="NODES")
    mod.node_group = ng

    # Measure peak vertices at final frame
    scene = bpy.context.scene
    prev_frame = scene.frame_current
    scene.frame_set(scene.frame_end)
    deps = bpy.context.evaluated_depsgraph_get()
    eval_obj = curve_obj.evaluated_get(deps)
    eval_mesh = eval_obj.to_mesh()
    peak_vertices = 0 if eval_mesh is None else int(len(eval_mesh.vertices))
    eval_obj.to_mesh_clear()
    scene.frame_set(prev_frame)

    return curve_obj, len(runs), total_points, peak_vertices


def _stamp_progressive_texture_timestamps(
    t_s: np.ndarray,
    p_paper_m: np.ndarray,
    width_ref_m: np.ndarray,
    is_contact_ref: np.ndarray,
    canvas_size_m: tuple[float, float],
    pixels_per_m: int = 5000,
) -> tuple[np.ndarray, int, int]:
    """Accumulate all 250 Hz contact steps into a `(H_tex, W_tex)` bottom-up float32 timestamp map.

    Strictly breaks strokes on every `~is_contact_ref` sample so lifted moves NEVER connect strokes,
    while preserving 1-sample micro-dots that fall wholly between two 60 FPS video frames.
    """
    W_m, H_m = float(canvas_size_m[0]), float(canvas_size_m[1])
    w_px = max(16, int(round(W_m * pixels_per_m)))
    h_px = max(16, int(round(H_m * pixels_per_m)))
    sentinel_t = np.float32(1e9)
    first_ink_time = np.full((h_px, w_px), sentinel_t, dtype=np.float32)

    runs = _contiguous_contact_runs(is_contact_ref)
    if not runs:
        return first_ink_time, 0, 0

    total_contact_pts = int(np.count_nonzero(is_contact_ref))
    xy_px_all = p_paper_m[:, :2] * float(pixels_per_m) - 0.5
    radii_px_all = np.maximum(0.65, 0.5 * width_ref_m * float(pixels_per_m))

    # Group contiguous contact segments into dense sub-stepped pixel centers (<= 0.45 px spacing)
    xs_chunks: list[np.ndarray] = []
    ys_chunks: list[np.ndarray] = []
    ts_chunks: list[np.ndarray] = []
    rs_chunks: list[np.ndarray] = []

    for s0, s1 in runs:
        pts = xy_px_all[s0:s1]
        ts = t_s[s0:s1]
        rs = radii_px_all[s0:s1]

        # Always include the initial contact touchpoint (covers 1-sample micro-dots too!)
        xs_chunks.append(pts[:1, 0])
        ys_chunks.append(pts[:1, 1])
        ts_chunks.append(ts[:1])
        rs_chunks.append(rs[:1])

        if s1 - s0 >= 2:
            p_a = pts[:-1]
            p_b = pts[1:]
            t_b = ts[1:]
            r_b = 0.5 * (rs[:-1] + rs[1:])
            dists = np.hypot(p_b[:, 0] - p_a[:, 0], p_b[:, 1] - p_a[:, 1])
            n_sub = np.maximum(1, np.ceil(dists / 0.45).astype(np.int32))
            max_sub = int(n_sub.max())

            if max_sub == 1:
                xs_chunks.append(p_b[:, 0])
                ys_chunks.append(p_b[:, 1])
                ts_chunks.append(t_b)
                rs_chunks.append(r_b)
            else:
                # Vectorized interpolation across all segments in this stroke
                u_grid = (np.arange(1, max_sub + 1, dtype=np.float64)[None, :]) / n_sub[:, None]
                valid = u_grid <= 1.0 + 1e-9
                u_clamped = np.minimum(u_grid, 1.0)
                sx = (p_a[:, 0:1] + u_clamped * (p_b[:, 0:1] - p_a[:, 0:1]))[valid]
                sy = (p_a[:, 1:2] + u_clamped * (p_b[:, 1:2] - p_a[:, 1:2]))[valid]
                st = np.broadcast_to(t_b[:, None], u_grid.shape)[valid]
                sr = np.broadcast_to(r_b[:, None], u_grid.shape)[valid]
                xs_chunks.append(sx)
                ys_chunks.append(sy)
                ts_chunks.append(st)
                rs_chunks.append(sr)

    cx = np.rint(np.concatenate(xs_chunks)).astype(np.int32)
    cy = np.rint(np.concatenate(ys_chunks)).astype(np.int32)
    ct = np.concatenate(ts_chunks).astype(np.float32)
    cr = np.concatenate(rs_chunks)

    max_r = max(1, int(math.ceil(float(cr.max()))))
    dy_grid, dx_grid = np.mgrid[-max_r : max_r + 1, -max_r : max_r + 1]
    dist_sq = (dx_grid * dx_grid + dy_grid * dy_grid).ravel()
    dx_flat = dx_grid.ravel()
    dy_flat = dy_grid.ravel()

    r_sq = cr * cr
    for dx, dy, d2 in zip(dx_flat.tolist(), dy_flat.tolist(), dist_sq.tolist()):
        active = d2 <= r_sq
        if not np.any(active):
            continue
        px = cx[active] + dx
        py = cy[active] + dy
        pt = ct[active]
        in_bounds = (px >= 0) & (px < w_px) & (py >= 0) & (py < h_px)
        if np.any(in_bounds):
            np.minimum.at(first_ink_time, (py[in_bounds], px[in_bounds]), pt[in_bounds])

    return first_ink_time, len(runs), total_contact_pts


def _build_progressive_texture_ink(
    paper_obj,
    t_s: np.ndarray,
    p_ref_base_m: np.ndarray,
    width_ref_m: np.ndarray,
    is_contact_ref: np.ndarray,
    T_base_paper: np.ndarray,
    canvas_size_m: tuple[float, float],
    frames_f64: np.ndarray,
    frame_times_s: np.ndarray,
) -> tuple[Any, Any, int, int]:
    """Attach a 32-bit float timestamp texture + animated time-threshold shader to `A4_Paper_Sheet`."""
    import bpy  # type: ignore

    R_bp = T_base_paper[:3, :3]
    p0_bp = T_base_paper[:3, 3]
    p_paper_m = (p_ref_base_m - p0_bp) @ R_bp

    first_ink_time, num_strokes, total_points = _stamp_progressive_texture_timestamps(
        t_s=t_s,
        p_paper_m=p_paper_m,
        width_ref_m=width_ref_m,
        is_contact_ref=is_contact_ref,
        canvas_size_m=canvas_size_m,
        pixels_per_m=5000,
    )
    h_px, w_px = first_ink_time.shape

    img_name = "A4_Ink_Timestamp_Map"
    old_img = bpy.data.images.get(img_name)
    if old_img is not None:
        bpy.data.images.remove(old_img)

    tex_img = bpy.data.images.new(
        name=img_name,
        width=w_px,
        height=h_px,
        alpha=False,
        float_buffer=True,
        is_data=True,
    )
    tex_img.colorspace_settings.name = "Non-Color"
    rgba = np.ones((h_px, w_px, 4), dtype=np.float32)
    rgba[..., 0] = first_ink_time
    rgba[..., 1] = first_ink_time
    rgba[..., 2] = first_ink_time
    tex_img.pixels.foreach_set(rgba.ravel())
    tex_img.update()
    tex_img.file_format = "OPEN_EXR"
    tex_img.pack()

    old_mat = bpy.data.materials.get("Mat_A4_ProgressiveTexture")
    if old_mat is not None:
        bpy.data.materials.remove(old_mat)
    mat = bpy.data.materials.new("Mat_A4_ProgressiveTexture")
    mat.use_nodes = True
    nt = mat.node_tree
    nt.nodes.clear()

    n_out = nt.nodes.new("ShaderNodeOutputMaterial")
    n_bsdf = nt.nodes.new("ShaderNodeBsdfPrincipled")
    n_bsdf.inputs["Roughness"].default_value = 0.78

    n_uv = nt.nodes.new("ShaderNodeTexCoord")
    n_tex = nt.nodes.new("ShaderNodeTexImage")
    n_tex.image = tex_img
    n_tex.interpolation = "Closest"
    n_tex.extension = "CLIP"

    n_sep = nt.nodes.new("ShaderNodeSeparateColor")
    n_time_val = nt.nodes.new("ShaderNodeValue")
    n_time_val.name = "u_sim_time_s"
    n_time_val.outputs[0].default_value = 0.0

    # `is_visible_ink = (first_ink_time <= u_sim_time_s + 1e-7)` -> `first_ink_time < u_sim_time_s + 2e-7`
    n_eps = nt.nodes.new("ShaderNodeMath")
    n_eps.operation = "ADD"
    n_eps.inputs[1].default_value = 2e-7

    n_lt = nt.nodes.new("ShaderNodeMath")
    n_lt.operation = "LESS_THAN"

    n_mix = nt.nodes.new("ShaderNodeMix")
    n_mix.data_type = "RGBA"
    n_mix.inputs["A"].default_value = (0.97, 0.96, 0.93, 1.0)  # Clean A4 drawing paper
    n_mix.inputs["B"].default_value = (0.06, 0.06, 0.08, 1.0)  # Fine-liner dark ink

    nt.links.new(n_uv.outputs["UV"], n_tex.inputs["Vector"])
    nt.links.new(n_tex.outputs["Color"], n_sep.inputs["Color"])
    nt.links.new(n_time_val.outputs["Value"], n_eps.inputs[0])
    nt.links.new(n_sep.outputs["Red"], n_lt.inputs[0])
    nt.links.new(n_eps.outputs["Value"], n_lt.inputs[1])
    nt.links.new(n_lt.outputs["Value"], n_mix.inputs["Factor"])
    nt.links.new(n_mix.outputs["Result"], n_bsdf.inputs["Base Color"])
    nt.links.new(n_bsdf.outputs["BSDF"], n_out.inputs["Surface"])

    # Keyframe `u_sim_time_s` on the material node tree across `1 .. frame_end`
    _bulk_set_fcurve_linear(
        nt,
        data_path='nodes["u_sim_time_s"].outputs[0].default_value',
        array_index=None,
        frames_f64=frames_f64,
        values_f64=frame_times_s,
    )

    paper_obj.data.materials.clear()
    paper_obj.data.materials.append(mat)
    return tex_img, mat, num_strokes, total_points


def apply_bundle_animation(
    rig_handles: dict[str, Any],
    bundle_npz_path: Path | str,
    fps: int = 60,
    ink_mode: Literal["progressive_curve", "progressive_texture"] = "progressive_curve",
) -> dict[str, float]:
    """Load `.npz` strictly with `allow_pickle=False`, animate 4 joints, and build progressive ink.

    Returns benchmark dictionary `{"num_strokes", "num_points", "build_time_s", "peak_vertices"}`.
    """
    import bpy  # type: ignore

    if fps <= 0:
        raise ValueError(f"fps must be positive, got {fps}")
    if ink_mode not in ("progressive_curve", "progressive_texture"):
        raise ValueError(f"Unsupported ink_mode: {ink_mode!r}")

    t_start_wall = time.perf_counter()
    npz_file = Path(bundle_npz_path)
    with np.load(npz_file, allow_pickle=False) as archive:
        t_s = np.array(archive["t_s"], dtype=np.float64)
        q_rad = np.array(archive["q_rad"], dtype=np.float64)
        dq_radps = np.array(archive["dq_radps"], dtype=np.float64)
        ddq_radps2 = np.array(archive["ddq_radps2"], dtype=np.float64)
        p_ref_base_m = np.array(archive["p_ref_base_m"], dtype=np.float64)
        width_ref_m = np.array(archive["width_ref_m"], dtype=np.float64)
        is_contact_ref = np.array(archive["is_contact_ref"], dtype=bool)
        T_base_paper = np.array(archive["T_base_paper"], dtype=np.float64)
        canvas_raw = np.array(archive["canvas_size_m"], dtype=np.float64)

    t_end = float(t_s[-1]) if len(t_s) > 0 else 0.0
    n_frames = max(2, int(math.ceil(t_end * float(fps))) + 1)

    scene = bpy.context.scene
    scene.render.fps = int(fps)
    scene.frame_start = 1
    scene.frame_end = n_frames

    frames_f64 = np.arange(1, n_frames + 1, dtype=np.float64)
    frame_times_s = np.clip((frames_f64 - 1.0) / float(fps), 0.0, t_end)

    q_frames = _sample_quintic_hermite_np(t_s, q_rad, dq_radps, ddq_radps2, frame_times_s)
    offsets = np.asarray(rig_handles["theta_offsets_rad"], dtype=np.float64).reshape(4)
    ang_frames = q_frames + offsets[None, :]

    l1_obj, l2_obj, l3_obj, l4_obj = rig_handles["joint_objects"]
    _bulk_set_fcurve_linear(l1_obj, "rotation_euler", 2, frames_f64, ang_frames[:, 0])
    _bulk_set_fcurve_linear(l2_obj, "rotation_euler", 1, frames_f64, -ang_frames[:, 1])
    _bulk_set_fcurve_linear(l3_obj, "rotation_euler", 1, frames_f64, -ang_frames[:, 2])
    _bulk_set_fcurve_linear(l4_obj, "rotation_euler", 1, frames_f64, -ang_frames[:, 3])

    canvas_size_m = (float(canvas_raw[0]), float(canvas_raw[1]))
    paper_obj, tbl_obj = _ensure_a4_paper_and_table(
        rig_handles["collection"],
        T_base_paper,
        canvas_size_m,
    )

    if ink_mode == "progressive_curve":
        curve_obj, num_strokes, num_points, peak_vertices = _build_progressive_curve_ink(
            rig_col=rig_handles["collection"],
            paper_obj=paper_obj,
            t_s=t_s,
            p_ref_base_m=p_ref_base_m,
            width_ref_m=width_ref_m,
            is_contact_ref=is_contact_ref,
            T_base_paper=T_base_paper,
            fps=fps,
        )
        rig_handles["ink_state"] = {
            "mode": "progressive_curve",
            "curve_obj": curve_obj,
            "paper_obj": paper_obj,
            "table_obj": tbl_obj,
            "fps": int(fps),
        }
    else:
        tex_img, mat, num_strokes, num_points = _build_progressive_texture_ink(
            paper_obj=paper_obj,
            t_s=t_s,
            p_ref_base_m=p_ref_base_m,
            width_ref_m=width_ref_m,
            is_contact_ref=is_contact_ref,
            T_base_paper=T_base_paper,
            canvas_size_m=canvas_size_m,
            frames_f64=frames_f64,
            frame_times_s=frame_times_s,
        )
        peak_vertices = int(len(paper_obj.data.vertices))
        rig_handles["ink_state"] = {
            "mode": "progressive_texture",
            "paper_obj": paper_obj,
            "table_obj": tbl_obj,
            "timestamp_image": tex_img,
            "material": mat,
            "fps": int(fps),
        }

    scene.frame_set(1)
    build_time_s = float(time.perf_counter() - t_start_wall)
    return {
        "num_strokes": float(num_strokes),
        "num_points": float(num_points),
        "build_time_s": build_time_s,
        "peak_vertices": float(peak_vertices),
    }


def evaluate_progressive_ink_at_frame(rig_handles: dict[str, Any], frame: int) -> dict[str, Any]:
    """Evaluate visible progressive ink at `frame` through Blender 5.3's live scene/depsgraph."""
    import bpy  # type: ignore

    ink_state = rig_handles.get("ink_state")
    if not isinstance(ink_state, dict):
        raise RuntimeError("No progressive ink loaded on rig_handles; call apply_bundle_animation first")

    scene = bpy.context.scene
    scene.frame_set(int(frame))
    deps = bpy.context.evaluated_depsgraph_get()
    fps = int(ink_state["fps"])
    t_sim = max(0.0, float(frame - 1) / float(fps))

    if ink_state["mode"] == "progressive_curve":
        curve_eval = ink_state["curve_obj"].evaluated_get(deps)
        mesh_eval = curve_eval.to_mesh()
        n_verts = 0 if mesh_eval is None else int(len(mesh_eval.vertices))
        n_polys = 0 if mesh_eval is None else int(len(mesh_eval.polygons))
        curve_eval.to_mesh_clear()
        return {
            "mode": "progressive_curve",
            "frame": int(frame),
            "sim_time_s": t_sim,
            "eval_vertices": n_verts,
            "eval_polygons": n_polys,
        }

    mat_eval = ink_state["material"].evaluated_get(deps)
    t_node = mat_eval.node_tree.nodes["u_sim_time_s"]
    t_shader = float(t_node.outputs[0].default_value)

    tex_img = ink_state["timestamp_image"]
    w_px, h_px = int(tex_img.size[0]), int(tex_img.size[1])
    buf = np.empty(w_px * h_px * 4, dtype=np.float32)
    tex_img.pixels.foreach_get(buf)
    r_map = buf[0::4].reshape(h_px, w_px)
    visible_mask = r_map < (t_shader + 2e-7)
    return {
        "mode": "progressive_texture",
        "frame": int(frame),
        "sim_time_s": t_shader,
        "ink_pixel_count": int(np.count_nonzero(visible_mask)),
        "visible_mask": visible_mask,
    }
