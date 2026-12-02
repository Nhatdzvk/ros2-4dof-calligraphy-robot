"""Automated Blender 5.3 Simulation & Stage Gate 2 Verifier.

Can be executed in two ways:
1. Directly inside Blender 5.3's embedded Python (even from a CWD outside the repository):
   `blender --background --factory-startup --python scripts/run_blender_sim.py -- --repo-root <path>`
2. From standard Python on Windows: auto-discovers `blender.exe` and runs in an external temp CWD.
"""

from __future__ import annotations

import argparse
import json
import math
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
from typing import Any
import numpy as np

SCRIPT_PATH = Path(__file__).resolve()
DEFAULT_REPO_ROOT = SCRIPT_PATH.parents[1]


def find_blender_executable() -> Path | None:
    env_bin = os.environ.get("BLENDER_BIN")
    if env_bin and Path(env_bin).is_file():
        return Path(env_bin)

    which_bin = shutil.which("blender")
    if which_bin and Path(which_bin).is_file():
        return Path(which_bin)

    candidates = [
        Path(r"D:\blender.exe"),
        Path(r"C:\Program Files\Blender Foundation\Blender 5.3\blender.exe"),
        Path(r"C:\Program Files\Blender Foundation\Blender 5.2\blender.exe"),
        Path(r"C:\Program Files\Blender Foundation\Blender 5.1\blender.exe"),
        Path(r"C:\Program Files\Blender Foundation\Blender 5.0\blender.exe"),
    ]
    for cand in candidates:
        if cand.is_file():
            return cand
    return None


def _build_robot_config_from_minimal_yaml(yaml_data: dict[str, Any]):
    """Construct `RobotConfig4R` using ONLY `contracts.py` + `numpy` (no `PyYAML` needed in Blender)."""
    from robo_artist.contracts import DHLink4R, InertialSpec, JOINT_NAMES_4DOF, MeshSpec, RobotConfig4R

    def to_inertial(d: dict[str, Any]) -> InertialSpec:
        com = tuple(float(v) for v in d["com_xyz_m"])
        t6 = tuple(float(v) for v in d["ixx_iyy_izz_ixy_ixz_iyz"])
        return InertialSpec(
            mass_kg=float(d["mass_kg"]),
            com_xyz_m=(com[0], com[1], com[2]),
            ixx_iyy_izz_ixy_ixz_iyz=(t6[0], t6[1], t6[2], t6[3], t6[4], t6[5]),
        )

    def to_mesh(d: dict[str, Any]) -> MeshSpec:
        sc = tuple(float(v) for v in d.get("scale_xyz", [0.001, 0.001, 0.001]))
        b0 = tuple(float(v) for v in d.get("bbox_min_mm", [0.0, 0.0, 0.0]))
        b1 = tuple(float(v) for v in d.get("bbox_max_mm", [0.0, 0.0, 0.0]))
        return MeshSpec(
            rel_path=str(d["rel_path"]),
            scale_xyz=(sc[0], sc[1], sc[2]),
            sha256=str(d.get("sha256", "")),
            bbox_min_mm=(b0[0], b0[1], b0[2]),
            bbox_max_mm=(b1[0], b1[1], b1[2]),
        )

    def ang(d: dict[str, Any], rk: str, dk: str, default: float = 0.0) -> float:
        if rk in d:
            return float(d[rk])
        if dk in d:
            return math.radians(float(d[dk]))
        return default

    links = []
    for idx, lk in enumerate(yaml_data["links"]):
        links.append(
            DHLink4R(
                joint_name=str(lk.get("joint_name", JOINT_NAMES_4DOF[idx])),
                d_m=float(lk["d_m"]),
                theta_offset_rad=ang(lk, "theta_offset_rad", "theta_offset_deg", 0.0),
                a_m=float(lk["a_m"]),
                alpha_rad=ang(lk, "alpha_rad", "alpha_deg", 0.0),
                q_min_rad=ang(lk, "q_min_rad", "q_min_deg"),
                q_max_rad=ang(lk, "q_max_rad", "q_max_deg"),
                dq_max_radps=float(lk["dq_max_radps"]),
                ddq_max_radps2=float(lk["ddq_max_radps2"]),
                inertial=to_inertial(lk["inertial"]),
                mesh=to_mesh(lk["mesh"]),
            )
        )

    q_home = (
        np.asarray(yaml_data["q_home_rad"], dtype=np.float64)
        if "q_home_rad" in yaml_data
        else np.deg2rad(np.asarray(yaml_data.get("q_home_deg", [0.0, 45.0, -90.0, -45.0]), dtype=np.float64))
    )
    return RobotConfig4R(
        name=str(yaml_data.get("name", "cobot_4dof_ur5_style")),
        base_mesh=to_mesh(yaml_data["base_mesh"]),
        base_inertial=to_inertial(yaml_data["base_inertial"]),
        links=(links[0], links[1], links[2], links[3]),
        flange_to_tcp_x_m=float(yaml_data["flange_to_tcp_x_m"]),
        q_home_rad=q_home,
    )


def _create_synthetic_1200_stroke_microdot_bundle(tmp_npz: Path, q_home: np.ndarray) -> dict[str, Any]:
    """Synthesize a 1,200-stroke 250 Hz bundle containing a 1-sample micro-dot between 60 FPS frames 2 & 3.

    At 60 FPS:
    - Frame 1 -> t = 0.000000 s
    - Frame 2 -> t = 0.016667 s
    - Micro-dot stroke #0 at sample k = 6 -> t = 0.024000 s (wholly inside (Frame 2, Frame 3)!)
      placed at Paper (0.020 m, 0.025 m, -0.0003 m), followed by lifted air travel (`is_contact = False`)
      to stroke #1 starting at sample k = 15 -> t = 0.060000 s (Frame 5) at Paper (0.180 m, 0.250 m)!
    - Followed by 1,198 short strokes across the A4 sheet (total 1,200 strokes).
    """
    dt_s = 0.004
    # 1,200 strokes * 5 samples (3 contact + 2 air) + 20 header samples = ~6,020 samples
    n_strokes_tail = 1199
    k_total = 15 + n_strokes_tail * 5
    t_s = np.arange(k_total, dtype=np.float64) * dt_s
    q_rad = np.broadcast_to(q_home.reshape(1, 4), (k_total, 4)).copy()
    dq_radps = np.zeros((k_total, 4), dtype=np.float64)
    ddq_radps2 = np.zeros((k_total, 4), dtype=np.float64)

    T_base_paper = np.eye(4, dtype=np.float64)
    T_base_paper[:3, 3] = [0.175, -0.1485, 0.0]

    p_paper = np.zeros((k_total, 3), dtype=np.float64)
    p_paper[:, 2] = 0.012
    is_contact = np.zeros(k_total, dtype=bool)
    width_ref = np.zeros(k_total, dtype=np.float64)

    # Stroke 0: isolated 1-sample micro-dot at k = 6 (t = 0.024 s, strictly between Frame 2 and Frame 3)
    dot_xy = np.array([0.020, 0.025], dtype=np.float64)
    p_paper[6] = [dot_xy[0], dot_xy[1], -0.0003]
    is_contact[6] = True
    width_ref[6] = 0.0008

    # Air samples k = 7..14 linearly move toward Stroke 1 at (0.180, 0.250) with z = +0.012 m (lifted!)
    next_xy = np.array([0.180, 0.250], dtype=np.float64)
    for k in range(7, 15):
        alpha = (k - 6) / 9.0
        xy = (1.0 - alpha) * dot_xy + alpha * next_xy
        p_paper[k] = [xy[0], xy[1], 0.012]

    # Stroke 1 at k = 15..17 (t = 0.060 .. 0.068 s) at (0.180, 0.250)
    for j in range(3):
        p_paper[15 + j] = [next_xy[0] + 0.0004 * j, next_xy[1], -0.0003]
        is_contact[15 + j] = True
        width_ref[15 + j] = 0.0006

    # Remaining 1,198 strokes distributed on a tidy grid across A4
    cursor = 20
    for s_idx in range(1, n_strokes_tail):
        col = s_idx % 30
        row = s_idx // 30
        x0 = 0.040 + col * 0.0045
        y0 = 0.050 + row * 0.0048
        for j in range(3):
            p_paper[cursor + j] = [x0 + 0.0005 * j, y0, -0.0003]
            is_contact[cursor + j] = True
            width_ref[cursor + j] = 0.0005
        # 2 lifted air samples
        p_paper[cursor + 3] = [x0 + 0.001, y0, 0.012]
        p_paper[cursor + 4] = [x0 + 0.002, y0, 0.012]
        cursor += 5

    p_base = p_paper @ T_base_paper[:3, :3].T + T_base_paper[:3, 3]
    pitch_ref = np.full(k_total, -0.5 * math.pi, dtype=np.float64)

    np.savez_compressed(
        tmp_npz,
        dt_s=np.asarray(dt_s, dtype=np.float64),
        t_s=t_s,
        q_rad=q_rad,
        dq_radps=dq_radps,
        ddq_radps2=ddq_radps2,
        p_ref_base_m=p_base,
        pitch_ref_rad=pitch_ref,
        width_ref_m=width_ref,
        is_contact_ref=is_contact,
        p0_base_m=T_base_paper[:3, 3],
        px_base_m=T_base_paper[:3, 3] + np.array([0.210, 0.0, 0.0]),
        py_base_m=T_base_paper[:3, 3] + np.array([0.0, 0.297, 0.0]),
        T_base_paper=T_base_paper,
        canvas_size_m=np.array([0.210, 0.297], dtype=np.float64),
        safe_z_m=np.asarray(0.012, dtype=np.float64),
    )
    return {
        "dot_xy_m": dot_xy.tolist(),
        "next_xy_m": next_xy.tolist(),
        "midpoint_xy_m": (0.5 * (dot_xy + next_xy)).tolist(),
    }


def _setup_studio_camera_lights_and_viewport(shading_mode: str = "SOLID") -> None:
    import bpy  # type: ignore

    scene = bpy.context.scene
    for default_name in ("Camera", "Light"):
        old_default = bpy.data.objects.get(default_name)
        if old_default is not None:
            bpy.data.objects.remove(old_default, do_unlink=True)

    for helper_name in ("StudioCamTarget", "StudioCam", "StudioKeyLight", "StudioFillLight"):
        old_h = bpy.data.objects.get(helper_name)
        if old_h is not None:
            bpy.data.objects.remove(old_h, do_unlink=True)

    target_emp = bpy.data.objects.new("StudioCamTarget", None)
    target_emp.location = (0.24, 0.00, 0.11)
    bpy.context.scene.collection.objects.link(target_emp)

    cam_data = bpy.data.cameras.new("StudioCam")
    cam_data.lens = 36.0
    cam_obj = bpy.data.objects.new("StudioCam", cam_data)
    bpy.context.scene.collection.objects.link(cam_obj)
    cam_obj.location = (0.64, -0.56, 0.44)
    track = cam_obj.constraints.new(type="TRACK_TO")
    track.target = target_emp
    track.track_axis = "TRACK_NEGATIVE_Z"
    track.up_axis = "UP_Y"
    scene.camera = cam_obj

    key_data = bpy.data.lights.new("StudioKeyLight", type="SUN")
    key_data.energy = 3.2
    key_obj = bpy.data.objects.new("StudioKeyLight", key_data)
    bpy.context.scene.collection.objects.link(key_obj)
    key_obj.rotation_euler = (math.radians(38.0), math.radians(15.0), math.radians(32.0))

    fill_data = bpy.data.lights.new("StudioFillLight", type="AREA")
    fill_data.energy = 35.0
    fill_data.size = 0.8
    fill_obj = bpy.data.objects.new("StudioFillLight", fill_data)
    bpy.context.scene.collection.objects.link(fill_obj)
    fill_obj.location = (0.25, -0.45, 0.65)

    scene.display.shading.light = "STUDIO"
    scene.display.shading.color_type = "MATERIAL"
    scene.display.shading.show_cavity = True
    scene.display.shading.show_shadows = True
    if scene.world is not None and scene.world.node_tree is not None:
        bg = scene.world.node_tree.nodes.get("Background")
        if bg is not None:
            bg.inputs[0].default_value = (0.88, 0.90, 0.93, 1.0)
            bg.inputs[1].default_value = 0.9

    for screen in bpy.data.screens:
        for area in screen.areas:
            if area.type == "VIEW_3D":
                for space in area.spaces:
                    if space.type == "VIEW_3D":
                        space.shading.type = shading_mode
                        if shading_mode == "SOLID":
                            space.shading.color_type = "MATERIAL"
                            space.shading.show_cavity = True
                        if space.region_3d is not None:
                            space.region_3d.view_perspective = "CAMERA"


def _run_inside_blender(
    repo_root: Path,
    render_preview_path: Path | None = None,
    json_out_path: Path | None = None,
    save_blend_dir: Path | None = None,
) -> dict[str, Any]:
    import bpy  # type: ignore

    if str(repo_root / "src") not in sys.path:
        sys.path.insert(0, str(repo_root / "src"))

    from robo_artist.blender_sim import (
        apply_bundle_animation,
        build_blender_4dof_rig,
        evaluate_progressive_ink_at_frame,
        load_robot_yaml_minimal,
        verify_blender_mesh_tip_fk,
    )
    from robo_artist.robotics.dh_model import forward_kinematics

    # 1. Build 4-DOF rig from the 5 proximal STL meshes
    yaml_data = load_robot_yaml_minimal(repo_root / "configs" / "robot_4dof_dh.yaml")
    robot_cfg = _build_robot_config_from_minimal_yaml(yaml_data)
    rig = build_blender_4dof_rig(repo_root / "assets" / "meshes", yaml_data)

    # 2. 50-pose FK audit (home + single-joint isolated rotations + 45 random combined poses with q1 != 0)
    rng = np.random.default_rng(20260608)
    lows = np.array([lk.q_min_rad for lk in robot_cfg.links], dtype=np.float64)
    highs = np.array([lk.q_max_rad for lk in robot_cfg.links], dtype=np.float64)

    test_poses = [
        robot_cfg.q_home_rad.copy(),
        np.array([0.65, 0.0, -0.5, 0.0]),
        np.array([0.0, 0.85, -0.5, 0.0]),
        np.array([0.0, 0.35, -1.45, 0.0]),
        np.array([0.0, 0.35, -0.95, 0.75]),
    ]
    for _ in range(45):
        q_rand = rng.uniform(lows, highs)
        if abs(q_rand[0]) < 0.15:
            q_rand[0] = 0.45
        test_poses.append(q_rand)
    test_q = np.asarray(test_poses, dtype=np.float64)

    exp_tips = np.empty((len(test_q), 3), dtype=np.float64)
    exp_axes = np.empty((len(test_q), 3), dtype=np.float64)
    for idx, q in enumerate(test_q):
        _, tcp, _, _ = forward_kinematics(q, robot_cfg)
        exp_tips[idx] = tcp[:3, 3]
        exp_axes[idx] = tcp[:3, 0]

    max_fk_err_m = verify_blender_mesh_tip_fk(rig, test_q, exp_tips, exp_axes, tol_pos_m=1e-5, tol_axis=1e-5)

    # 3. Calligraphy "Tâm" progressive multi-spline 3D Curve audit
    cal_npz = repo_root / "assets" / "bundles_verified" / "calligraphy_tam.npz"
    cal_bench = apply_bundle_animation(rig, cal_npz, fps=60, ink_mode="progressive_curve")
    scene = bpy.context.scene
    cal_f1 = evaluate_progressive_ink_at_frame(rig, 1)
    cal_fmid = evaluate_progressive_ink_at_frame(rig, max(2, scene.frame_end // 2))
    cal_fend = evaluate_progressive_ink_at_frame(rig, scene.frame_end)
    if not (0 == cal_f1["eval_vertices"] < cal_fmid["eval_vertices"] < cal_fend["eval_vertices"]):
        raise AssertionError(
            f"Calligraphy progressive_curve failed monotone non-leaking check: "
            f"f1={cal_f1['eval_vertices']}, fmid={cal_fmid['eval_vertices']}, fend={cal_fend['eval_vertices']}"
        )

    if render_preview_path is not None or save_blend_dir is not None:
        _setup_studio_camera_lights_and_viewport(shading_mode="SOLID")

    if render_preview_path is not None:
        render_preview_path.parent.mkdir(parents=True, exist_ok=True)
        # Render near end of stroke #8 where brush is actively touching "Tâm" on A4 paper
        scene.frame_set(max(1, scene.frame_end - 18))
        scene.render.engine = "BLENDER_WORKBENCH"
        scene.render.resolution_x = 1280
        scene.render.resolution_y = 720
        scene.render.filepath = str(render_preview_path)
        bpy.ops.render.render(write_still=True)

    if save_blend_dir is not None:
        save_blend_dir.mkdir(parents=True, exist_ok=True)
        scene.frame_set(1)
        cal_blend = save_blend_dir / "demo_calligraphy_tam_blender53.blend"
        bpy.ops.wm.save_as_mainfile(filepath=str(cal_blend.resolve()), compress=True)

    # 4. Portrait progressive A4 texture audit on `portrait_demo.npz`
    por_npz = repo_root / "assets" / "bundles_verified" / "portrait_demo.npz"
    por_bench = apply_bundle_animation(rig, por_npz, fps=60, ink_mode="progressive_texture")
    por_f1 = evaluate_progressive_ink_at_frame(rig, 1)
    por_fmid = evaluate_progressive_ink_at_frame(rig, max(2, scene.frame_end // 2))
    por_fend = evaluate_progressive_ink_at_frame(rig, scene.frame_end)
    if not (0 == por_f1["ink_pixel_count"] < por_fmid["ink_pixel_count"] < por_fend["ink_pixel_count"]):
        raise AssertionError(
            f"Portrait progressive_texture failed monotone non-leaking check: "
            f"f1={por_f1['ink_pixel_count']}, fmid={por_fmid['ink_pixel_count']}, fend={por_fend['ink_pixel_count']}"
        )

    if save_blend_dir is not None:
        scene.render.engine = "BLENDER_EEVEE"
        _setup_studio_camera_lights_and_viewport(shading_mode="RENDERED")
        scene.frame_set(1)
        por_blend = save_blend_dir / "demo_portrait_blender53.blend"
        bpy.ops.wm.save_as_mainfile(filepath=str(por_blend.resolve()), compress=True)

    # 5. 1,200-stroke comparative benchmark + sub-frame micro-dot & non-bridging check (`DEBATE.md` Sec 4)
    with tempfile.TemporaryDirectory() as tmp_dir:
        syn_npz = Path(tmp_dir) / "synthetic_1200_microdot.npz"
        syn_meta = _create_synthetic_1200_stroke_microdot_bundle(syn_npz, robot_cfg.q_home_rad)

        bench_1200_curve = apply_bundle_animation(rig, syn_npz, fps=60, ink_mode="progressive_curve")
        bench_1200_tex = apply_bundle_animation(rig, syn_npz, fps=60, ink_mode="progressive_texture")

        # Frame 2 (t = 0.0167 s): BEFORE micro-dot at t = 0.024 s -> 0 pixels
        st_f2 = evaluate_progressive_ink_at_frame(rig, 2)
        # Frame 3 (t = 0.0333 s): AFTER micro-dot at t = 0.024 s, BEFORE stroke #1 at t = 0.060 s
        st_f3 = evaluate_progressive_ink_at_frame(rig, 3)
        # Frame 6 (t = 0.0833 s): AFTER stroke #1 at (0.180, 0.250), check midpoint is STILL empty!
        st_f6 = evaluate_progressive_ink_at_frame(rig, 6)

        mask_f3 = st_f3["visible_mask"]
        mask_f6 = st_f6["visible_mask"]
        ppm = 5000.0
        dot_px = (int(round(syn_meta["dot_xy_m"][0] * ppm)), int(round(syn_meta["dot_xy_m"][1] * ppm)))
        nxt_px = (int(round(syn_meta["next_xy_m"][0] * ppm)), int(round(syn_meta["next_xy_m"][1] * ppm)))
        mid_px = (int(round(syn_meta["midpoint_xy_m"][0] * ppm)), int(round(syn_meta["midpoint_xy_m"][1] * ppm)))

        def patch_has_ink(mask: np.ndarray, xy_px: tuple[int, int], pad: int = 4) -> bool:
            cx, cy = xy_px
            return bool(np.any(mask[max(0, cy - pad) : cy + pad + 1, max(0, cx - pad) : cx + pad + 1]))

        microdot_ok = (
            st_f2["ink_pixel_count"] == 0
            and st_f3["ink_pixel_count"] > 0
            and patch_has_ink(mask_f3, dot_px)
            and (not patch_has_ink(mask_f3, nxt_px))
            and patch_has_ink(mask_f6, nxt_px)
            and (not patch_has_ink(mask_f6, mid_px))
        )
        if not microdot_ok:
            raise AssertionError("Sub-frame micro-dot or pen-lift non-bridging check failed in Blender 5.3")

    # Verify zero heavy external C-extension leakage inside Blender's Python
    leaked_modules = [m for m in ("scipy", "cv2", "PIL", "rclpy") if m in sys.modules]
    if leaked_modules:
        raise AssertionError(f"Forbidden external modules imported inside Blender Python: {leaked_modules}")

    report: dict[str, Any] = {
        "blender_version": bpy.app.version_string,
        "cwd_during_run": os.getcwd(),
        "outside_repo_cwd": Path(os.getcwd()).resolve() != repo_root.resolve(),
        "leaked_external_modules": leaked_modules,
        "fk_50pose_max_err_mm": max_fk_err_m * 1000.0,
        "calligraphy_progressive_curve": {
            **cal_bench,
            "frame1_verts": cal_f1["eval_vertices"],
            "framemid_verts": cal_fmid["eval_vertices"],
            "frameend_verts": cal_fend["eval_vertices"],
        },
        "portrait_progressive_texture": {
            **por_bench,
            "frame1_ink_px": por_f1["ink_pixel_count"],
            "framemid_ink_px": por_fmid["ink_pixel_count"],
            "frameend_ink_px": por_fend["ink_pixel_count"],
        },
        "benchmark_1200_strokes": {
            "progressive_curve": bench_1200_curve,
            "progressive_texture": bench_1200_tex,
            "microdot_and_non_bridging_passed": microdot_ok,
        },
    }
    if json_out_path is not None:
        json_out_path.parent.mkdir(parents=True, exist_ok=True)
        json_out_path.write_text(json.dumps(report, indent=2), encoding="utf-8")

    print("BLENDER_SIM_AUDIT_JSON_BEGIN")
    print(json.dumps(report, indent=2))
    print("BLENDER_SIM_AUDIT_JSON_END")
    return report


def run_blender_audit_from_host(
    repo_root: Path = DEFAULT_REPO_ROOT,
    blender_bin: Path | None = None,
    render_preview_path: Path | None = None,
    json_out_path: Path | None = None,
) -> dict[str, Any]:
    exe = blender_bin or find_blender_executable()
    if exe is None:
        raise FileNotFoundError("Could not locate Blender 5.3 executable (`blender.exe` or `BLENDER_BIN`)")

    with tempfile.TemporaryDirectory() as external_cwd:
        out_json = json_out_path or (Path(external_cwd) / "blender_audit_result.json")
        cmd = [
            str(exe),
            "--background",
            "--factory-startup",
            "--python-exit-code",
            "1",
            "--python",
            str(SCRIPT_PATH),
            "--",
            "--repo-root",
            str(repo_root.resolve()),
            "--json-out",
            str(out_json),
        ]
        if render_preview_path is not None:
            cmd.extend(["--render-preview", str(render_preview_path.resolve())])

        proc = subprocess.run(
            cmd,
            cwd=external_cwd,
            capture_output=True,
            text=True,
            check=False,
        )
        if proc.returncode != 0 or not out_json.is_file():
            raise RuntimeError(
                f"Blender 5.3 headless audit failed (exit={proc.returncode}):\n"
                f"STDOUT:\n{proc.stdout}\nSTDERR:\n{proc.stderr}"
            )
        return json.loads(out_json.read_text(encoding="utf-8"))


def _parse_cli_args() -> argparse.Namespace:
    argv = sys.argv[sys.argv.index("--") + 1 :] if "--" in sys.argv else sys.argv[1:]
    parser = argparse.ArgumentParser(description="Run Blender 5.3 4-DOF FK and Progressive Ink audit.")
    parser.add_argument("--repo-root", type=Path, default=DEFAULT_REPO_ROOT)
    parser.add_argument("--blender-bin", type=Path, default=None)
    parser.add_argument("--render-preview", type=Path, default=None)
    parser.add_argument("--save-blend-dir", type=Path, default=None)
    parser.add_argument("--json-out", type=Path, default=None)
    return parser.parse_args(argv)


def main() -> None:
    args = _parse_cli_args()
    try:
        import bpy  # type: ignore  # noqa: F401

        in_blender = True
    except ImportError:
        in_blender = False

    if in_blender:
        _run_inside_blender(
            repo_root=args.repo_root.resolve(),
            render_preview_path=args.render_preview,
            json_out_path=args.json_out,
            save_blend_dir=args.save_blend_dir,
        )
    else:
        report = run_blender_audit_from_host(
            repo_root=args.repo_root.resolve(),
            blender_bin=args.blender_bin,
            render_preview_path=args.render_preview,
            json_out_path=args.json_out,
        )
        print(json.dumps(report, indent=2))


if __name__ == "__main__":
    main()
