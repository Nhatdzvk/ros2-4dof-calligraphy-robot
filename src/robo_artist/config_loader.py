"""Typed YAML configuration loaders for robot, workspace, brush/pen, and portrait pipelines."""

from __future__ import annotations

import math
from pathlib import Path
from typing import Any, Mapping
import numpy as np
import yaml

from robo_artist.contracts import (
    JOINT_NAMES_4DOF,
    BrushConfig,
    DHLink4R,
    InertialSpec,
    MeshSpec,
    PenConfig,
    PortraitConfig,
    RobotConfig4R,
)


def load_yaml_dict(path: Path | str) -> dict[str, Any]:
    file_path = Path(path)
    with file_path.open("r", encoding="utf-8") as fh:
        data = yaml.safe_load(fh)
    if not isinstance(data, dict):
        raise ValueError(f"Expected YAML mapping at {file_path}, got {type(data).__name__}")
    return data


def _parse_angle_rad(mapping: Mapping[str, Any], rad_key: str, deg_key: str, default_rad: float = 0.0) -> float:
    if rad_key in mapping:
        return float(mapping[rad_key])
    if deg_key in mapping:
        return math.radians(float(mapping[deg_key]))
    return float(default_rad)


def _parse_inertial(data: Mapping[str, Any]) -> InertialSpec:
    com = tuple(float(v) for v in data["com_xyz_m"])
    if "ixx_iyy_izz_ixy_ixz_iyz" in data:
        inertia6 = tuple(float(v) for v in data["ixx_iyy_izz_ixy_ixz_iyz"])
    else:
        inertia6 = (
            float(data["ixx"]),
            float(data["iyy"]),
            float(data["izz"]),
            float(data.get("ixy", 0.0)),
            float(data.get("ixz", 0.0)),
            float(data.get("iyz", 0.0)),
        )
    return InertialSpec(
        mass_kg=float(data["mass_kg"]),
        com_xyz_m=(com[0], com[1], com[2]),
        ixx_iyy_izz_ixy_ixz_iyz=(
            inertia6[0],
            inertia6[1],
            inertia6[2],
            inertia6[3],
            inertia6[4],
            inertia6[5],
        ),
    )


def _parse_mesh(data: Mapping[str, Any]) -> MeshSpec:
    scale_raw = data.get("scale_xyz", [0.001, 0.001, 0.001])
    bmin_raw = data.get("bbox_min_mm", [0.0, 0.0, 0.0])
    bmax_raw = data.get("bbox_max_mm", [0.0, 0.0, 0.0])
    return MeshSpec(
        rel_path=str(data["rel_path"]),
        scale_xyz=(float(scale_raw[0]), float(scale_raw[1]), float(scale_raw[2])),
        sha256=str(data.get("sha256", "")),
        bbox_min_mm=(float(bmin_raw[0]), float(bmin_raw[1]), float(bmin_raw[2])),
        bbox_max_mm=(float(bmax_raw[0]), float(bmax_raw[1]), float(bmax_raw[2])),
    )


def parse_robot_config(data: Mapping[str, Any]) -> RobotConfig4R:
    links_raw = data.get("links")
    if not isinstance(links_raw, list) or len(links_raw) != 4:
        raise ValueError("Robot YAML must define a 'links' list of length 4")

    parsed_links: list[DHLink4R] = []
    for idx, lk in enumerate(links_raw):
        jname = str(lk.get("joint_name", JOINT_NAMES_4DOF[idx]))
        parsed_links.append(
            DHLink4R(
                joint_name=jname,
                d_m=float(lk["d_m"]),
                theta_offset_rad=_parse_angle_rad(lk, "theta_offset_rad", "theta_offset_deg", 0.0),
                a_m=float(lk["a_m"]),
                alpha_rad=_parse_angle_rad(lk, "alpha_rad", "alpha_deg", 0.0),
                q_min_rad=_parse_angle_rad(lk, "q_min_rad", "q_min_deg"),
                q_max_rad=_parse_angle_rad(lk, "q_max_rad", "q_max_deg"),
                dq_max_radps=float(lk["dq_max_radps"]),
                ddq_max_radps2=float(lk["ddq_max_radps2"]),
                inertial=_parse_inertial(lk["inertial"]),
                mesh=_parse_mesh(lk["mesh"]),
            )
        )

    if "q_home_rad" in data:
        q_home = np.asarray(data["q_home_rad"], dtype=np.float64)
    elif "q_home_deg" in data:
        q_home = np.deg2rad(np.asarray(data["q_home_deg"], dtype=np.float64))
    else:
        q_home = np.zeros(4, dtype=np.float64)

    return RobotConfig4R(
        name=str(data.get("name", "cobot_4dof_ur5_style")),
        base_mesh=_parse_mesh(data["base_mesh"]),
        base_inertial=_parse_inertial(data["base_inertial"]),
        links=(parsed_links[0], parsed_links[1], parsed_links[2], parsed_links[3]),
        flange_to_tcp_x_m=float(data["flange_to_tcp_x_m"]),
        q_home_rad=q_home,
        pos_tol_m=float(data.get("pos_tol_m", 5e-5)),
        pitch_tol_rad=float(data.get("pitch_tol_rad", 1e-3)),
        sing_sigma_min=float(data.get("sing_sigma_min", 0.015)),
    )


def load_robot_config(path: Path | str) -> RobotConfig4R:
    return parse_robot_config(load_yaml_dict(path))


def load_paper_workspace_spec(
    path: Path | str,
    preset: str = "flat_0deg",
) -> tuple[np.ndarray, np.ndarray, np.ndarray, tuple[float, float], float]:
    """Load 3 calibration points `(p0, px, py)` in Base meters, `canvas_size_m`, and `safe_z_m`."""
    data = load_yaml_dict(path)
    canvas_raw = data.get("canvas_size_m", [0.210, 0.297])
    canvas_size_m = (float(canvas_raw[0]), float(canvas_raw[1]))
    safe_z_m = float(data.get("safe_z_m", 0.015))

    presets = data.get("presets", {})
    block = presets[preset] if preset in presets else data
    p0 = np.asarray(block["p0_base_m"], dtype=np.float64)
    px = np.asarray(block["px_base_m"], dtype=np.float64)
    py = np.asarray(block["py_base_m"], dtype=np.float64)
    if p0.shape != (3,) or px.shape != (3,) or py.shape != (3,):
        raise ValueError("Paper workspace p0_base_m, px_base_m, py_base_m must each have 3 floats")
    return p0, px, py, canvas_size_m, safe_z_m


def load_brush_and_pen_config(path: Path | str) -> tuple[BrushConfig, PenConfig]:
    data = load_yaml_dict(path)
    b_raw = data.get("brush", {})
    p_raw = data.get("pen", {})
    return BrushConfig(**b_raw), PenConfig(**p_raw)


def load_portrait_config(path: Path | str, preset: str | None = None) -> PortraitConfig:
    data = load_yaml_dict(path)
    base = dict(data.get("defaults", data))
    presets = base.pop("presets", data.get("presets", {}))
    if preset is not None and isinstance(presets, Mapping) and preset in presets:
        base.update(presets[preset])
    if "hatch_levels" in base:
        base["hatch_levels"] = tuple(int(v) for v in base["hatch_levels"])
    if "hatch_angles_deg" in base:
        base["hatch_angles_deg"] = tuple(float(v) for v in base["hatch_angles_deg"])
    if "hatch_spacings_mm" in base:
        base["hatch_spacings_mm"] = tuple(float(v) for v in base["hatch_spacings_mm"])
    return PortraitConfig(**base)
