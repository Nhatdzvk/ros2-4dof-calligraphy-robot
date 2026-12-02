"""Pickle-free cross-platform bundle serializer between Windows/Blender 5.3 and Linux/ROS2 Humble.

Guarantees:
- `.npz` archive contains strictly numeric NumPy arrays (`float64`, `bool_`), loaded with `allow_pickle=False`.
- `.json` sidecar stores structured `StrokePlan`, `PaperFrameCalibration`, and segment metadata.
"""

from __future__ import annotations

from dataclasses import asdict
import json
from pathlib import Path
from typing import Any
import numpy as np

from robo_artist.contracts import (
    ArtMode,
    JointTrajectory,
    OrderProvenance,
    PaperFrameCalibration,
    Stroke3D,
    StrokeKind,
    StrokePlan,
    TrajectorySegmentMeta,
    WaypointPaper3D,
)


def _resolve_bundle_pair(bundle_path: Path | str) -> tuple[Path, Path]:
    p = Path(bundle_path)
    if p.suffix.lower() == ".npz":
        return p, p.with_suffix(".json")
    if p.suffix.lower() == ".json":
        return p.with_suffix(".npz"), p
    return p.with_suffix(".npz"), p.with_suffix(".json")


def save_trajectory_bundle(
    bundle_dir: Path | str,
    name: str,
    plan: StrokePlan,
    paper_cal: PaperFrameCalibration,
    traj: JointTrajectory,
) -> Path:
    """Save `StrokePlan` + `PaperFrameCalibration` + `JointTrajectory` as `<name>.npz` + `<name>.json`."""
    out_dir = Path(bundle_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    stem = Path(name).stem
    npz_path = out_dir / f"{stem}.npz"
    json_path = out_dir / f"{stem}.json"

    np.savez_compressed(
        npz_path,
        dt_s=np.asarray(traj.dt_s, dtype=np.float64),
        t_s=np.asarray(traj.t_s, dtype=np.float64),
        q_rad=np.asarray(traj.q_rad, dtype=np.float64),
        dq_radps=np.asarray(traj.dq_radps, dtype=np.float64),
        ddq_radps2=np.asarray(traj.ddq_radps2, dtype=np.float64),
        p_ref_base_m=np.asarray(traj.p_ref_base_m, dtype=np.float64),
        pitch_ref_rad=np.asarray(traj.pitch_ref_rad, dtype=np.float64),
        width_ref_m=np.asarray(traj.width_ref_m, dtype=np.float64),
        is_contact_ref=np.asarray(traj.is_contact_ref, dtype=np.bool_),
        p0_base_m=np.asarray(paper_cal.p0_base_m, dtype=np.float64),
        px_base_m=np.asarray(paper_cal.px_base_m, dtype=np.float64),
        py_base_m=np.asarray(paper_cal.py_base_m, dtype=np.float64),
        T_base_paper=np.asarray(paper_cal.T_base_paper, dtype=np.float64),
        canvas_size_m=np.asarray(plan.canvas_size_m, dtype=np.float64),
        safe_z_m=np.asarray(plan.safe_z_m, dtype=np.float64),
    )

    payload: dict[str, Any] = {
        "schema_version": 1,
        "joint_names": list(traj.joint_names),
        "dt_s": float(traj.dt_s),
        "segments": [asdict(seg) for seg in traj.segments],
        "paper_calibration": {
            "p0_base_m": paper_cal.p0_base_m.tolist(),
            "px_base_m": paper_cal.px_base_m.tolist(),
            "py_base_m": paper_cal.py_base_m.tolist(),
            "T_base_paper": paper_cal.T_base_paper.tolist(),
        },
        "stroke_plan": {
            "plan_id": plan.plan_id,
            "mode": plan.mode.value,
            "provenance": plan.provenance.value,
            "canvas_size_m": [float(plan.canvas_size_m[0]), float(plan.canvas_size_m[1])],
            "safe_z_m": float(plan.safe_z_m),
            "metadata": plan.metadata,
            "strokes": [
                {
                    "stroke_id": st.stroke_id,
                    "kind": st.kind.value,
                    "waypoints": [asdict(wp) for wp in st.waypoints],
                }
                for st in plan.strokes
            ],
        },
    }
    with json_path.open("w", encoding="utf-8") as fh:
        json.dump(payload, fh, indent=2, ensure_ascii=False)

    return npz_path


def load_trajectory_bundle_arrays(npz_path: Path | str) -> dict[str, np.ndarray]:
    """Load pure numeric arrays with `allow_pickle=False` (safe inside Blender's embedded Python)."""
    resolved_npz, _ = _resolve_bundle_pair(npz_path)
    with np.load(resolved_npz, allow_pickle=False) as archive:
        return {key: np.array(archive[key], copy=True) for key in archive.files}


def load_trajectory_bundle(
    bundle_path: Path | str,
) -> tuple[StrokePlan, PaperFrameCalibration, JointTrajectory]:
    """Reconstruct `(StrokePlan, PaperFrameCalibration, JointTrajectory)` from `<stem>.npz` + `<stem>.json`."""
    npz_path, json_path = _resolve_bundle_pair(bundle_path)
    arrays = load_trajectory_bundle_arrays(npz_path)
    with json_path.open("r", encoding="utf-8") as fh:
        meta = json.load(fh)

    sp_raw = meta["stroke_plan"]
    strokes = tuple(
        Stroke3D(
            stroke_id=int(st["stroke_id"]),
            kind=StrokeKind(st["kind"]),
            waypoints=tuple(WaypointPaper3D(**wp) for wp in st["waypoints"]),
        )
        for st in sp_raw["strokes"]
    )
    plan = StrokePlan(
        plan_id=str(sp_raw["plan_id"]),
        mode=ArtMode(sp_raw["mode"]),
        provenance=OrderProvenance(sp_raw["provenance"]),
        canvas_size_m=(float(sp_raw["canvas_size_m"][0]), float(sp_raw["canvas_size_m"][1])),
        safe_z_m=float(sp_raw["safe_z_m"]),
        strokes=strokes,
        metadata=dict(sp_raw.get("metadata", {})),
    )

    paper_cal = PaperFrameCalibration(
        p0_base_m=arrays["p0_base_m"],
        px_base_m=arrays["px_base_m"],
        py_base_m=arrays["py_base_m"],
        T_base_paper=arrays["T_base_paper"],
    )

    jnames_raw = meta["joint_names"]
    if len(jnames_raw) != 4:
        raise ValueError(f"Expected 4 joint_names in bundle metadata, got {jnames_raw}")
    segments = tuple(TrajectorySegmentMeta(**seg) for seg in meta.get("segments", []))

    traj = JointTrajectory(
        joint_names=(str(jnames_raw[0]), str(jnames_raw[1]), str(jnames_raw[2]), str(jnames_raw[3])),
        dt_s=float(arrays["dt_s"]),
        t_s=arrays["t_s"],
        q_rad=arrays["q_rad"],
        dq_radps=arrays["dq_radps"],
        ddq_radps2=arrays["ddq_radps2"],
        p_ref_base_m=arrays["p_ref_base_m"],
        pitch_ref_rad=arrays["pitch_ref_rad"],
        width_ref_m=arrays["width_ref_m"],
        is_contact_ref=arrays["is_contact_ref"],
        segments=segments,
    )
    return plan, paper_cal, traj
