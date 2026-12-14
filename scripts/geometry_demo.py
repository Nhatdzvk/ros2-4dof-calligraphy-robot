"""Draw one A4 preset, or benchmark every preset with --shape all --headless."""

import argparse
import csv
import json
from pathlib import Path
import struct
import time
import zlib

import mujoco as mj
import numpy as np

if __package__:
    from .brush_demo import Brush, show_simulation
    from .trajectory import MAX_ACCEL, MAX_SPEED, SHAPES, make_plan
else:
    from brush_demo import Brush, show_simulation
    from trajectory import MAX_ACCEL, MAX_SPEED, SHAPES, make_plan


def save_ink(path, image):
    """Serialize the actual MuJoCo RGB texture as a lossless PNG."""

    def chunk(tag, data):
        return struct.pack(">I", len(data)) + tag + data + struct.pack(">I", zlib.crc32(tag + data))

    h, w, _ = image.shape
    header = struct.pack(">IIBBBBB", w, h, 8, 2, 0, 0, 0)
    pixels = b"".join(b"\0" + row.tobytes() for row in image)
    path.write_bytes(
        b"\x89PNG\r\n\x1a\n"
        + chunk(b"IHDR", header)
        + chunk(b"IDAT", zlib.compress(pixels))
        + chunk(b"IEND", b"")
    )


def write_csv(path, plan, dt, actual, joints, speeds, accel, torque, force, error, xy_speed):
    columns = ["time_s", "phase"]
    for name in ("ref", "actual"):
        columns.extend(f"{axis}_{name}_m" for axis in "xyz")
    for name, unit in [
        ("q_ref", "rad"),
        ("q", "rad"),
        ("dq_ref", "rad_s"),
        ("dq", "rad_s"),
        ("ddq", "rad_s2"),
        ("tau", "Nm"),
    ]:
        columns.extend(f"{name}{i}_{unit}" for i in range(1, 5))
    columns.extend(
        [
            "contact_force_N",
            "error_xy_mm",
            "error_z_mm",
            "speed_xy_ref_mm_s",
            "speed_xy_actual_mm_s",
        ]
    )
    rows = np.column_stack(
        (plan.xyz, actual, plan.q, joints, plan.dq, speeds, accel, torque, force, error, xy_speed)
    )
    if plan.brush_phase is not None:
        columns.extend(["stroke_id", "brush_phase"])
        stroke_ids = np.cumsum((plan.phase == "lower") & np.r_[True, plan.phase[:-1] != "lower"])
    with path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.writer(stream)
        writer.writerow(columns)
        for i, row in enumerate(rows):
            values = [f"{i*dt:.6f}", plan.phase[i], *(f"{x:.10g}" for x in row)]
            if plan.brush_phase is not None:
                values.extend(
                    [0 if plan.phase[i] == "travel" else stroke_ids[i], plan.brush_phase[i]]
                )
            writer.writerow(values)


def execute(brush, plan, viewer=None, output=None):
    """Run from Home. Sample all signals at the start of the same physics step."""
    m, d = brush.model, brush.data
    dt = m.opt.timestep
    actual = np.empty_like(plan.xyz)
    joints, speeds, accel, torque = (np.empty_like(plan.q) for _ in range(4))
    force = np.zeros(len(plan.q))
    start = time.monotonic()
    for i, (q, velocity) in enumerate(zip(plan.q, plan.dq)):
        joints[i], speeds[i] = d.qpos, d.qvel
        force[i] = brush.step(q, velocity)
        actual[i] = d.site("brush_tip").xpos
        accel[i], torque[i] = d.qacc, d.qfrc_actuator
        if plan.phase[i] == "travel" and force[i] > 0:
            raise RuntimeError(f"Ink during pen-up travel at step {i}")
        if viewer is not None and i % 10 == 0:
            if not viewer.is_running():
                return None
            brush.refresh(viewer)
            time.sleep(max(0, start + d.time - time.monotonic()))
    mj.mj_forward(m, d)
    delta = (actual - plan.xyz) * 1000
    error = np.column_stack((np.linalg.norm(delta[:, :2], axis=1), delta[:, 2]))
    drawing = plan.phase == "draw"
    xy = error[drawing, 0]
    # Differentiate the whole record so distinct strokes are never bridged.
    xy_speed = np.column_stack(
        [
            1000 * np.linalg.norm(np.gradient(path[:, :2], dt, axis=0), axis=1)
            for path in (plan.xyz, actual)
        ]
    )
    summary = {
        "duration_s": round(len(plan.q) * dt, 6),
        "draw_duration_s": round(float(drawing.sum() * dt), 6),
        "strokes": int(np.count_nonzero(drawing & ~np.r_[False, drawing[:-1]])),
        "xy_rmse_mm": float(np.sqrt(np.mean(xy**2))),
        "xy_max_mm": float(xy.max()),
        "contact_fraction": float(np.mean(force[drawing] > 0)),
        "mean_force_N": float(force[drawing].mean()),
        "peak_speed_rad_s": float(np.abs(speeds).max()),
        "peak_accel_rad_s2": float(np.abs(accel).max()),
        "ink_pixels": int((brush.image[:, :, 0] < 255).sum()),
    }
    summary["passed"] = bool(
        summary["xy_rmse_mm"] < 0.5
        and summary["xy_max_mm"] < 1.0
        and summary["contact_fraction"] >= 0.99
        and summary["ink_pixels"] > 0
        and summary["peak_speed_rad_s"] <= MAX_SPEED
        and summary["peak_accel_rad_s2"] <= MAX_ACCEL
        and brush.arm.check_joint_limits(joints).all()
        and np.all(np.abs(torque) <= m.actuator_forcerange[:, 1] + 1e-8)
        and d.ncon == 0
        and np.linalg.norm(d.site("brush_tip").xpos - brush.home) < 1e-4
    )
    if plan.brush_phase is not None:
        starts = np.flatnonzero(drawing & ~np.r_[False, drawing[:-1]])
        stops = np.flatnonzero(drawing & ~np.r_[drawing[1:], False]) + 1
        summary["per_stroke"] = [
            {
                "stroke_id": number,
                "draw_s": round((int(end) - int(start)) * dt, 6),
                "xy_rmse_mm": float(np.sqrt(np.mean(error[start:end, 0] ** 2))),
                "contact_fraction": float(np.mean(force[start:end] > 0)),
                "force_range_N": [float(force[start:end].min()), float(force[start:end].max())],
            }
            for number, (start, end) in enumerate(zip(starts, stops), 1)
        ]
        summary["passed"] &= all(
            s["contact_fraction"] >= 0.99 and s["xy_rmse_mm"] < 0.5 for s in summary["per_stroke"]
        )
    if output is not None:
        output.parent.mkdir(exist_ok=True, parents=True)
        write_csv(
            output.with_suffix(".csv"),
            plan,
            dt,
            actual,
            joints,
            speeds,
            accel,
            torque,
            force,
            error,
            xy_speed,
        )
        save_ink(output.with_suffix(".png"), brush.image)
    return summary


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--shape", choices=(*SHAPES, "all"), default="circle")
    parser.add_argument("--headless", action="store_true", help="Run without a viewer")
    parser.add_argument("--output", type=Path, help="Directory for CSV, PNG and JSON results")
    args = parser.parse_args()
    shapes = SHAPES if args.shape == "all" else [args.shape]
    reports = {}
    for name in shapes:
        brush = Brush()
        plan = make_plan(brush, name)
        output = args.output / name if args.output is not None else None
        if args.headless:
            result = execute(brush, plan, output=output)
        else:
            result = show_simulation(brush, lambda view: execute(brush, plan, view, output))
        if result is None:
            return
        reports[name] = result
    report = json.dumps(reports, indent=2)
    if args.headless:
        print(report)
    if args.output is not None:
        (args.output / f"{args.shape}.json").write_text(report + "\n", encoding="utf-8")
    if not all(r["passed"] for r in reports.values()):
        raise SystemExit(1)


if __name__ == "__main__":
    main()
