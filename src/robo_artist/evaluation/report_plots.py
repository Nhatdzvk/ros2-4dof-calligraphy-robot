"""Publication-grade Matplotlib figures (.png + .pdf) for the Robotics course report & viva."""

from __future__ import annotations

from pathlib import Path
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from robo_artist.contracts import (
    CanvasFeasibilityReport,
    ExecutionReport,
    JointTrajectory,
    RawArtwork2D,
    RobotConfig4R,
)


def _save_pair(fig: plt.Figure, stem_path: Path) -> list[Path]:
    png_path = stem_path.with_suffix(".png")
    pdf_path = stem_path.with_suffix(".pdf")
    fig.savefig(png_path, dpi=240, bbox_inches="tight")
    fig.savefig(pdf_path, bbox_inches="tight")
    plt.close(fig)
    return [png_path, pdf_path]


def _plot_workspace_manipulability(
    feas_report: CanvasFeasibilityReport,
    tilted_report: CanvasFeasibilityReport | None,
    out_dir: Path,
) -> list[Path]:
    u_mm = feas_report.grid_uv_m[..., 0] * 1000.0
    v_mm = feas_report.grid_uv_m[..., 1] * 1000.0

    if tilted_report is not None:
        fig, axes = plt.subplots(1, 2, figsize=(11.5, 5.2), constrained_layout=True)
        panels = [
            (axes[0], feas_report, "Flat Easel (0 deg) - Yoshikawa mu(q)"),
            (axes[1], tilted_report, "Tilted Easel (20 deg) - Yoshikawa mu(q)"),
        ]
        for ax, rep, title in panels:
            uu = rep.grid_uv_m[..., 0] * 1000.0
            vv = rep.grid_uv_m[..., 1] * 1000.0
            pcm = ax.pcolormesh(uu, vv, rep.manipulability_map, shading="auto", cmap="viridis")
            fig.colorbar(pcm, ax=ax, label="Manipulability index mu(q)")
            unreach_y, unreach_x = np.nonzero(~rep.reachable_mask)
            if len(unreach_x) > 0:
                ax.scatter(uu[unreach_y, unreach_x], vv[unreach_y, unreach_x], c="red", marker="x", s=28, label="Unreachable")
                ax.legend(loc="upper right")
            ax.set_title(f"{title}\nReachable: {100.0 * np.mean(rep.reachable_mask):.1f}% | min sigma={rep.min_sigma_map.min():.4f}")
            ax.set_xlabel("Paper X_p [mm]")
            ax.set_ylabel("Paper Y_p [mm]")
            ax.set_aspect("equal", adjustable="box")
    else:
        fig, axes = plt.subplots(1, 2, figsize=(11.5, 5.2), constrained_layout=True)
        pcm0 = axes[0].pcolormesh(u_mm, v_mm, feas_report.manipulability_map, shading="auto", cmap="viridis")
        fig.colorbar(pcm0, ax=axes[0], label="Yoshikawa mu(q)")
        axes[0].set_title(f"A4 Manipulability mu(q) (Reachable: {100.0 * np.mean(feas_report.reachable_mask):.1f}%)")
        axes[0].set_xlabel("Paper X_p [mm]")
        axes[0].set_ylabel("Paper Y_p [mm]")
        axes[0].set_aspect("equal", adjustable="box")

        pcm1 = axes[1].pcolormesh(u_mm, v_mm, feas_report.min_sigma_map, shading="auto", cmap="magma")
        fig.colorbar(pcm1, ax=axes[1], label="Min Singular Value sigma_min(J)")
        axes[1].set_title(f"Minimum Singular Value sigma_min(J) (min={feas_report.min_sigma_map.min():.4f})")
        axes[1].set_xlabel("Paper X_p [mm]")
        axes[1].set_ylabel("Paper Y_p [mm]")
        axes[1].set_aspect("equal", adjustable="box")

    return _save_pair(fig, out_dir / "fig01_workspace_manipulability")


def _plot_joint_profiles(
    traj: JointTrajectory,
    robot_cfg: RobotConfig4R | None,
    out_dir: Path,
) -> list[Path]:
    fig, axes = plt.subplots(3, 1, figsize=(11.5, 8.2), sharex=True, constrained_layout=True)
    colors = ["#1f77b4", "#d62728", "#2ca02c", "#9467bd"]
    t = traj.t_s
    q_deg = np.rad2deg(traj.q_rad)

    for j in range(4):
        lbl = traj.joint_names[j]
        axes[0].plot(t, q_deg[:, j], color=colors[j], lw=1.3, label=lbl)
        axes[1].plot(t, traj.dq_radps[:, j], color=colors[j], lw=1.1, label=lbl)
        axes[2].plot(t, traj.ddq_radps2[:, j], color=colors[j], lw=1.0, label=lbl)

    if robot_cfg is not None:
        dq_lim = max(lk.dq_max_radps for lk in robot_cfg.links)
        ddq_lim = max(lk.ddq_max_radps2 for lk in robot_cfg.links)
        axes[1].axhline(dq_lim, color="black", ls="--", lw=0.9, alpha=0.65, label="+/- dq_max")
        axes[1].axhline(-dq_lim, color="black", ls="--", lw=0.9, alpha=0.65)
        axes[2].axhline(ddq_lim, color="black", ls="--", lw=0.9, alpha=0.65, label="+/- ddq_max")
        axes[2].axhline(-ddq_lim, color="black", ls="--", lw=0.9, alpha=0.65)

    axes[0].set_ylabel("Joint Angle [deg]")
    axes[0].set_title("4-DOF Trajectory Profiles at 250 Hz (Rest-to-Rest Quintic + Time-Stretched)")
    axes[0].grid(True, alpha=0.25)
    axes[0].legend(loc="upper right", ncol=4, fontsize=9)

    axes[1].set_ylabel("Velocity [rad/s]")
    axes[1].grid(True, alpha=0.25)
    axes[1].legend(loc="upper right", ncol=5, fontsize=8)

    axes[2].set_ylabel("Acceleration [rad/s^2]")
    axes[2].set_xlabel("Time t [s]")
    axes[2].grid(True, alpha=0.25)
    axes[2].legend(loc="upper right", ncol=5, fontsize=8)

    return _save_pair(fig, out_dir / "fig02_joint_kinematic_profiles")


def _draw_artwork_air_path(ax: plt.Axes, artwork: RawArtwork2D, air_color: str, title: str) -> float:
    origin = np.array([0.0, 0.0], dtype=np.float64)
    cur = origin.copy()
    air_mm = 0.0
    for st in artwork.strokes:
        if not st.points:
            continue
        xy = np.array([[p.x_mm, p.y_mm] for p in st.points], dtype=np.float64)
        air_mm += float(np.linalg.norm(xy[0] - cur))
        ax.plot([cur[0], xy[0, 0]], [cur[1], xy[0, 1]], color=air_color, ls="--", lw=0.55, alpha=0.55)
        ax.plot(xy[:, 0], xy[:, 1], color="#111111", lw=0.95)
        cur = xy[-1]
    ax.set_xlim(0.0, artwork.width_mm)
    ax.set_ylim(0.0, artwork.height_mm)
    ax.set_aspect("equal", adjustable="box")
    ax.set_xlabel("Paper X_p [mm]")
    ax.set_ylabel("Paper Y_p [mm]")
    ax.set_title(f"{title}\nAir Travel = {air_mm:.1f} mm ({len(artwork.strokes)} strokes)")
    ax.grid(True, alpha=0.2)
    return air_mm


def _plot_tsp_comparison(
    exec_report: ExecutionReport,
    raw_before: RawArtwork2D | None,
    raw_after: RawArtwork2D | None,
    out_dir: Path,
) -> list[Path]:
    if raw_before is not None and raw_after is not None:
        fig, axes = plt.subplots(1, 2, figsize=(11.0, 5.8), constrained_layout=True)
        b_mm = _draw_artwork_air_path(axes[0], raw_before, "#d62728", "Before Optimization (Unordered)")
        a_mm = _draw_artwork_air_path(axes[1], raw_after, "#00897b", "After Bidirectional NN + 2-Opt TSP")
        red_pct = 100.0 * (b_mm - a_mm) / max(b_mm, 1e-9)
        fig.suptitle(f"Stroke Ordering Optimization: Air Travel Reduced by {red_pct:.1f}%", fontsize=12, fontweight="bold")
    else:
        fig, ax = plt.subplots(figsize=(6.5, 4.2), constrained_layout=True)
        bars = ["Draw Distance [m]", "Air Travel [m]"]
        vals = [exec_report.draw_distance_m, exec_report.air_travel_distance_m]
        ax.bar(bars, vals, color=["#1b5e20", "#0277bd"], width=0.5)
        ax.set_ylabel("Distance [m]")
        ax.set_title(
            f"Execution Path Breakdown ({exec_report.plan_id})\n"
            f"TSP Air Reduction: {exec_report.tsp_reduction_pct:.1f}% | Strokes: {exec_report.num_strokes}"
        )
        ax.grid(True, axis="y", alpha=0.25)

    return _save_pair(fig, out_dir / "fig03_tsp_air_travel_comparison")


def _plot_method_comparisons(
    cart_traj: JointTrajectory,
    joint_traj: JointTrajectory | None,
    dls_traj: JointTrajectory | None,
    out_dir: Path,
) -> list[Path]:
    fig, axes = plt.subplots(1, 2, figsize=(11.8, 4.8), constrained_layout=True)

    # Panel A: Cartesian vs Joint-space interpolation path fidelity
    axes[0].plot(
        cart_traj.p_ref_base_m[:, 0] * 1000.0,
        cart_traj.p_ref_base_m[:, 2] * 1000.0,
        color="#1f77b4",
        lw=1.5,
        label="Cartesian Task-Space Interp",
    )
    if joint_traj is not None:
        axes[0].plot(
            joint_traj.p_ref_base_m[:, 0] * 1000.0,
            joint_traj.p_ref_base_m[:, 2] * 1000.0,
            color="#e65100",
            ls="--",
            lw=1.3,
            label="Joint-Space Quintic Interp",
        )
    axes[0].set_xlabel("Base X [mm]")
    axes[0].set_ylabel("Base Z [mm]")
    axes[0].set_title("Cartesian vs. Joint-Space Interpolation (Sagitta Check)")
    axes[0].grid(True, alpha=0.25)
    axes[0].legend(loc="best")

    # Panel B: Analytical 4R IK vs Damped Least Squares (DLS) IK
    if dls_traj is not None and len(dls_traj.q_rad) == len(cart_traj.q_rad):
        diff_mrad = np.linalg.norm(cart_traj.q_rad - dls_traj.q_rad, axis=1) * 1000.0
        axes[1].plot(cart_traj.t_s, diff_mrad, color="#6a1b9a", lw=1.3)
        axes[1].set_xlabel("Time t [s]")
        axes[1].set_ylabel("||q_analytical - q_DLS||_2 [mrad]")
        axes[1].set_title(f"Analytical Elbow-Up vs. DLS IK (max diff = {diff_mrad.max():.4f} mrad)")
        axes[1].grid(True, alpha=0.25)
    else:
        width_mm = cart_traj.width_ref_m * 1000.0
        axes[1].plot(cart_traj.t_s, width_mm, color="#2e7d32", lw=1.3)
        axes[1].set_xlabel("Time t [s]")
        axes[1].set_ylabel("Target Brush Width w(t) [mm]")
        axes[1].set_title("Dynamic Conical Brush Width Modulation w(Delta_z)")
        axes[1].grid(True, alpha=0.25)

    return _save_pair(fig, out_dir / "fig04_interpolation_and_ik_comparison")


def _plot_master_ink_summary(
    exec_report: ExecutionReport,
    master_ink_u8: np.ndarray | None,
    out_dir: Path,
) -> list[Path]:
    fig, axes = plt.subplots(1, 2, figsize=(10.5, 5.8), constrained_layout=True)

    if master_ink_u8 is not None:
        axes[0].imshow(
            master_ink_u8,
            cmap="gray",
            vmin=0,
            vmax=255,
            extent=[0.0, 210.0, 0.0, 297.0],
        )
        axes[0].set_title(f"VirtualInkCanvas Master Output ({master_ink_u8.shape[1]}x{master_ink_u8.shape[0]} px)")
        axes[0].set_xlabel("Paper X_p [mm]")
        axes[0].set_ylabel("Paper Y_p [mm]")
    else:
        axes[0].text(0.5, 0.5, "No Master Ink Raster Supplied", ha="center", va="center")
        axes[0].set_axis_off()

    axes[1].set_axis_off()
    iou_str = f"{exec_report.stroke_iou:.3f}" if exec_report.stroke_iou is not None else "N/A"
    rows = [
        ["Plan ID", str(exec_report.plan_id)],
        ["Art Mode", exec_report.mode.value],
        ["Total Duration", f"{exec_report.total_duration_s:.2f} s"],
        ["Stroke Count", f"{exec_report.num_strokes}"],
        ["Pen-Down Count", f"{exec_report.pen_down_count}"],
        ["Draw Path Length", f"{exec_report.draw_distance_m:.3f} m"],
        ["Air Travel Length", f"{exec_report.air_travel_distance_m:.3f} m"],
        ["TSP Air Reduction", f"{exec_report.tsp_reduction_pct:.1f} %"],
        ["Tracking RMSE", f"{exec_report.tracking_rmse_mm:.4f} mm"],
        ["Tracking Max Error", f"{exec_report.tracking_max_err_mm:.4f} mm"],
        ["Stroke IoU", iou_str],
    ]
    tbl = axes[1].table(
        cellText=rows,
        colLabels=["Metric", "Value"],
        loc="center",
        cellLoc="left",
        colWidths=[0.52, 0.42],
    )
    tbl.auto_set_font_size(False)
    tbl.set_fontsize(10)
    tbl.scale(1.0, 1.45)
    axes[1].set_title("Quantitative Execution Summary", fontweight="bold")

    return _save_pair(fig, out_dir / "fig05_virtual_canvas_master_ink")


def generate_all_report_figures(
    exec_report: ExecutionReport,
    feas_report: CanvasFeasibilityReport,
    out_dir: Path | str,
    *,
    traj: JointTrajectory | None = None,
    robot_cfg: RobotConfig4R | None = None,
    master_ink_u8: np.ndarray | None = None,
    tilted_feas_report: CanvasFeasibilityReport | None = None,
    raw_before_tsp: RawArtwork2D | None = None,
    raw_after_tsp: RawArtwork2D | None = None,
    joint_interp_traj: JointTrajectory | None = None,
    dls_ik_traj: JointTrajectory | None = None,
) -> list[Path]:
    """Export publication-quality report figures (`.png` + `.pdf`) into `out_dir`."""
    target_dir = Path(out_dir)
    target_dir.mkdir(parents=True, exist_ok=True)
    generated: list[Path] = []

    generated.extend(_plot_workspace_manipulability(feas_report, tilted_feas_report, target_dir))
    if traj is not None:
        generated.extend(_plot_joint_profiles(traj, robot_cfg, target_dir))
        generated.extend(_plot_method_comparisons(traj, joint_interp_traj, dls_ik_traj, target_dir))
    generated.extend(_plot_tsp_comparison(exec_report, raw_before_tsp, raw_after_tsp, target_dir))
    generated.extend(_plot_master_ink_summary(exec_report, master_ink_u8, target_dir))
    return generated
