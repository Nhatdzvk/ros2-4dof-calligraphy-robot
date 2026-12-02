"""Pre-push portability, safety, syntax, and repository hygiene gate before pushing to GitHub.

Verifies Stage Gate 1 & Stage Gate 2 invariants on Windows before `git push` -> Linux Ubuntu 22.04:
1. 5 `.STL` SHA-256 hashes, bounding boxes, URDF/MJCF sync, and exact filename case (`os.listdir`).
2. Python >= 3.10 AST syntax & zero Python 3.11+-only stdlib constructs (`StrEnum`, `typing.Self`).
3. Verified bundles (`assets/bundles_verified/*.npz`) load with `allow_pickle=False`, obey mechanical
   joint/rate limits, and pass `audit_trajectory_clearance` (`is_collision_free == True`).
4. `.gitignore` rules and repository file sizes prevent `.blend` / `.mp4` / binary bloat on GitHub.
"""

from __future__ import annotations

import argparse
import ast
import json
from pathlib import Path
import sys
from typing import Any
import numpy as np

REPO_ROOT = Path(__file__).resolve().parents[1]
if str(REPO_ROOT / "src") not in sys.path:
    sys.path.insert(0, str(REPO_ROOT / "src"))

from robo_artist.bundle_io import load_trajectory_bundle, load_trajectory_bundle_arrays
from robo_artist.config_loader import load_robot_config
from robo_artist.portability import validate_repo_portability
from robo_artist.robotics.clearance import audit_trajectory_clearance

MAX_TRACKED_FILE_BYTES = 25 * 1024 * 1024  # 25 MB ceiling per tracked repo file
REQUIRED_BUNDLES = ("calligraphy_tam", "portrait_demo")
IGNORED_SCAN_DIRS = {
    ".git",
    ".venv",
    "__pycache__",
    ".pytest_cache",
    ".ruff_cache",
    "outputs",
    "build",
    "dist",
    "install",
    "log",
}


def check_python310_compatibility(repo_root: Path) -> list[str]:
    """Ensure every `.py` file parses cleanly and avoids Python 3.11+ exclusive stdlib symbols."""
    errors: list[str] = []
    scan_roots = [
        repo_root / "src",
        repo_root / "scripts",
        repo_root / "tests",
        repo_root / "ros2_ws",
    ]
    py311_banned_imports = {
        ("enum", "StrEnum"),
        ("typing", "Self"),
        ("typing", "Never"),
        ("typing", "LiteralString"),
    }

    for base in scan_roots:
        if not base.exists():
            continue
        for py_file in base.rglob("*.py"):
            if any(part in IGNORED_SCAN_DIRS for part in py_file.parts):
                continue
            rel = py_file.relative_to(repo_root)
            try:
                source = py_file.read_text(encoding="utf-8")
                tree = ast.parse(source, filename=str(rel))
            except (OSError, SyntaxError, UnicodeDecodeError) as exc:
                errors.append(f"Syntax/encoding error in {rel}: {exc}")
                continue

            for node in ast.walk(tree):
                if isinstance(node, ast.ImportFrom) and node.module:
                    for alias in node.names:
                        if (node.module, alias.name) in py311_banned_imports:
                            errors.append(
                                f"Python 3.10 incompatible import `{node.module}.{alias.name}` in {rel}:{node.lineno}"
                            )
                elif isinstance(node, ast.Import):
                    for alias in node.names:
                        if alias.name == "tomllib":
                            errors.append(
                                f"Python 3.11+ `tomllib` imported directly in {rel}:{node.lineno} (breaks Ubuntu 22.04 Py3.10)"
                            )
    return errors


def check_gitignore_and_bloat(repo_root: Path) -> list[str]:
    """Check `.gitignore` patterns and ensure no unignored `.blend`/`.mp4` or >25 MB files exist."""
    errors: list[str] = []
    gitignore = repo_root / ".gitignore"
    if not gitignore.is_file():
        return ["Missing .gitignore at repository root"]

    gi_text = gitignore.read_text(encoding="utf-8")
    for pattern in (".venv/", "*.blend", "*.mp4", "outputs/", "ros2_ws/build/"):
        if pattern not in gi_text:
            errors.append(f"Missing required ignore pattern {pattern!r} in .gitignore")

    for path in repo_root.rglob("*"):
        rel_parts = path.relative_to(repo_root).parts
        if any(p in IGNORED_SCAN_DIRS for p in rel_parts):
            continue
        if not path.is_file():
            continue
        rel_str = "/".join(rel_parts)
        if path.suffix.lower() in {".blend", ".blend1", ".mp4", ".avi"}:
            errors.append(f"Heavy media/scene artifact should not live in tracked tree: {rel_str}")
        size_b = path.stat().st_size
        if size_b > MAX_TRACKED_FILE_BYTES:
            errors.append(
                f"File exceeds {MAX_TRACKED_FILE_BYTES // (1024 * 1024)} MB Git limit: "
                f"{rel_str} ({size_b / (1024 * 1024):.2f} MB)"
            )
    return errors


def check_verified_bundles(
    repo_root: Path,
    robot_cfg,
    run_clearance: bool = True,
) -> tuple[list[str], dict[str, Any]]:
    errors: list[str] = []
    bundle_stats: dict[str, Any] = {}
    bundles_dir = repo_root / "assets" / "bundles_verified"
    mesh_dir = repo_root / "assets" / "meshes"

    q_min = np.array([lk.q_min_rad for lk in robot_cfg.links], dtype=np.float64)
    q_max = np.array([lk.q_max_rad for lk in robot_cfg.links], dtype=np.float64)
    dq_max = np.array([lk.dq_max_radps for lk in robot_cfg.links], dtype=np.float64)
    ddq_max = np.array([lk.ddq_max_radps2 for lk in robot_cfg.links], dtype=np.float64)

    for stem in REQUIRED_BUNDLES:
        npz_path = bundles_dir / f"{stem}.npz"
        json_path = bundles_dir / f"{stem}.json"
        if not npz_path.is_file() or not json_path.is_file():
            errors.append(f"Missing verified bundle pair for {stem!r} in assets/bundles_verified/")
            continue

        try:
            arrays = load_trajectory_bundle_arrays(npz_path)
            plan, paper_cal, traj = load_trajectory_bundle(npz_path)
        except Exception as exc:
            errors.append(f"Failed loading {stem} with allow_pickle=False: {exc}")
            continue

        if np.any(traj.q_rad < q_min - 1e-6) or np.any(traj.q_rad > q_max + 1e-6):
            errors.append(f"Joint position limit exceeded in {stem}")
        if np.any(np.abs(traj.dq_radps) > dq_max + 1e-5):
            errors.append(f"Joint velocity limit exceeded in {stem}")
        if np.any(np.abs(traj.ddq_radps2) > ddq_max + 1e-4):
            errors.append(f"Joint acceleration limit exceeded in {stem}")

        stat_entry: dict[str, Any] = {
            "num_samples": int(len(arrays["t_s"])),
            "duration_s": float(traj.t_s[-1]),
            "num_strokes": int(len(plan.strokes)),
            "npz_bytes": int(npz_path.stat().st_size),
        }

        if run_clearance:
            audit = audit_trajectory_clearance(
                traj,
                robot_cfg,
                mesh_dir=mesh_dir,
                table_z_m=0.0,
                paper_cal=paper_cal,
            )
            stat_entry["is_collision_free"] = audit.is_collision_free
            stat_entry["min_clearance_mm"] = audit.min_clearance_mm
            stat_entry["worst_pair"] = list(audit.worst_pair)
            if not audit.is_collision_free:
                errors.append(
                    f"Clearance audit failed on {stem}: min_clearance={audit.min_clearance_mm:.3f} mm "
                    f"at t={audit.worst_time_s:.3f}s ({audit.worst_pair})"
                )

        bundle_stats[stem] = stat_entry

    return errors, bundle_stats


def run_pre_push_checks(repo_root: Path = REPO_ROOT, run_clearance: bool = True) -> dict[str, Any]:
    root = Path(repo_root).resolve()
    errors: list[str] = []

    robot_yaml = root / "configs" / "robot_4dof_dh.yaml"
    urdf_rel = Path("assets/urdf/arm_4dof_calligraphy.urdf")
    mjcf_rel = Path("assets/mjcf/arm_4dof_calligraphy.xml")

    robot_cfg = load_robot_config(robot_yaml)
    portability_errors = validate_repo_portability(root, robot_cfg, urdf_rel, mjcf_rel)
    errors.extend(portability_errors)

    py310_errors = check_python310_compatibility(root)
    errors.extend(py310_errors)

    hygiene_errors = check_gitignore_and_bloat(root)
    errors.extend(hygiene_errors)

    bundle_errors, bundle_stats = check_verified_bundles(root, robot_cfg, run_clearance=run_clearance)
    errors.extend(bundle_errors)

    for required_doc in ("docs/MATH_FORMULATION.md", "docs/VIVA_QA_GUIDE.md"):
        doc_p = root / required_doc
        if not doc_p.is_file() or doc_p.stat().st_size < 500:
            errors.append(f"Missing or incomplete documentation file: {required_doc}")

    return {
        "passed": len(errors) == 0,
        "error_count": len(errors),
        "errors": errors,
        "bundles": bundle_stats,
    }


def main() -> int:
    parser = argparse.ArgumentParser(description="Run pre-push portability & safety gate.")
    parser.add_argument("--repo-root", type=Path, default=REPO_ROOT)
    parser.add_argument("--skip-clearance", action="store_true", help="Skip swept GJK clearance re-audit")
    args = parser.parse_args()

    report = run_pre_push_checks(repo_root=args.repo_root, run_clearance=not args.skip_clearance)
    print(json.dumps(report, indent=2, ensure_ascii=False))
    return 0 if report["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
