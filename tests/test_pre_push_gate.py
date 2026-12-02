"""Tests for T08: Pre-push portability gate, Python 3.10 AST check, and Viva/Math documentation."""

from __future__ import annotations

import importlib.util
from pathlib import Path
import shutil

REPO_ROOT = Path(__file__).resolve().parents[1]


def _load_pre_push_module():
    spec = importlib.util.spec_from_file_location(
        "pre_push_check", REPO_ROOT / "scripts" / "pre_push_check.py"
    )
    assert spec is not None and spec.loader is not None
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def test_pre_push_gate_passes_on_live_repository() -> None:
    mod = _load_pre_push_module()
    report = mod.run_pre_push_checks(repo_root=REPO_ROOT, run_clearance=True)
    assert report["passed"] is True, f"Pre-push gate failed: {report['errors']}"
    assert report["error_count"] == 0
    assert report["bundles"]["calligraphy_tam"]["is_collision_free"] is True
    assert report["bundles"]["calligraphy_tam"]["min_clearance_mm"] >= 9.0
    assert report["bundles"]["portrait_demo"]["is_collision_free"] is True
    assert report["bundles"]["portrait_demo"]["min_clearance_mm"] >= 9.0


def test_pre_push_detects_py311_strenum_and_unignored_blend(tmp_path: Path) -> None:
    mod = _load_pre_push_module()
    # Build a minimal mock repo tree to verify negative checks catch violations
    (tmp_path / "src").mkdir()
    bad_py = tmp_path / "src" / "bad_py311.py"
    bad_py.write_text("from enum import StrEnum\nclass Bad(StrEnum):\n    A = 'a'\n", encoding="utf-8")

    py_errs = mod.check_python310_compatibility(tmp_path)
    assert any("enum.StrEnum" in err for err in py_errs)

    shutil.copy2(REPO_ROOT / ".gitignore", tmp_path / ".gitignore")
    rogue_blend = tmp_path / "src" / "accidental_scene.blend"
    rogue_blend.write_bytes(b"BLENDER-v503")
    hygiene_errs = mod.check_gitignore_and_bloat(tmp_path)
    assert any("accidental_scene.blend" in err for err in hygiene_errs)
