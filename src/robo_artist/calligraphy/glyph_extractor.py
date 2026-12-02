"""Calligraphy glyph extraction from curated SVGs, live handwriting, and TTF fallback."""

from __future__ import annotations

import json
import math
from pathlib import Path
from typing import Sequence
import xml.etree.ElementTree as ET
import numpy as np
from PIL import Image, ImageDraw, ImageFont
from scipy.interpolate import PchipInterpolator
from scipy.ndimage import distance_transform_edt
from svgpathtools import parse_path

from robo_artist.contracts import (
    ArtMode,
    OrderProvenance,
    RawArtwork2D,
    RawStroke2D,
    StrokeKind,
    StrokePoint2D,
)


def _zhang_suen_medial_axis(mask: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Compute 1-px 8-connected skeleton + Euclidean distance transform using NumPy/SciPy."""
    fg = np.pad(mask.astype(np.uint8), 1, mode="constant", constant_values=0)
    dist = distance_transform_edt(mask)
    while True:
        changed = False
        for step in (1, 2):
            p2 = fg[:-2, 1:-1]
            p3 = fg[:-2, 2:]
            p4 = fg[1:-1, 2:]
            p5 = fg[2:, 2:]
            p6 = fg[2:, 1:-1]
            p7 = fg[2:, :-2]
            p8 = fg[1:-1, :-2]
            p9 = fg[:-2, :-2]

            B = p2 + p3 + p4 + p5 + p6 + p7 + p8 + p9
            A = (
                ((p2 == 0) & (p3 == 1)).astype(np.uint8)
                + ((p3 == 0) & (p4 == 1)).astype(np.uint8)
                + ((p4 == 0) & (p5 == 1)).astype(np.uint8)
                + ((p5 == 0) & (p6 == 1)).astype(np.uint8)
                + ((p6 == 0) & (p7 == 1)).astype(np.uint8)
                + ((p7 == 0) & (p8 == 1)).astype(np.uint8)
                + ((p8 == 0) & (p9 == 1)).astype(np.uint8)
                + ((p9 == 0) & (p2 == 1)).astype(np.uint8)
            )
            cond = (fg[1:-1, 1:-1] == 1) & (B >= 2) & (B <= 6) & (A == 1)
            if step == 1:
                cond &= (p2 * p4 * p6 == 0) & (p4 * p6 * p8 == 0)
            else:
                cond &= (p2 * p4 * p8 == 0) & (p2 * p6 * p8 == 0)
            if np.any(cond):
                fg[1:-1, 1:-1][cond] = 0
                changed = True
        if not changed:
            break
    return fg[1:-1, 1:-1].astype(bool), dist


def _compute_arc_lengths_mm(xy_mm: np.ndarray) -> np.ndarray:
    if len(xy_mm) <= 1:
        return np.zeros(len(xy_mm), dtype=np.float64)
    diffs = np.diff(xy_mm, axis=0)
    seg_lens = np.hypot(diffs[:, 0], diffs[:, 1])
    return np.concatenate(([0.0], np.cumsum(seg_lens)))


def _make_raw_stroke(
    stroke_id: int,
    xy_mm: np.ndarray,
    widths_mm: np.ndarray,
    lock_direction: bool = True,
) -> RawStroke2D:
    s_mm = _compute_arc_lengths_mm(xy_mm)
    pts = tuple(
        StrokePoint2D(
            s_mm=float(s_mm[i]),
            x_mm=float(xy_mm[i, 0]),
            y_mm=float(xy_mm[i, 1]),
            width_mm=float(widths_mm[i]),
        )
        for i in range(len(xy_mm))
    )
    return RawStroke2D(
        stroke_id=stroke_id,
        kind=StrokeKind.CALLIGRAPHY,
        points=pts,
        lock_direction=lock_direction,
    )


def _parse_svg_glyph(svg_path: Path, samples_per_stroke: int = 36) -> tuple[float, float, list[tuple[np.ndarray, np.ndarray]]]:
    tree = ET.parse(svg_path)
    root = tree.getroot()
    vb = root.attrib.get("viewBox", "0 0 100 120").replace(",", " ").split()
    vw = float(vb[2]) if len(vb) >= 4 else 100.0
    vh = float(vb[3]) if len(vb) >= 4 else 120.0

    strokes_out: list[tuple[np.ndarray, np.ndarray]] = []
    for elem in root.iter():
        tag = elem.tag.split("}")[-1]
        if tag != "path":
            continue
        d_attr = elem.attrib.get("d", "").strip()
        if not d_attr:
            continue
        path_obj = parse_path(d_attr)
        total_len = path_obj.length(error=1e-4)
        if total_len < 1e-3:
            continue

        n_pts = max(8, int(samples_per_stroke))
        u_vals = np.linspace(0.0, 1.0, n_pts)
        xy = np.empty((n_pts, 2), dtype=np.float64)
        for idx, u in enumerate(u_vals):
            target_s = u * total_len
            t_param = path_obj.ilength(target_s, error=1e-4) if 0.0 < u < 1.0 else u
            c_pt = path_obj.point(t_param)
            xy[idx, 0] = float(c_pt.real)
            xy[idx, 1] = float(vh - c_pt.imag)  # Flip SVG top-down Y to upright Paper +Y

        w_attr = elem.attrib.get("data-widths", "").strip()
        if w_attr:
            w_knots = np.array([float(v) for v in w_attr.split(",") if v.strip()], dtype=np.float64)
            if len(w_knots) >= 2:
                interp = PchipInterpolator(np.linspace(0.0, 1.0, len(w_knots)), w_knots)
                widths = np.clip(interp(u_vals), 0.5, 12.0)
            else:
                widths = np.full(n_pts, float(w_knots[0]), dtype=np.float64)
        else:
            base_w = float(elem.attrib.get("stroke-width", "3.5"))
            envelope = 0.45 + 0.55 * np.sin(np.pi * np.clip(u_vals * 0.92 + 0.04, 0.0, 1.0)) ** 0.7
            widths = base_w * envelope

        strokes_out.append((xy, widths))
    return vw, vh, strokes_out


def extract_from_curated_svg(
    text: str,
    svg_dir: Path | str,
    canvas_size_mm: tuple[float, float],
) -> RawArtwork2D:
    """Extract authoritative stroke-ordered calligraphy from curated SVG templates."""
    folder = Path(svg_dir)
    manifest_path = folder / "manifest.json"
    manifest: dict[str, str] = {}
    if manifest_path.exists():
        manifest = json.loads(manifest_path.read_text(encoding="utf-8"))

    non_empty = [ch for ch in text if not ch.isspace()]
    if not non_empty:
        raise ValueError("Input calligraphy text must contain at least one non-space character")

    glyph_items: list[tuple[float, float, list[tuple[np.ndarray, np.ndarray]]] | None] = []
    cursor_units = 0.0
    offsets_x: list[float] = []
    max_vh = 120.0

    for ch in text:
        if ch.isspace():
            offsets_x.append(cursor_units)
            glyph_items.append(None)
            cursor_units += 45.0
            continue

        fname = manifest.get(ch, f"{ch}.svg")
        svg_path = folder / fname
        if not svg_path.exists():
            raise KeyError(
                f"Character {ch!r} not found in curated SVG directory {folder}. "
                "Use extract_from_ttf_fallback for out-of-vocabulary characters."
            )
        vw, vh, g_strokes = _parse_svg_glyph(svg_path)
        offsets_x.append(cursor_units)
        glyph_items.append((vw, vh, g_strokes))
        cursor_units += vw * 0.92
        max_vh = max(max_vh, vh)

    total_vw = max(cursor_units - 8.0, 100.0)
    W_mm, H_mm = float(canvas_size_mm[0]), float(canvas_size_mm[1])
    margin_x = 0.14 * W_mm
    margin_y = 0.14 * H_mm
    scale = min((W_mm - 2.0 * margin_x) / total_vw, (H_mm - 2.0 * margin_y) / max_vh)

    placed_w = total_vw * scale
    placed_h = max_vh * scale
    origin_x = 0.5 * (W_mm - placed_w)
    origin_y = 0.5 * (H_mm - placed_h)
    width_scale = np.clip(scale * 0.95, 0.45, 1.35)

    raw_strokes: list[RawStroke2D] = []
    sid = 0
    for x_off, item in zip(offsets_x, glyph_items):
        if item is None:
            continue
        _, _, g_strokes = item
        for xy_u, w_u in g_strokes:
            xy_mm = np.empty_like(xy_u)
            xy_mm[:, 0] = origin_x + (x_off + xy_u[:, 0]) * scale
            xy_mm[:, 1] = origin_y + xy_u[:, 1] * scale
            w_mm = np.clip(w_u * width_scale, 0.85, 6.2)
            raw_strokes.append(_make_raw_stroke(sid, xy_mm, w_mm, lock_direction=True))
            sid += 1

    return RawArtwork2D(
        mode=ArtMode.CALLIGRAPHY,
        width_mm=W_mm,
        height_mm=H_mm,
        strokes=tuple(raw_strokes),
        provenance=OrderProvenance.CURATED_SVG,
        lock_stroke_order=True,
        metadata={"text": text, "source_dir": str(folder)},
    )


def extract_from_handwriting(
    strokes_xy_t: Sequence[np.ndarray],
    canvas_size_mm: tuple[float, float],
) -> RawArtwork2D:
    """Preserve exact pen-down to pen-up handwriting stroke order and endpoints."""
    if not strokes_xy_t:
        raise ValueError("strokes_xy_t must contain at least one stroke array")

    W_mm, H_mm = float(canvas_size_mm[0]), float(canvas_size_mm[1])
    parsed_arrays: list[np.ndarray] = []
    for idx, arr in enumerate(strokes_xy_t):
        a = np.asarray(arr, dtype=np.float64)
        if a.ndim != 2 or a.shape[0] < 2 or a.shape[1] < 2:
            raise ValueError(f"Handwriting stroke {idx} must have shape (N>=2, D>=2), got {a.shape}")
        parsed_arrays.append(a)

    all_xy = np.vstack([a[:, :2] for a in parsed_arrays])
    xmin, ymin = np.min(all_xy, axis=0)
    xmax, ymax = np.max(all_xy, axis=0)
    span = max(xmax - xmin, ymax - ymin)

    # Keep direct millimeter coordinates if already inside canvas bounds and > 2 mm span;
    # otherwise scale normalized/pixel coordinates cleanly into canvas with 12% margin.
    already_in_mm = (
        xmin >= 0.0 and ymin >= 0.0 and xmax <= W_mm and ymax <= H_mm and span > 2.0
    )
    if not already_in_mm:
        margin_x, margin_y = 0.12 * W_mm, 0.12 * H_mm
        scale = min(
            (W_mm - 2.0 * margin_x) / max(xmax - xmin, 1e-6),
            (H_mm - 2.0 * margin_y) / max(ymax - ymin, 1e-6),
        )
        cx = 0.5 * (xmin + xmax)
        cy = 0.5 * (ymin + ymax)
    else:
        scale = 1.0
        cx = cy = 0.0

    raw_strokes: list[RawStroke2D] = []
    for sid, a in enumerate(parsed_arrays):
        xy = a[:, :2].copy()
        if not already_in_mm:
            xy[:, 0] = 0.5 * W_mm + (xy[:, 0] - cx) * scale
            xy[:, 1] = 0.5 * H_mm + (xy[:, 1] - cy) * scale

        n_pts = len(xy)
        u = np.linspace(0.0, 1.0, n_pts)
        taper = np.minimum(np.clip(u / 0.15, 0.35, 1.0), np.clip((1.0 - u) / 0.20, 0.25, 1.0))

        if a.shape[1] >= 4:
            pressure = np.clip(a[:, 3], 0.0, 1.0)
            widths = 0.9 + 4.8 * pressure
        elif a.shape[1] == 3:
            dt = np.maximum(np.diff(a[:, 2], prepend=a[0, 2] - 0.016), 1e-4)
            ds = np.hypot(
                np.diff(xy[:, 0], prepend=xy[0, 0]),
                np.diff(xy[:, 1], prepend=xy[0, 1]),
            )
            speed = ds / dt
            med_v = max(float(np.median(speed)), 1.0)
            inv_v = np.clip(1.0 / (0.5 + speed / med_v), 0.3, 1.4)
            widths = np.clip((1.2 + 3.0 * inv_v) * taper, 0.85, 6.0)
        else:
            widths = np.clip(4.2 * taper, 0.9, 5.5)

        raw_strokes.append(_make_raw_stroke(sid, xy, widths, lock_direction=True))

    return RawArtwork2D(
        mode=ArtMode.CALLIGRAPHY,
        width_mm=W_mm,
        height_mm=H_mm,
        strokes=tuple(raw_strokes),
        provenance=OrderProvenance.LIVE_HANDWRITING,
        lock_stroke_order=True,
    )


def _trace_skeleton_chains(
    skel: np.ndarray, dist: np.ndarray
) -> list[tuple[np.ndarray, np.ndarray]]:
    """Decompose a 2D medial-axis skeleton into smooth chains, merging collinear X/Y junctions."""
    ys, xs = np.nonzero(skel)
    if len(xs) == 0:
        return []

    pts_set = set(zip(xs.tolist(), ys.tolist()))
    nbrs: dict[tuple[int, int], list[tuple[int, int]]] = {}
    for x, y in pts_set:
        adj = []
        for dx in (-1, 0, 1):
            for dy in (-1, 0, 1):
                if dx == 0 and dy == 0:
                    continue
                q = (x + dx, y + dy)
                if q in pts_set:
                    adj.append(q)
        nbrs[(x, y)] = adj

    nodes = {p for p, adj in nbrs.items() if len(adj) != 2}
    visited_edges: set[tuple[tuple[int, int], tuple[int, int]]] = set()
    chains: list[list[tuple[int, int]]] = []

    def add_edge(u: tuple[int, int], v: tuple[int, int]) -> None:
        visited_edges.add((u, v))
        visited_edges.add((v, u))

    for start in sorted(nodes):
        for nxt in nbrs[start]:
            if (start, nxt) in visited_edges:
                continue
            chain = [start, nxt]
            add_edge(start, nxt)
            cur, prev = nxt, start
            while cur not in nodes:
                cands = [w for w in nbrs[cur] if w != prev and (cur, w) not in visited_edges]
                if not cands:
                    break
                w = cands[0]
                add_edge(cur, w)
                chain.append(w)
                prev, cur = cur, w
            chains.append(chain)

    # Pure closed loops with no degree != 2 nodes
    for p in sorted(pts_set):
        for nxt in nbrs[p]:
            if (p, nxt) in visited_edges:
                continue
            chain = [p, nxt]
            add_edge(p, nxt)
            cur, prev = nxt, p
            while True:
                cands = [w for w in nbrs[cur] if w != prev and (cur, w) not in visited_edges]
                if not cands:
                    break
                w = cands[0]
                add_edge(cur, w)
                chain.append(w)
                prev, cur = cur, w
            chains.append(chain)

    # Prune tiny skeleton spurs attached to junctions
    filtered: list[list[tuple[int, int]]] = []
    for ch in chains:
        end_deg1 = len(nbrs[ch[0]]) == 1 or len(nbrs[ch[-1]]) == 1
        end_junc = len(nbrs[ch[0]]) >= 3 or len(nbrs[ch[-1]]) >= 3
        if end_deg1 and end_junc and len(ch) < 8:
            continue
        if len(ch) >= 4:
            filtered.append(ch)

    # Greedily merge chains across junctions when tangent angles align (< 35 deg)
    def end_tangent(c: list[tuple[int, int]], at_end: bool) -> np.ndarray:
        step = min(5, len(c) - 1)
        if at_end:
            p_a, p_b = c[-1 - step], c[-1]
        else:
            p_a, p_b = c[step], c[0]
        v = np.array([p_b[0] - p_a[0], p_b[1] - p_a[1]], dtype=np.float64)
        nrm = np.linalg.norm(v)
        return v / max(nrm, 1e-9)

    merged = True
    while merged:
        merged = False
        for i in range(len(filtered)):
            for j in range(i + 1, len(filtered)):
                ci, cj = filtered[i], filtered[j]
                pairs = [
                    (ci[-1] == cj[0], ci, cj),
                    (ci[-1] == cj[-1], ci, list(reversed(cj))),
                    (ci[0] == cj[0], list(reversed(ci)), cj),
                    (ci[0] == cj[-1], cj, ci),
                ]
                for match, left_c, right_c in pairs:
                    if not match:
                        continue
                    t_out = end_tangent(left_c, at_end=True)
                    t_in = -end_tangent(right_c, at_end=False)
                    cos_ang = float(np.dot(t_out, t_in))
                    if cos_ang >= math.cos(math.radians(35.0)):
                        filtered[i] = left_c + right_c[1:]
                        filtered.pop(j)
                        merged = True
                        break
                if merged:
                    break
            if merged:
                break

    out_strokes: list[tuple[np.ndarray, np.ndarray]] = []
    for ch in filtered:
        # Canonicalize heuristic start->end (top-to-bottom or left-to-right in image coords)
        p0, p1 = ch[0], ch[-1]
        if (p1[1] < p0[1] - 6) or (abs(p1[1] - p0[1]) <= 6 and p1[0] < p0[0]):
            ch = list(reversed(ch))
        arr_xy = np.array(ch, dtype=np.float64)
        arr_w = np.array([2.0 * float(dist[p[1], p[0]]) for p in ch], dtype=np.float64)
        if len(arr_xy) > 32:
            idx = np.linspace(0, len(arr_xy) - 1, 32).round().astype(int)
            idx = np.unique(idx)
            arr_xy = arr_xy[idx]
            arr_w = arr_w[idx]
        out_strokes.append((arr_xy, arr_w))

    out_strokes.sort(key=lambda item: (float(np.min(item[0][:, 1])), float(np.min(item[0][:, 0]))))
    return out_strokes


def extract_from_ttf_fallback(
    text: str,
    font_path: Path | str,
    canvas_size_mm: tuple[float, float],
) -> RawArtwork2D:
    """Estimate calligraphy outline skeleton + EDT widths from a TrueType (.ttf) font.

    Explicitly marks `provenance = OrderProvenance.ESTIMATED_TTF` (shape/width fallback only).
    """
    non_empty = [ch for ch in text if not ch.isspace()]
    if not non_empty:
        raise ValueError("Input text must contain at least one non-space character")

    font_size_px = 240
    font = ImageFont.truetype(str(font_path), size=font_size_px)

    char_blocks: list[tuple[float, float, list[tuple[np.ndarray, np.ndarray]]] | None] = []
    cursor_px = 0.0
    offsets_px: list[float] = []
    box_h_px = float(font_size_px * 1.35)

    for ch in text:
        if ch.isspace():
            offsets_px.append(cursor_px)
            char_blocks.append(None)
            cursor_px += font_size_px * 0.45
            continue

        img_w = int(font_size_px * 1.5)
        img_h = int(box_h_px)
        canvas = Image.new("L", (img_w, img_h), color=0)
        draw = ImageDraw.Draw(canvas)
        draw.text((int(font_size_px * 0.15), int(font_size_px * 0.1)), ch, fill=255, font=font)
        mask = np.asarray(canvas) > 96
        if not np.any(mask):
            offsets_px.append(cursor_px)
            char_blocks.append(None)
            cursor_px += font_size_px * 0.45
            continue

        skel, dist = _zhang_suen_medial_axis(mask)
        c_strokes = _trace_skeleton_chains(skel, dist)
        ys_m, xs_m = np.nonzero(mask)
        adv_px = float(np.max(xs_m) - np.min(xs_m) + font_size_px * 0.22)
        min_x = float(np.min(xs_m))
        shifted = []
        for xy_px, w_px in c_strokes:
            xy_local = xy_px.copy()
            xy_local[:, 0] -= min_x
            xy_local[:, 1] = img_h - xy_local[:, 1]  # Flip image Y to Paper +Y
            shifted.append((xy_local, w_px))
        offsets_px.append(cursor_px)
        char_blocks.append((adv_px, float(img_h), shifted))
        cursor_px += adv_px

    total_w_px = max(cursor_px, float(font_size_px * 0.6))
    W_mm, H_mm = float(canvas_size_mm[0]), float(canvas_size_mm[1])
    margin_x, margin_y = 0.14 * W_mm, 0.14 * H_mm
    scale = min((W_mm - 2.0 * margin_x) / total_w_px, (H_mm - 2.0 * margin_y) / box_h_px)
    origin_x = 0.5 * (W_mm - total_w_px * scale)
    origin_y = 0.5 * (H_mm - box_h_px * scale)

    raw_strokes: list[RawStroke2D] = []
    sid = 0
    for x_off, blk in zip(offsets_px, char_blocks):
        if blk is None:
            continue
        _, _, strokes_px = blk
        for xy_px, w_px in strokes_px:
            xy_mm = np.empty_like(xy_px)
            xy_mm[:, 0] = origin_x + (x_off + xy_px[:, 0]) * scale
            xy_mm[:, 1] = origin_y + xy_px[:, 1] * scale
            w_mm = np.clip(w_px * scale, 0.85, 6.2)
            raw_strokes.append(_make_raw_stroke(sid, xy_mm, w_mm, lock_direction=True))
            sid += 1

    if not raw_strokes:
        raise ValueError(f"TTF font {font_path} produced zero strokes for text {text!r}")

    return RawArtwork2D(
        mode=ArtMode.CALLIGRAPHY,
        width_mm=W_mm,
        height_mm=H_mm,
        strokes=tuple(raw_strokes),
        provenance=OrderProvenance.ESTIMATED_TTF,
        lock_stroke_order=True,
        metadata={"text": text, "font_path": str(font_path), "stroke_order_estimated": True},
    )
