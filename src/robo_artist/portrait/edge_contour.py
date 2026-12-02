"""Hybrid XDoG + Canny contour extraction, skeletonization, and polyline tracing."""

from __future__ import annotations

import cv2
import numpy as np

from robo_artist.contracts import PortraitConfig, RawStroke2D, StrokeKind, StrokePoint2D


def _thin_binary_1px(binary_mask: np.ndarray) -> np.ndarray:
    """Vectorized Zhang-Suen 1-pixel morphological thinning in pure NumPy."""
    fg = np.pad((binary_mask > 0).astype(np.uint8), 1, mode="constant", constant_values=0)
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
    return fg[1:-1, 1:-1].astype(bool)


def _rdp_indices(pts: np.ndarray, epsilon: float) -> list[int]:
    if len(pts) <= 2:
        return list(range(len(pts)))
    start, end = pts[0], pts[-1]
    line_vec = end - start
    line_len = float(np.hypot(line_vec[0], line_vec[1]))
    if line_len < 1e-9:
        dists = np.hypot(pts[:, 0] - start[0], pts[:, 1] - start[1])
    else:
        diffs = pts - start
        dists = np.abs(diffs[:, 0] * line_vec[1] - diffs[:, 1] * line_vec[0]) / line_len

    max_idx = int(np.argmax(dists[1:-1])) + 1 if len(pts) > 2 else 0
    if float(dists[max_idx]) > epsilon:
        left = _rdp_indices(pts[: max_idx + 1], epsilon)
        right = _rdp_indices(pts[max_idx:], epsilon)
        return left[:-1] + [max_idx + r for r in right]
    return [0, len(pts) - 1]


def _compute_xdog_edges(gray_u8: np.ndarray, sigma: float = 0.9, k: float = 1.6, p: float = 18.0) -> np.ndarray:
    norm = gray_u8.astype(np.float32) / 255.0
    g1 = cv2.GaussianBlur(norm, (0, 0), sigmaX=sigma)
    g2 = cv2.GaussianBlur(norm, (0, 0), sigmaX=sigma * k)
    u = (1.0 + p) * g1 - p * g2
    # Dark lines in XDoG have u < epsilon_xdog
    return (u < 0.52).astype(np.uint8) * 255


def _trace_1px_skeleton(skel: np.ndarray) -> list[np.ndarray]:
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
    visited: set[tuple[tuple[int, int], tuple[int, int]]] = set()
    polylines: list[np.ndarray] = []

    def mark(u: tuple[int, int], v: tuple[int, int]) -> None:
        visited.add((u, v))
        visited.add((v, u))

    for start in sorted(nodes):
        for nxt in nbrs[start]:
            if (start, nxt) in visited:
                continue
            chain = [start, nxt]
            mark(start, nxt)
            cur, prev = nxt, start
            while cur not in nodes:
                cands = [w for w in nbrs[cur] if w != prev and (cur, w) not in visited]
                if not cands:
                    break
                w = cands[0]
                mark(cur, w)
                chain.append(w)
                prev, cur = cur, w
            polylines.append(np.array(chain, dtype=np.float64))

    for p in sorted(pts_set):
        for nxt in nbrs[p]:
            if (p, nxt) in visited:
                continue
            chain = [p, nxt]
            mark(p, nxt)
            cur, prev = nxt, p
            while True:
                cands = [w for w in nbrs[cur] if w != prev and (cur, w) not in visited]
                if not cands:
                    break
                w = cands[0]
                mark(cur, w)
                chain.append(w)
                prev, cur = cur, w
            chain.append(p)
            polylines.append(np.array(chain, dtype=np.float64))

    return polylines


def extract_contour_strokes(
    gray_u8: np.ndarray,
    fg_mask_u8: np.ndarray,
    cfg: PortraitConfig,
    pixel_pitch_mm: float = 0.42,
    offset_xy_mm: tuple[float, float] = (0.0, 0.0),
    line_width_mm: float = 0.50,
    min_length_mm: float = 2.2,
    rdp_eps_mm: float = 0.25,
) -> list[RawStroke2D]:
    """Extract thinned 1-px facial/silhouette contour strokes in Paper millimeters (`lock_direction=False`)."""
    h, w = gray_u8.shape
    canny = cv2.Canny(gray_u8, int(cfg.canny_low), int(cfg.canny_high))
    xdog = _compute_xdog_edges(gray_u8)

    # Restrict internal XDoG edges strictly inside eroded foreground to avoid mask-border artifacts
    eroded_fg = cv2.erode(fg_mask_u8, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5)))
    dilated_fg = cv2.dilate(fg_mask_u8, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (3, 3)))
    combined = ((canny > 0) & (dilated_fg > 0)) | ((xdog > 0) & (eroded_fg > 0) & (canny > 0))

    skel = _thin_binary_1px(combined)
    chains_px = _trace_1px_skeleton(skel)

    ox_mm, oy_mm = float(offset_xy_mm[0]), float(offset_xy_mm[1])
    strokes: list[RawStroke2D] = []
    sid = 0
    for ch_px in chains_px:
        if len(ch_px) < 3:
            continue
        xy_mm = np.empty_like(ch_px)
        xy_mm[:, 0] = ox_mm + ch_px[:, 0] * pixel_pitch_mm
        xy_mm[:, 1] = oy_mm + (float(h - 1) - ch_px[:, 1]) * pixel_pitch_mm

        keep_idx = _rdp_indices(xy_mm, rdp_eps_mm)
        xy_simp = xy_mm[keep_idx]
        diffs = np.diff(xy_simp, axis=0)
        seg_lens = np.hypot(diffs[:, 0], diffs[:, 1])
        total_len = float(np.sum(seg_lens))
        if total_len < min_length_mm:
            continue

        s_vals = np.concatenate(([0.0], np.cumsum(seg_lens)))
        pts = tuple(
            StrokePoint2D(
                s_mm=float(s_vals[k]),
                x_mm=float(xy_simp[k, 0]),
                y_mm=float(xy_simp[k, 1]),
                width_mm=float(line_width_mm),
            )
            for k in range(len(xy_simp))
        )
        strokes.append(
            RawStroke2D(
                stroke_id=sid,
                kind=StrokeKind.CONTOUR,
                points=pts,
                lock_direction=False,
            )
        )
        sid += 1

    # Order longest/most structurally salient contours first before budget selection
    strokes.sort(key=lambda st: st.points[-1].s_mm, reverse=True)
    return [
        RawStroke2D(
            stroke_id=idx,
            kind=st.kind,
            points=st.points,
            lock_direction=False,
        )
        for idx, st in enumerate(strokes)
    ]
