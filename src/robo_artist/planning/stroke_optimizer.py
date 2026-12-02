"""Open-path stroke ordering in millimetres; pen-down geometry is preserved."""

from dataclasses import replace

import numpy as np

from robo_artist.contracts import (
    ArtMode,
    OrderProvenance,
    Stroke3D,
    StrokePlan,
    WaypointPaper3D,
)


def rdp(points_xy_mm, epsilon_mm=0.3):
    """Return retained indices; distance is measured to the finite segment."""
    xy = np.asarray(points_xy_mm, dtype=float)
    if epsilon_mm < 0 or (
        xy.size and (xy.ndim != 2 or xy.shape[1] != 2 or not np.isfinite(xy).all())
    ):
        raise ValueError("Expected finite Nx2 points and nonnegative epsilon")
    if len(xy) < 3:
        return np.arange(len(xy))
    keep = {0, len(xy) - 1}
    stack = [(0, len(xy) - 1)]
    while stack:
        lo, hi = stack.pop()
        if hi <= lo + 1:
            continue
        direction = xy[hi] - xy[lo]
        points = xy[lo + 1 : hi] - xy[lo]
        squared = direction @ direction
        u = (
            np.clip(points @ direction / squared, 0, 1)
            if squared
            else np.zeros(len(points))
        )
        dist = np.linalg.norm(points - u[:, None] * direction, axis=1)
        far = int(np.argmax(dist))
        if dist[far] > epsilon_mm:
            index = lo + 1 + far
            keep.add(index)
            stack.extend(((lo, index), (index, hi)))
    return np.array(sorted(keep))


def simplify_stroke_rdp(stroke, epsilon_mm=0.3):
    xy = [(p.x_mm, p.y_mm) for p in stroke.points]
    return replace(stroke, points=tuple(stroke.points[i] for i in rdp(xy, epsilon_mm)))


def _reverse(stroke):
    length = stroke.points[-1].s_mm
    return replace(
        stroke,
        points=tuple(replace(p, s_mm=length - p.s_mm) for p in reversed(stroke.points)),
    )


def optimize_stroke_order_tsp(artwork, start_xy_mm=(0.0, 0.0)):
    if (
        artwork.mode == ArtMode.CALLIGRAPHY
        or artwork.lock_stroke_order
        or not artwork.strokes
    ):
        return artwork
    strokes = artwork.strokes
    if any(not s.points for s in strokes):
        raise ValueError("Cannot order a stroke without endpoints")
    starts = np.array([(s.points[0].x_mm, s.points[0].y_mm) for s in strokes])
    ends = np.array([(s.points[-1].x_mm, s.points[-1].y_mm) for s in strokes])
    locked = np.array([s.lock_direction for s in strokes])
    origin = np.asarray(start_xy_mm, dtype=float)
    remaining = np.ones(len(strokes), bool)
    order, flips = [], []
    current = origin
    for _ in strokes:
        front = np.where(remaining, np.linalg.norm(starts - current, axis=1), np.inf)
        back = np.where(
            remaining & ~locked, np.linalg.norm(ends - current, axis=1), np.inf
        )
        i = int(np.argmin(np.minimum(front, back)))
        flip = back[i] < front[i]
        order.append(i)
        flips.append(flip)
        current = starts[i] if flip else ends[i]
        remaining[i] = False
    entry = np.where(np.array(flips)[:, None], ends[order], starts[order])
    exit_xy = np.where(np.array(flips)[:, None], starts[order], ends[order])
    # Reverse an entire subsequence with all of its strokes. Only its two
    # boundary air moves change. The last stroke has no return-to-origin cost.
    for _ in range(8):
        changed = False
        for i in range(len(order)):
            if locked[order[i]]:
                continue
            stop = next(
                (j for j in range(i + 1, len(order)) if locked[order[j]]), len(order)
            )
            prev = origin if i == 0 else exit_xy[i - 1]
            js = np.arange(i, stop)
            gain = np.linalg.norm(prev - entry[i]) - np.linalg.norm(
                exit_xy[js] - prev, axis=1
            )
            interior = js[js < len(order) - 1]
            gain[: len(interior)] += np.linalg.norm(
                exit_xy[interior] - entry[interior + 1], axis=1
            ) - np.linalg.norm(entry[i] - entry[interior + 1], axis=1)
            best = int(np.argmax(gain))
            if gain[best] > 1e-9:
                sl = slice(i, int(js[best]) + 1)
                entry[sl], exit_xy[sl] = (
                    exit_xy[sl][::-1].copy(),
                    entry[sl][::-1].copy(),
                )
                order[sl] = order[sl][::-1]
                flips[sl] = [not v for v in flips[sl][::-1]]
                changed = True
        if not changed:
            break

    def travel(first, last):
        return float(
            np.linalg.norm(first - np.vstack((origin, last[:-1])), axis=1).sum()
        )

    before, after = travel(starts, ends), travel(entry, exit_xy)
    result = tuple(
        _reverse(strokes[i]) if flip else strokes[i] for i, flip in zip(order, flips)
    )
    if after > before:
        result, after = strokes, before
    return replace(
        artwork,
        strokes=result,
        provenance=OrderProvenance.TSP_OPTIMIZED,
        metadata={
            **artwork.metadata,
            "air_before_mm": before,
            "air_after_mm": after,
            "tsp_reduction_pct": 100 * (before - after) / before if before else 0.0,
        },
    )


def build_portrait_stroke_plan(artwork, pen_cfg, plan_id="portrait"):
    """Simplify portrait contours in mm before ordering and conversion to SI."""
    if artwork.mode != ArtMode.PORTRAIT:
        raise ValueError("Expected portrait artwork")
    simplified = tuple(
        simplify_stroke_rdp(s, pen_cfg.rdp_epsilon_mm)
        for s in artwork.strokes
        if s.points
        and s.points[-1].s_mm - s.points[0].s_mm >= pen_cfg.min_stroke_length_mm
    )
    ordered = optimize_stroke_order_tsp(replace(artwork, strokes=simplified))
    strokes = []
    for stroke in ordered.strokes:
        points = tuple(
            WaypointPaper3D(
                p.x_mm * 0.001,
                p.y_mm * 0.001,
                -pen_cfg.contact_depth_m,
                width_target_m=pen_cfg.line_width_m,
                v_cap_mps=pen_cfg.draw_speed_mps,
            )
            for p in stroke.points
        )
        strokes.append(Stroke3D(stroke.stroke_id, stroke.kind, points))
    return StrokePlan(
        plan_id,
        ordered.mode,
        ordered.provenance,
        (0.001 * artwork.width_mm, 0.001 * artwork.height_mm),
        pen_cfg.safe_z_m,
        tuple(strokes),
        {
            **ordered.metadata,
            "max_lat_accel_mps2": pen_cfg.max_lat_accel_mps2,
            "air_speed_mps": pen_cfg.air_speed_mps,
        },
    )
