"""Accumulate the actual contact trace at physics rate, independent of rendering."""

import numpy as np
from PIL import Image

from robo_artist.contracts import PenConfig


class VirtualInkCanvas:
    def __init__(self, canvas_size_m=(0.210, 0.297), pixels_per_m=10000):
        self.size_m = np.asarray(canvas_size_m, dtype=float)
        if self.size_m.shape != (2,) or min(self.size_m) <= 0 or pixels_per_m <= 0:
            raise ValueError("Expected positive canvas dimensions and resolution")
        width, height = np.maximum(1, np.rint(self.size_m * pixels_per_m).astype(int))
        self.master = np.full((height, width), 255, dtype=np.uint8)
        self.pixels_per_m = pixels_per_m
        self.ink_version = 0
        self._previous = None
        self._step = -1
        self._time = 0.0
        self._preview_time = -np.inf
        self._preview = None
        self._preview_version = -1

    def step_deposit(self, step_idx, dt_sim_s, p_act_paper_m, brush_cfg):
        if (
            step_idx < 0
            or int(step_idx) != step_idx
            or dt_sim_s <= 0
            or not np.isfinite(dt_sim_s)
        ):
            raise ValueError("Invalid simulation clock")
        if step_idx < self._step:
            raise ValueError("Physics steps must be monotone")
        if step_idx == self._step:
            return False
        x, y, z = p_act_paper_m
        if not np.isfinite([x, y, z]).all():
            raise ValueError("Nonfinite brush coordinates")
        if step_idx != self._step + 1:
            self._previous = None
        self._step, self._time = step_idx, step_idx * dt_sim_s
        if z > 0:
            self._previous = None
            return False
        if isinstance(brush_cfg, PenConfig):
            width = brush_cfg.line_width_m
        else:
            depth = min(-z, brush_cfg.max_penetration_m)
            width = np.clip(
                brush_cfg.min_width_m
                + brush_cfg.stiffness_k * depth**brush_cfg.exponent_gamma,
                brush_cfg.min_width_m,
                brush_cfg.max_width_m,
            )
        end = np.array([x, self.size_m[1] - y]) * self.pixels_per_m - 0.5
        radius = max(0.5, width * self.pixels_per_m / 2)
        start, r0 = self._previous if self._previous is not None else (end, radius)
        self._previous = (end, radius)
        pad = max(r0, radius)
        lo = np.maximum(0, np.floor(np.minimum(start, end) - pad).astype(int))
        hi = np.minimum(
            self.master.shape[::-1],
            np.ceil(np.maximum(start, end) + pad).astype(int) + 1,
        )
        if np.any(hi <= lo):
            return False
        ys, xs = np.ogrid[lo[1] : hi[1], lo[0] : hi[0]]
        d = end - start
        u = (
            np.clip(
                ((xs - start[0]) * d[0] + (ys - start[1]) * d[1]) / (d @ d), 0.0, 1.0
            )
            if d @ d
            else 1.0
        )
        inside = (xs - start[0] - u * d[0]) ** 2 + (ys - start[1] - u * d[1]) ** 2 <= (
            r0 + (radius - r0) * u
        ) ** 2
        region = self.master[lo[1] : hi[1], lo[0] : hi[0]]
        if not np.any(region[inside]):
            return False
        region[inside] = 0
        self.ink_version += 1
        return True

    def preview_rgb(self):
        """Latest thumbnail, refreshed on demand at up to 25 Hz of simulation time."""
        if self._preview is None or (
            self._preview_version != self.ink_version
            and self._time - self._preview_time >= 0.04
        ):
            grey = Image.fromarray(self.master).resize((512, 724), Image.Resampling.BOX)
            self._preview = np.asarray(grey.convert("RGB"))
            self._preview_version, self._preview_time = self.ink_version, self._time
        return self._preview
