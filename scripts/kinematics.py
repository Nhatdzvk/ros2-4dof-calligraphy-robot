"""4R task coordinates (x, y, z, phi) in metres/radians. Paper coordinates in mm."""

import numpy as np

VERTICAL = -np.pi / 2


class Kinematics:
    """Yaw about +Z followed by three hinges about local -Y."""

    def __init__(self, model):
        self.height = model.body("link1_shoulder").pos[2]
        self.a = model.body("link3_forearm").pos[0]
        self.b = model.body("link4_wrist_brush").pos[0]
        self.tool = model.site("brush_tip").pos[0]
        self.limits = model.jnt_range.copy()
        self.origin = model.site("paper_origin_site").pos.copy()
        paper = model.geom("a4_paper_sheet")
        self.paper_size = 2000 * paper.size[:2]
        if not np.allclose(self.origin, paper.pos + paper.size * [-1, -1, 1]):
            raise ValueError("Paper origin must be the lower-left corner of the top surface")
        if not np.allclose(model.jnt_axis, [[0, 0, 1]] + [[0, -1, 0]] * 3):
            raise ValueError("Expected the 4R calligraphy joint axes")

    def paper_to_base(self, xyz_mm):
        return self.origin + np.asarray(xyz_mm, dtype=float) / 1000

    def base_to_paper(self, xyz_m):
        return (np.asarray(xyz_m, dtype=float) - self.origin) * 1000

    def check_joint_limits(self, q):
        """Return one boolean per pose, including finite-value checks."""
        lo, hi = self.limits.T
        q = np.asarray(q)
        return np.all((q >= lo - 1e-12) & (q <= hi + 1e-12), axis=-1)

    def _projections(self, q):
        angles = np.cumsum(np.asarray(q)[..., 1:], axis=-1)
        lengths = [self.a, self.b, self.tool]
        return lengths * np.cos(angles), lengths * np.sin(angles)

    def forward_kinematics(self, q):
        q = np.asarray(q)
        dx, dz = self._projections(q)
        r = dx.sum(axis=-1)
        return np.stack(
            [
                r * np.cos(q[..., 0]),
                r * np.sin(q[..., 0]),
                self.height + dz.sum(axis=-1),
                q[..., 1:].sum(axis=-1),
            ],
            axis=-1,
        )

    def jacobian(self, q):
        """Analytical derivative of the four task coordinates at one pose."""
        dx, dz = self._projections(q)
        dr = -np.cumsum(dz[::-1])[::-1]
        dh = np.cumsum(dx[::-1])[::-1]
        c, s = np.cos(q[0]), np.sin(q[0])
        return np.array([[-s * dh[0], *(c * dr)], [c * dh[0], *(s * dr)], [0, *dh], [0, 1, 1, 1]])

    def check_singularity(self, q, tolerance=1e-7):
        # det(J) vanishes at the yaw axis or when links 2 and 3 are collinear.
        dx, _ = self._projections(q)
        return (np.abs(dx.sum(axis=-1)) < tolerance) | (
            np.abs(np.sin(np.asarray(q)[..., 2])) < tolerance
        )

    def inverse_kinematics(self, xyz, phi=VERTICAL):
        """One or more points, elbow negative. Prefer the forward radial solution."""
        x, y, z = np.moveaxis(np.asarray(xyz, dtype=float), -1, 0)
        r = np.hypot(x, y)
        if np.any(r < 1e-7):
            raise ValueError("Singular target on yaw axis")
        h = z - self.height - self.tool * np.sin(phi)
        for sign in (1, -1):
            yaw = np.arctan2(sign * y, sign * x)
            w = sign * r - self.tool * np.cos(phi)
            cosine = (w * w + h * h - self.a**2 - self.b**2) / (2 * self.a * self.b)
            elbow = -np.arccos(np.clip(cosine, -1, 1))
            shoulder = np.arctan2(h, w) - np.arctan2(
                self.b * np.sin(elbow), self.a + self.b * cosine
            )
            shoulder = (shoulder + np.pi) % (2 * np.pi) - np.pi
            wrist = phi - shoulder - elbow
            candidate = np.stack(np.broadcast_arrays(yaw, shoulder, elbow, wrist), axis=-1)
            valid = (np.abs(cosine) <= 1 + 1e-12) & self.check_joint_limits(candidate)
            if sign == 1:
                solution, found = candidate, valid
            else:
                solution = np.where(found[..., None], solution, candidate)
                found = found | valid
            if np.all(found):
                return solution
        raise ValueError(f"Unreachable or joint limit at target index {np.flatnonzero(~found)[0]}")

    def is_reachable(self, xyz, phi=VERTICAL):
        try:
            self.inverse_kinematics(xyz, phi)
            return True
        except ValueError:
            return False
