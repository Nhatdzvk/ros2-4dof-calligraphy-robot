"""Run three pressure strokes on the existing A4 model. Add --headless for JSON."""
import argparse
import json
from pathlib import Path
import time
import xml.etree.ElementTree as ET

import mujoco as mj
import numpy as np


MODEL = Path(__file__).resolve().parents[1] / "assets/mjcf/arm_4dof_calligraphy.xml"
PAPER = "a4_paper_sheet"
NIB = "brush_contact"
# Offset from paper centre, half length, initial and final commanded indentation (mm).
STROKES = [(60, 65, 0.16, 0.16), (0, 45, 0.50, 0.50), (-60, 85, 0.55, 0.12)]


def load_model():
    """Extend the generated MJCF in memory. Keep the original wrist/table collision."""
    root = ET.parse(MODEL).getroot()
    root.find("compiler").set("meshdir", str(MODEL.parent))
    root.find("option").set("cone", "elliptic")
    paper = root.find(f".//geom[@name='{PAPER}']")
    asset = root.find("asset")
    ET.SubElement(asset, "texture", name="ink", type="2d", builtin="flat",
                  rgb1="1 1 1", width="630", height="891")
    asset.find(f"material[@name='{paper.get('material')}']").set("texture", "ink")

    wrist = root.find(".//body[@name='link4_wrist_brush']")
    tip = np.fromstring(wrist.find("site[@name='brush_tip']").get("pos"), sep=" ")
    # The sphere's forward pole coincides with the end of the CAD brush.
    radius = 0.0015
    tip[0] -= radius
    ET.SubElement(wrist, "geom", name=NIB, type="sphere", size=str(radius),
                  pos=" ".join(map(str, tip)), group="3", mass="0",
                  contype="0", conaffinity="0")
    # Explicit pair so neither the wrist mesh nor the table also acts as the paper.
    ET.SubElement(ET.SubElement(root, "contact"), "pair", geom1=NIB, geom2=PAPER,
                  condim="3", friction="0.04 0.04 0.001 0.0001 0.0001",
                  solref="0.03 1", solimp="0.65 0.65 0.001")
    return mj.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))


def vertical_ik(model, xyz):
    """Elbow-up branch of this 4R arm with q2 + q3 + q4 = -pi/2."""
    x, y, z = xyz
    a = model.body("link3_forearm").pos[0]
    b = model.body("link4_wrist_brush").pos[0]
    r = np.hypot(x, y)
    h = z + model.site("brush_tip").pos[0] - model.body("link1_shoulder").pos[2]
    c = (r*r + h*h - a*a - b*b) / (2*a*b)
    if not -1 <= c <= 1:
        raise ValueError(f"Unreachable point {xyz}")
    elbow = -np.arccos(c)
    shoulder = np.arctan2(h, r) - np.arctan2(b*np.sin(elbow), a + b*c)
    q = np.array([np.arctan2(y, x), shoulder, elbow, -np.pi/2 - shoulder - elbow])
    if np.any(q < model.jnt_range[:, 0]) or np.any(q > model.jnt_range[:, 1]):
        raise ValueError(f"Joint limit at {xyz}")
    return q


def trajectory(model, home):
    """Cartesian quintics, with complete stops before lowering and lifting."""
    paper = model.geom(PAPER)
    centre = paper.pos.copy()
    centre[2] += paper.size[2]
    dt = model.opt.timestep
    start = home
    moves = [(3, home, "hold")]
    for i, (y, half, depth0, depth1) in enumerate(STROKES):
        above = centre + np.array([-half, y, 10]) / 1000
        begin = centre + np.array([-half, y, -depth0]) / 1000
        end = centre + np.array([half, y, -depth1]) / 1000
        lifted = centre + np.array([half, y, 10]) / 1000
        moves.extend([(2, above, "travel"), (0.8, begin, "lower"),
                      (4, end, f"stroke{i+1}"), (0.8, lifted, "lift")])
    moves.append((2, home, "travel"))
    for seconds, goal, phase in moves:
        steps = round(seconds / dt)
        for i in range(steps):
            u = i / steps
            yield phase, start + (goal - start) * (u**3 * (10 + u*(-15 + 6*u)))
        start = goal
    yield "travel", home


class Brush:
    def __init__(self):
        m = self.model = load_model()
        d = self.data = mj.MjData(m)
        mj.mj_resetDataKeyframe(m, d, m.key("home").id)
        mj.mj_forward(m, d)
        self.home = d.site("brush_tip").xpos.copy()
        self.pair = {m.geom(NIB).id, m.geom(PAPER).id}
        self.texture = m.texture("ink").id
        t = self.texture
        h, w = m.tex_height[t], m.tex_width[t]
        addr = m.tex_adr[t]
        self.image = m.tex_data[addr:addr + h*w*3].reshape(h, w, 3)
        self.dirty = False
        self.force = np.zeros(6)

    def paint(self, point, normal):
        """Map the measured contact to top-face UV. Image rows run towards -Y."""
        paper = self.model.geom(PAPER)
        uv = (point[:2] - paper.pos[:2]) / (2 * paper.size[:2]) + 0.5
        if np.any(uv < 0) or np.any(uv > 1):
            return
        h, w = self.image.shape[:2]
        x, y = round(uv[0]*(w-1)), round((1-uv[1])*(h-1))
        # Illustrative force-to-width curve for this soft contact, not a brush calibration.
        pressure = min(normal / 1.0, 1.0)
        radius = round(2 + 8*pressure)
        left, right = max(x-radius, 0), min(x+radius+1, w)
        top, bottom = max(y-radius, 0), min(y+radius+1, h)
        dy, dx = np.ogrid[top-y:bottom-y, left-x:right-x]
        patch = self.image[top:bottom, left:right]
        mask = dx*dx + dy*dy <= radius*radius
        patch[mask] = np.minimum(patch[mask], round(110 - 100*pressure))
        self.dirty = True

    def step(self, q, velocity):
        m, d = self.model, self.data
        mj.mj_step1(m, d)
        # For these direct position servos: tau = kp*(ctrl-qpos) - kv*qvel.
        # Keep compensation inside the actuator so its force limits still apply.
        kp, kv = m.actuator_gainprm[:, 0], -m.actuator_biasprm[:, 2]
        command = q + (d.qfrc_bias + kv * velocity) / kp
        d.ctrl[:] = np.clip(command, *m.actuator_ctrlrange.T)
        mj.mj_step2(m, d)
        # Contacts and site_xpos refer to the same pre-integration sample.
        normal = 0.0
        for index, contact in enumerate(d.contact):
            if {contact.geom1, contact.geom2} != self.pair:
                names = [m.geom(g).name for g in contact.geom]
                raise RuntimeError(f"Unexpected contact at {d.time:.3f} s: {names}")
            mj.mj_contactForce(m, d, index, self.force)
            if self.force[0] > 0:
                normal += self.force[0]
                self.paint(contact.pos, self.force[0])
        return normal

    def run(self, viewer=None):
        m, d = self.model, self.data
        dt = m.opt.timestep
        path = iter(trajectory(m, self.home))
        phase, target = next(path)
        q = prev = vertical_ik(m, target)
        drift = 0.0
        stats = {f"stroke{i+1}": [] for i in range(len(STROKES))}
        start = time.monotonic()
        for i, (next_phase, next_target) in enumerate(path):
            nxt = vertical_ik(m, next_target)
            normal = self.step(q, (nxt - prev) / (2*dt))
            actual = d.site("brush_tip").xpos
            if phase == "hold":
                drift = max(drift, abs(actual[2] - self.home[2])*1000)
            if phase == "travel" and normal > 0:
                raise RuntimeError("Brush still in contact during pen-up travel")
            if phase in stats:
                stats[phase].append((normal, np.linalg.norm(actual[:2]-target[:2])*1000))
            prev, q = q, nxt
            phase, target = next_phase, next_target
            if viewer is not None and i % 10 == 0:
                if not viewer.is_running():
                    return None
                self.refresh(viewer)
                time.sleep(max(0, start + d.time - time.monotonic()))
        mj.mj_forward(m, d)
        result = {"home_drift_mm": float(drift), "ink_pixels": int((self.image[:,:,0]<255).sum())}
        for name, samples in stats.items():
            forces, errors = np.asarray(samples).T
            result[name] = {"mean_force_N": float(forces.mean()),
                            "max_force_N": float(forces.max()),
                            "contact_fraction": float((forces > 0).mean()),
                            "xy_rmse_mm": float(np.sqrt(np.mean(errors**2)))}
        return result

    def refresh(self, viewer):
        if self.dirty:
            viewer.update_texture(self.texture)
            self.dirty = False
        viewer.sync()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--headless", action="store_true", help="Run without opening the viewer")
    args = parser.parse_args()
    brush = Brush()
    if args.headless:
        print(json.dumps(brush.run(), indent=2))
        return
    import mujoco.viewer as viewer
    with viewer.launch_passive(brush.model, brush.data, show_left_ui=False,
                               show_right_ui=False) as window:
        with window.lock():
            window.opt.geomgroup[3] = 0
            window.opt.sitegroup[4] = 0
            window.cam.lookat[:] = [0.21, 0, 0.06]
            window.cam.distance = 0.79
            window.cam.azimuth = 115
            window.cam.elevation = -54
        result = brush.run(window)
        if result is not None:
            print(json.dumps(result, indent=2), flush=True)
            while window.is_running():
                brush.refresh(window)
                time.sleep(0.03)


if __name__ == "__main__":
    main()
