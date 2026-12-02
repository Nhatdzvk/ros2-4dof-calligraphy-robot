"""MuJoCo closed loop. Time is indexed in physics steps, independently of ROS."""

from pathlib import Path
from xml.etree import ElementTree as ET

import mujoco as mj
import numpy as np

from robo_artist.contracts import PenConfig, SimStepSample
from robo_artist.planning.profiles import sample_quintic_hermite
from robo_artist.portability import read_stl_triangles
from robo_artist.robotics.dh_model import forward_kinematics, mesh_frames
from robo_artist.simulation.virtual_canvas import VirtualInkCanvas

DT = 0.002


def _rotation(quat):
    matrix = np.empty(9)
    mj.mju_quat2Mat(matrix, quat)
    return matrix.reshape(3, 3)


def _rpy(angles):
    roll, pitch, yaw = angles
    a, b, c = np.cos([roll, pitch, yaw])
    u, v, w = np.sin([roll, pitch, yaw])
    return np.array(
        [
            [b * c, c * v * u - w * a, c * v * a + w * u],
            [b * w, w * v * u + c * a, w * v * a - c * u],
            [-v, b * u, b * a],
        ]
    )


def verify_mjcf_kinematics_and_statics(mjcf_path, urdf_path, robot_cfg, test_q_rad):
    model = mj.MjModel.from_xml_path(str(mjcf_path))
    data = mj.MjData(model)
    urdf = ET.parse(urdf_path)
    specs = [(robot_cfg.base_mesh, robot_cfg.base_inertial)] + [
        (link.mesh, link.inertial) for link in robot_cfg.links
    ]
    errors = dict(
        mass_kg=0.0,
        com_m=0.0,
        inertia_kgm2=0.0,
        tcp_m=0.0,
        tool_axis=0.0,
        gravity_nm=0.0,
    )
    for mesh, cfg in specs:
        name = Path(mesh.rel_path).stem
        u = urdf.find(f"link[@name='{name}']/inertial")
        if u is None:
            raise ValueError(f"Missing URDF inertial for {name}")
        b = model.body(name)
        origin = u.find("origin")
        xyz = np.fromstring(origin.get("xyz", "0 0 0"), sep=" ")
        rot = _rpy(np.fromstring(origin.get("rpy", "0 0 0"), sep=" "))

        def tensor(vals):
            xx, yy, zz, xy, xz, yz = vals
            return np.array([[xx, xy, xz], [xy, yy, yz], [xz, yz, zz]])

        umass = float(u.find("mass").get("value"))
        inertia = u.find("inertia")
        ui = (
            rot
            @ tensor(
                [
                    float(inertia.get(k))
                    for k in ("ixx", "iyy", "izz", "ixy", "ixz", "iyz")
                ]
            )
            @ rot.T
        )
        r = _rotation(b.iquat)
        mi = r @ np.diag(b.inertia) @ r.T
        for key, actual, ur, nominal in (
            ("mass_kg", b.mass, umass, cfg.mass_kg),
            ("com_m", b.ipos, xyz, cfg.com_xyz_m),
            ("inertia_kgm2", mi, ui, tensor(cfg.ixx_iyy_izz_ixy_ixz_iyz)),
        ):
            if not all(np.isfinite(value).all() for value in (actual, ur, nominal)):
                raise ValueError(f"Nonfinite {key} for {name}")
            errors[key] = max(
                errors[key],
                float(np.max(np.abs(actual - ur))),
                float(np.max(np.abs(ur - nominal))),
            )
    joints = [model.joint(n) for n in robot_cfg.joint_names]
    poses = np.asarray(test_q_rad, dtype=float)
    if (
        poses.ndim != 2
        or poses.shape[1] != 4
        or not len(poses)
        or not np.isfinite(poses).all()
    ):
        raise ValueError("Expected nonempty finite Nx4 verification poses")
    for q in poses:
        for joint, angle in zip(joints, q):
            data.qpos[joint.qposadr] = angle
        mj.mj_forward(model, data)
        tcp = forward_kinematics(q, robot_cfg)[1]
        site = data.site("brush_tip")
        errors["tcp_m"] = max(errors["tcp_m"], np.linalg.norm(site.xpos - tcp[:3, 3]))
        errors["tool_axis"] = max(
            errors["tool_axis"],
            np.linalg.norm(site.xmat.reshape(3, 3)[:, 0] - tcp[:3, 0]),
        )
        frames = mesh_frames(q, robot_cfg)
        tau = np.zeros(4)
        for i, (_, cfg) in enumerate(specs[1:], start=1):
            frame = frames[i]
            center = frame[:3, :3] @ cfg.com_xyz_m + frame[:3, 3]
            support = -cfg.mass_kg * model.opt.gravity
            for j in range(1, i + 1):
                axis = frames[j][:3, 2] if j == 1 else -frames[j][:3, 1]
                tau[j - 1] += axis @ np.cross(center - frames[j][:3, 3], support)
        bias = np.array([data.qfrc_bias[j.dofadr[0]] for j in joints])
        errors["gravity_nm"] = max(errors["gravity_nm"], np.max(np.abs(bias - tau)))
    limits = dict(
        mass_kg=1e-8,
        com_m=1e-8,
        inertia_kgm2=1e-8,
        tcp_m=1e-5,
        tool_axis=1e-6,
        gravity_nm=1e-6,
    )
    for key, value in errors.items():
        if not np.isfinite(value) or value > limits[key]:
            raise ValueError(
                f"Model verification failed: {key}={value:g} (limit {limits[key]:g})"
            )
    return errors


def _slab_vertices(triangles, lo, hi):
    """Vertices of triangles clipped by two axial planes, in CAD millimetres."""
    verts = triangles.reshape(-1, 3)
    chunks = [verts[(verts[:, 0] >= lo) & (verts[:, 0] <= hi)]]
    ends = np.roll(triangles, -1, axis=1).reshape(-1, 3)
    for boundary in (lo, hi):
        crossed = (verts[:, 0] - boundary) * (ends[:, 0] - boundary) < 0
        a, b = verts[crossed], ends[crossed]
        chunks.append(
            a + (b - a) * ((boundary - a[:, 0]) / (b[:, 0] - a[:, 0]))[:, None]
        )
    return np.unique(np.concatenate(chunks), axis=0)


def _runtime_model(path, paper, size):
    path = Path(path).resolve()
    root = ET.parse(path).getroot()
    assets = root.find("asset")
    for mesh in assets.findall("mesh"):
        mesh.set("file", str((path.parent / mesh.attrib["file"]).resolve()))
    # MuJoCo collides convex hulls. Partition the distal taper without masking
    # any link pair; isolate the bristles so their compliance does not soften the holder.
    for name, cuts in (
        ("link3_forearm", [-1000, 160, 195, 205, 215, 1000]),
        ("link4_wrist_brush", [-1000, 48.1, 90.1, 1000]),
    ):
        mesh = assets.find(f"mesh[@name='{name}']")
        tris = read_stl_triangles(mesh.get("file"))
        body = root.find(f".//body[@name='{name}']")
        visual = body.find(f"geom[@mesh='{name}']")
        visual.attrib.update(contype="0", conaffinity="0")
        for i, (lo, hi) in enumerate(zip(cuts, cuts[1:])):
            vertices = _slab_vertices(tris, lo, hi)
            part = f"{name}_part_{i}"
            ET.SubElement(
                assets,
                "mesh",
                name=part,
                scale=mesh.get("scale"),
                vertex=" ".join(map(str, vertices.ravel())),
            )
            geom = ET.SubElement(
                body, "geom", type="mesh", mesh=part, group="3", rgba="0 0 0 0"
            )
            if name == "link4_wrist_brush" and i == 2:
                geom.attrib.update(
                    priority="1", solref="0.08 1", solimp="0.001 0.01 0.006 0.5 2"
                )
    frame = paper.T_base_paper

    def coords(values):
        return " ".join(map(str, values))

    ET.SubElement(
        assets,
        "texture",
        name="ink",
        type="2d",
        builtin="flat",
        width="512",
        height="724",
        rgb1="1 1 1",
    )
    ET.SubElement(assets, "material", name="paper_ink", texture="ink", texrepeat="1 1")
    center = frame[:3, 3] + frame[:3, :2] @ (np.asarray(size) / 2)
    world = root.find("worldbody")
    world.find("site[@name='paper_frame']").attrib.update(
        pos=coords(frame[:3, 3]), xyaxes=coords(frame[:3, :2].T.ravel())
    )
    ET.SubElement(
        world,
        "geom",
        name="paper",
        type="box",
        size=coords([size[0] / 2, size[1] / 2, 0.0001]),
        pos=coords(center - 0.0001 * frame[:3, 2]),
        xyaxes=coords(frame[:3, :2].T.ravel()),
        material="paper_ink",
    )
    return mj.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))


class MujocoClosedLoopRunner:
    def __init__(
        self,
        mjcf_path,
        robot_cfg,
        paper_cal,
        traj,
        brush_cfg,
        canvas_size_m=(0.210, 0.297),
    ):
        self.cfg, self.paper, self.tool = robot_cfg, paper_cal, brush_cfg
        if tuple(traj.joint_names) != robot_cfg.joint_names or traj.t_s[0] != 0:
            raise ValueError("Expected ordered robot joints and time origin zero")
        if not all(
            np.isfinite(a).all()
            for a in (
                traj.q_rad,
                traj.dq_radps,
                traj.ddq_radps2,
                traj.p_ref_base_m,
                traj.t_s,
            )
        ):
            raise ValueError("Nonfinite reference")
        self.model = _runtime_model(mjcf_path, paper_cal, canvas_size_m)
        if abs(self.model.opt.timestep - DT) > 1e-12:
            raise ValueError("Expected a 2 ms model")
        self.data = mj.MjData(self.model)
        self.canvas = VirtualInkCanvas(canvas_size_m)
        self.steps = int(np.ceil(round(traj.t_s[-1] / DT, 10)))
        clock = np.arange(self.steps + 1) * DT
        self.q_ref, self.v_ref, _ = sample_quintic_hermite(traj, clock)
        self.reference_xyz = np.column_stack(
            [np.interp(clock, traj.t_s, p) for p in traj.p_ref_base_m.T]
        )
        self.qadr = [int(self.model.joint(n).qposadr[0]) for n in traj.joint_names]
        self.vadr = [int(self.model.joint(n).dofadr[0]) for n in traj.joint_names]
        self.motors = [self.model.actuator(n + "_motor").id for n in traj.joint_names]
        self.data.qpos[self.qadr] = self.q_ref[0]
        self.data.qvel[self.vadr] = self.v_ref[0]
        mj.mj_forward(self.model, self.data)
        self.site = self.data.site("brush_tip")
        self.next_step = 0
        self.squared_error = 0.0
        self.error_mm = 0.0
        self.pitch_offset = sum(link.theta_offset_rad for link in robot_cfg.links[1:])

    @property
    def rmse_mm(self):
        return float(np.sqrt(self.squared_error / max(1, self.next_step)))

    def step_pd_2ms(self, step_idx):
        """Sample k=0 is the initial state; k>0 integrates once from k-1."""
        if step_idx != self.next_step:
            raise ValueError(f"Expected consecutive step {self.next_step}")
        m, d = self.model, self.data
        if step_idx:
            i = min(step_idx - 1, self.steps)
            # Mass-scaled critically damped joint PD. qfrc_bias includes gravity
            # and Coriolis. The motor limits in the compiled model remain active.
            omega = 90.0
            command = np.zeros(m.nv)
            command[self.vadr] = omega**2 * (
                self.q_ref[i] - d.qpos[self.qadr]
            ) + 2 * omega * (self.v_ref[i] - d.qvel[self.vadr])
            torque = np.empty(m.nv)
            mj.mj_mulM(m, d, torque, command)
            d.ctrl[self.motors] = (torque + d.qfrc_bias)[self.vadr]
            mj.mj_step(m, d)
            mj.mj_forward(m, d)  # kinematics and bias at the new state
        xyz = self.site.xpos.copy()
        uvz = (xyz - self.paper.p0_base_m) @ self.paper.T_base_paper[:3, :3]
        if not np.isfinite(xyz).all():
            raise RuntimeError("MuJoCo produced nonfinite TCP state")
        self.canvas.step_deposit(step_idx, DT, uvz, self.tool)
        contact = bool(uvz[2] <= 0)
        width = 0.0
        if contact:
            if isinstance(self.tool, PenConfig):
                width = self.tool.line_width_m
            else:
                depth = min(-uvz[2], self.tool.max_penetration_m)
                width = min(
                    self.tool.max_width_m,
                    self.tool.min_width_m
                    + self.tool.stiffness_k * depth**self.tool.exponent_gamma,
                )
        self.error_mm = float(
            1000 * np.linalg.norm(xyz - self.reference_xyz[min(step_idx, self.steps)])
        )
        self.squared_error += self.error_mm**2
        self.next_step += 1
        q = d.qpos[self.qadr].copy()
        return SimStepSample(
            step_idx,
            step_idx * DT,
            q,
            d.qvel[self.vadr].copy(),
            xyz,
            uvz,
            float(q[1:].sum() + self.pitch_offset),
            contact,
            width,
        )
