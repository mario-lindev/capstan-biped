"""MuJoCo contact model of the robot, with a stretchy rope drive on every joint.

Needs the `sim` extra: pip install "capstan-biped[sim]"

`base="planar"` is the phase 3 robot on a boom (free to move forward, up and to
pitch, held sideways). `base="rail"` is the phase 2 leg on a vertical rail.
"""
from pathlib import Path

import mujoco
import numpy as np

from . import design as d
from .rope import Rope, RopeDrive

MESH_DIR = Path(__file__).resolve().parents[2] / "cad" / "assembly"
DT = 0.000125
CONTROL_STEPS = 8            # 1 kHz control
LEG_JOINTS = ("hip", "knee", "ankle")
HIP_Y = d.STANCE_M / 2 - 0.005   # leg frame origin, so feet sit d.STANCE_M apart
TORSO_PLATE_Y = -0.089

NYLON, SHADE, MOTOR, TPU = "0.16 0.17 0.19 1", "0.96 0.46 0.12 1", "0.62 0.65 0.69 1", "0.08 0.45 0.42 1"


def _inertia_box(mass, sx, sy, sz):
    return [mass * (sy ** 2 + sz ** 2) / 12, mass * (sx ** 2 + sz ** 2) / 12, mass * (sx ** 2 + sy ** 2) / 12]


class _Body:
    """Collects point-ish masses and returns one MJCF inertial element."""

    def __init__(self):
        self.items = []

    def add(self, mass, pos, size):
        self.items.append((mass, np.array(pos, float), np.array(_inertia_box(mass, *size))))

    def xml(self):
        total = sum(m for m, _, _ in self.items)
        com = sum(m * p for m, p, _ in self.items) / total
        tensor = np.zeros((3, 3))
        for m, p, i in self.items:
            r = p - com
            tensor += np.diag(i) + m * (r @ r * np.eye(3) - np.outer(r, r))
        xx, yy, zz = np.diag(tensor)
        full = (xx, yy, zz, tensor[0, 1], tensor[0, 2], tensor[1, 2])
        return (f'<inertial mass="{total:.5f}" pos="{com[0]:.5f} {com[1]:.5f} {com[2]:.5f}" '
                f'fullinertia="{" ".join(f"{v:.8f}" for v in full)}"/>')


def _leg_xml(side, visual):
    s = 1 if side == "r" else -1
    p, small = d.PRINTED_KG, 0.045 + d.PRINTED_KG["encoder cap"]
    motor, pod, disc = (0.092, 0.0465, 0.092), (0.05, 0.04, 0.05), (0.13, 0.018, 0.13)
    ankle_motor_z = -(d.SHANK_M - d.JOINTS[2].centre_distance_m)

    thigh = _Body()
    thigh.add(p["thigh link"], (0, 0, -0.09), (0.07, 0.016, 0.28))
    thigh.add(p["joint drum"], (0, s * -0.017, 0), disc)
    thigh.add(d.MOTOR_MASS_KG, (0, s * 0.031, 0), motor)
    thigh.add(p["drive drum"] + small, (0, s * 0.065, 0), pod)
    shank = _Body()
    shank.add(p["shank link"], (0, s * 0.046, -0.09), (0.06, 0.016, 0.25))
    shank.add(p["joint drum"], (0, s * 0.065, 0), disc)
    shank.add(d.MOTOR_MASS_KG, (0, s * 0.0148, ankle_motor_z), motor)
    shank.add(p["drive drum"] + small + 0.045, (0, s * -0.019, ankle_motor_z), pod)
    foot = _Body()
    foot.add(p["foot"], (0.02, s * 0.005, -0.04), (0.17, 0.07, 0.03))
    foot.add(p["ankle drum"] + small, (0, s * -0.019, 0.01), (0.13, 0.018, 0.1))

    def mesh(name, rgba, extra=""):
        return f'<geom class="look" type="mesh" mesh="{name}_{side}" rgba="{rgba}" {extra}/>' if visual else ""

    def can(y, z):
        return (f'<geom class="look" type="cylinder" size="0.046 0.0225" pos="0 {s * y} {z}" euler="90 0 0" rgba="{MOTOR}"/>'
                f'<geom class="look" type="cylinder" size="0.034 0.0238" pos="0 {s * y} {z}" euler="90 0 0" rgba="0.12 0.12 0.13 1"/>')

    lim = {j.name: f'{j.lower_rad} {j.upper_rad}' for j in d.JOINTS}
    sole_x, half = (d.TOE_M - d.HEEL_M) / 2, (d.TOE_M + d.HEEL_M) / 2
    return f'''
    <body name="thigh_{side}" pos="0 {s * HIP_Y} 0">
      <joint name="hip_{side}" axis="0 -1 0" range="{lim['hip']}"/>{thigh.xml()}
      {mesh("thigh_link", NYLON)}{mesh("joint_drum", SHADE, f'pos="0 {s * -0.026} 0"')}
      {can(0.0313, 0)}{mesh("drive_drum", SHADE, f'pos="0 {s * 0.056} 0"')}
      <body name="shank_{side}" pos="0 0 {-d.THIGH_M}">
        <joint name="knee_{side}" axis="0 1 0" range="{lim['knee']}"/>{shank.xml()}
        {mesh("shank_link", NYLON)}{mesh("joint_drum", SHADE, f'pos="0 {s * 0.056} 0"')}
        {can(0.0147, ankle_motor_z)}{mesh("drive_drum", SHADE, f'pos="0 {s * -0.028} {ankle_motor_z}"')}
        <body name="foot_{side}" pos="0 0 {-d.SHANK_M}">
          <joint name="ankle_{side}" axis="0 -1 0" range="{lim['ankle']}"/>{foot.xml()}
          {mesh("ankle_drum", SHADE, f'pos="0 {s * -0.010} 0"')}{mesh("foot", NYLON)}{mesh("foot_sole_tpu", TPU)}
          <geom name="sole_{side}" type="box" size="{half} {d.FOOT_WIDTH_M / 2} 0.004"
                pos="{sole_x} {s * 0.005} {-d.ANKLE_HEIGHT_M + 0.004}" group="4" mass="0"/>
        </body>
      </body>
    </body>'''


def build_xml(base="planar", visual=None):
    """MJCF text. `visual` uses the CAD meshes; default is to use them if they exist."""
    if base not in ("planar", "rail"):
        raise ValueError("base must be 'planar' or 'rail'")
    visual = MESH_DIR.is_dir() if visual is None else visual
    small = 0.045
    p, share = d.PRINTED_KG, 1.0 if base == "planar" else 0.5
    top = d.JOINTS[0].centre_distance_m
    sides = ("r", "l") if base == "planar" else ("r",)
    torso = _Body()
    torso.add(p["torso frame"] * share, (0, 0, 0.09), (0.09, 0.07, 0.28))
    torso.add(d.ELECTRONICS_KG * share, (0, 0, 0.285), (0.12, 0.10, 0.04))
    torso.add(d.S1_MASS_KG * 6 * share, (-0.008, 0, 0.262), (0.16, 0.14, 0.012))
    torso.add(p["electronics tray"] * share, (0.006, 0, 0.256), (0.19, 0.17, 0.003))
    if base == "planar":                                       # the one-leg rig has no bodywork
        torso.add(p["body shell"], (0.005, 0, 0.27), (0.20, 0.18, 0.12))
    look = ""
    for side in sides:
        s = 1 if side == "r" else -1
        y = s * (HIP_Y - 0.050)
        torso.add(d.MOTOR_MASS_KG, (0, y, top), (0.092, 0.0465, 0.092))
        torso.add(p["drive drum"] + small, (0, s * (HIP_Y - 0.017), top), (0.05, 0.02, 0.05))
        torso.add(0.045, (0, s * (HIP_Y - 0.04), 0), (0.03, 0.06, 0.03))
        if visual:
            look += f'''<geom class="look" type="mesh" mesh="torso_plate_{side}" pos="0 {s * HIP_Y} 0" rgba="{NYLON}"/>
            <geom class="look" type="cylinder" size="0.046 0.0225" pos="0 {y} {top}" euler="90 0 0" rgba="{MOTOR}"/>
            <geom class="look" type="cylinder" size="0.034 0.0238" pos="0 {y} {top}" euler="90 0 0" rgba="0.12 0.12 0.13 1"/>
            <geom class="look" type="mesh" mesh="drive_drum_{side}" pos="0 {s * (HIP_Y - 0.026)} {top}" rgba="{SHADE}"/>'''
    if visual:
        for x, z in ((0.023, 0.235), (-0.023, 0.235), (0.023, 0.189), (-0.023, 0.189)):
            look += f'<geom class="look" type="mesh" mesh="torso_spacer" pos="{x} 0 {z}" rgba="{MOTOR}"/>'
        look += f'<geom class="look" type="box" size="0.028 0.03 0.008" pos="0 0 0.258" rgba="0.1 0.5 0.28 1"/>'
    meshes = ""
    if visual:
        for name in ("thigh_link", "shank_link", "joint_drum", "ankle_drum", "drive_drum", "foot", "foot_sole_tpu", "torso_plate"):
            meshes += f'<mesh name="{name}_r" file="{name}.stl" scale="0.001 0.001 0.001"/>'
            meshes += f'<mesh name="{name}_l" file="{name}.stl" scale="0.001 -0.001 0.001"/>'
        meshes += '<mesh name="torso_spacer" file="torso_spacer.stl" scale="0.001 0.001 0.001"/>'
    slides = '<joint name="z" type="slide" axis="0 0 1" limited="false"/>'
    if base == "planar":
        slides = ('<joint name="x" type="slide" axis="1 0 0" limited="false"/>' + slides +
                  '<joint name="pitch" type="hinge" axis="0 1 0" limited="false"/>')
    return f'''<mujoco model="capstan_biped_{base}">
  <compiler angle="radian" meshdir="{MESH_DIR}" inertiafromgeom="false"/>
  <option timestep="{DT}" integrator="implicitfast" cone="elliptic" impratio="5"/>
  <statistic extent="1.2" center="0 0 0.35"/>
  <visual><global offwidth="1920" offheight="1080"/><quality shadowsize="8192" offsamples="8"/>
    <map znear="0.02" zfar="30"/><headlight ambient="0.35 0.35 0.35" diffuse="0.35 0.35 0.35" specular="0.1 0.1 0.1"/></visual>
  <default>
    <joint damping="0.05" limited="true" armature="0.0005"/>
    <geom friction="0.9 0.005 0.0001" solref="0.008 1"/>
    <default class="look"><geom contype="0" conaffinity="0" group="1" mass="0"/></default>
  </default>
  <asset>{meshes}
    <texture name="sky" type="skybox" builtin="gradient" rgb1="0.96 0.965 0.97" rgb2="0.82 0.845 0.87" width="256" height="1536"/>
    <texture name="tile" type="2d" builtin="checker" rgb1="0.90 0.91 0.92" rgb2="0.86 0.87 0.885" width="512" height="512"/>
    <material name="floor" texture="tile" texrepeat="2.5 2.5" texuniform="true" reflectance="0"/>
  </asset>
  <worldbody>
    <light pos="-0.6 1.6 2.6" dir="0.25 -0.55 -0.9" directional="true" diffuse="0.65 0.65 0.65" castshadow="true"/>
    <geom name="floor" type="plane" size="20 20 0.1" material="floor"/>
    <body name="torso" pos="0 0 0">{slides}{torso.xml()}{look}
    {"".join(_leg_xml(s, visual) for s in sides)}
    </body>
  </worldbody>
  <contact>{"".join(f'<pair geom1="floor" geom2="sole_{s}" friction="0.9 0.9 0.005 0.0001 0.0001" solref="0.008 1"/>' for s in sides)}</contact>
</mujoco>'''


def leg_ik(dx, dz, pitch=0.0):
    """Hip, knee and ankle angles that put the ankle at (dx, dz) from the hip, foot level."""
    reach = np.hypot(dx, dz)
    longest = d.THIGH_M + d.SHANK_M
    if not 0.12 < reach <= longest:
        raise ValueError(f"foot target is {reach:.3f} m from the hip; the leg reaches {longest} m")
    knee = 2 * np.arccos(reach / longest)
    hip = np.arctan2(dx, -dz) + knee / 2
    return np.array([hip + pitch, knee, knee - hip])


class Robot:
    """Physics, rope drives and sensors. Torques in, encoder readings out."""

    def __init__(self, base="planar", visual=False, drive=d.DRIVE, pretension_n=None, rope=None):
        self.base, self.drive = base, drive
        self.model = mujoco.MjModel.from_xml_string(build_xml(base, visual))
        self.data = mujoco.MjData(self.model)
        self.sides = ("r", "l") if base == "planar" else ("r",)
        self.nb = 3 if base == "planar" else 1
        self.nj = 3 * len(self.sides)
        self.ropes = [RopeDrive(drive=drive, rope=rope or Rope(span_m=spec.centre_distance_m + 0.03),
                                pretension_n=pretension_n)
                      for _ in self.sides for spec in d.JOINTS]
        self.feet = [self.model.body(f"foot_{s}").id for s in self.sides]
        self.mass = float(self.model.body_subtreemass[1])
        self.rotor = d.ROTOR_INERTIA_KG_M2 * drive.ratio ** 2
        self.motor_nm = np.zeros(self.nj)
        self.torque = np.zeros(self.nj)
        self._clear_extremes()

    def _clear_extremes(self):
        self._tight, self._slack = np.zeros(self.nj), np.full(self.nj, np.inf)
        self._torque, self._ground = np.zeros(self.nj), np.zeros(len(self.sides))

    def extremes(self):
        """Largest and smallest values since the last call, so short impacts are not missed."""
        out = {"tight": self._tight, "slack": self._slack, "peak_torque": self._torque, "peak_force": self._ground}
        self._clear_extremes()
        return out

    def set_pose(self, base, joints):
        self.data.qpos[:] = np.concatenate([base, joints])
        self.data.qvel[:] = 0
        for rope, q in zip(self.ropes, joints):
            rope.reset(q)
        mujoco.mj_forward(self.model, self.data)

    def command(self, joint_torque):
        gain = self.drive.ratio * self.drive.efficiency
        limit = d.JOINT.motor_limit_nm
        self.motor_nm = np.clip(np.asarray(joint_torque) / gain, -limit, limit)

    def step(self):
        q, v = self.data.qpos[self.nb:], self.data.qvel[self.nb:]
        for i, rope in enumerate(self.ropes):
            self.torque[i] = rope.step(self.motor_nm[i], q[i], v[i], DT)
            self._tight[i] = max(self._tight[i], rope.tight_n, rope.slack_n)
            self._slack[i] = min(self._slack[i], rope.tight_n, rope.slack_n)
        self.data.qfrc_applied[self.nb:] = self.torque
        np.maximum(self._torque, np.abs(self.torque), out=self._torque)
        mujoco.mj_step(self.model, self.data)
        for i in range(len(self.sides)):
            self._ground[i] = max(self._ground[i], self.foot_force(i))

    @property
    def rope_rate(self):
        """Motor speed minus joint speed, both at the joint, in rad/s."""
        return np.array([r.motor_rad_s for r in self.ropes]) / self.drive.ratio - self.data.qvel[self.nb:]

    def foot_force(self, index):
        """Vertical ground force on one foot in N."""
        total, sole = np.zeros(6), self.model.geom(f"sole_{self.sides[index]}").id
        up = 0.0
        for c in range(self.data.ncon):
            if sole in self.data.contact[c].geom:
                mujoco.mj_contactForce(self.model, self.data, c, total)
                up += total[0]
        return up

    @property
    def com(self):
        return self.data.subtree_com[1].copy()
