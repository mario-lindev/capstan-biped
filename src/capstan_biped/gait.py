"""Controllers for phase 2 (leg on a rail) and phase 3 (planar biped on a boom).

Walking is planned with zero-moment-point preview control on a linear inverted
pendulum, then tracked with inverse dynamics. The controller uses the simulated
base position and velocity directly; a real robot has to estimate them from the
IMU and encoders, which is not done here.
"""
from dataclasses import dataclass, field

import mujoco
import numpy as np

from . import design as d
from .robot import CONTROL_STEPS, DT, Robot, leg_ik

ROPE_DAMPING = 8.0           # N m s/rad between motor and joint, calms the rope resonance
TICK = DT * CONTROL_STEPS
LAND_W = 8.0                 # landing stiffness, rad/s
FOOT_MID = 0.020             # planned pressure point, forward of the ankle


@dataclass
class Log:
    rows: list = field(default_factory=list)
    frames: list = field(default_factory=list)

    def column(self, name):
        return np.array([r[name] for r in self.rows])


def _preview_gains(dt, height, horizon, q_err=1.0, r=1e-6):
    """Kajita-style preview gains for a cart-table model."""
    a = np.array([[1, dt, dt * dt / 2], [0, 1, dt], [0, 0, 1]])
    b = np.array([[dt ** 3 / 6], [dt * dt / 2], [dt]])
    c = np.array([[1, 0, -height / d.G]])
    big_a = np.block([[np.eye(1), c @ a], [np.zeros((3, 1)), a]])
    big_b = np.vstack([c @ b, b])
    q = np.diag([q_err, 0, 0, 0])
    p = q.copy()
    for _ in range(20000):
        k = np.linalg.solve(r + big_b.T @ p @ big_b, big_b.T @ p @ big_a)
        new = big_a.T @ p @ (big_a - big_b @ k) + q
        if np.abs(new - p).max() < 1e-9 * np.abs(new).max():
            p = new
            break
        p = new
    inv = 1 / (r + (big_b.T @ p @ big_b).item())
    k = inv * (big_b.T @ p @ big_a)
    closed = big_a - big_b @ k
    x = -closed.T @ p @ np.array([[1.0], [0], [0], [0]])
    ahead = np.zeros(horizon)
    ahead[0] = -k[0, 0]
    for i in range(1, horizon):
        ahead[i] = inv * (big_b.T @ x).item()
        x = closed.T @ x
    return a, b, c, k, ahead


def plan_com(zmp, height, dt):
    """Centre-of-mass position, velocity and acceleration that follow a ZMP reference."""
    horizon = int(1.6 / dt)
    a, b, c, k, ahead = _preview_gains(dt, height, horizon)
    ref = np.concatenate([zmp, np.full(horizon + 1, zmp[-1])])
    x, err, out = np.array([[zmp[0]], [0.0], [0.0]]), 0.0, []
    for i in range(len(zmp)):
        out.append(x[:, 0].copy())
        err += (c @ x).item() - ref[i]
        u = -k[0, 0] * err - (k[:, 1:] @ x).item() - ahead @ ref[i + 1:i + 1 + horizon]
        x = a @ x + b * u
    return np.array(out)


@dataclass(frozen=True)
class Walk:
    steps: int = 8
    step_m: float = 0.12
    single_s: float = 0.45
    double_s: float = 0.15
    lift_m: float = 0.035
    hip_height_m: float = 0.455

    @property
    def speed_m_s(self):
        return self.step_m / (self.single_s + self.double_s)


class Plan:
    """Foot, pressure-point and body references sampled every `dt`."""

    def __init__(self, walk, settle=0.8, dt=0.005):
        self.dt, self.walk = dt, walk
        feet, weight, zmp = [], [], []
        here = [0.0, 0.0]                    # ankle x for right, left

        def hold(seconds, w0, w1, z0, z1):
            n = round(seconds / dt)
            for i in range(n):
                u = _smooth((i + 1) / n)
                feet.append([(here[0], 0.0), (here[1], 0.0)])
                weight.append(w0 + (w1 - w0) * u)
                zmp.append(z0 + (z1 - z0) * u)

        mid = FOOT_MID
        hold(settle, 0.5, 0.5, mid, mid)
        stance = 0                           # right foot carries first
        load, point = 0.5, mid
        for k in range(walk.steps):
            swing, target = 1 - stance, here[stance] + mid
            hold(walk.double_s if k else 0.4, load, 1.0 - stance, point, target)
            length = walk.step_m * (0.5 if k == 0 else 1.0)
            goal = here[stance] + (length if k < walk.steps - 1 else 0.0)
            start, n = here[swing], round(walk.single_s / dt)
            for i in range(n):
                u = (i + 1) / n
                x = start + (goal - start) * _smooth(min(1, u * 1.05))
                z = walk.lift_m * np.sin(np.pi * u) ** 2
                pair = [None, None]
                pair[stance], pair[swing] = (here[stance], 0.0), (x, z)
                feet.append(pair)
                weight.append(1.0 - stance)
                zmp.append(target)
            here[swing] = goal
            load, point, stance = 1.0 - stance, target, swing
        hold(0.5, load, 0.5, point, sum(here) / 2 + mid)
        hold(1.2, 0.5, 0.5, sum(here) / 2 + mid, sum(here) / 2 + mid)
        self.feet, self.weight, self.zmp = np.array(feet), np.array(weight), np.array(zmp)
        self.time = len(zmp) * dt
        self.steps_end = here
        self._body()

    def _body(self):
        """Find the torso path that puts the whole robot's mass on the planned path."""
        robot = Robot("planar")
        model, data, z = robot.model, robot.data, self.walk.hip_height_m
        data.qpos[:] = np.concatenate([[0, z, 0], leg_ik(0, d.ANKLE_HEIGHT_M - z), leg_ik(0, d.ANKLE_HEIGHT_M - z)])
        mujoco.mj_fwdPosition(model, data)
        self.com = plan_com(self.zmp, data.subtree_com[1][2], self.dt)
        qs, x = [], 0.0
        for i, feet in enumerate(self.feet):
            for _ in range(12 if i == 0 else 4):
                legs = [leg_ik(fx - x, fz + d.ANKLE_HEIGHT_M - z) for fx, fz in feet]
                data.qpos[:] = np.concatenate([[x, z, 0], *legs])
                mujoco.mj_fwdPosition(model, data)
                x += self.com[i, 0] - data.subtree_com[1][0]
            qs.append(data.qpos.copy())
        q = np.array(qs)
        kernel = np.hanning(9) / np.hanning(9).sum()
        pad = np.pad(q, ((4, 4), (0, 0)), mode="edge")
        self.q = np.stack([np.convolve(pad[:, j], kernel, "valid") for j in range(q.shape[1])], 1)
        self.v = np.gradient(self.q, self.dt, axis=0)
        self.a = np.gradient(self.v, self.dt, axis=0)

    def at(self, t):
        f = min(max(t / self.dt, 0), len(self.q) - 1.001)
        i, u = int(f), f - int(f)
        mix = lambda arr: arr[i] * (1 - u) + arr[i + 1] * u
        return mix(self.q), mix(self.v), mix(self.a), float(mix(self.weight)), self.feet[i]


def _smooth(u):
    return u * u * u * (10 - 15 * u + 6 * u * u)


class Balance:
    """Inverse dynamics: body goals become foot forces, foot forces become torques."""

    def __init__(self, robot, kp=(60.0, 120.0, 220.0), kd=(16.0, 22.0, 30.0)):
        self.r = robot
        self.kp, self.kd = np.array(kp), np.array(kd)
        self.mass_matrix = np.zeros((robot.model.nv, robot.model.nv))
        self.jp, self.jr = np.zeros((3, robot.model.nv)), np.zeros((3, robot.model.nv))

    def foot_jacobian(self, i):
        """Rows: forward, up, pitch, at the point on the sole under the ankle."""
        r = self.r
        point = r.data.xpos[r.feet[i]] + np.array([0, 0, -d.ANKLE_HEIGHT_M])
        mujoco.mj_jac(r.model, r.data, self.jp, self.jr, point, r.feet[i])
        return np.vstack([self.jp[0], self.jp[2], self.jr[1]])

    def torques(self, q, v, a, weight, down):
        """Joint torques for a planar robot. `down` marks planned stance feet."""
        r, nb = self.r, 3
        data = r.data
        mujoco.mj_fullM(r.model, data, self.mass_matrix)
        m = self.mass_matrix.copy()
        m[range(nb, nb + r.nj), range(nb, nb + r.nj)] += r.rotor
        want = a.copy()
        want[:nb] += self.kp * (q[:nb] - data.qpos[:nb]) + self.kd * (v[:nb] - data.qvel[:nb])
        err, rate = q[nb:] - data.qpos[nb:], v[nb:] - data.qvel[nb:]
        want[nb:] += 900 * err + 50 * rate
        jac = [self.foot_jacobian(i) for i in range(2)]
        for i in range(2):
            if down[i]:              # stance leg accelerations follow from a foot that stays put
                own = slice(nb + 3 * i, nb + 3 * i + 3)
                drift = -20.0 * (jac[i] @ data.qvel)
                want[own] = np.linalg.solve(jac[i][:, own], drift - jac[i][:, :nb] @ want[:nb])
        full = m @ want + data.qfrc_bias
        tau = full[nb:].copy()
        share = [weight, 1 - weight]
        for i in range(2):
            if share[i] <= 0:
                continue
            f = np.linalg.solve(jac[i][:, :nb].T, share[i] * full[:nb])
            f[1] = max(f[1], 0.0)
            f[0] = np.clip(f[0], -0.7 * f[1], 0.7 * f[1])
            # + moment about y loads the heel; keep the pressure point inside the sole
            f[2] = np.clip(f[2], -(d.TOE_M - 0.012) * f[1], (d.HEEL_M - 0.012) * f[1])
            tau -= jac[i][:, nb:].T @ f
        return tau + 60 * err + 1.5 * rate - ROPE_DAMPING * r.rope_rate


def run_walk(walk=Walk(), push=None, visual=False, frame_hz=0, on_frame=None, pretension_n=None, drive=d.DRIVE):
    """Walk on a boom. `push` is (start_s, seconds, newtons) applied to the torso."""
    plan = Plan(walk)
    robot = Robot("planar", visual=visual, pretension_n=pretension_n, drive=drive)
    robot.set_pose(plan.q[0][:3], plan.q[0][3:])
    control, log = Balance(robot), Log()
    ticks = int(plan.time / TICK)
    every = int(1 / (frame_hz * TICK)) if frame_hz else 0
    fell = False
    for n in range(ticks):
        t = n * TICK
        q, v, a, weight, feet = plan.at(t)
        down = [feet[i][1] < 1e-4 for i in range(2)]
        robot.command(control.torques(q, v, a, weight, down))
        robot.data.xfrc_applied[1, :] = 0
        if push and push[0] <= t < push[0] + push[1]:
            robot.data.xfrc_applied[1, 0] = push[2]
        for _ in range(CONTROL_STEPS):
            robot.step()
        if n % 5 == 0:
            log.rows.append(_row(t, robot, q, plan))
        if every and n % every == 0 and on_frame:
            on_frame(t, robot)
        if robot.data.qpos[1] < 0.3 or abs(robot.data.qpos[2]) > 0.7:
            fell = True
            break
    return log, {"fell": fell, "distance_m": float(robot.data.qpos[0] - plan.q[0][0]), "time_s": n * TICK}, plan


def run_stand(push=None, seconds=3.0, **kwargs):
    """Stand still on two feet, optionally while being pushed."""
    still = Walk(steps=0)
    plan_time = max(0.0, seconds - 2.5)
    return _stand(still, plan_time, push, **kwargs)


def _stand(walk, extra, push, visual=False, frame_hz=0, on_frame=None):
    plan = Plan(walk, settle=0.8 + extra)
    robot = Robot("planar", visual=visual)
    robot.set_pose(plan.q[0][:3], plan.q[0][3:])
    control, log, fell = Balance(robot), Log(), False
    every = int(1 / (frame_hz * TICK)) if frame_hz else 0
    for n in range(int(plan.time / TICK)):
        t = n * TICK
        q, v, a, weight, _ = plan.at(t)
        robot.command(control.torques(q, v, a, weight, [True, True]))
        robot.data.xfrc_applied[1, 0] = push[2] if push and push[0] <= t < push[0] + push[1] else 0
        for _ in range(CONTROL_STEPS):
            robot.step()
        if n % 5 == 0:
            log.rows.append(_row(t, robot, q, plan))
        if every and n % every == 0 and on_frame:
            on_frame(t, robot)
        if robot.data.qpos[1] < 0.3 or abs(robot.data.qpos[2]) > 0.7:
            fell = True
            break
    return log, {"fell": fell, "distance_m": float(robot.data.qpos[0] - plan.q[0][0]), "time_s": n * TICK}, plan


def _row(t, robot, q, plan):
    return {"t": t, "qpos": robot.data.qpos.copy(), "plan": q.copy(), "com": robot.com,
            "torque": robot.torque.copy(), "motor": robot.motor_nm.copy(),
                             "motor_speed": np.array([r.motor_rad_s for r in robot.ropes]),
            "motor_speed": np.array([r.motor_rad_s for r in robot.ropes]),
            **robot.extremes(),
            "stretch": np.array([r.deflection_rad for r in robot.ropes]),
            "force": np.array([robot.foot_force(i) for i in range(len(robot.sides))])}


class LegControl:
    """One leg on a rail: follow a hip height, with the push force fed forward."""

    KP, KD = np.array([220.0, 220.0, 90.0]), np.array([9.0, 9.0, 4.0])

    def __init__(self, robot):
        self.r, self.balance = robot, Balance(robot)

    def torques(self, z, vz, push_n):
        """Hold the pose for hip height z above the sole, moving at vz, pushing with push_n."""
        r = self.r
        down = d.ANKLE_HEIGHT_M - z
        want = leg_ik(0.0, down)
        rate = (leg_ik(0.0, down - 1e-4) - leg_ik(0.0, down + 1e-4)) / 2e-4 * vz
        motor_rate = np.array([rope.motor_rad_s for rope in r.ropes]) / r.drive.ratio
        jac = self.balance.foot_jacobian(0)[:, 1:]
        return (self.KP * (want - r.data.qpos[1:]) + self.KD * (rate - motor_rate)
                - jac[1] * push_n)


def run_leg(test="squat", visual=False, frame_hz=0, on_frame=None, drop_m=0.10, hops=5, drive=d.DRIVE,
            pretension_n=None):
    """Phase 2 tests: "squat", "drop" or "hop"."""
    if test not in ("squat", "drop", "hop"):
        raise ValueError("test must be squat, drop or hop")
    robot, log = Robot("rail", visual=visual, drive=drive, pretension_n=pretension_n), Log()
    rest, weight = 0.440, robot.mass * d.G
    robot.set_pose([rest + (drop_m if test == "drop" else 0.0)], leg_ik(0, d.ANKLE_HEIGHT_M - rest))
    control = LegControl(robot)
    seconds = {"squat": 6.0, "drop": 1.5, "hop": 0.4 + hops * 0.95}[test]
    every = int(1 / (frame_hz * TICK)) if frame_hz else 0
    air, phase, since = (rest, 0.0, 0.0), "air" if test == "drop" else "crouch", 0.0
    z, vz, best, apexes = rest, 0.0, 0.0, []
    crouch, crouch_s, lift_z, lift_v = rest - 0.075, 0.40, rest + 0.010, 0.85
    thrust = lift_v ** 2 / (2 * (lift_z - crouch))
    for n in range(int(seconds / TICK)):
        t, hip = n * TICK, robot.data.qpos[0]
        ground = robot.foot_force(0) > 2.0
        if test == "squat":
            z, vz = rest - 0.06 + 0.06 * np.cos(np.pi * t), -0.06 * np.pi * np.sin(np.pi * t)
            az = -0.06 * np.pi ** 2 * np.cos(np.pi * t)
        elif phase == "air":
            z, vz, az = air
            best = max(best, robot.data.xpos[robot.feet[0]][2] - d.ANKLE_HEIGHT_M)
            if ground and robot.data.qvel[0] < 0 and t - since > 0.05 * (test == "hop"):
                apexes.append(best)
                phase, since, z, vz = "land", t, hip, robot.data.qvel[0]
        if phase == "land" and test != "squat":     # critically damped stop from touchdown speed
            az = -LAND_W ** 2 * (z - rest) - 2 * LAND_W * vz
            vz += az * TICK
            z += vz * TICK
            if test == "hop" and t - since > 0.45:
                phase, since = "crouch", t
        elif phase == "crouch" and test == "hop":
            u, span = min(1.0, (t - since) / crouch_s), crouch - rest
            z, vz = rest + span * _smooth(u), span * 30 * u * u * (1 - u) ** 2 / crouch_s
            az = span * 60 * u * (1 - u) * (1 - 2 * u) / crouch_s ** 2
            if u >= 1:
                phase, vz = "push", 0.0
        elif phase == "push":
            az = thrust
            vz += az * TICK
            z += vz * TICK
            if z >= lift_z:
                phase, since, best = "air", t, 0.0
        tau = control.torques(z, vz, robot.mass * max(0.0, d.G + az) if phase != "air" else 0.0)
        robot.command(tau)
        for _ in range(CONTROL_STEPS):
            robot.step()
        if n % 5 == 0:
            q = robot.data.qpos.copy()
            log.rows.append({"t": t, "qpos": q, "torque": robot.torque.copy(), "motor": robot.motor_nm.copy(),
                             "motor_speed": np.array([r.motor_rad_s for r in robot.ropes]),
                             **robot.extremes(),
                             "stretch": np.array([r.deflection_rad for r in robot.ropes]),
                             "foot_z": robot.data.xpos[robot.feet[0]][2] - d.ANKLE_HEIGHT_M,
                             "force": np.array([robot.foot_force(0)])})
        if every and n % every == 0 and on_frame:
            on_frame(t, robot)
    feet = log.column("foot_z")
    return log, {"mass_kg": robot.mass, "hop_heights_m": [float(a) for a in apexes],
                 "foot_clearance_m": float(feet.max()), "lowest_hip_m": float(log.column("qpos")[:, 0].min()),
                 "final_hip_m": float(robot.data.qpos[0])}
