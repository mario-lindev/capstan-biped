"""Elastic rope drive: motor inertia, two stretchy spans, slack, slip and creep.

The rigid model in sim.py answers "how much torque". This one answers the
questions hardware will ask: how far the rope stretches, when a span goes loose,
and what the two encoders see.
"""
from dataclasses import dataclass, field
from math import isfinite, log10, pi, sin
from .design import DRIVE, JOINT, ROTOR_INERTIA_KG_M2

# 2 mm Dyneema: 0.6 % elongation at 10 % of a 4.5 kN break load (Gleistein
# DynaOne, a different grade from DM20) gives EA = 75 kN.
ROPE_EA_N = 75_000.0


@dataclass(frozen=True)
class Rope:
    ea_n: float = ROPE_EA_N
    span_m: float = 0.250           # free span plus the part of the wrap that stretches
    damping_n_s_m: float = 60.0
    creep_per_decade: float = 0.03  # assumed pretension lost per tenfold of time

    def __post_init__(self):
        if not all(isfinite(v) for v in (self.ea_n, self.span_m, self.damping_n_s_m, self.creep_per_decade)):
            raise ValueError("rope parameters must be finite")
        if self.ea_n <= 0 or self.span_m <= 0 or self.damping_n_s_m < 0 or not 0 <= self.creep_per_decade < 1:
            raise ValueError("invalid rope parameters")

    @property
    def stiffness_n_m(self):
        return self.ea_n / self.span_m

    def pretension_after(self, initial_n, seconds, reference_s=60.0):
        """Logarithmic relaxation of pretension at fixed drum positions."""
        if seconds < 0:
            raise ValueError("time must not be negative")
        return max(0.0, initial_n * (1 - self.creep_per_decade * log10(1 + seconds / reference_s)))


@dataclass
class RopeDrive:
    """State of one motor, drum pair and rope. Angles in rad, step in s."""
    drive: object = DRIVE
    rope: Rope = field(default_factory=Rope)
    rotor_inertia_kg_m2: float = ROTOR_INERTIA_KG_M2
    pretension_n: float = None
    motor_rad: float = 0.0
    motor_rad_s: float = 0.0
    slip_m: float = 0.0
    tight_n: float = 0.0
    slack_n: float = 0.0

    def __post_init__(self):
        if self.pretension_n is None:
            self.pretension_n = self.drive.pretension_n
        self.tight_n = self.slack_n = self.pretension_n

    def reset(self, joint_rad):
        self.motor_rad, self.motor_rad_s, self.slip_m = joint_rad * self.drive.ratio, 0.0, 0.0
        self.tight_n = self.slack_n = self.pretension_n

    @property
    def deflection_rad(self):
        """Joint angle the rope has given up: motor encoder / ratio - joint encoder."""
        return self._deflection

    _deflection: float = 0.0

    def step(self, motor_nm, joint_rad, joint_rad_s, dt):
        """Advance the motor by dt and return the torque on the joint in N m."""
        d, t0, k = self.drive, self.pretension_n, self.rope.stiffness_n_m
        stretch = d.drive_radius_m * self.motor_rad - d.joint_radius_m * joint_rad - self.slip_m
        if not d.anchored:
            ratio = d.tension_ratio_limit
            most = t0 * (ratio - 1) / (ratio + 1) / k
            if abs(stretch) > most:  # the rope walks around the drum until friction holds
                held = most if stretch > 0 else -most
                self.slip_m += stretch - held
                stretch = held
        rate = d.drive_radius_m * self.motor_rad_s - d.joint_radius_m * joint_rad_s
        drag = self.rope.damping_n_s_m * rate
        self.tight_n = max(0.0, t0 + k * stretch + drag) if t0 + k * stretch > 0 else 0.0
        self.slack_n = max(0.0, t0 - k * stretch - drag) if t0 - k * stretch > 0 else 0.0
        pull = self.tight_n - self.slack_n
        accel = (motor_nm * d.efficiency - d.drive_radius_m * pull) / self.rotor_inertia_kg_m2
        self.motor_rad_s += accel * dt
        self.motor_rad += self.motor_rad_s * dt
        self._deflection = self.motor_rad / d.ratio - joint_rad
        return d.joint_radius_m * pull


@dataclass(frozen=True)
class ElasticSample:
    time_s: float
    target_rad: float
    joint_rad: float
    joint_rad_s: float
    motor_rad: float
    joint_torque_nm: float
    motor_torque_nm: float
    tight_n: float
    slack_n: float
    deflection_rad: float


def simulate_elastic(duration=4.0, dt=0.0002, amplitude=0.6, frequency=1.0, kp=120.0, kd=6.0,
                     feedforward=True, load_nm=None, drive=DRIVE, joint=JOINT, rope=None,
                     pretension_n=None, record_every=10):
    """One joint with a stretchy rope. The controller reads both encoders.

    `load_nm(t)` adds an outside torque, such as a foot impact.
    """
    if not all(isfinite(v) for v in (duration, dt, amplitude, frequency, kp, kd)):
        raise ValueError("simulation parameters must be finite")
    if duration <= 0 or not 0 < dt <= 0.001 or duration / dt > 2_000_000 or frequency < 0 or min(kp, kd) < 0:
        raise ValueError("invalid simulation parameters")
    unit = RopeDrive(drive=drive, rope=rope or Rope(), pretension_n=pretension_n)
    unit.reset(0.0)
    w = 2 * pi * frequency
    q, v = 0.0, amplitude * w       # start on the reference, not behind it
    unit.motor_rad_s = v * drive.ratio
    gain = drive.ratio * drive.efficiency
    reflected = unit.rotor_inertia_kg_m2 * drive.ratio ** 2 / drive.efficiency
    samples = []
    for i in range(int(duration / dt) + 1):
        t = i * dt
        target, rate = amplitude * sin(w * t), amplitude * w * sin(w * t + pi / 2)
        want = kp * (target - q) + kd * (rate - unit.motor_rad_s / drive.ratio)
        if feedforward:
            accel = -amplitude * w * w * sin(w * t)
            want += (joint.inertia_kg_m2 + reflected) * accel + joint.damping_nm_s_rad * rate + joint.gravity_nm * sin(target)
        motor = max(-joint.motor_limit_nm, min(joint.motor_limit_nm, want / gain))
        torque = unit.step(motor, q, v, dt)
        if i % record_every == 0:
            samples.append(ElasticSample(t, target, q, v, unit.motor_rad, torque, motor,
                                         unit.tight_n, unit.slack_n, unit.deflection_rad))
        outside = load_nm(t) if load_nm else 0.0
        v += (torque + outside - joint.damping_nm_s_rad * v - joint.gravity_nm * sin(q)) / joint.inertia_kg_m2 * dt
        q += v * dt
    return samples
