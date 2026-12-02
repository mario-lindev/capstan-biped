"""Lumped, planar joint model. SI units throughout; not a hardware controller."""
from dataclasses import dataclass
from math import exp, isfinite, pi

@dataclass(frozen=True)
class Transmission:
    drive_radius_m: float = 0.012
    joint_radius_m: float = 0.060
    efficiency: float = 0.85
    friction_coefficient: float = 0.15
    wrap_angle_rad: float = 3 * pi
    pretension_n: float = 150.0
    cable_limit_n: float = 500.0

    def __post_init__(self):
        vals = (self.drive_radius_m, self.joint_radius_m, self.efficiency,
                self.friction_coefficient, self.wrap_angle_rad, self.pretension_n, self.cable_limit_n)
        if not all(isfinite(x) and x > 0 for x in vals):
            raise ValueError("transmission parameters must be finite and positive")
        if self.efficiency > 1 or self.pretension_n >= self.cable_limit_n:
            raise ValueError("efficiency must be <= 1 and pretension below cable limit")

    @property
    def ratio(self):
        return self.joint_radius_m / self.drive_radius_m

    @property
    def tension_ratio_limit(self):
        return exp(self.friction_coefficient * self.wrap_angle_rad)

    @property
    def torque_limit_nm(self):
        # Two opposed cable spans, each initially at pretension. The tight side
        # rises by dT while the slack side falls by dT. Enforce capstan friction,
        # positive slack tension, and the chosen per-span tension limit.
        ratio = self.tension_ratio_limit
        delta = min(self.pretension_n * (ratio - 1) / (ratio + 1),
                    self.cable_limit_n - self.pretension_n)
        return 2 * delta * self.joint_radius_m

    def motor_to_joint_torque(self, motor_torque_nm):
        return motor_torque_nm * self.ratio * self.efficiency

@dataclass(frozen=True)
class Joint:
    inertia_kg_m2: float = 0.18
    damping_nm_s_rad: float = 0.45
    gravity_nm: float = 3.0
    motor_limit_nm: float = 2.5

    def __post_init__(self):
        vals = (self.inertia_kg_m2, self.damping_nm_s_rad, self.gravity_nm, self.motor_limit_nm)
        if not all(isfinite(x) for x in vals) or self.inertia_kg_m2 <= 0 or min(vals[1:]) < 0:
            raise ValueError("invalid joint parameters")
