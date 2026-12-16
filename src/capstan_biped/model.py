"""Lumped, planar joint model. SI units throughout; not a hardware controller."""
from dataclasses import dataclass
from math import exp, isfinite, pi

@dataclass(frozen=True)
class Transmission:
    # Radii are to the rope centreline, which is what sets the ratio.
    drive_radius_m: float = 0.010
    joint_radius_m: float = 0.080
    efficiency: float = 0.85
    friction_coefficient: float = 0.15
    wrap_angle_rad: float = 3 * pi
    pretension_n: float = 150.0
    cable_limit_n: float = 500.0
    anchored: bool = False  # rope ends fixed to the drums, so friction carries no load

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
    def friction_limit_nm(self):
        """Torque at which an unanchored rope starts to slip on the drive drum."""
        ratio = self.tension_ratio_limit
        return 2 * self.pretension_n * (ratio - 1) / (ratio + 1) * self.joint_radius_m

    @property
    def taut_limit_nm(self):
        """Torque at which the slack span goes loose and the joint loses half its stiffness."""
        return 2 * self.pretension_n * self.joint_radius_m

    @property
    def strength_limit_nm(self):
        """Torque at which the tight span reaches the chosen working tension."""
        rise = self.cable_limit_n - self.pretension_n
        if rise <= self.pretension_n:
            return 2 * rise * self.joint_radius_m
        return self.cable_limit_n * self.joint_radius_m  # slack span already at zero

    @property
    def torque_limit_nm(self):
        # Two opposed spans start at pretension; the tight side rises by dT while
        # the slack side falls by dT. The joint must stay backlash-free (both
        # spans taut) and below the working tension. Friction only matters when
        # the rope ends are free to slip.
        limit = min(self.taut_limit_nm, self.strength_limit_nm)
        return limit if self.anchored else min(limit, self.friction_limit_nm)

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
