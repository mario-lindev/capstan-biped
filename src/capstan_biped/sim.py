"""Fixed-step, semi-implicit Euler simulation of one actuated joint."""
from dataclasses import dataclass
from math import isfinite, sin
from .model import Joint, Transmission

@dataclass(frozen=True)
class Sample:
    time_s: float
    target_rad: float
    position_rad: float
    velocity_rad_s: float
    applied_torque_nm: float
    saturated: bool

def simulate(duration=4.0, dt=0.002, amplitude=0.35, frequency=0.5,
             kp=35.0, kd=4.0, joint=None, transmission=None):
    from math import pi
    if not all(isfinite(x) for x in (duration, dt, amplitude, frequency, kp, kd)):
        raise ValueError("simulation parameters must be finite")
    if duration <= 0 or dt <= 0 or duration / dt > 1_000_000 or frequency < 0 or kp < 0 or kd < 0:
        raise ValueError("invalid simulation parameters")
    joint = joint or Joint()
    transmission = transmission or Transmission()
    limit = min(transmission.torque_limit_nm,
                transmission.motor_to_joint_torque(joint.motor_limit_nm))
    position = velocity = 0.0
    samples = []
    for i in range(int(duration / dt) + 1):
        t = i * dt
        target = amplitude * sin(2 * pi * frequency * t)
        # Position PD controller with zero velocity setpoint.
        requested = kp * (target - position) - kd * velocity
        torque = max(-limit, min(limit, requested))
        samples.append(Sample(t, target, position, velocity, torque, abs(requested) > limit))
        acceleration = (torque - joint.damping_nm_s_rad * velocity - joint.gravity_nm * sin(position)) / joint.inertia_kg_m2
        velocity += acceleration * dt
        position += velocity * dt
    return samples
