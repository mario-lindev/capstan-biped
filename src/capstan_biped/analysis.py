"""Reproducible metrics and frequency sweeps for joint traces."""
from dataclasses import asdict, dataclass
from math import isfinite, sqrt
from .sim import simulate

@dataclass(frozen=True)
class Metrics:
    samples: int
    duration_s: float
    rms_error_rad: float
    peak_error_rad: float
    peak_velocity_rad_s: float
    peak_torque_nm: float
    saturation_fraction: float
    mechanical_work_abs_j: float

    def to_dict(self):
        return asdict(self)

def summarize(samples):
    """Summarize a trace; integrate absolute joint power with trapezoids."""
    if not samples:
        raise ValueError("trace must contain at least one sample")
    if any(not all(isfinite(v) for v in (s.time_s, s.target_rad, s.position_rad,
                                          s.velocity_rad_s, s.applied_torque_nm)) for s in samples):
        raise ValueError("trace must contain finite values")
    if any(b.time_s <= a.time_s for a, b in zip(samples, samples[1:])):
        raise ValueError("trace times must strictly increase")
    errors = [s.target_rad - s.position_rad for s in samples]
    work = sum((b.time_s - a.time_s) * (abs(a.applied_torque_nm * a.velocity_rad_s) +
               abs(b.applied_torque_nm * b.velocity_rad_s)) / 2
               for a, b in zip(samples, samples[1:]))
    return Metrics(len(samples), samples[-1].time_s - samples[0].time_s,
                   sqrt(sum(e * e for e in errors) / len(errors)), max(map(abs, errors)),
                   max(abs(s.velocity_rad_s) for s in samples),
                   max(abs(s.applied_torque_nm) for s in samples),
                   sum(s.saturated for s in samples) / len(samples), work)

def frequency_sweep(frequencies, **kwargs):
    """Evaluate each target frequency independently from rest, in input order."""
    return [(frequency, summarize(simulate(frequency=frequency, **kwargs)))
            for frequency in frequencies]
