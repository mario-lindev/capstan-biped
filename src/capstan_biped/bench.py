"""Turn phase 1 bench measurements into model parameters.

Test: lock the joint drum to a load cell, ramp the motor torque up and down, and
log both encoders. While both spans are taut the joint has stiffness 2 k r^2.
Once the slack span lets go it drops to k r^2. The corner between the two slopes
gives the pretension, so one ramp measures stiffness and pretension together.
"""
import csv
import random
from dataclasses import asdict, dataclass
from math import sqrt
from .design import DRIVE
from .rope import Rope

COLUMNS = ("motor_angle_rad", "joint_angle_rad", "joint_torque_nm")


@dataclass(frozen=True)
class BenchFit:
    samples: int
    span_stiffness_n_m: float
    joint_stiffness_nm_rad: float
    pretension_n: float            # None when the ramp never reached the corner
    residual_nm: float

    def to_dict(self):
        return asdict(self)


def read_csv(path):
    """Return (deflection, torque) pairs from a bench log."""
    with open(path, newline="", encoding="utf-8") as f:
        reader = csv.DictReader(f)
        missing = [c for c in COLUMNS if c not in (reader.fieldnames or [])]
        if missing:
            raise ValueError(f"bench log is missing columns: {', '.join(missing)}")
        return [tuple(float(row[c]) for c in COLUMNS) for row in reader]


def _slope_fit(points, corner):
    # torque = K * x, with x = |phi| below the corner and (phi + corner) / 2 above it
    sxy = sxx = 0.0
    for phi, tau in points:
        x = phi if phi <= corner else (phi + corner) / 2
        sxy, sxx = sxy + x * tau, sxx + x * x
    k = sxy / sxx
    err = sum((tau - k * (phi if phi <= corner else (phi + corner) / 2)) ** 2 for phi, tau in points)
    return k, err


def fit(rows, drive=DRIVE):
    """Fit span stiffness and pretension to (motor, joint, torque) rows."""
    points = [(m / drive.ratio - q, tau) for m, q, tau in rows]
    points = [(abs(phi), tau if phi >= 0 else -tau) for phi, tau in points]
    if len(points) < 10:
        raise ValueError("need at least 10 bench samples")
    top = max(phi for phi, _ in points)
    if top <= 0:
        raise ValueError("the log shows no rope deflection")
    best = min((_slope_fit(points, top * i / 200) + (top * i / 200,) for i in range(20, 201)), key=lambda r: r[1])
    stiffness, err, corner = best
    r = drive.joint_radius_m
    # Only believe the corner if a single straight line is clearly worse.
    straight = _slope_fit(points, top)
    found = corner < 0.97 * top and len(points) * (straight[1] / max(err, 1e-12) - 1) > 20
    if not found:
        stiffness, err = straight
    return BenchFit(len(points), stiffness / (2 * r * r), stiffness,
                    stiffness * corner / (2 * r) if found else None, sqrt(err / len(points)))


def synthetic_rows(pretension_n=90.0, peak_nm=24.0, rope=None, drive=DRIVE, count=400,
                   encoder_noise_rad=0.0002, torque_noise_nm=0.05, seed=1):
    """Made-up bench data with known answers, for testing the fit. Not a measurement."""
    rng, k, r = random.Random(seed), (rope or Rope()).stiffness_n_m, drive.joint_radius_m
    rows = []
    for i in range(count):
        x = 4 * i / count
        tau = peak_nm * (x if x < 1 else 2 - x if x < 3 else x - 4)
        size = abs(tau)
        corner = 2 * pretension_n * r
        phi = size / (2 * k * r * r) if size <= corner else (size / r - pretension_n) / (k * r)
        phi = phi if tau >= 0 else -phi
        joint = rng.gauss(0, encoder_noise_rad)
        rows.append((phi * drive.ratio + rng.gauss(0, encoder_noise_rad), joint, tau + rng.gauss(0, torque_noise_nm)))
    return rows


def write_csv(path, rows):
    with open(path, "w", newline="", encoding="utf-8") as f:
        writer = csv.writer(f)
        writer.writerow(COLUMNS)
        writer.writerows(rows)
