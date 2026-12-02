import argparse
import csv
from math import sqrt
from pathlib import Path
from .model import Transmission
from .sim import simulate

def main():
    parser = argparse.ArgumentParser(description="Simulate a conceptual capstan-driven joint")
    parser.add_argument("--duration", type=float, default=4.0, help="duration in seconds")
    parser.add_argument("--dt", type=float, default=0.002, help="time step in seconds")
    parser.add_argument("--amplitude", type=float, default=0.35, help="target amplitude in radians")
    parser.add_argument("--frequency", type=float, default=0.5, help="target frequency in Hz")
    parser.add_argument("--output", type=Path, default=Path("joint_trace.csv"))
    args = parser.parse_args()
    try:
        samples = simulate(args.duration, args.dt, args.amplitude, args.frequency)
    except ValueError as exc:
        parser.error(str(exc))
    with args.output.open("w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(samples[0].__dataclass_fields__)
        for sample in samples:
            writer.writerow((sample.time_s, sample.target_rad, sample.position_rad,
                             sample.velocity_rad_s, sample.applied_torque_nm, sample.saturated))
    rms = sqrt(sum((s.target_rad-s.position_rad)**2 for s in samples) / len(samples))
    print(f"Transmission ratio: {Transmission().ratio:.2f}:1")
    print(f"Cable torque limit: {Transmission().torque_limit_nm:.2f} N m")
    print(f"RMS tracking error: {rms:.4f} rad")
    print(f"Saturated samples: {sum(s.saturated for s in samples)}/{len(samples)}")
    print(f"Trace: {args.output}")

if __name__ == "__main__":
    main()
