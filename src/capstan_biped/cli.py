import argparse
import csv
import json
from dataclasses import asdict
from pathlib import Path
from .analysis import frequency_sweep, summarize
from .model import Joint, Transmission
from .sim import simulate

def main():
    parser = argparse.ArgumentParser(description="Simulate and analyze a capstan-driven joint")
    parser.add_argument("--duration", type=float, default=4.0, help="duration in seconds")
    parser.add_argument("--dt", type=float, default=0.002, help="time step in seconds")
    parser.add_argument("--amplitude", type=float, default=0.35, help="target amplitude in radians")
    parser.add_argument("--frequency", type=float, default=0.5, help="target frequency in Hz")
    parser.add_argument("--kp", type=float, default=35.0, help="position gain in N m/rad")
    parser.add_argument("--kd", type=float, default=4.0, help="damping gain in N m s/rad")
    parser.add_argument("--output", type=Path, default=Path("joint_trace.csv"))
    parser.add_argument("--report", type=Path, help="write JSON parameters and metrics")
    parser.add_argument("--sweep", type=float, nargs='+', metavar="HZ", help="evaluate a list of frequencies")
    args = parser.parse_args()
    if args.report and args.report.resolve() == args.output.resolve():
        parser.error("--output and --report must be different files")
    params = dict(duration=args.duration, dt=args.dt, amplitude=args.amplitude, kp=args.kp, kd=args.kd)
    try:
        samples = simulate(frequency=args.frequency, **params)
        metrics = summarize(samples)
        sweep = frequency_sweep(args.sweep, **params) if args.sweep else []
    except ValueError as exc:
        parser.error(str(exc))
    with args.output.open("w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=list(asdict(samples[0])))
        writer.writeheader()
        writer.writerows(asdict(sample) for sample in samples)
    tx = Transmission()
    report = {"schema_version": 1, "simulation": {**params, "frequency": args.frequency},
              "joint": asdict(Joint()), "transmission": asdict(tx),
              "transmission_ratio": tx.ratio, "cable_torque_limit_nm": tx.torque_limit_nm,
              "metrics": metrics.to_dict(),
              "sweep": [{"frequency_hz": f, **m.to_dict()} for f, m in sweep]}
    if args.report:
        args.report.write_text(json.dumps(report, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    print(f"Transmission ratio: {tx.ratio:.2f}:1")
    print(f"Cable torque limit: {tx.torque_limit_nm:.2f} N m")
    print(f"RMS tracking error: {metrics.rms_error_rad:.4f} rad")
    print(f"Saturation: {metrics.saturation_fraction:.1%}")
    for frequency, result in sweep:
        print(f"{frequency:g} Hz: RMS error {result.rms_error_rad:.4f} rad, saturation {result.saturation_fraction:.1%}")
    print(f"Trace: {args.output}")
    if args.report:
        print(f"Report: {args.report}")

if __name__ == "__main__":
    main()
