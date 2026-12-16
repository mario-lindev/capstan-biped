"""Command line entry point.

`capstan-biped` alone runs the rigid joint simulation. The subcommands budget,
electronics, rope, bench, leg and walk cover the rest of the robot.
"""
import argparse
import csv
import json
import sys
from dataclasses import asdict
from pathlib import Path
from .analysis import frequency_sweep, summarize
from . import bench, design, electronics
from .model import Joint
from .rope import Rope, simulate_elastic
from .sim import simulate


def _budget(argv):
    parser = argparse.ArgumentParser(prog="capstan-biped budget", description="Mass, torque and rope budget of the robot")
    parser.add_argument("--actuators", type=int, choices=(6, 8), default=6)
    parser.add_argument("--target", type=float, default=7.0, help="mass target in kg")
    args = parser.parse_args(argv)
    for item in design.mass_budget(args.actuators):
        print(f"{item.name:36}{item.count:>3} x {item.each_kg:.3f} = {item.total_kg:6.3f} kg  ({item.source})")
    total = design.total_mass(args.actuators)
    motors = args.actuators * design.MOTOR_MASS_KG
    print(f"{'Total, no battery':36}{total:>17.2f} kg")
    print(f"Target {args.target:g} kg: {'met' if total <= args.target else f'missed by {total - args.target:.2f} kg'}; "
          f"motors alone are {motors:.2f} kg")
    tx = design.DRIVE
    motor = tx.motor_to_joint_torque(design.JOINT.motor_limit_nm)
    print(f"Joint torque: motor {motor:.1f} N m at {design.motor_current(motor):.0f} A, "
          f"free rope ends {tx.friction_limit_nm:.1f} N m, anchored ends {tx.taut_limit_nm:.1f} N m")
    for spec in design.JOINTS:
        lay = design.rope_layout(spec)
        print(f"{spec.name:6} rope travel {lay.rope_travel_m * 1000:.0f} mm, {lay.drive_turns:.1f} drive-drum turns, "
              f"groove width {lay.drive_width_m * 1000:.1f} mm, fleet angle {lay.fleet_angle_rad * 57.2958:.1f} deg")


def _rope(argv):
    parser = argparse.ArgumentParser(prog="capstan-biped rope", description="Joint simulation with a stretchy rope")
    parser.add_argument("--duration", type=float, default=4.0)
    parser.add_argument("--amplitude", type=float, default=0.6)
    parser.add_argument("--frequency", type=float, default=1.0)
    parser.add_argument("--pretension", type=float, default=design.DRIVE.pretension_n, help="rope pretension in N")
    parser.add_argument("--output", type=Path, default=Path("rope_trace.csv"))
    args = parser.parse_args(argv)
    if not args.pretension > 0:
        parser.error("--pretension must be positive")
    try:
        samples = simulate_elastic(args.duration, amplitude=args.amplitude, frequency=args.frequency,
                                   pretension_n=args.pretension)
    except ValueError as exc:
        parser.error(str(exc))
    with args.output.open("w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=list(asdict(samples[0])))
        writer.writeheader()
        writer.writerows(asdict(s) for s in samples)
    print(f"Peak tracking error: {max(abs(s.target_rad - s.joint_rad) for s in samples):.4f} rad")
    print(f"Peak rope stretch at the joint: {max(abs(s.deflection_rad) for s in samples):.5f} rad")
    print(f"Rope tension: {min(min(s.tight_n, s.slack_n) for s in samples):.0f} to "
          f"{max(max(s.tight_n, s.slack_n) for s in samples):.0f} N")
    print(f"Trace: {args.output}")


def _bench(argv):
    parser = argparse.ArgumentParser(prog="capstan-biped bench", description="Fit rope stiffness and pretension to a bench log")
    parser.add_argument("log", type=Path, help=f"CSV with columns {', '.join(bench.COLUMNS)}")
    parser.add_argument("--demo", action="store_true", help="first write a synthetic log to this path")
    args = parser.parse_args(argv)
    if args.demo:
        if args.log.exists():
            parser.error(f"{args.log} exists; --demo will not overwrite it")
        bench.write_csv(args.log, bench.synthetic_rows())
        print(f"Synthetic data, not a measurement: pretension 90 N, span stiffness {Rope().stiffness_n_m / 1000:.0f} N/mm")
    try:
        result = bench.fit(bench.read_csv(args.log))
    except (OSError, ValueError) as exc:
        parser.error(str(exc))
    print(f"Span stiffness: {result.span_stiffness_n_m / 1000:.0f} N/mm")
    print(f"Joint stiffness: {result.joint_stiffness_nm_rad:.0f} N m/rad")
    if result.pretension_n is None:
        print("Pretension: not visible, the slack span never let go. Ramp to a higher torque.")
    else:
        print(f"Pretension: {result.pretension_n:.0f} N")
    print(f"Fit residual: {result.residual_nm:.2f} N m")


def _gait():
    try:
        from . import gait
    except ImportError as exc:
        raise SystemExit(f"The robot simulation needs MuJoCo: pip install 'capstan-biped[sim]' ({exc})")
    return gait


def _leg(argv):
    parser = argparse.ArgumentParser(prog="capstan-biped leg", description="One leg on a vertical rail (phase 2)")
    parser.add_argument("test", choices=("squat", "drop", "hop"))
    parser.add_argument("--drop", type=float, default=0.03, help="drop height in m")
    parser.add_argument("--pretension", type=float, default=design.DRIVE.pretension_n)
    args = parser.parse_args(argv)
    log, result = _gait().run_leg(args.test, drop_m=args.drop, pretension_n=args.pretension)
    print(f"Peak joint torque: {log.column('peak_torque').max():.1f} N m")
    print(f"Peak ground force: {log.column('peak_force').max():.0f} N on a {result['mass_kg']:.2f} kg leg and carriage")
    print(f"Lowest rope tension: {log.column('slack').min():.0f} N")
    if result["hop_heights_m"]:
        print("Foot height: " + ", ".join(f"{1000 * h:.0f} mm" for h in result["hop_heights_m"]))


def _walk(argv):
    parser = argparse.ArgumentParser(prog="capstan-biped walk", description="Planar biped on a boom (phase 3)")
    parser.add_argument("--steps", type=int, default=8)
    parser.add_argument("--step-length", type=float, default=0.12, help="m")
    parser.add_argument("--pretension", type=float, default=design.DRIVE.pretension_n)
    parser.add_argument("--push", type=float, nargs=3, metavar=("START_S", "SECONDS", "NEWTONS"))
    args = parser.parse_args(argv)
    if args.steps < 1 or args.pretension <= 0:
        parser.error("steps and pretension must be positive")
    gait = _gait()
    try:
        log, result, _ = gait.run_walk(gait.Walk(steps=args.steps, step_m=args.step_length),
                                       pretension_n=args.pretension, push=args.push)
    except ValueError as exc:
        parser.error(str(exc))
    print(f"{'Fell' if result['fell'] else 'Finished'} after {result['time_s']:.1f} s, {result['distance_m']:.2f} m travelled")
    print(f"Peak joint torque: {log.column('peak_torque').max():.1f} N m")
    print(f"Lowest rope tension: {log.column('slack').min():.0f} N")


def _electronics(argv):
    parser = argparse.ArgumentParser(prog="capstan-biped electronics", description="CAN load, drive addresses and wiring")
    parser.add_argument("--rate", type=float, default=electronics.CONTROL_HZ, help="control rate in Hz")
    parser.add_argument("--wiring", type=Path, help="write the wiring list as CSV")
    args = parser.parse_args(argv)
    if not 0 < args.rate <= 8000:
        parser.error("--rate must be between 0 and 8000 Hz")
    for label, axes in (("one bus per leg", 3), ("one bus for all six", 6)):
        load = electronics.bus_load(args.rate, axes)
        print(f"CAN at {args.rate:g} Hz, {label}: {load:.0%} of 1 Mbit/s, worst case{'' if load < 1 else ' (impossible)'}")
    for axis in electronics.AXES:
        frame = axis.torque_frame(5.0)
        print(f"{axis.name:12} {axis.bus} node {axis.node}   5 N m at the joint -> id {frame.can_id:#05x} data {frame.data.hex(' ')}")
    for wire in electronics.WIRING:
        print(f"{wire.start} -> {wire.end}: {wire.carries} ({wire.conductor}; {wire.connector})")
    if args.wiring:
        with args.wiring.open("w", newline="", encoding="utf-8") as f:
            writer = csv.DictWriter(f, fieldnames=list(asdict(electronics.WIRING[0])))
            writer.writeheader()
            writer.writerows(asdict(w) for w in electronics.WIRING)
        print(f"Wiring list: {args.wiring}")


COMMANDS = {"budget": _budget, "electronics": _electronics, "rope": _rope, "bench": _bench, "leg": _leg, "walk": _walk}


def main(argv=None):
    argv = sys.argv[1:] if argv is None else list(argv)
    if argv and argv[0] in COMMANDS:
        return COMMANDS[argv[0]](argv[1:])
    _joint(argv)


def _joint(argv):
    parser = argparse.ArgumentParser(description="Simulate and analyze a capstan-driven joint",
                                     epilog="Subcommands: " + ", ".join(COMMANDS) + ". Try `capstan-biped budget`.")
    parser.add_argument("--duration", type=float, default=4.0, help="duration in seconds")
    parser.add_argument("--dt", type=float, default=0.002, help="time step in seconds")
    parser.add_argument("--amplitude", type=float, default=0.35, help="target amplitude in radians")
    parser.add_argument("--frequency", type=float, default=0.5, help="target frequency in Hz")
    parser.add_argument("--kp", type=float, default=35.0, help="position gain in N m/rad")
    parser.add_argument("--kd", type=float, default=4.0, help="damping gain in N m s/rad")
    parser.add_argument("--output", type=Path, default=Path("joint_trace.csv"))
    parser.add_argument("--report", type=Path, help="write JSON parameters and metrics")
    parser.add_argument("--sweep", type=float, nargs='+', metavar="HZ", help="evaluate a list of frequencies")
    args = parser.parse_args(argv)
    if args.report and args.report.resolve() == args.output.resolve():
        parser.error("--output and --report must be different files")
    params = dict(duration=args.duration, dt=args.dt, amplitude=args.amplitude, kp=args.kp, kd=args.kd)
    tx = design.DRIVE
    try:
        samples = simulate(transmission=tx, frequency=args.frequency, **params)
        metrics = summarize(samples)
        sweep = frequency_sweep(args.sweep, transmission=tx, **params) if args.sweep else []
    except ValueError as exc:
        parser.error(str(exc))
    with args.output.open("w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=list(asdict(samples[0])))
        writer.writeheader()
        writer.writerows(asdict(sample) for sample in samples)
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
