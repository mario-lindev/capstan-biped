# CAPSTAN / BIPED

**A lightweight biped design driven by cable transmissions.**

CAPSTAN is a robotics project with a runnable single-joint simulation. The idea is to keep heavy motors close to the body and route torque to the legs through tensioned cables. The result is a project built around a compelling question: how much responsiveness can a leg retain when its transmission is designed for low reflected inertia and backdrivability?

> **Software status:** This repository contains a single-joint simulation. Hardware documentation, a walking controller, CAD, and measured performance are not yet included. Simulation defaults are assumed values.

## The idea

Each leg has hip, knee, and ankle joints. Motors mounted near the torso drive small capstans; paired cable paths transmit force to larger joint pulleys. An encoder at the motor and another at the joint would make it possible to study transmission deflection and detect disagreement. The long-term ambition is a compact biped that can balance, recover from disturbances, and move with an athletic gait.

Designing the joint is the coolest part of the project: the capstan turns motor rotation into cable motion, while an antagonistic pair of tensioned spans turns that motion into joint torque. Pulley size, pretension, wrap angle, friction, and cable strength all interact. That makes the joint both a mechanical design problem and a controls problem.

```text
    motor + encoder                  joint + encoder
          │                                │
       [capstan] ═════ tensioned cable ══ (pulley) ── leg
          │          opposing return       │
          └────────────────────────────────┘
             simplified cable routing
```

## Run the simulation

Requires Python 3.10+. The model has no runtime dependencies.

```bash
python -m pip install .
capstan-biped --duration 4 --frequency 0.5 --amplitude 0.35 --output trace.csv --report report.json --sweep 0.25 0.5 1.0
python -m unittest discover -s tests -v
```

The CLI reports transmission ratio, cable torque limit, RMS tracking error, and saturation fraction. Optional JSON reports include all simulation parameters, peak errors, velocity and torque, absolute joint mechanical work, and independent frequency-sweep results. Each sweep run starts from rest. The CSV contains time, target angle, angle, velocity, applied joint torque, and saturation status. All angles are radians and all quantities use SI units.

Without installing, run `PYTHONPATH=src python -m capstan_biped.cli` and `PYTHONPATH=src python -m unittest discover -s tests -v`.

## What's modeled

A sinusoidal reference drives a position PD controller. The resulting torque is clipped by both the motor and an idealized cable-friction/tension bound. A single rigid joint responds to applied torque, viscous damping, and sinusoidal gravity. Integration uses fixed-step semi-implicit Euler. This is useful for exploring parameters and software structure, not predicting real robot behavior.

**Not modeled:** contact, balance, a full biped, cable stretch or mass, elasticity, backlash, motor electrical dynamics, thermal limits, fatigue, variable friction, slip dynamics, or collisions. Simulation results do not establish hardware safety or feasibility. See [the design notes](docs/design.md) for equations, assumptions, and a path to a more complete model.

## Repository map

- `src/capstan_biped/model.py` — transmission assumptions and joint parameters
- `src/capstan_biped/analysis.py` — trace metrics and frequency sweeps
- `src/capstan_biped/sim.py` — deterministic joint dynamics and controller
- `src/capstan_biped/cli.py` — simulation and CSV export
- `tests/` — model and simulation checks
- `docs/design.md` — architecture, equations, and limitations
- `.github/workflows/ci.yml` — Python test matrix

## Roadmap

1. Add cable compliance and an explicit motor state; compare against analytical cases.
2. Develop a coupled multibody model with ground contact and validate its energy behavior.
3. Explore state estimation and balance in simulation before considering any physical prototype.
4. If hardware is pursued, independently review loads, guarding, electrical safety, and controlled testing.

MIT licensed; see [LICENSE](LICENSE).
