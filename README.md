# CAPSTAN / BIPED

**A lightweight biped design driven by cable transmissions.**

CAPSTAN is a robotics project with a runnable single-joint simulation. The idea is to keep heavy motors close to the body and route torque to the legs through tensioned cables. The result is a project built around a compelling question: how much responsiveness can a leg retain when its transmission is designed for low reflected inertia and backdrivability?

## Status

- **Working today:** the single-joint model and simulation in this repository, with tests.
- **Next:** a physical build, starting with one bench-tested actuator. The plan is in [Hardware plan](#hardware-plan).
- **Not built yet:** no hardware exists. Every number and figure below comes from the model or is a design target.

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

![One CAPSTAN joint](docs/figures/04-capstan-joint-concept.png)

## Hardware plan

The first physical version is a planar biped: six actuated joints (hip pitch, knee and ankle pitch on each leg), tested on a boom that stops it from falling sideways. Two hip-roll joints come later, for free walking.

| | Design target |
|---|---|
| Leg links | 220 mm thigh, 220 mm shank |
| Mass | under 7 kg |
| Reduction | 8:1 capstan per joint: 10 mm drive drum, 80 mm joint drum |
| Rope | 2 mm Dyneema DM20, both ends anchored, printed tensioner on every joint |
| Motor and drive | ODrive M8325s (100 KV) with an ODrive S1 controller per joint |
| Sensing | encoder on the motor and on the joint, so their difference measures rope stretch; BNO085 IMU |
| Control | Raspberry Pi 5 over CAN |
| Printed parts | carbon-fiber nylon for drums and links, TPU for foot soles |

These parts are chosen, not bought. Motor current and thermal limits still have to be confirmed on a bench rig.

### What the model says about this joint

With a 2.5 N·m motor limit, 8:1 and 85 % efficiency, the motor can deliver 17.0 N·m at the joint. At the model's default 150 N pretension the friction bound is lower, 14.6 N·m, so the rope would slip before the motor saturates. The model gives two ways out: pretension between about 176 N and 394 N, or anchoring the rope ends so friction no longer carries the load. The plan uses anchored ends.

![Pretension window](docs/figures/02-pretension-window.png)

Holding a 7 kg robot on one bent knee needs roughly 7.5 N·m (a 0.11 m moment arm), which is inside both limits.

![Joint tracking](docs/figures/01-joint-tracking.png)

![Frequency sweep](docs/figures/03-frequency-sweep.png)

With the default PD gains the joint lags a 1 Hz swing by a wide margin (0.28 rad RMS error at 0.6 rad amplitude). Better control, starting with velocity feedforward and gravity compensation, is part of the work.

### Build phases

1. **Single actuator.** Print the 8:1 capstan, mount the motor and controller, and measure torque, stiffness, rope creep and heat on a bench rig with a load cell. Compare against this model.
2. **One leg.** Hip, knee and ankle on a vertical rail: squats, drop tests, hopping.
3. **Planar biped.** Two legs on a boom: standing balance, weight shifting, walking.
4. **Hip roll and free walking.** Two more actuators, off the boom, on a safety tether.
5. **Release.** Print files, bill of materials, firmware and a build log.

Loads, guarding, electrical safety and controlled testing get an independent review before each powered phase.

![Planned layout](docs/figures/05-robot-layout-concept.png)

`cad/capstan-8to1-drums-concept.stl` is a concept model of the drum pair with helical rope grooves. It shows proportions; it is not a print-ready part.

![Drum pair](docs/figures/06-drum-pair-render.png)

Regenerate every figure and the STL with `PYTHONPATH=src python docs/make_figures.py` (needs matplotlib and numpy).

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
- `docs/make_figures.py`, `docs/figures/` — figures generated from the model
- `cad/` — concept geometry
- `.github/workflows/ci.yml` — Python test matrix

## Roadmap

Simulation work continues alongside the build:

1. Add cable compliance and an explicit motor state; compare against analytical cases and against bench measurements from phase 1.
2. Develop a coupled multibody model with ground contact and validate its energy behavior.
3. Explore state estimation and balance in simulation before each hardware phase that depends on them.

MIT licensed; see [LICENSE](LICENSE).
