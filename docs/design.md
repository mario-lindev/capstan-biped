# Design notes

All quantities are SI. Numbers come from `design.py`, `docs/results.json` or the linked datasheets.

## Rope drive

With drum radii `r_d` = 10 mm and `r_j` = 80 mm the ratio is `N = 8`. Two rope spans pull against each other at pretension `T0`. Joint torque `tau` shifts them to `T0 + dT` and `T0 - dT`, with `dT = tau / (2 r_j)`.

Three limits matter at 150 N pretension:

| Limit | Joint torque | Why |
|---|---|---|
| Free rope ends slip | 14.6 N·m | `(T0 + dT) / (T0 - dT) <= exp(mu * wrap)` |
| Motor at 30 A | 17.0 N·m | 2.5 N·m x 8 x 0.85 |
| Loose span reaches zero, ends anchored | 24.0 N·m | `dT = T0` |

Anchoring both ends removes the slip limit, so the motor becomes the limit. A landing can still pass it, because the ground drives the joint and not the motor.

**Stretch.** Each span is a spring with stiffness `EA / L`. A span can pull but not push, so when one lets go the joint loses half its stiffness. The motor and joint encoders see this as `motor / N - joint`. `EA` is taken as 75 kN, from a published figure for a different 2 mm Dyneema rope. The bench rig has to replace it.

## Body and mass

The planar robot weighs 8.65 kg: motors 5.04, printed parts 2.3, the rest electronics, shafts and wiring. The free-walking version with eight motors comes to 10.9 kg. Neither includes a battery.

Hip and knee motors sit at the hip and on the upper thigh. The ankle motor sits on the upper shank, not in the torso, because a rope routed past two moving joints changes length as they bend.

Controllers are in the body, not on the legs. That keeps 80 g each off the moving parts and shortens the CAN wiring, at the cost of longer motor leads.

## Simulation

MuJoCo, 0.125 ms physics steps and a 1 kHz control loop. Every motor has its own rotor inertia and every joint its own pair of rope spans. The planar model moves forward, up and in pitch. The boom holds the other directions.

- **Leg on a rail:** inverse dynamics with a planned vertical path. A critically damped stop handles landing.
- **Walking:** preview control of the centre of mass, planned footsteps, and ground forces shared between the feet. Joint torques follow from those forces.

Results are repeated at half the time step. Walking agrees to within rounding. Impacts are less settled: the lowest rope tension in the hop moves from 9.8 to 11.4 N and peak motor power from 160 to 173 W.

## Electronics

| Choice | Reason |
|---|---|
| Two CAN buses at 1 Mbit/s, 500 Hz | Torque command, motor encoder and joint encoder for three drives fill 69% of a bus in the worst case. Six drives on one bus need 139% |
| Walking still works at 250 Hz, not at 200 Hz | 500 Hz leaves a factor of two for delays |
| Torque commands only | Joint control runs on the Raspberry Pi, which sees both encoders |
| Power box on the boom post | No battery on the robot, and the main switch is out of reach of the legs |
| One shared regen clamp, about 1 ohm | Two legs can return about 308 W on landing. ODrive says not to share one resistor between several S1s |
| CAN ground tied to DC minus at one point | Asked for in the ODrive CAN guide |
| Termination at both ends of each bus | The S1 has a switchable 120 ohm resistor. Turn it on only in the last one |

`capstan-biped electronics --wiring wiring.csv` writes the 15-wire list.

**Start-up order.** Stop buttons released and robot hanging from its strap. Precharge, then close the contactor. Wait for all six heartbeats. Compare every joint encoder with its motor encoder. Set limits and the drive watchdog. Enter closed loop at zero torque, then raise the gains.

**Rope monitor.** Trips when the encoders differ by more than 0.02 rad for 4 ms. The largest stretch in simulated walking and hopping is about 0.005 rad.

## Known limits

- The controller reads the simulated body position and speed directly. A real robot has to estimate them.
- Rope stiffness, creep, friction, rotor inertia, and the mass of electronics and hardware are estimates.
- Rope creep, heat, sensor noise and CAN delay are not simulated. The slower control loops were.
- Motor power leaves out iron loss, controllers and the computer.
- Printed parts were checked for fit and overlap, not for strength, stiffness or fatigue.
- Motors and boards in the renders are look-alikes from published outside dimensions, not manufacturer CAD.
- Sideways balance is not modelled.

## Sources

- [ODrive S1 datasheet](https://docs.odriverobotics.com/v/latest/hardware/s1-datasheet.html), [motor comparison](https://docs.odriverobotics.com/v/latest/hardware/odrive-comparison.html), [OA1 encoder](https://docs.odriverobotics.com/v/latest/hardware/oa1-datasheet.html), [regen clamp](https://docs.odriverobotics.com/v/latest/hardware/regen-clamp-datasheet.html)
- [ODrive CAN protocol](https://docs.odriverobotics.com/v/latest/manual/can-protocol.html) and [CAN guide](https://docs.odriverobotics.com/v/latest/guides/can-guide.html)
- [Raspberry Pi 5 power delivery](https://pip-assets.raspberrypi.com/categories/685-app-notes-guides-whitepapers/documents/RP-009856-WP-1-USB%20Power%20delivery%20on%20Raspberry%20Pi%205.pdf)
