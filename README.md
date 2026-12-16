# CAPSTAN

**An open-source walking robot that drives its joints with rope instead of gears.**

![CAPSTAN on its boom, rendered from the CAD with a simulated pose](media/01_hero.jpg)

Each joint has two printed drums joined by 2 mm rope. The motor turns a 10 mm radius drum, the rope turns an 80 mm one, and the joint gets eight times the torque with no gear teeth to wear or rattle. This repository holds the CAD, the simulation, the wiring plan and the control code.

## What is real and what is not

| | State |
|---|---|
| Joint, leg and walking simulation | Runs, with tests |
| CAD for every printed part | Exported, checked for fit and overlap. **Not printed, strength not checked** |
| Wiring plan, CAN messages, rope monitor | Written and tested in software. **Never run on a motor controller** |
| Hardware | **None yet.** The first bench actuator comes next |

Every number below comes from simulation or CAD. The pictures are renders.

## The robot

| | |
|---|---|
| Joints | 6: hip, knee and ankle pitch on each leg, with a boom holding it upright sideways |
| Links | 220 mm thigh, 220 mm shank |
| Rope drive | 8:1, 2 mm Dyneema DM20, ends anchored, a printed tensioner on every joint |
| Motors | ODrive M8325s 100KV, one ODrive S1 each |
| Computer | Raspberry Pi 5, one CAN bus per leg, 500 Hz |
| Sensors | Encoder on the motor and on the joint, IMU in the body |
| Mass | **8.65 kg in CAD. The target is under 7 kg** |

The motors alone weigh 5.04 kg, so the mass target needs lighter motors or fewer of them. Trimming printed parts will not close the gap.

## What the simulation says

| Test | Result |
|---|---|
| Walk at 0.2 m/s | 0.78 m, peak joint torque 8.2 N·m, rope never below 98 N |
| Walk at 0.31 m/s | 1.04 m, peak joint torque 10.4 N·m, motors average 7 W, peak 54 W |
| Hop on one leg | 23 mm, rope drops to 9.8 N on landing |
| Drop one leg 50 mm | The rope goes slack at 150 N pretension, stays tight at 250 N |
| Walk with unanchored rope at 60 N | The rope creeps round the drum and the robot falls |
| Slower control loop | Walks at 250 Hz, falls at 200 Hz |

The motor can give 17.0 N·m at the joint. With free rope ends the rope would slip first, at 14.6 N·m, so both ends are anchored. `docs/results.json` has every number, run again at half the time step to check that the results hold.

![Rope tension against drop height](media/10_drop_test_rope_tension.png)

## Electronics

![The electronics tray with the lid off](media/05_electronics.jpg)

The six motor controllers sit in the body. The 24 V supply, contactor, fuse, regen clamp and a stop button sit in a box on the boom post, and there is a second stop button on the robot.

- **Two CAN buses.** At 500 Hz one bus for all six controllers would need 139% of its capacity. One per leg needs 69%.
- **Rope monitor.** The motor and joint encoders should agree. If they differ by more than 0.02 rad for 4 ms, the code reports a slack or slipping rope.
- **Braking energy.** Landing a hop returns about 154 W per leg. The plan is one shared regen clamp with a resistor of about 1 ohm.

![Wiring diagram](media/13_wiring.png)

## Run it

Python 3.10 or newer. The joint model and the website need nothing else. On the website you can load the knee, loosen the rope and watch the CAD leg respond; the model behind it runs in Python.

```bash
python app.py                        # website and live joint simulator at http://127.0.0.1:8000
```

```bash
python -m pip install -e ".[sim,cad]"
capstan-biped budget                 # mass, torque and current
capstan-biped electronics            # CAN load, addresses, wiring list
capstan-biped rope                   # one joint with a stretchy rope
capstan-biped leg hop                # one leg on a rail
capstan-biped walk                   # two legs on a boom
python cad/build_parts.py            # write every STL and check for overlaps
python -m unittest discover -s tests
```

Once there is a bench rig, `capstan-biped bench log.csv` fits ratio, stiffness, pretension and efficiency from its data. `--demo` writes a made-up log to try it on.

## Repository

- `src/capstan_biped/`: `design` (dimensions, mass), `rope` (stretchy rope joint), `robot` and `gait` (MuJoCo legs and walking), `electronics` (CAN, power, wiring), `bench` (test rig data), `model` and `sim` (the original rigid joint)
- `cad/`: `build_parts.py` makes the printable parts in `cad/stl/`, `build_details.py` makes look-alike motors and boards for renders only
- `media/`: pictures, [film](media/15_film.mp4), [PDF brief](media/16_brief.pdf) and the scripts that make them
- `app.py`, `public/`: the website
- `docs/`: [design notes](docs/design.md) and `results.json`

## Plan

1. **One actuator**, weeks 1 to 5. Measure torque, stiffness, creep and heat, then correct the model.
2. **One leg on a rail**, weeks 6 to 10. Squat, drop, hop.
3. **Two legs on a boom**, weeks 11 to 18. Stand, shift weight, walk.
4. **Hip roll and free walking**, weeks 19 to 24. Two more motors, on a safety tether.
5. **Release**, weeks 25 to 26. Print files, parts list, firmware, build log.

Someone other than the designer should review guarding, electrical safety and the test procedure before each powered phase.

MIT licensed, see [LICENSE](LICENSE). In `public/vendor/`, Three.js is MIT, the Draco decoder is Apache 2.0 and GSAP has its own [no-charge licence](https://gsap.com/standard-license). The Sofia Sans fonts are under the SIL Open Font License.
