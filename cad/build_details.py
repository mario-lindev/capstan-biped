"""Bought-in parts for renders only: motor, bearing, screws, controller, computer.

These are look-alikes built from the published outside dimensions. They are not
manufacturer CAD and must not be used for fit checks beyond the motor envelope.

    python cad/build_details.py      # writes cad/details/*.stl, in millimetres
"""
from math import cos, pi, sin
from pathlib import Path

from manifold3d import CrossSection, Manifold

from build_parts import HERE, MOTOR_D, MOTOR_R, chamfered, circle, ring_holes, to_trimesh

SLOTS = 24


def cylinder(r, h, z=0.0, n=96):
    return Manifold.cylinder(h, r, r, n).translate((0, 0, z))


def tube(r1, r0, h, z=0.0):
    return (circle(r1, n=160) - circle(r0, n=160)).extrude(h).translate((0, 0, z))


def wedge(a0, a1, r0, r1):
    pts = [(r0 * cos(a0), r0 * sin(a0)), (r1 * cos(a0), r1 * sin(a0)), (r1 * cos((a0 + a1) / 2) * 1.01, r1 * sin((a0 + a1) / 2) * 1.01),
           (r1 * cos(a1), r1 * sin(a1)), (r0 * cos(a1), r0 * sin(a1))]
    return CrossSection([pts])


def motor():
    """Outrunner with its mounting face at z=0 and output face at z=MOTOR_D."""
    base = chamfered(circle(MOTOR_R - 2, n=160) - ring_holes(3, 34, 8) - circle(8), 5, 0.8)
    base += tube(16, 8, 30, 2)
    for i in range(8):
        a = 2 * pi * i / 8 + pi / 8
        base -= Manifold.cube((9, 3, 20), True).rotate((0, 0, a * 180 / pi)).translate((40 * cos(a), 40 * sin(a), 0))
    core = tube(22, 15.5, 22, 11)
    copper = Manifold()
    for i in range(SLOTS):
        a = 2 * pi * i / SLOTS
        tooth = Manifold.cube((16, 2.6, 22), True).translate((30, 0, 22)) + Manifold.cube((2, 8.6, 22), True).translate((38, 0, 22))
        core += tooth.rotate((0, 0, a * 180 / pi))
        coil = Manifold()
        for layer in range(9):                      # stacked turns, so the windings read as wire
            coil += (Manifold.cube((1.25, 6.6, 27.5), True) - Manifold.cube((3, 2.7, 22), True)).translate((24.2 + layer * 1.45, 0, 22))
        copper += coil.rotate((0, 0, a * 180 / pi))
    bell = tube(MOTOR_R, MOTOR_R - 2.6, MOTOR_D - 9, 8)
    for z in (11, 13, 37):
        bell -= tube(MOTOR_R + 1, MOTOR_R - 0.5, 0.8, z)
    face = circle(MOTOR_R, n=160) - circle(5)
    for i in range(8):
        a = 2 * pi * i / 8
        face -= wedge(a + 0.10, a + pi / 4 - 0.10, 26, 39).offset(-1.5).offset(1.5)
    bell += chamfered(face, 5, 1.0).translate((0, 0, MOTOR_D - 5.5))
    bell += tube(24, 5, 3, MOTOR_D - 3)
    magnets = Manifold()
    for i in range(40):
        magnets += Manifold.cube((2.2, 5.6, 24), True).translate((42.2, 0, 22)).rotate((0, 0, 9 * i))
    return {"motor_base": base, "motor_core": core, "motor_copper": copper, "motor_bell": bell, "motor_magnets": magnets}


def bearing():
    """608 bearing, 22 x 8 x 7 mm."""
    rings = tube(11, 9.4, 7) + tube(5.8, 4, 7)
    shield = tube(9.3, 5.9, 5.6, 0.7)
    return {"bearing_rings": rings, "bearing_shield": shield}


def screw(d, head_d, head_h, key):
    head = chamfered(circle(head_d / 2, n=48), head_h, 0.35)
    return head - CrossSection.circle(key / 2 / cos(pi / 6), 6).extrude(head_h).translate((0, 0, head_h * 0.45))


def board(w, h, parts, t=1.6, holes=3.0):
    pcb = CrossSection.square((w, h), True).offset(-3).offset(3)
    for x in (-1, 1):
        for y in (-1, 1):
            pcb -= circle(1.4, x * (w / 2 - holes), y * (h / 2 - holes), 24)
    chips = Manifold()
    for x, y, a, b, c in parts:
        chips += Manifold.cube((a, b, c)).translate((x - a / 2, y - b / 2, t))
    return pcb.extrude(t), chips


def cubes(*items):
    """Boxes given as centre x, centre y, base z, then size."""
    out = Manifold()
    for x, y, z, a, b, c in items:
        out += Manifold.cube((a, b, c)).translate((x - a / 2, y - b / 2, z))
    return out


def electronics():
    fets = [(x, y, 5, 6, 1.1) for x in (14, 21, 28) for y in (-9, -1, 7, 15)]
    s1, s1_chips = board(66, 50, [(-18, 8, 9, 9, 1.2), (-4, 12, 7, 7, 1), (5, 14, 5, 6, 1), (-6, 0, 4, 4, 1), (4, 2, 6, 4, 1.4)] + fets)
    small = [(-30 + 3.1 * i, 19 - 2.4 * (i % 3), 1.6, 1.0, 0.6) for i in range(12)]
    s1_chips += cubes(*[(x, y, 1.6, a, b, c) for x, y, a, b, c in small])
    caps = Manifold()
    for i in range(4):
        caps += chamfered(circle(4, n=48), 10, 0.6).translate((-2 + 8.8 * i, -19, 1.6))
    sockets = cubes((-27, -14, 1.6, 8, 5, 5), (-27, -5, 1.6, 8, 5, 5), (-14, -18, 1.6, 11, 6, 5)) - cubes((-30, -14, 2.6, 4, 3.6, 3), (-30, -5, 2.6, 4, 3.6, 3))
    pads = cubes(*[(30.5, -18 + 7 * i, 1.6, 4, 4.5, 0.5) for i in range(6)])
    spreader = chamfered(CrossSection.square((64, 48), True).offset(-2).offset(2), 4, 0.5).translate((0, 0, -4))

    pi5, pi_chips = board(85, 56, [(-6, 4, 17, 17, 2.2), (14, 10, 12, 10, 1.2), (-28, 6, 9, 9, 1), (10, -8, 8, 8, 1)])
    ports = cubes((36, -18, 1.6, 18, 15, 14), (36, 0, 1.6, 18, 15, 16), (36, 18, 1.6, 18, 16, 13.5))
    for y, w, z in ((-18, 12, 5), (0, 12, 3.2), (0, 12, 10.4), (18, 12.5, 3.2), (18, 12.5, 10)):
        ports -= cubes((44, y, z, 10, w, 5.2))
    hat, hat_chips = board(65, 56, [(-12, 4, 7, 5, 1.2), (4, 4, 7, 5, 1.2), (-12, -8, 5, 4, 1.4), (4, -8, 5, 4, 1.4), (18, 6, 4, 8, 1.6)])
    hat_chips += cubes((0, 24, -8, 51, 5, 8))                      # stacking header to the Pi
    green = cubes((-24, -19, 1.6, 11, 9, 9), (-10, -19, 1.6, 11, 9, 9))
    for x in (-27.5, -24, -20.5, -13.5, -10, -6.5):
        green -= cylinder(1.4, 3, 8.6, 20).translate((x, -19, 0))
    imu, imu_chips = board(26, 20, [(0, 1, 5, 4, 1.1), (7, -3, 3, 3, 0.9), (-8, 0, 5, 8, 3.2)], holes=2.6)
    dc, dc_chips = board(46, 24, [(-14, 0, 8, 12, 6), (14, 4, 5, 6, 1.2), (16, -6, 8, 6, 4)], holes=2.6)
    coil = chamfered(circle(6.5, n=48), 7, 0.8).translate((1, 0, 1.6))
    coil -= circle(2.4, n=32).translate((1, 0)).extrude(3).translate((0, 0, 7))

    button = chamfered(circle(15), 9, 2.4).translate((0, 0, 11)) + cylinder(7, 12)
    collar = chamfered(circle(19) - circle(9), 3.2, 0.8) + tube(13, 8, 8)
    plug = chamfered(CrossSection.square((17, 9), True).offset(-2).offset(2), 18, 0.8)
    round_plug = chamfered(circle(7.5), 14, 0.8) + tube(9, 7, 4)
    for i in range(16):
        round_plug -= cylinder(0.7, 20, 5, 12).translate((7.6 * cos(i * pi / 8), 7.6 * sin(i * pi / 8), 0))
    return {"s1_pcb": s1, "s1_chips": s1_chips, "s1_caps": caps, "s1_sockets": sockets, "s1_pads": pads, "s1_spreader": spreader,
            "pi_pcb": pi5, "pi_chips": pi_chips, "pi_ports": ports, "hat_pcb": hat, "hat_chips": hat_chips, "hat_terminals": green,
            "imu_pcb": imu, "imu_chips": imu_chips, "converter_pcb": dc, "converter_chips": dc_chips, "converter_coil": coil,
            "stop_button": button, "stop_collar": collar, "power_plug": plug, "signal_plug": round_plug}


def main():
    out = HERE / "details"
    out.mkdir(exist_ok=True)
    built = {**motor(), **bearing(), **electronics(), "screw_m4": screw(4, 7, 4, 3), "screw_m5": screw(5, 8.5, 5, 4),
             "bolt_m8": screw(8, 13, 8, 6), "washer_m8": tube(8, 4.2, 1.6)}
    for name, solid in built.items():
        mesh = to_trimesh(solid)
        if mesh.volume <= 0:
            raise SystemExit(f"{name} is empty")
        mesh.export(out / f"{name}.stl")
        print(f"{name:16}{len(mesh.faces):>8} faces")


if __name__ == "__main__":
    main()
