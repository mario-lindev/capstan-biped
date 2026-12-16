"""Build the concept parts from the numbers in capstan_biped.design.

    pip install -e ".[cad]"
    python cad/build_parts.py            # writes cad/stl/*.stl and cad/assembly/*.stl

Units are millimetres. Parts are modelled where they sit on the right leg
(x forward, y outward, z up, origin on the part's own joint axis), then laid
flat for printing. These are concept parts: proportions, clearances and print
size are checked, strength is not.
"""
import argparse
from math import cos, pi, radians, sin
from pathlib import Path

import numpy as np
import trimesh
from manifold3d import CrossSection, Manifold, Mesh

from capstan_biped import design as d

HERE = Path(__file__).parent
THIGH, SHANK = d.THIGH_M * 1000, d.SHANK_M * 1000
BIG, SMALL = d.DRIVE.joint_radius_m * 1000, d.DRIVE.drive_radius_m * 1000
PITCH, ROPE = d.GROOVE_PITCH_M * 1000, d.ROPE_DIAMETER_M * 1000
ANKLE, HEEL, TOE, FOOT_W = (v * 1000 for v in (d.ANKLE_HEIGHT_M, d.HEEL_M, d.TOE_M, d.FOOT_WIDTH_M))
MOTOR_R, MOTOR_D = d.MOTOR_DIAMETER_M * 500, d.MOTOR_DEPTH_M * 1000
DRUM_W = 18.0          # 3 mm flanges around the widest groove in design.rope_layout
PLATE = 16.0
DENSITY, FILL = 1.15e-6, 0.65   # carbon-fibre nylon kg/mm3, walls plus infill
SOLID = ("body_pan", "body_lid", "body_visor", "body_light")   # skins too thin for infill

# Outward (y) position of each layer on a leg, inner face first.
LAYERS = {"hip drum": -26, "thigh": -8, "knee motor": 8, "shank": 38, "knee drum": 56,
          "ankle motor": 38 - MOTOR_D, "ankle drum": -28, "torso plate": -89, "hip motor": -27 - MOTOR_D}
CENTRES = {s.name: s.centre_distance_m * 1000 for s in d.JOINTS}


def circle(r, x=0, z=0, n=96):
    return CrossSection.circle(r, n).translate((x, z))


def bar(x0, z0, r0, x1, z1, r1):
    """Tapered link outline: the hull of two circles."""
    return CrossSection.batch_hull([circle(r0, x0, z0), circle(r1, x1, z1)])


def ring_holes(r, radius, count, x=0, z=0, start=0.0):
    out = CrossSection()
    for i in range(count):
        a = start + 2 * pi * i / count
        out += circle(r, x + radius * cos(a), z + radius * sin(a), 32)
    return out


def chamfered(section, thickness, size=1.2, steps=4):
    """Extrusion whose outline and holes are broken back at both faces, in print-layer steps."""
    if not size:
        return section.extrude(thickness)
    body = section.extrude(thickness - 2 * size).translate((0, 0, size))
    for i in range(steps):
        inset = size * (i + 0.5) / steps
        half = size * (i + 1) / steps
        body += section.offset(-inset).extrude(thickness - 2 * (size - half)).translate((0, 0, size - half))
    return body


def slab(section, y0, thickness, size=0.0):
    """Extrude an x-z outline from y0 outward."""
    return chamfered(section, thickness, size).rotate((90, 0, 0)).translate((0, y0 + thickness, 0))


def ribbed_plate(outline, cut, solid_pads, y0, thickness, depth=4.5, rim=5.0, rib=4.0):
    """Link plate with pockets on both faces: a rim, ribs around the windows and solid pads."""
    pocket = outline.offset(-rim) - cut.offset(rib) - solid_pads
    pocket = pocket.offset(-2.5).offset(2.5)
    body = slab(outline - cut, y0, thickness, 1.2)
    for face in (y0 - 1, y0 + thickness - depth):
        body -= slab(pocket, face, depth + 1)
    return body


def grooved(radius, width, turns_from, turns_to, n=180):
    """Solid drum along z with a helical rope groove whose rope centre sits at `radius`."""
    r_groove, surface = ROPE / 2 + 0.1, radius + 0.1
    nz = int(width / 0.3) + 1
    th, zs = np.linspace(0, 2 * pi, n, endpoint=False), np.linspace(0, width, nz)
    tt, zz = np.meshgrid(th, zs)
    off = np.mod(zz - width / 2 - PITCH * tt / (2 * pi) + PITCH / 2, PITCH) - PITCH / 2
    cut = np.sqrt(np.maximum(r_groove ** 2 - off ** 2, 0))
    rr = np.where(cut > 0, np.minimum(surface, radius - cut + 0.0), surface)
    flange = 2.2
    rr = np.where((zz < flange) | (zz > width - flange), radius + 2.5, rr)
    verts = np.stack([rr * np.cos(tt), rr * np.sin(tt), zz], -1).reshape(-1, 3)
    verts = np.vstack([verts, [[0, 0, 0], [0, 0, width]]])
    faces = []
    for i in range(nz - 1):
        for j in range(n):
            a, b = i * n + j, i * n + (j + 1) % n
            faces += [(a, b, b + n), (a, b + n, a + n)]
    lo, hi, top = nz * n, nz * n + 1, (nz - 1) * n
    for j in range(n):
        k = (j + 1) % n
        faces += [(lo, k, j), (hi, top + j, top + k)]
    return Manifold(Mesh(verts.astype(np.float32), np.array(faces, np.uint32)))


def stand(solid, y0):
    """Turn a drum built along z so its axis lies along y, starting at y0."""
    return solid.rotate((-90, 0, 0)).translate((0, y0, 0))


def drive_drum():
    body = grooved(SMALL, DRUM_W, 0, 0)
    body += Manifold.cylinder(4, 26, 26, 96)                     # flange that bolts to the motor bell
    body -= ring_holes(2.2, 20, 4).extrude(10).translate((0, 0, -2))
    body -= Manifold.cylinder(60, 2.6, 2.6, 32).translate((0, 0, -5))
    for z in (6.2, DRUM_W - 3.6):                                  # rope anchor cross-holes
        body -= Manifold.cylinder(60, 1.15, 1.15, 24, True).rotate((90, 0, 30)).translate((0, 0, z))
    return body


def joint_drum(flat=None, anchors=(60, 120)):
    body = grooved(BIG, DRUM_W, 0, 0)
    web = circle(BIG - 9) - circle(30)
    for i in range(6):
        a = pi * i / 3 + pi / 6
        spoke = CrossSection.square((BIG, 11), True).translate((BIG / 2 + 10, 0)).rotate(a * 180 / pi)
        web -= spoke
    web = web.offset(-3).offset(3)
    body -= web.extrude(DRUM_W + 2).translate((0, 0, -1))
    recess = circle(BIG - 9) - circle(30)                          # spokes thinner than the rim
    for z in (-1, DRUM_W - 3):
        body -= recess.extrude(4).translate((0, 0, z))
    body -= circle(11.1).extrude(DRUM_W + 2).translate((0, 0, -1))           # 608 bearing seat
    body -= ring_holes(2.7, 20, 6).extrude(DRUM_W + 2).translate((0, 0, -1))
    for side, angle in zip((-1, 1), anchors):                      # anchor + tensioner screw bores
        a = radians(angle)
        hole = Manifold.cylinder(40, 2.2, 2.2, 32, True).rotate((90, 0, a * 180 / pi + 90))
        body -= hole.translate(((BIG - 6) * cos(a), (BIG - 6) * sin(a), DRUM_W / 2 + side * 4))
    if flat is not None:
        body = body.trim_by_plane((0, -1, 0), flat)   # -y here is up on the robot
    return body


def windows(x0, z0, z1, half0, half1, count):
    """Triangulated lightening holes down a link."""
    out, step = CrossSection(), (z1 - z0) / count
    for i in range(count):
        za, zb = z0 + i * step, z0 + (i + 1) * step
        wa, wb = (half0 + (half1 - half0) * (z - z0) / (z1 - z0) for z in (za, zb))
        if i % 2:
            tri = [(-wa, za), (wa, za), (wb, zb)]
        else:
            tri = [(-wa, za), (wa, za), (-wb, zb)]
        tri = CrossSection([[(x0 + x, z) for x, z in tri]])
        if tri.area() < 0 or tri.is_empty():
            tri = CrossSection([[(x0 + x, z) for x, z in tri_pts[::-1]] for tri_pts in [tri]])
        out += tri.offset(-4.5).offset(2)
    return out


def motor_mount(x, z):
    return circle(11, x, z) + ring_holes(2.2, 20, 4, x, z, pi / 4)


def thigh_link():
    outline = bar(0, 0, 50, 0, -THIGH, 28)
    # Knee motor bolts to the outer face on the hip axis; hip drum bolts to the inner face.
    cut = motor_mount(0, 0) + ring_holes(2.7, 20, 6, 0, 0) + circle(11.1, 0, -THIGH)
    cut += windows(0, -THIGH + 34, -54, 24, 40, 4)
    body = ribbed_plate(outline, cut, circle(30) + circle(23, 0, -THIGH), LAYERS["thigh"], PLATE)
    boss = circle(20, 0, -THIGH) - circle(11.1, 0, -THIGH)
    return body + slab(boss, LAYERS["thigh"] + PLATE, LAYERS["shank"] - LAYERS["thigh"] - PLATE - 1)


def shank_link():
    motor_z = -(SHANK - CENTRES["ankle"])
    outline = bar(0, 0, 30, 0, motor_z, 48) + bar(0, motor_z, 48, 0, -SHANK, 22)
    cut = circle(11.1) + ring_holes(2.7, 20, 6) + motor_mount(0, motor_z) + circle(11.1, 0, -SHANK)
    cut += windows(0, -SHANK + 28, motor_z - 34, 17, 34, 3)
    pads = circle(27) + circle(30, 0, motor_z) + circle(17, 0, -SHANK)
    return ribbed_plate(outline, cut, pads, LAYERS["shank"], PLATE)


def foot():
    base = -ANKLE + 4                                             # TPU sole fills the last 4 mm
    sole = CrossSection.square((TOE + HEEL, FOOT_W)).translate((-HEEL, -FOOT_W / 2))
    sole = sole.offset(-14).offset(14)
    slots = CrossSection()
    for x in (-38, 46, 68, 90):
        slots += CrossSection.square((9, FOOT_W - 30), True).translate((x, 0))
    plate = chamfered(sole - slots.offset(-2).offset(2), 7, 1.0).translate((0, 5, base))
    side = CrossSection.batch_hull([circle(27), CrossSection.square((136, 4)).translate((-46, base + 2))])
    side -= circle(8.1) + ring_holes(2.7, 20, 6)
    side = side ^ CrossSection.square((400, 400)).translate((-200, base))
    return plate + slab(side, -9, 8, 1.0) + slab(side, 27, 8, 1.0)


def foot_sole():
    sole = CrossSection.square((TOE + HEEL, FOOT_W)).translate((-HEEL, -FOOT_W / 2)).offset(-14).offset(14)
    body = sole.extrude(4).translate((0, 5, -ANKLE))
    for i in range(11):                                           # grip grooves
        body -= Manifold.cube((2.5, 200, 1.5)).translate((-HEEL + 12 + i * 14, -100, -ANKLE - 0.01))
    return body


def torso_plate():
    top = CENTRES["hip"]
    outline = bar(0, 0, 34, 0, top, 50) + bar(0, top, 50, 0, top + 62, 40)
    cut = circle(11.1) + motor_mount(0, top) + windows(0, 36, top - 34, 22, 34, 2)
    cut += ring_holes(2.7, 32, 4, 0, top + 62, pi / 4) + circle(20, 0, top + 62)
    pads = circle(24) + circle(30, 0, top)
    return ribbed_plate(outline, cut, pads, LAYERS["torso plate"], 10, depth=2.5) + slab(circle(17) - circle(11.1), LAYERS["torso plate"] + 10, 50)


def torso_spacer():
    """Cross-member between the two torso plates; four are used."""
    length = 2 * (d.STANCE_M * 500 - 5 + LAYERS["torso plate"])
    tube = circle(7) - circle(2.7)
    return slab(tube, -length / 2, length)


# Faceted body: (height, rear x, front x, half width, corner cut), millimetres from the hip axis.
BODY = ((206, -58, 66, 62, 22), (250, -96, 112, 94, 30), (272, -98, 116, 96, 30), (338, -84, 58, 66, 24))
SEAM, SKIN, TRAY_Z = 262.0, 1.8, 254.5


def body_hull(inset=0.0):
    points = []
    for i, (z, rear, front, half, cut) in enumerate(BODY):
        z += inset if i == 0 else -inset if i == len(BODY) - 1 else 0
        rear, front, half = rear + inset, front - inset, half - inset
        for x, y in ((front, half - cut), (front - cut, half), (rear + cut, half), (rear, half - cut)):
            points += [(x, y, z), (x, -y, z)]
    return Manifold.hull_points(np.array(points, np.float32))


def block(x0, x1, y0, y1, z0, z1):
    return Manifold.cube((x1 - x0, y1 - y0, z1 - z0)).translate((x0, y0, z0))


def skin(region, out=0.0, depth=1.0):
    """The part of the body surface inside `region`, `depth` thick, raised by `out`."""
    return (body_hull(-out) - body_hull(depth - out)) ^ region


VISOR = (block(40, 140, -50, 50, 284, 329), 1.0)
LIGHT = block(60, 140, -80, 80, 274.5, 277.5)


def bosses(z0, z1, r=5.0, hole=1.6):
    """Screw posts shared by the pan, the tray and the lid, trimmed to the inside of the shell."""
    out = Manifold()
    for x, y in ((-80, 70), (94, 70), (-80, -70), (94, -70)):
        out += (Manifold.cylinder(z1 - z0, r + 4, r + 4, 32) - Manifold.cylinder(z1 - z0, hole, hole, 24)).translate((x, y, z0))
    return out ^ body_hull(SKIN - 0.4)


def body_pan():
    """Lower half. The two torso plates pass up through it."""
    pan = (body_hull() - body_hull(SKIN)).trim_by_plane((0, 0, -1), -(SEAM - 0.4))
    for s in (-1, 1):
        pan -= block(-53, 53, min(s * 27, s * 45), max(s * 27, s * 45), 190, 270)
    pan -= block(-38, 38, -22, 22, 190, 225)                    # leg wiring drops through here
    return pan + bosses(TRAY_Z - 12, TRAY_Z)


def body_lid():
    lid = (body_hull() - body_hull(SKIN)).trim_by_plane((0, 0, 1), SEAM + 0.4)
    region, depth = VISOR
    lid -= skin(region, 0.2, depth + 0.2)
    lid -= skin(LIGHT, 0.2, SKIN + 2)
    for s in (-1, 1):                                             # cooling slots, both sides and the back
        for i in range(7):
            slot = Manifold.cube((4, 60, 30), True).rotate((0, 24, 0))
            lid -= slot.translate((-52 + 11 * i, s * 84, 300))
        lid -= Manifold.cylinder(60, 3.2, 3.2, 32).translate((-6, s * 46, 320))      # lifting strap
    lid -= Manifold.cylinder(60, 11, 11, 64).translate((-58, 0, 320))                # stop button
    lid -= block(-120, -60, -34, 34, 283, 303)                                       # rear connector panel
    return lid


def body_visor():
    return skin(block(40.4, 140, -49.6, 49.6, 284.4, 328.6), 0.0, VISOR[1])


def body_light():
    return skin(LIGHT, -0.3, SKIN - 0.3)


def body_stripe():
    bands = block(-38, 49, -15, -3, 300, 360) + block(-38, 49, 0, 3, 300, 360)
    for s in (-1, 1):
        bands += block(-74, 74, min(s * 60, s * 120), max(s * 60, s * 120), 266.5, 270.5)
    return skin(bands, 0.5, 0.5)


def electronics_tray():
    """Deck for six motor controllers and the power converter, inside the body."""
    plate = block(-92, 104, -88, 88, TRAY_Z, TRAY_Z + 3) ^ body_hull(SKIN + 1.0)
    for x in (-62, -8, 46):
        for y in (-38, 38):
            plate -= block(x - 17, x + 17, y - 25, y + 25, 200, 300)
            for dx in (-22, 22):
                for dy in (-30, 30):
                    plate -= Manifold.cylinder(20, 1.6, 1.6, 24).translate((x + dx, y + dy, TRAY_Z - 5))
    for s in (-1, 1):                                             # motor leads drop through here
        for x in (-62, -8, 46):
            plate -= block(x - 16, x + 16, min(s * 75, s * 84), max(s * 75, s * 84), 200, 300)
    for x, y in ((-80, 70), (94, 70), (-80, -70), (94, -70)):
        plate -= Manifold.cylinder(20, 1.7, 1.7, 24).translate((x, y, TRAY_Z - 5))
    return plate


def edge_stripe(outline, z0, z1, y0):
    """Thin accent strip glued along the front edge of a link's outer face."""
    band = outline.offset(-1.2) - outline.offset(-4.4)
    band = band ^ CrossSection.square((80, z1 - z0)).translate((0, z0))
    return slab(band, y0, 0.8)


def thigh_stripe():
    return edge_stripe(bar(0, 0, 50, 0, -THIGH, 28), -THIGH + 4, -50, LAYERS["thigh"] + PLATE)


def shank_stripe():
    motor_z = -(SHANK - CENTRES["ankle"])
    outline = bar(0, 0, 30, 0, motor_z, 48) + bar(0, motor_z, 48, 0, -SHANK, 22)
    return edge_stripe(outline, -SHANK + 4, -36, LAYERS["shank"] + PLATE)


def encoder_cap():
    """Holds the joint encoder over the end of the axle; bolts to the drum's screw circle."""
    cap = chamfered(circle(26), 9, 1.5) - circle(15).extrude(6.5).translate((0, 0, -0.01))
    cap -= ring_holes(1.7, 20, 3, start=pi / 6).extrude(20).translate((0, 0, -1))
    return cap - Manifold.cube((14, 6, 5)).translate((14, -3, -0.01))            # cable exit


def tensioner():
    """Screw block that pulls one rope end tight inside the joint drum rim."""
    block = Manifold.cube((22, 12, 12), True)
    block -= Manifold.cylinder(40, 2.2, 2.2, 32, True).rotate((0, 90, 0))       # M4 tension screw
    block -= Manifold.cylinder(40, 1.2, 1.2, 24, True).translate((6, 0, 0))     # rope hole
    return block - Manifold.cylinder(4, 3, 3, 24).translate((6, 0, 3))         # knot pocket


def parts():
    """name -> (solid in assembly position, rotation that lays it on the bed, quantity)"""
    flat, up = (-90, 0, 0), (0, 0, 0)
    return {
        "drive_drum": (stand(drive_drum(), 0), (90, 0, 0), 6),
        "joint_drum": (stand(joint_drum(), 0), flat, 4),
        "ankle_drum": (stand(joint_drum(flat=-38, anchors=(20, 160)), 0), flat, 2),
        "thigh_link": (thigh_link(), (90, 0, 0), 2),
        "shank_link": (shank_link(), (90, 0, 0), 2),
        "foot": (foot(), up, 2),
        "foot_sole_tpu": (foot_sole(), up, 2),
        "torso_plate": (torso_plate(), (90, 0, 0), 2),
        "torso_spacer": (torso_spacer(), flat, 4),
        "body_pan": (body_pan(), up, 1),
        "body_lid": (body_lid(), (180, 0, 0), 1),
        "body_visor": (body_visor(), up, 1),
        "body_light": (body_light(), up, 1),
        "electronics_tray": (electronics_tray(), up, 1),
        "encoder_cap": (stand(encoder_cap(), 0), (-90, 0, 0), 6),
        "rope_tensioner": (tensioner(), up, 12),
    }


def clearance():
    """Sweep the leg through its range and measure overlap between neighbours, in mm3."""
    built = {name: solid for name, (solid, _, _) in parts().items()}

    def motor(y, z):
        return slab(circle(MOTOR_R), y, MOTOR_D).translate((0, 0, z))
    ankle_z = -(SHANK - CENTRES["ankle"])
    thigh = {"thigh link": built["thigh_link"], "hip drum": built["joint_drum"].translate((0, LAYERS["hip drum"], 0)),
             "knee motor": motor(LAYERS["knee motor"], 0), "knee drive drum": built["drive_drum"].translate((0, LAYERS["knee drum"], 0))}
    shank = {"shank link": built["shank_link"], "knee drum": built["joint_drum"].translate((0, LAYERS["knee drum"], 0)),
             "ankle motor": motor(LAYERS["ankle motor"], ankle_z),
             "ankle drive drum": built["drive_drum"].translate((0, LAYERS["ankle drum"], ankle_z))}
    foot_group = {"foot": built["foot"] + built["foot_sole_tpu"], "ankle drum": built["ankle_drum"].translate((0, LAYERS["ankle drum"], 0))}
    torso = {"torso plate": built["torso_plate"], "hip motor": motor(LAYERS["hip motor"], CENTRES["hip"]),
             "hip drive drum": built["drive_drum"].translate((0, LAYERS["hip drum"], CENTRES["hip"]))}
    hip_y = d.STANCE_M * 500 - 5
    body = (built["body_pan"] + built["body_lid"] + built["electronics_tray"]).translate((0, -hip_y, 0))
    worst = {}

    def compare(fixed, moving, place):
        for a, x in fixed.items():
            for b, y in moving.items():
                hit = (x ^ place(y)).volume()
                if hit > 1:
                    worst[(a, b)] = max(hit, worst.get((a, b), 0))
    deg = 180 / pi
    compare(torso, {"body": body}, lambda s: s)
    hip, knee, ankle = d.JOINTS
    for q in np.linspace(hip.lower_rad, hip.upper_rad, 9):
        compare({**torso, "body": body}, thigh, lambda s: s.rotate((0, -q * deg, 0)))
    for q in np.linspace(knee.lower_rad, knee.upper_rad, 9):
        compare(thigh, shank, lambda s: s.rotate((0, q * deg, 0)).translate((0, 0, -THIGH)))
    for q in np.linspace(ankle.lower_rad, ankle.upper_rad, 9):
        compare(shank, foot_group, lambda s: s.rotate((0, -q * deg, 0)).translate((0, 0, -SHANK)))
    hit = (foot_group["foot"] ^ foot_group["ankle drum"]).volume()
    if hit > 1:
        worst[("foot", "ankle drum")] = hit
    return worst


def to_trimesh(solid):
    m = solid.simplify(0.02).to_mesh()
    return trimesh.Trimesh(np.asarray(m.vert_properties)[:, :3], np.asarray(m.tri_verts), process=False)


def check(name, mesh):
    bed = sorted(d.PRINTER_BED_MM[:2])
    size = sorted(mesh.extents[:2])
    problems = []
    if not mesh.is_watertight or mesh.volume <= 0:
        problems.append("not watertight")
    if mesh.body_count != 1:
        problems.append(f"{mesh.body_count} separate bodies")
    if size[0] > bed[0] or size[1] > bed[1] or mesh.extents[2] > d.PRINTER_BED_MM[2]:
        problems.append("does not fit the print volume")
    if problems:
        raise SystemExit(f"{name}: {', '.join(problems)}")


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("--out", type=Path, default=HERE)
    args = parser.parse_args()
    for folder in ("stl", "assembly"):
        (args.out / folder).mkdir(parents=True, exist_ok=True)
    print(f"{'part':16}{'qty':>4}{'size (mm)':>22}{'solid cm3':>11}{'est. kg':>9}")
    for name, (solid, rotation, count) in parts().items():
        placed = to_trimesh(solid)
        flat = to_trimesh(solid.rotate(rotation))
        flat.apply_translation(-flat.bounds[0])
        check(name, flat)
        placed.export(args.out / "assembly" / f"{name}.stl")
        flat.export(args.out / "stl" / f"{name}_x{count}.stl")
        size = " x ".join(f"{v:.0f}" for v in flat.extents)
        print(f"{name:16}{count:>4}{size:>22}{flat.volume / 1000:>11.1f}{flat.volume * DENSITY * (1 if name in SOLID else FILL):>9.3f}")
    for name, solid in {"thigh_stripe": thigh_stripe(), "shank_stripe": shank_stripe(), "body_stripe": body_stripe()}.items():
        to_trimesh(solid).export(args.out / "assembly" / f"{name}.stl")      # coloured tape, renders only

    overlaps = clearance()
    for (a, b), volume in overlaps.items():
        print(f"overlap: {a} and {b}, {volume:.0f} mm3")
    if overlaps:
        raise SystemExit("parts collide inside the joint range")
    print("clearance: no overlap between parts over the full joint range")


if __name__ == "__main__":
    main()
