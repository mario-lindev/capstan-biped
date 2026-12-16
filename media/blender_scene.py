"""Path-traced renders of the simulated robot, in Blender's Cycles.

    python media/export_motion.py                      # in the MuJoCo environment
    python media/blender_scene.py still hero           # in an environment with `bpy`
    python media/blender_scene.py clip walk

Body motion comes from build/*.npz, written by the simulation. The workshop,
cables, motor internals and circuit boards are set dressing.
"""
import math
import random
import sys
from pathlib import Path

import bpy
import numpy as np
from mathutils import Matrix, Quaternion, Vector

HERE = Path(__file__).parent
sys.path.insert(0, str(HERE.parent / "src"))
from capstan_biped import design as d  # noqa: E402

CAD, BUILD = HERE.parent / "cad", HERE / "build"
HIP_Y = d.STANCE_M / 2 - 0.005
MM = 0.001
ANKLE_MOTOR_Z = d.JOINTS[2].centre_distance_m - d.SHANK_M
HIP_MOTOR_Z = d.JOINTS[0].centre_distance_m
random.seed(4)


# ---------------------------------------------------------------- materials
class Nodes:
    """Tiny helper so materials read as a list of connections."""

    def __init__(self, name):
        self.mat = bpy.data.materials.new(name)
        self.mat.use_nodes = True
        self.tree = self.mat.node_tree
        self.bsdf = self.tree.nodes["Principled BSDF"]

    def add(self, kind, **values):
        node = self.tree.nodes.new(kind)
        for key, value in values.items():
            if hasattr(node, key) and key not in node.inputs:
                setattr(node, key, value)
            else:
                node.inputs[key].default_value = value
        return node

    def link(self, a, b):
        self.tree.links.new(a, b)

    def set(self, **values):
        for key, value in values.items():
            self.bsdf.inputs[key.replace("_", " ")].default_value = value
        return self


def rgb(r, g, b):
    return (r, g, b, 1.0)


def plain(name, color, rough=0.5, metal=0.0, bevel=0.0, coat=0.0):
    n = Nodes(name).set(Base_Color=rgb(*color), Roughness=rough, Metallic=metal, Coat_Weight=coat)
    if bevel:
        node = n.add("ShaderNodeBevel", samples=4, Radius=bevel)
        n.link(node.outputs["Normal"], n.bsdf.inputs["Normal"])
    return n.mat


def printed(name, color, axis, rough=0.5, fleck=0.0, bevel=0.0007, lines=0.35):
    """FDM plastic: layer lines across `axis`, faint fibre flecks, softened edges."""
    n = Nodes(name).set(Base_Color=rgb(*color), Roughness=rough, **{"Specular_IOR_Level": 0.45})
    coord = n.add("ShaderNodeTexCoord")
    split = n.add("ShaderNodeSeparateXYZ")
    n.link(coord.outputs["Object"], split.inputs[0])
    # meshes are stored in millimetres; layers are 0.28 mm apart
    wave = n.add("ShaderNodeMath", operation="MULTIPLY")
    wave.inputs[1].default_value = 2 * math.pi / 0.28
    n.link(split.outputs["XYZ".index(axis)], wave.inputs[0])
    sine = n.add("ShaderNodeMath", operation="SINE")
    n.link(wave.outputs[0], sine.inputs[0])
    noise = n.add("ShaderNodeTexNoise", Scale=1.6, Detail=4.0)
    n.link(coord.outputs["Object"], noise.inputs["Vector"])
    edge = n.add("ShaderNodeBevel", samples=4, Radius=bevel)
    grain = n.add("ShaderNodeBump", Strength=0.12, Distance=0.00015)
    n.link(noise.outputs[0], grain.inputs["Height"])
    n.link(edge.outputs[0], grain.inputs["Normal"])
    bump = n.add("ShaderNodeBump", Strength=lines, Distance=0.00006)
    n.link(sine.outputs[0], bump.inputs["Height"])
    n.link(grain.outputs[0], bump.inputs["Normal"])
    n.link(bump.outputs[0], n.bsdf.inputs["Normal"])
    if fleck:
        fine = n.add("ShaderNodeTexNoise", Scale=9.0, Detail=2.0)
        n.link(coord.outputs["Object"], fine.inputs["Vector"])
        ramp = n.add("ShaderNodeValToRGB")
        ramp.color_ramp.elements[0].position, ramp.color_ramp.elements[1].position = 0.55, 0.72
        ramp.color_ramp.elements[0].color = rgb(*color)
        ramp.color_ramp.elements[1].color = rgb(*(c + fleck for c in color))
        n.link(fine.outputs[0], ramp.inputs[0])
        n.link(ramp.outputs[0], n.bsdf.inputs["Base Color"])
    return n.mat


def concrete(name, dark, light, scale=1.2, rough=(0.28, 0.6), bump=0.25):
    n = Nodes(name)
    coord = n.add("ShaderNodeTexCoord")
    big = n.add("ShaderNodeTexNoise", Scale=scale, Detail=9.0, Roughness=0.62)
    fine = n.add("ShaderNodeTexNoise", Scale=scale * 55, Detail=5.0)
    for t in (big, fine):
        n.link(coord.outputs["Object"], t.inputs["Vector"])
    ramp = n.add("ShaderNodeValToRGB")
    ramp.color_ramp.elements[0].position, ramp.color_ramp.elements[1].position = 0.32, 0.70
    ramp.color_ramp.elements[0].color, ramp.color_ramp.elements[1].color = rgb(*dark), rgb(*light)
    n.link(big.outputs[0], ramp.inputs[0])
    n.link(ramp.outputs[0], n.bsdf.inputs["Base Color"])
    shine = n.add("ShaderNodeMapRange")
    shine.inputs["From Min"].default_value, shine.inputs["From Max"].default_value = 0.3, 0.7
    shine.inputs["To Min"].default_value, shine.inputs["To Max"].default_value = rough
    n.link(big.outputs[0], shine.inputs["Value"])
    n.link(shine.outputs[0], n.bsdf.inputs["Roughness"])
    b = n.add("ShaderNodeBump", Strength=bump, Distance=0.002)
    n.link(fine.outputs[0], b.inputs["Height"])
    n.link(b.outputs[0], n.bsdf.inputs["Normal"])
    return n.mat


def braid(name, color):
    """Twelve-strand rope: two crossed waves in the curve's own coordinates."""
    n = Nodes(name).set(Base_Color=rgb(*color), Roughness=0.42, Sheen_Weight=0.3)
    coord = n.add("ShaderNodeTexCoord")
    mapping = n.add("ShaderNodeMapping")
    mapping.inputs["Scale"].default_value = (130, 3, 1)
    n.link(coord.outputs["UV"], mapping.inputs["Vector"])
    checker = n.add("ShaderNodeTexBrick")
    n.link(mapping.outputs[0], checker.inputs["Vector"])
    b = n.add("ShaderNodeBump", Strength=0.6, Distance=0.0003)
    n.link(checker.outputs["Fac"], b.inputs["Height"])
    n.link(b.outputs[0], n.bsdf.inputs["Normal"])
    return n.mat


def glow(name, color, strength):
    n = Nodes(name).set(Base_Color=rgb(0, 0, 0), Emission_Color=rgb(*color), Emission_Strength=strength)
    return n.mat


def wood(name, dark, light):
    n = Nodes(name).set(Roughness=0.45)
    coord = n.add("ShaderNodeTexCoord")
    mapping = n.add("ShaderNodeMapping")
    mapping.inputs["Scale"].default_value = (1.2, 14, 14)
    n.link(coord.outputs["Object"], mapping.inputs["Vector"])
    noise = n.add("ShaderNodeTexNoise", Scale=2.0, Detail=8.0, Distortion=0.6)
    n.link(mapping.outputs[0], noise.inputs["Vector"])
    ramp = n.add("ShaderNodeValToRGB")
    ramp.color_ramp.elements[0].position, ramp.color_ramp.elements[1].position = 0.35, 0.68
    ramp.color_ramp.elements[0].color, ramp.color_ramp.elements[1].color = rgb(*dark), rgb(*light)
    n.link(noise.outputs[0], ramp.inputs[0])
    n.link(ramp.outputs[0], n.bsdf.inputs["Base Color"])
    return n.mat


def make_materials():
    return {
        "link": printed("link", (0.016, 0.017, 0.019), "Y", 0.48, fleck=0.03),
        "foot": printed("foot", (0.016, 0.017, 0.019), "Z", 0.48, fleck=0.03),
        "drum": printed("drum", (0.78, 0.17, 0.025), "Y", 0.40, lines=0.25),
        "tpu": printed("tpu", (0.01, 0.16, 0.15), "Z", 0.62, lines=0.2),
        "alu": plain("alu", (0.62, 0.63, 0.65), 0.28, 1.0, 0.0004),
        "bell": plain("bell", (0.035, 0.037, 0.042), 0.26, 0.9, 0.0005),
        "steel": plain("steel", (0.55, 0.55, 0.56), 0.18, 1.0, 0.0002),
        "black steel": plain("black steel", (0.03, 0.03, 0.033), 0.32, 0.9, 0.0002),
        "copper": plain("copper", (0.80, 0.27, 0.09), 0.25, 1.0, 0.0003),
        "core": plain("core", (0.20, 0.20, 0.21), 0.5, 0.8),
        "magnet": plain("magnet", (0.6, 0.6, 0.62), 0.2, 1.0),
        "pcb": plain("pcb", (0.008, 0.02, 0.045), 0.35, 0.0, 0.0, 0.6),
        "pi": plain("pi", (0.005, 0.12, 0.04), 0.35, 0.0, 0.0, 0.6),
        "chip": plain("chip", (0.012, 0.012, 0.014), 0.4, 0.0, 0.0002),
        "cap": plain("cap", (0.05, 0.07, 0.16), 0.3, 0.3),
        "rope": braid("rope", (0.02, 0.22, 0.85)),
        "cable": plain("cable", (0.012, 0.012, 0.013), 0.55),
        "cable red": plain("cable red", (0.5, 0.015, 0.012), 0.45),
        "body": printed("body", (0.66, 0.65, 0.61), "Z", 0.42, lines=0.16, bevel=0.0012),
        "visor": plain("visor", (0.006, 0.007, 0.009), 0.06, 0.0, 0.0, 1.0),
        "light": glow("light", (0.10, 0.42, 1.0), 7.0),
        "stripe": plain("stripe", (0.85, 0.16, 0.015), 0.75),
        "socket": plain("socket", (0.62, 0.60, 0.54), 0.4, 0.0, 0.0002),
        "gold": plain("gold", (0.85, 0.55, 0.16), 0.22, 1.0),
        "hat": plain("hat", (0.010, 0.012, 0.016), 0.5, 0.0, 0.0, 0.1),
        "terminal": plain("terminal", (0.01, 0.22, 0.07), 0.4, 0.0, 0.0002),
        "imu": plain("imu", (0.22, 0.008, 0.008), 0.5),
        "stop": plain("stop", (0.62, 0.01, 0.008), 0.25, 0.0, 0.0, 0.5),
        "yellow": plain("yellow", (0.80, 0.50, 0.01), 0.4),
        "wire yellow": plain("wire yellow", (0.75, 0.48, 0.01), 0.45),
        "wire green": plain("wire green", (0.01, 0.30, 0.07), 0.45),
        "wire grey": plain("wire grey", (0.22, 0.22, 0.23), 0.5),
        "led": glow("led", (0.05, 1.0, 0.18), 12.0),
        "carbon": plain("carbon", (0.02, 0.02, 0.022), 0.25, 0.2, 0.0, 0.8),
    }


# ---------------------------------------------------------------- geometry
_meshes = {}


def mesh(path):
    """Load an STL once (millimetres) and share it between objects."""
    if path not in _meshes:
        raw = np.frombuffer(Path(path).read_bytes()[84:], dtype=np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")]))
        points, index = np.unique(raw["v"].reshape(-1, 3).round(4), axis=0, return_inverse=True)
        faces = index.reshape(-1, 3)
        faces = faces[(faces[:, 0] != faces[:, 1]) & (faces[:, 1] != faces[:, 2]) & (faces[:, 0] != faces[:, 2])]
        data = bpy.data.meshes.new(Path(path).stem)
        data.from_pydata(points.tolist(), [], faces.tolist())
        data.polygons.foreach_set("use_smooth", np.ones(len(data.polygons), bool))
        data.set_sharp_from_angle(angle=math.radians(28))
        _meshes[path] = data
    return _meshes[path]


def place(path, material, parent=None, matrix=None, mirror=False):
    data = mesh(str(path))
    key = f"{data.name}|{material.name}"
    copy = bpy.data.meshes.get(key)
    if copy is None:
        copy = data.copy()
        copy.name = key
        copy.materials.append(material)
    ob = bpy.data.objects.new(Path(path).stem, copy)
    bpy.context.collection.objects.link(ob)
    ob.parent = parent
    flip = Matrix.Diagonal((1, -1, 1, 1)) if mirror else Matrix.Identity(4)
    ob.matrix_local = flip @ (matrix or Matrix.Identity(4)) @ Matrix.Scale(MM, 4)
    return ob


def empty(name, parent=None, matrix=None):
    ob = bpy.data.objects.new(name, None)
    bpy.context.collection.objects.link(ob)
    ob.parent = parent
    if matrix:
        ob.matrix_local = matrix
    ob.rotation_mode = "QUATERNION"
    return ob


def box(name, size, at, material, bevel=0.004, turn=0.0):
    bpy.ops.mesh.primitive_cube_add(size=1, location=at, rotation=(0, 0, turn))
    ob = bpy.context.object
    ob.name, ob.scale = name, size
    bpy.ops.object.transform_apply(location=False, rotation=False, scale=True)
    if bevel:
        mod = ob.modifiers.new("b", "BEVEL")
        mod.width, mod.segments = bevel, 2
    ob.data.materials.append(material)
    return ob


def rod(name, radius, a, b, material, vertices=32):
    a, b = Vector(a), Vector(b)
    bpy.ops.mesh.primitive_cylinder_add(radius=radius, depth=(b - a).length, location=(a + b) / 2, vertices=vertices)
    ob = bpy.context.object
    ob.name = name
    ob.rotation_mode = "QUATERNION"
    ob.rotation_quaternion = (b - a).to_track_quat("Z", "Y")
    bpy.ops.object.shade_auto_smooth()
    ob.data.materials.append(material)
    return ob


def curve(name, radius, material, count, order=3):
    data = bpy.data.curves.new(name, "CURVE")
    data.dimensions, data.bevel_depth, data.bevel_resolution, data.resolution_u = "3D", radius, 4, 6
    spline = data.splines.new("NURBS" if order > 2 else "POLY")
    spline.points.add(count - 1)
    if order > 2:
        spline.order_u, spline.use_endpoint_u = order, True
    data.materials.append(material)
    ob = bpy.data.objects.new(name, data)
    bpy.context.collection.objects.link(ob)
    return ob


def set_curve(ob, points):
    flat = np.ones((len(points), 4))
    flat[:, :3] = points
    ob.data.splines[0].points.foreach_set("co", flat.ravel())
    ob.data.update_tag()


def move(x=0.0, y=0.0, z=0.0):
    return Matrix.Translation((x, y, z))


OUT_Y = Matrix.Rotation(math.radians(-90), 4, "X")     # part z axis -> +y
IN_Y = Matrix.Rotation(math.radians(90), 4, "X")       # part z axis -> -y


# ---------------------------------------------------------------- robot
class RobotModel:
    """The CAD robot as Blender objects, posed from simulated body transforms."""

    def __init__(self, names, mats, lid_up=0.0):
        self.lid_up = lid_up
        self.m, self.bodies, self.rotors = mats, {}, []
        for name in names:
            self.bodies[str(name)] = empty(str(name))
        self.sides = [s for s in "rl" if f"thigh_{s}" in self.bodies]
        self._torso()
        for s in self.sides:
            self._leg(s)
        self.ropes = [[curve(f"rope {s} {j} {k}", 0.0011, mats["rope"], 26 if k < 2 else 72, 2) for k in range(3)]
                      for s in self.sides for j in range(3)]
        self.cables = [[curve(f"cable {s} {k}", r, mats[c], 12) for k, (r, c) in
                        enumerate(((0.0032, "cable"), (0.0026, "cable"), (0.0014, "cable red")))] for s in self.sides]

    def part(self, name, mat, parent, matrix=None, mirror=False):
        return place(CAD / "assembly" / f"{name}.stl", self.m[mat], parent, matrix, mirror)

    def detail(self, name, mat, parent, matrix=None, mirror=False):
        return place(CAD / "details" / f"{name}.stl", self.m[mat], parent, matrix, mirror)

    def ring(self, name, mat, parent, radius, count, at, facing, start=0.0, mirror=False):
        for i in range(count):
            a = start + 2 * math.pi * i / count
            spot = move(at[0] + radius * math.cos(a), at[1], at[2] + radius * math.sin(a))
            self.detail(name, mat, parent, spot @ facing, mirror)

    def motor(self, parent, y, z, facing, mirror, turn_sign):
        base = move(0, y, z) @ facing
        for name, mat in (("motor_base", "alu"), ("motor_core", "core"), ("motor_copper", "copper")):
            self.detail(name, mat, parent, base, mirror)
        hub = empty("rotor", parent, move(0, -y if mirror else y, z))
        for name, mat in (("motor_bell", "bell"), ("motor_magnets", "magnet")):
            self.detail(name, mat, hub, facing, mirror)
        self.rotors.append((hub, turn_sign))
        return hub

    def drive_drum(self, hub, offset, flipped, mirror):
        turn = Matrix.Rotation(math.pi, 4, "Z") if flipped else Matrix.Identity(4)
        self.part("drive_drum", "drum", hub, move(0, offset, 0) @ turn, mirror)
        facing, y = (IN_Y, offset - 0.004) if flipped else (OUT_Y, offset + 0.004)
        self.ring("screw_m4", "black steel", hub, 0.020, 4, (0, y, 0), facing, mirror=mirror)

    def axle(self, parent, y, z, facing, mirror):
        step = 0.0016 if facing is OUT_Y else -0.0016
        self.detail("bearing_rings", "steel", parent, move(0, y - (0.0068 if facing is OUT_Y else -0.0068), z) @ facing, mirror)
        self.detail("bearing_shield", "black steel", parent, move(0, y - (0.0068 if facing is OUT_Y else -0.0068), z) @ facing, mirror)
        self.detail("washer_m8", "steel", parent, move(0, y, z) @ facing, mirror)
        self.detail("bolt_m8", "steel", parent, move(0, y + step, z) @ facing, mirror)

    def _torso(self):
        t, m = self.bodies["torso"], self.m
        both = self.sides if len(self.sides) == 2 else ["r"]
        for s in both:
            flip = s == "l"
            at = lambda y: HIP_Y + y       # leg frame -> torso frame, right side; mirrored for the left
            self.part("torso_plate", "link", t, move(0, HIP_Y, 0), flip)
            hub = self.motor(t, at(-0.0785), HIP_MOTOR_Z, OUT_Y, flip, -1)
            self.drive_drum(hub, 0.0525, False, flip)
            self.ring("screw_m4", "black steel", t, 0.020, 4, (0, at(-0.089), HIP_MOTOR_Z), IN_Y, math.pi / 4, flip)
            self.axle(t, at(-0.089), 0, IN_Y, flip)
        for x in (0.0226, -0.0226):
            for z in (0.2346, 0.1894):
                self.part("torso_spacer", "alu", t, move(x, 0, z))
                for s in both:
                    self.detail("screw_m5", "black steel", t, move(x, HIP_Y - 0.079, z) @ OUT_Y, s == "l")
        if len(both) == 2:
            self._body(t)
            self._bay(t)
        else:
            for i in range(3):                           # the one-leg rig carries three controllers in the open
                self.board("s1", t, move(0, 0.001, 0.036 + 0.026 * i))
            self.board("pi", t, move(0, 0, 0.262))

    BOARDS = {"s1": (("pcb", "pcb"), ("chips", "chip"), ("caps", "cap"), ("sockets", "socket"), ("pads", "gold"), ("spreader", "alu")),
              "pi": (("pcb", "pi"), ("chips", "chip"), ("ports", "steel")), "hat": (("pcb", "hat"), ("chips", "chip"), ("terminals", "terminal")),
              "imu": (("pcb", "imu"), ("chips", "chip")), "converter": (("pcb", "pcb"), ("chips", "chip"), ("coil", "core"))}

    def board(self, name, parent, at):
        for piece, mat in self.BOARDS[name]:
            self.detail(f"{name}_{piece}", mat, parent, at)

    def wire(self, parent, mat, radius, points, smooth=3):
        ob = curve("wire", radius, self.m[mat], len(points), smooth)
        set_curve(ob, np.array(points, float))
        ob.parent = parent
        return ob

    def twisted(self, parent, points, pitch=0.009, gap=0.0011):
        """A CAN pair following a smooth path."""
        p = np.array(points, float)
        seg = np.r_[0, np.cumsum(np.linalg.norm(np.diff(p, axis=0), axis=1))]
        s = np.linspace(0, seg[-1], max(16, int(seg[-1] / 0.0016)))
        path = np.stack([np.interp(s, seg, p[:, k]) for k in range(3)], 1)
        pad = np.pad(path, ((6, 6), (0, 0)), mode="edge")
        path = np.stack([np.convolve(pad[:, k], np.ones(13) / 13, "valid") for k in range(3)], 1)
        self.can_paths = getattr(self, "can_paths", []) + [path]
        tangent = np.gradient(path, axis=0)
        tangent /= np.linalg.norm(tangent, axis=1)[:, None] + 1e-12
        u = np.cross(tangent, [0.31, 0.22, 0.92])
        u /= np.linalg.norm(u, axis=1)[:, None]
        v = np.cross(tangent, u)
        for mat, phase in (("wire yellow", 0), ("wire green", math.pi)):
            a = 2 * math.pi * s / pitch + phase
            self.wire(parent, mat, 0.00085, path + gap * (u * np.cos(a)[:, None] + v * np.sin(a)[:, None]))

    def _body(self, t):
        self.part("body_pan", "body", t)
        lid = self.lid = empty("lid", t, move(0, 0, self.lid_up))
        for name, mat in (("body_lid", "body"), ("body_visor", "visor"), ("body_light", "light"), ("body_stripe", "stripe")):
            self.part(name, mat, lid)
        self.detail("stop_collar", "yellow", lid, move(-0.058, 0, 0.338))
        self.detail("stop_button", "stop", lid, move(-0.058, 0, 0.338))
        back = Matrix.Rotation(math.radians(-90), 4, "Y")     # part z axis -> -x
        panel = box("panel", (0.0025, 0.066, 0.019), (-0.0905, 0, 0.293), self.m["hat"], 0.001)
        panel.parent = lid
        self.detail("power_plug", "yellow", lid, move(-0.0915, -0.018, 0.293) @ back @ Matrix.Rotation(math.radians(90), 4, "Z"))
        for y in (0.003, 0.023):
            self.detail("signal_plug", "alu", lid, move(-0.0915, y, 0.293) @ back)
        arch = [(-0.006, 0.0455 * math.cos(a) * (1 + 0.25 * math.sin(a)), 0.322 + 0.098 * math.sin(a)) for a in np.linspace(0, math.pi, 24)]
        self.wire(lid, "rope", 0.0032, arch)

    def _bay(self, t):
        """Electronics on the tray inside the body."""
        deck = 0.2575
        self.part("electronics_tray", "link", t)
        top = deck + 0.004
        for k in (1, -1):
            for n, x in enumerate((0.046, -0.008, -0.062)):
                self.board("s1", t, move(x, k * 0.038, top) @ Matrix.Rotation(math.radians(90 * k), 4, "Z"))
                for c, mat in ((0, "cable"), (1, "cable red"), (2, "wire grey")):      # motor leads, outer edge
                    dx = x + k * (0.004 - 0.007 * c) * -1
                    self.wire(t, mat, 0.0017, [(dx, k * 0.0685, top + 0.0024), (dx, k * 0.074, top + 0.007), (dx, k * 0.0795, top + 0.006),
                                               (dx, k * 0.080, top - 0.004), (dx, k * 0.080, top - 0.02)])
                for c, mat in ((0, "cable red"), (1, "cable")):                          # 24 V from the bus bars
                    dx = x - k * (0.004 + 0.006 * c)
                    z = deck + (0.0165 if c == 0 else 0.0085)
                    self.wire(t, mat, 0.0014, [(dx, k * 0.0022, z), (dx, k * 0.006, z + 0.006), (dx, k * 0.011, z + 0.005), (dx, k * 0.016, top + 0.0035)])
            spots = [(x + k * 0.014, k * 0.0105) for x in (0.046, -0.008, -0.062)]      # CAN daisy chain per leg
            hat = (-0.032 if k < 0 else -0.018, -0.019, 0.3145)
            self.twisted(t, [hat, (hat[0], -0.030, 0.318), (0.030, k * 0.034, 0.312), (0.066, k * 0.030, 0.292), (spots[0][0] + 0.004, k * 0.006, top + 0.012), (*spots[0], top + 0.005)])
            for a, b in zip(spots, spots[1:]):
                self.twisted(t, [(*a, top + 0.005), (a[0] - 0.008, k * 0.004, top + 0.013), (b[0] + 0.018, k * 0.004, top + 0.013), (*b, top + 0.005)])
        for z, mat in ((deck + 0.008, "copper"), (deck + 0.016, "copper")):
            bar = box("bus bar", (0.150, 0.003, 0.005), (-0.008, 0, z), self.m[mat], 0.0006)
            bar.parent = t
        for x in (-0.078, 0.062):
            post = box("bus post", (0.008, 0.007, 0.020), (x, 0, deck + 0.010), self.m["chip"], 0.0006)
            post.parent = t
        self.board("converter", t, move(0.0885, -0.028, deck + 0.004) @ Matrix.Rotation(math.radians(90), 4, "Z"))
        self.board("imu", t, move(0.089, 0.018, deck + 0.004) @ Matrix.Rotation(math.radians(90), 4, "Z"))
        pi_z = 0.2885
        self.board("pi", t, move(-0.012, 0, pi_z))
        self.board("hat", t, move(-0.020, 0, pi_z + 0.0125))
        for x in (-0.0515, 0.0275):
            for y in (-0.025, 0.025):
                r = rod("standoff", 0.0022, (x, y, deck), (x, y, pi_z), self.m["alu"], 6)
                r.parent = t
        self.wire(t, "cable", 0.0018, [(0.0885, -0.008, deck + 0.008), (0.086, 0.0, deck + 0.02), (0.066, -0.016, deck + 0.036), (0.03, -0.034, pi_z + 0.006), (0.012, -0.030, pi_z + 0.004)])
        for i, mat in enumerate(("cable red", "cable", "wire yellow", "wire grey")):
            y = 0.013 + 0.0026 * i
            self.wire(t, mat, 0.0006, [(0.089, y, deck + 0.0085), (0.082, y, deck + 0.018), (0.060, y + 0.006, deck + 0.040), (0.026, y + 0.004, pi_z + 0.021), (0.006, 0.020 + 0.002 * i, pi_z + 0.0155)])
        for at in ((-0.040, 0.018, pi_z + 0.0143), (-0.0435, 0.018, pi_z + 0.0143)):
            ob = box("led", (0.0014, 0.0010, 0.0007), at, self.m["led"], 0)
            ob.parent = t

    def encoder(self, parent, y, facing, mirror):
        """Joint encoder cap over the end of an axle, with its status light."""
        turn = Matrix.Identity(4) if facing is OUT_Y else Matrix.Rotation(math.pi, 4, "Z")
        self.part("encoder_cap", "hat", parent, move(0, y, 0) @ turn, mirror)
        step = 0.009 if facing is OUT_Y else -0.009
        self.ring("screw_m4", "steel", parent, 0.020, 3, (0, y + step * 0.75, 0), facing, math.pi / 6, mirror)
        side = -1 if mirror else 1
        ob = box("led", (0.003, 0.0008, 0.003), (0, side * (y + step), 0.009), self.m["led"], 0)
        ob.parent = parent

    def _leg(self, s):
        flip = s == "l"
        thigh, shank, foot = (self.bodies[f"{n}_{s}"] for n in ("thigh", "shank", "foot"))
        sign = -1 if flip else 1
        self.part("thigh_link", "link", thigh, None, flip)
        self.part("joint_drum", "drum", thigh, move(0, -0.026, 0), flip)
        self.ring("screw_m5", "black steel", thigh, 0.020, 6, (0, -0.023, 0), IN_Y, mirror=flip)
        hub = self.motor(thigh, 0.008, 0, OUT_Y, flip, 1)
        self.drive_drum(hub, 0.0485, False, flip)

        self.part("shank_link", "link", shank, None, flip)
        self.part("joint_drum", "drum", shank, move(0, 0.056, 0), flip)
        self.ring("screw_m5", "black steel", shank, 0.020, 6, (0, 0.071, 0), OUT_Y, mirror=flip)
        self.encoder(shank, 0.074, OUT_Y, flip)
        self.part("thigh_stripe", "stripe", thigh, None, flip)
        self.part("shank_stripe", "stripe", shank, None, flip)
        self.axle(shank, 0.054, -d.SHANK_M, OUT_Y, flip)
        self.ring("screw_m4", "black steel", shank, 0.020, 4, (0, 0.054, ANKLE_MOTOR_Z), OUT_Y, math.pi / 4, flip)
        hub = self.motor(shank, 0.038, ANKLE_MOTOR_Z, IN_Y, flip, -1)
        self.drive_drum(hub, -0.048, True, flip)

        self.part("foot", "foot", foot, None, flip)
        self.part("foot_sole_tpu", "tpu", foot, None, flip)
        self.part("ankle_drum", "drum", foot, move(0, -0.028, 0), flip)
        self.ring("screw_m5", "black steel", foot, 0.020, 6, (0, -0.025, 0), IN_Y, mirror=flip)
        self.encoder(foot, -0.028, IN_Y, flip)
        self.sign = sign

    def pose(self, names, pos, mat, motor, frame=None):
        self.world = {}
        for name, p, r in zip(names, pos, mat):
            ob = self.bodies[str(name)]
            q = Matrix(r.tolist()).to_quaternion()
            if frame is not None and ob.rotation_quaternion.dot(q) < 0:
                q = -q
            ob.location, ob.rotation_quaternion = p.tolist(), q
            self.world[str(name)] = (np.array(p), np.array(r))
            if frame is not None:
                ob.keyframe_insert("location", frame=frame)
                ob.keyframe_insert("rotation_quaternion", frame=frame)
        # rotors were added torso motors first, then knee and ankle for each leg
        n = len(self.sides)
        angles = [motor[3 * i] for i in range(n)]
        for i in range(n):
            angles += [motor[3 * i + 1], motor[3 * i + 2]]
        for (hub, sign), angle in zip(self.rotors, angles):
            q = Quaternion((0, 1, 0), sign * angle)
            if frame is not None and hub.rotation_quaternion.dot(q) < 0:
                q = -q
            hub.rotation_quaternion = q
            if frame is not None:
                hub.keyframe_insert("rotation_quaternion", frame=frame)

    def at(self, body, x, y, z):
        p, r = self.world[body]
        return p + r @ np.array([x, y, z])

    def lines(self, motor):
        """Ropes and cables for the current pose. Call after pose()."""
        for i, s in enumerate(self.sides):
            k = 1 if s == "r" else -1
            torso, thigh, shank, foot = "torso", f"thigh_{s}", f"shank_{s}", f"foot_{s}"
            runs = ((self.at(torso, 0, k * (HIP_Y - 0.017), HIP_MOTOR_Z), self.at(thigh, 0, k * -0.017, 0), None),
                    (self.at(thigh, 0, k * 0.065, 0), self.at(shank, 0, k * 0.065, 0), None),
                    (self.at(shank, 0, k * -0.019, ANKLE_MOTOR_Z), self.at(foot, 0, k * -0.019, 0), foot))
            for j, (drive, joint, cut) in enumerate(runs):
                self._loop(self.ropes[3 * i + j], drive, joint, cut, motor[3 * i + j])
            a = self.at
            main = [a(torso, -0.030, k * 0.004, 0.10), a(torso, -0.058, k * 0.012, 0.09), a(torso, -0.074, k * 0.035, 0.05),
                    a(thigh, -0.085, k * 0.0, 0.03), a(thigh, -0.072, k * 0.004, -0.04), a(thigh, -0.046, k * 0.011, -0.09),
                    a(thigh, -0.036, k * 0.012, -0.14), a(thigh, -0.040, k * 0.018, -0.18), a(shank, -0.052, k * 0.026, 0.015),
                    a(shank, -0.060, k * 0.030, -0.03), a(shank, -0.054, k * 0.033, -0.06), a(shank, -0.040, k * 0.034, ANKLE_MOTOR_Z)]
            short = main[:5] + [a(thigh, -0.060, k * 0.010, -0.045), a(thigh, -0.052, k * 0.011, -0.030), a(thigh, -0.046, k * 0.012, -0.018)]
            short += [a(thigh, -0.038, k * 0.0115, -0.012)] * 4
            shift = np.array([0.0045, 0, 0.003])
            set_curve(self.cables[i][0], main)
            set_curve(self.cables[i][1], [p + shift for p in short])
            set_curve(self.cables[i][2], [p - shift * 0.9 for p in main])

    def _loop(self, curves, drive, joint, cut, angle):
        axis = np.array([0, 1.0, 0])
        small, big = d.DRIVE.drive_radius_m, d.DRIVE.joint_radius_m
        along = joint - drive
        c = np.linalg.norm(along)
        along = along / c
        across = np.cross(axis, along)
        lean = math.asin((big - small) / c)
        for k, (sign, shift) in enumerate(((1, 0.0024), (-1, -0.0024))):
            normal = -along * math.sin(lean) + sign * across * math.cos(lean)
            side = along - normal * (along @ normal)
            side /= np.linalg.norm(side)
            points = [drive + axis * shift + small * normal]
            for n in range(25):
                q = n * 0.062
                p = joint + axis * shift + big * (normal * math.cos(q) + side * math.sin(q))
                if cut:
                    origin, r = self.world[cut]
                    if n and (r.T @ (p - origin))[2] < -0.030:
                        p = points[-1]
                points.append(p)
            set_curve(curves[k], points)
        turns = np.linspace(0, 2 * math.pi * 3, 72)
        set_curve(curves[2], [drive + axis * (0.0072 * (q / turns[-1] - 0.5)) + small * (along * math.cos(q) + across * math.sin(q))
                              for q in turns])


# ---------------------------------------------------------------- workshop
def workshop():
    floor = concrete("floor", (0.055, 0.056, 0.058), (0.135, 0.133, 0.128), 0.9, (0.16, 0.42), 0.12)
    wall = concrete("wall", (0.10, 0.105, 0.115), (0.17, 0.175, 0.185), 0.7, (0.6, 0.85), 0.5)
    mat = printed("rubber mat", (0.018, 0.018, 0.02), "X", 0.75, bevel=0.002)
    yellow = plain("paint", (0.75, 0.42, 0.01), 0.45)
    white = plain("tick", (0.6, 0.6, 0.58), 0.5)
    steel = plain("shelf", (0.06, 0.065, 0.075), 0.4, 0.6)
    red = plain("cabinet", (0.33, 0.018, 0.014), 0.28, 0.1, coat=0.6)
    chrome = plain("chrome", (0.7, 0.7, 0.72), 0.15, 1.0)
    plank = wood("plank", (0.16, 0.075, 0.03), (0.42, 0.24, 0.11))
    box("floor", (14, 12, 0.1), (0, 0, -0.0565), floor, 0)
    box("wall", (14, 0.1, 5), (0, -3.0, 2.45), wall, 0)
    box("mat", (4.4, 0.62, 0.006), (0.6, 0, -0.0034), mat, 0.002)
    for y in (-0.36, 0.36):
        box("line", (9, 0.035, 0.0006), (0.6, y, -0.0062), yellow, 0)
    for i in range(44):                                   # ruler along the walking lane, every 100 mm
        x, long = -1.6 + 0.1 * i, i % 5 == 0
        box("tick", (0.004, 0.05 if long else 0.024, 0.0004), (x, 0.285 - (0.0 if long else -0.013), -0.0002), white, 0)

    def spool(x, y, z, color, lay=False):
        body = plain(f"filament {x:.2f} {z:.2f}", color, 0.35)
        a, b = ((x, y - 0.03, z), (x, y + 0.03, z)) if not lay else ((x, y, z - 0.03), (x, y, z + 0.03))
        rod("wound", 0.085, a, b, body, 48)
        for end in (a, b):
            e = Vector(end)
            n = (Vector(b) - Vector(a)).normalized() * 0.002
            rod("flange", 0.1, e - n, e + n, steel, 48)
        n = (Vector(b) - Vector(a)).normalized() * 0.0335
        mid = (Vector(a) + Vector(b)) / 2
        rod("hole", 0.028, mid - n, mid + n, plain("hole", (0.005, 0.005, 0.005), 0.9), 32)

    colors = [(0.02, 0.02, 0.022), (0.75, 0.16, 0.02), (0.02, 0.2, 0.7), (0.65, 0.65, 0.62), (0.01, 0.3, 0.26), (0.7, 0.45, 0.02), (0.35, 0.02, 0.02)]
    sx, sy = -1.55, -2.6                                  # filament shelf
    for x in (sx - 0.85, sx + 0.85):
        for y in (sy - 0.2, sy + 0.2):
            box("post", (0.035, 0.035, 2.0), (x, y, 1.0), steel, 0.002)
    for level, z in enumerate((0.12, 0.52, 0.92, 1.32, 1.72)):
        box("shelf", (1.74, 0.44, 0.025), (sx, sy, z), plank, 0.002)
        if level % 2 == 0:
            for i in range(7):
                if random.random() < 0.88:
                    spool(sx - 0.70 + i * 0.235, sy + random.uniform(-0.02, 0.05), z + 0.114, random.choice(colors))
        else:
            for i in range(5):
                h = random.uniform(0.12, 0.2)
                tint = random.choice([(0.05, 0.09, 0.14), (0.32, 0.30, 0.27), (0.10, 0.10, 0.11), (0.24, 0.13, 0.05)])
                box("bin", (0.28, 0.32, h), (sx - 0.66 + i * 0.33, sy, z + 0.0125 + h / 2), plain(f"bin {level}{i}", tint, 0.5), 0.012)
    for cx in (0.15,):                                    # rolling tool cabinet
        box("cabinet", (0.80, 0.46, 0.86), (cx, -2.62, 0.56), red, 0.008)
        z = 0.17
        for h in (0.17, 0.17, 0.12, 0.12, 0.09, 0.09):
            box("drawer", (0.75, 0.02, h - 0.012), (cx, -2.385, z + h / 2), red, 0.004)
            box("handle", (0.66, 0.016, 0.014), (cx, -2.368, z + h - 0.026), chrome, 0.004)
            z += h
        box("top", (0.84, 0.5, 0.03), (cx, -2.62, 1.005), plank, 0.004)
        for dx in (-0.34, 0.34):
            rod("wheel", 0.06, (cx + dx, -2.47, 0.06), (cx + dx, -2.43, 0.06), plain("wheel", (0.01, 0.01, 0.01), 0.6), 32)
        spool(cx - 0.2, -2.6, 1.05, colors[1], lay=True)
        spool(cx - 0.2, -2.6, 1.116, colors[0], lay=True)
        box("case", (0.3, 0.22, 0.12), (cx + 0.2, -2.6, 1.08), plain("case", (0.02, 0.05, 0.08), 0.4), 0.012)
    bx = 1.95                                             # bench with a printer, plain enclosure
    box("bench top", (1.9, 0.66, 0.05), (bx, -2.55, 0.80), plank, 0.004)
    for dx in (-0.88, 0.88):
        for dy in (-0.26, 0.26):
            box("leg", (0.06, 0.06, 0.78), (bx + dx, -2.55 + dy, 0.39), steel, 0.003)
    box("rail", (1.8, 0.04, 0.06), (bx, -2.3, 0.2), steel, 0.003)
    shell = plain("printer", (0.045, 0.047, 0.05), 0.4, 0.3)
    px = bx - 0.45
    for size, at in (((0.5, 0.48, 0.05), (px, -2.58, 0.85)), ((0.5, 0.48, 0.07), (px, -2.58, 1.36)), ((0.5, 0.03, 0.5), (px, -2.8, 1.1)),
                     ((0.035, 0.48, 0.5), (px - 0.233, -2.58, 1.1)), ((0.035, 0.48, 0.5), (px + 0.233, -2.58, 1.1))):
        box("printer", size, at, shell, 0.008)
    box("plate", (0.36, 0.34, 0.01), (px, -2.58, 1.0), plain("pei", (0.35, 0.22, 0.05), 0.5, 0.4), 0.002)
    box("printer light", (0.4, 0.012, 0.012), (px, -2.4, 1.318), glow("printer light", (1.0, 0.93, 0.82), 14), 0)
    part = place(CAD / "stl" / "joint_drum_x4.stl", plain("printed drum", (0.78, 0.17, 0.025), 0.45))
    part.matrix_world = move(px - 0.0825, -2.66, 1.006) @ Matrix.Scale(MM, 4)
    spool(bx + 0.25, -2.6, 0.928, colors[4])
    box("laptop", (0.34, 0.23, 0.014), (bx + 0.62, -2.5, 0.833), chrome, 0.004)
    screen = box("screen", (0.34, 0.008, 0.22), (bx + 0.62, -2.62, 0.94), chrome, 0.003)
    screen.rotation_euler[0] = 0.22
    lit = box("screen on", (0.32, 0.002, 0.2), (bx + 0.62, -2.6145, 0.941), glow("screen on", (0.15, 0.4, 0.75), 1.6), 0)
    lit.rotation_euler[0] = 0.22
    board = plain("pegboard", (0.22, 0.21, 0.19), 0.7)
    box("pegboard", (1.9, 0.02, 0.8), (bx, -2.93, 1.75), board, 0.003)
    for i in range(9):
        x = bx - 0.8 + i * 0.2
        h = random.uniform(0.18, 0.34)
        rod("tool", 0.008, (x, -2.9, 1.98 - h), (x, -2.9, 1.98), chrome, 16)
        rod("grip", 0.016, (x, -2.9, 1.98 - h - 0.11), (x, -2.9, 1.98 - h), plain(f"grip {i}", random.choice(colors), 0.5), 16)
    tube = glow("tube", (1.0, 0.95, 0.88), 9)
    for x in (-1.9, 0.5, 2.9):
        rod("tube", 0.018, (x - 0.6, -2.3, 2.75), (x + 0.6, -2.3, 2.75), tube, 16)
        box("fitting", (1.3, 0.09, 0.05), (x, -2.3, 2.80), steel, 0.004)


def light(name, at, target, size, watts, color):
    data = bpy.data.lights.new(name, "AREA")
    data.shape, data.size, data.size_y, data.energy, data.color = "RECTANGLE", size[0], size[1], watts, color
    ob = bpy.data.objects.new(name, data)
    bpy.context.collection.objects.link(ob)
    ob.location = at
    ob.rotation_euler = (Vector(target) - Vector(at)).to_track_quat("-Z", "Y").to_euler()
    ob.visible_camera = False
    return ob


def lighting(x=0.0):
    light("key", (x + 1.5, 1.9, 2.1), (x, 0, 0.35), (1.1, 1.1), 62, (1.0, 0.90, 0.78))
    light("fill", (x - 2.4, 2.0, 1.0), (x, 0, 0.35), (1.6, 1.2), 20, (0.72, 0.84, 1.0))
    light("rim", (x - 1.3, -1.7, 1.7), (x, 0, 0.4), (0.5, 1.4), 60, (0.62, 0.80, 1.0))
    light("kick", (x + 1.7, -1.5, 0.9), (x, 0, 0.3), (0.4, 1.1), 26, (1.0, 0.62, 0.35))
    light("wall wash", (0.2, -1.6, 2.7), (0.2, -2.9, 0.9), (5.5, 0.4), 95, (1.0, 0.92, 0.82))
    world = bpy.data.worlds.new("world")
    bpy.context.scene.world = world
    world.use_nodes = True
    world.node_tree.nodes["Background"].inputs[0].default_value = (0.35, 0.42, 0.52, 1)
    world.node_tree.nodes["Background"].inputs[1].default_value = 0.10


def sign(text="CAPSTAN", at=(-3.78, -2.93, 1.20), size=0.46):
    """Backlit letters on the workshop wall."""
    data = bpy.data.curves.new("sign", "FONT")
    data.body, data.size, data.extrude, data.align_x = text, size, 0.012, "CENTER"
    for path in ("/System/Library/Fonts/Supplemental/DIN Condensed Bold.ttf", "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf"):
        if Path(path).exists():
            data.font = bpy.data.fonts.load(path, check_existing=True)
            break
    data.materials.append(glow("sign", (1.0, 0.30, 0.05), 5.0))
    ob = bpy.data.objects.new("sign", data)
    bpy.context.collection.objects.link(ob)
    ob.location, ob.rotation_euler = at, (math.radians(90), 0, math.radians(180))


def boom(model, mats, base=(0.5, -1.9, 0.72)):
    """The rig that stops sideways falls: a carbon tube from the torso to a post."""
    dark = mats["black steel"]
    box("boom post", (0.08, 0.08, base[2]), (base[0], base[1], base[2] / 2), dark, 0.004)
    box("boom plate", (0.42, 0.42, 0.016), (base[0], base[1], 0.002), dark, 0.003)
    for x in (-0.16, 0.16):
        for y in (-0.16, 0.16):
            rod("anchor", 0.014, (base[0] + x, base[1] + y, 0), (base[0] + x, base[1] + y, 0.026), mats["steel"], 6)
    rod("swivel", 0.034, (base[0], base[1], base[2]), (base[0], base[1], base[2] + 0.05), mats["alu"], 48)
    pivot = np.array([base[0], base[1], base[2] + 0.025])
    tube = curve("boom", 0.0105, mats["carbon"], 2, 2)
    grey = plain("enclosure", (0.36, 0.37, 0.38), 0.45)     # supply box: contactor, fuse, regen clamp, stop button
    front = base[1] + 0.04
    box("power box", (0.22, 0.10, 0.30), (base[0], front + 0.05, 0.46), grey, 0.006)
    box("power lid", (0.21, 0.006, 0.29), (base[0], front + 0.102, 0.46), plain("lid", (0.05, 0.052, 0.056), 0.4), 0.003)
    for name, mat in (("stop_collar", "yellow"), ("stop_button", "stop")):
        place(CAD / "details" / f"{name}.stl", mats[mat], None, move(base[0] - 0.045, front + 0.105, 0.52) @ OUT_Y)
    box("meter", (0.07, 0.004, 0.035), (base[0] + 0.05, front + 0.106, 0.52), mats["visor"], 0.001)
    for i, h in enumerate((0.016, 0.016, 0.006)):
        box("digit", (0.009, 0.001, h), (base[0] + 0.066 - i * 0.016, front + 0.1085, 0.52), glow("digit", (1.0, 0.25, 0.04), 6), 0)
    cords = [curve("supply cable", 0.0042, mats["cable"], 14), curve("supply cable", 0.0042, mats["cable red"], 14)]

    def update():
        end = model.at("torso", 0, -0.095, 0.256)
        set_curve(tube, [end, pivot])
        plug = model.at("torso", -0.110, -0.018, 0.293)
        for k, cord in enumerate(cords):
            off = np.array([0.0, 0.004 * k, 0.009 * k])
            points = [plug + off, plug + off + model.world["torso"][1] @ np.array([-0.03, -0.004, 0]), plug + model.world["torso"][1] @ np.array([-0.035, -0.06, -0.01])]
            for u in np.linspace(0.12, 0.96, 8):
                points.append(end + (pivot - end) * u + np.array([0, 0, -0.016 - 0.03 * math.sin(math.pi * u)]) + off * 0.6)
            points += [np.array([base[0] - 0.05, base[1] + 0.05, 0.68]), np.array([base[0] - 0.05 + 0.01 * k, front + 0.04, 0.64]), np.array([base[0] - 0.05 + 0.01 * k, front + 0.04, 0.60])]
            set_curve(cord, points)
    return update


def leg_rail(model, mats):
    """Phase 2 rig: two vertical guide rods and a carriage on the half torso."""
    for x in (-0.05, 0.05):
        rod("guide", 0.006, (x, -0.06, 0), (x, -0.06, 1.15), mats["steel"])
    box("rail base", (0.30, 0.16, 0.03), (0, -0.10, 0.012), mats["black steel"], 0.003)
    box("rail top", (0.16, 0.05, 0.03), (0, -0.06, 1.15), mats["black steel"], 0.003)
    box("rail back", (0.06, 0.04, 1.15), (0, -0.14, 0.575), mats["black steel"], 0.003)
    box("rail arm", (0.06, 0.1, 0.03), (0, -0.10, 1.15), mats["black steel"], 0.003)
    for z in (0.11, 0.212):
        ob = box("carriage", (0.14, 0.032, 0.05), (0, 0, 0), mats["alu"], 0.003)
        ob.parent = model.bodies["torso"]
        ob.location = (0, -0.06, z)


# ---------------------------------------------------------------- rendering
def setup(width, height, samples):
    for ob in list(bpy.data.objects):
        bpy.data.objects.remove(ob)
    scene = bpy.context.scene
    prefs = bpy.context.preferences.addons["cycles"].preferences
    for kind in ("METAL", "OPTIX", "CUDA", "HIP"):
        try:
            prefs.compute_device_type = kind
            prefs.get_devices()
            for dev in prefs.devices:
                dev.use = dev.type == kind
            scene.cycles.device = "GPU"
            break
        except TypeError:
            continue
    scene.render.engine = "CYCLES"
    c = scene.cycles
    c.samples, c.use_denoising, c.denoiser = samples, True, "OPENIMAGEDENOISE"
    c.denoising_use_gpu = True
    c.max_bounces, c.diffuse_bounces, c.glossy_bounces, c.transmission_bounces = 6, 3, 4, 2
    c.sample_clamp_indirect, c.caustics_reflective, c.caustics_refractive = 4.0, False, False
    scene.render.use_persistent_data = True
    scene.render.resolution_x, scene.render.resolution_y, scene.render.resolution_percentage = width, height, 100
    scene.view_settings.view_transform, scene.view_settings.look = "AgX", "AgX - Medium High Contrast"
    scene.view_settings.exposure = 0.35
    return scene


def camera(at, target, lens=50, fstop=2.8):
    data = bpy.data.cameras.new("camera")
    ob = bpy.data.objects.new("camera", data)
    bpy.context.collection.objects.link(ob)
    data.lens, data.clip_start = lens, 0.01
    data.dof.use_dof, data.dof.aperture_fstop = fstop > 0, fstop or 8
    bpy.context.scene.camera = ob
    aim(ob, at, target)
    return ob


def aim(ob, at, target, frame=None, focus=None):
    at, target = Vector(at), Vector(target)
    ob.location = at
    ob.rotation_mode = "QUATERNION"
    q = (target - at).to_track_quat("-Z", "Y")
    if ob.rotation_quaternion.dot(q) < 0:
        q = -q
    ob.rotation_quaternion = q
    ob.data.dof.focus_distance = focus or (target - at).length
    if frame is not None:
        ob.keyframe_insert("location", frame=frame)
        ob.keyframe_insert("rotation_quaternion", frame=frame)
        ob.data.dof.keyframe_insert("focus_distance", frame=frame)


def load(name):
    return dict(np.load(BUILD / f"{name}.npz"))


def clear():
    _meshes.clear()
    for ob in list(bpy.data.objects):
        bpy.data.objects.remove(ob)
    for group in (bpy.data.meshes, bpy.data.materials, bpy.data.curves, bpy.data.lights, bpy.data.cameras, bpy.data.worlds):
        for item in list(group):
            group.remove(item)


STILLS = {
    # name: (clip, frame, camera and target relative to the torso's x, lens, f-stop)
    "hero": ("fast_walk", 150, (1.22, 1.62, 0.62), (-0.06, 0.0, 0.415), 47, 3.2),
    "back": ("fast_walk", 137, (-1.20, 1.48, 0.78), (0.02, 0.0, 0.405), 43, 3.2),
    "joint": ("fast_walk", 150, (0.50, 0.70, 0.46), (0.05, 0.14, 0.345), 46, 5.6),
    "side": ("fast_walk", 150, (0.0, 2.6, 0.50), (0.0, 0.0, 0.41), 58, 11),
    "body": ("pose", 0, (0.74, 0.66, 0.93), (0.005, 0.0, 0.705), 56, 5.6),
    "electronics": ("pose", 0, (0.31, 0.37, 1.10), (0.0, 0.0, 0.712), 58, 11),
}


def build(clip, lid_up=0.0):
    mats, data = make_materials(), load(clip)
    model = RobotModel(data["names"], mats, lid_up)
    workshop()
    sign()
    update = None
    if len(model.sides) == 2:
        update = boom(model, mats)
    else:
        leg_rail(model, mats)
    return mats, data, model, update


def pose(model, data, i, update, frame=None):
    model.pose(data["names"], data["pos"][i], data["mat"][i], data["motor"][i], frame)
    model.lines(data["motor"][i])
    if update:
        update()


def render_still(name, width=2400, height=1500, samples=256):
    clear()
    scene = setup(width, height, samples)
    if name == "exploded":
        exploded()
    elif name == "plate":
        print_plate()
    else:
        clip, i, at, target, lens, fstop = STILLS[name]
        _, data, model, update = build(clip, 0.6 if name == "electronics" else 0.0)
        pose(model, data, i, update)
        if name == "electronics":                        # lid and power lead lifted away
            for ob in bpy.data.objects:
                ob.hide_render = ob.hide_render or ob.name.startswith("supply cable")
        x = float(data["pos"][i][0][0])
        lighting(x)
        camera((at[0] + x, at[1], at[2]), (target[0] + x, target[1], target[2]), lens, fstop)
    scene.render.filepath = str(BUILD / f"{name}.png")
    bpy.ops.render.render(write_still=True)


def studio(height=0.0, tone=(0.46, 0.45, 0.43), turn=0.0, floor=True):
    """Seamless backdrop for product shots."""
    backdrop = plain("backdrop", tone, 0.55)
    profile = [(y, height) for y in np.linspace(3, -1.2, 8)]
    profile += [(-1.2 - 0.8 * math.sin(a), height + 0.8 - 0.8 * math.cos(a)) for a in np.linspace(0.1, math.pi / 2, 16)]
    profile += [(-2.0, height + z) for z in (1.5, 4)]
    verts = [(x, y, z) for y, z in profile for x in (-6, 6)]
    faces = [(2 * i, 2 * i + 1, 2 * i + 3, 2 * i + 2) for i in range(len(profile) - 1)]
    data = bpy.data.meshes.new("backdrop")
    data.from_pydata(verts, [], faces)
    data.materials.append(backdrop)
    data.polygons.foreach_set("use_smooth", [True] * len(faces))
    if floor:
        ob = bpy.data.objects.new("backdrop", data)
        ob.rotation_euler[2] = math.radians(turn)
        bpy.context.collection.objects.link(ob)
    light("key", (1.3, 1.5, 1.9), (0, 0, height + 0.25), (1.3, 1.3), 48, (1.0, 0.95, 0.88))
    light("fill", (-1.9, 1.5, 1.0), (0, 0, height + 0.25), (1.5, 1.2), 20, (0.8, 0.9, 1.0))
    light("rim", (-0.9, -1.2, 1.6), (0, 0, height + 0.25), (1.3, 0.5), 45, (0.75, 0.87, 1.0))
    world = bpy.data.worlds.new("world")
    bpy.context.scene.world = world
    world.use_nodes = True
    world.node_tree.nodes["Background"].inputs[0].default_value = (0.6, 0.65, 0.7, 1)
    world.node_tree.nodes["Background"].inputs[1].default_value = 0.25


def actuator():
    """The knee actuator. Returns a function that pulls it apart, 0 assembled to 1 spread out."""
    m = make_materials()
    root = empty("actuator")
    root.location = (0, -0.30, 0.42)
    knee, moving = -d.THIGH_M, []

    def part(folder, name, mat, near, far, z=0.0, facing=None, x=0.0):
        ob = place(CAD / folder / f"{name}.stl", m[mat], root)
        moving.append((ob, near, far, x, z, facing or Matrix.Identity(4)))

    def ring(name, mat, radius, count, near, far, z, facing=OUT_Y, start=0.0):
        for i in range(count):
            a = start + 2 * math.pi * i / count
            part("details", name, mat, near, far, z + radius * math.sin(a), facing, radius * math.cos(a))
    part("assembly", "thigh_link", "link", 0, 0)
    part("assembly", "thigh_stripe", "stripe", 0, 0)
    ring("screw_m4", "steel", 0.020, 4, -0.008, -0.10, 0, IN_Y, math.pi / 4)
    part("details", "motor_base", "alu", 0.008, 0.085, 0, OUT_Y)
    part("details", "motor_core", "core", 0.008, 0.135, 0, OUT_Y)
    part("details", "motor_copper", "copper", 0.008, 0.135, 0, OUT_Y)
    part("details", "motor_magnets", "magnet", 0.008, 0.215, 0, OUT_Y)
    part("details", "motor_bell", "bell", 0.008, 0.215, 0, OUT_Y)
    part("assembly", "drive_drum", "drum", 0.0565, 0.315)
    ring("screw_m4", "steel", 0.020, 4, 0.0605, 0.365, 0)
    for near, far in ((0.039, 0.075), (0.0672, 0.350)):
        part("details", "bearing_rings", "steel", near, far, knee, OUT_Y)
        part("details", "bearing_shield", "black steel", near, far, knee, OUT_Y)
    part("assembly", "shank_link", "link", 0, 0.105, knee)
    part("assembly", "shank_stripe", "stripe", 0, 0.105, knee)
    part("assembly", "joint_drum", "drum", 0.056, 0.240, knee)
    ring("screw_m5", "steel", 0.020, 6, 0.071, 0.310, knee)
    part("assembly", "encoder_cap", "hat", 0.074, 0.400, knee)
    ring("screw_m4", "steel", 0.020, 3, 0.081, 0.445, knee, start=math.pi / 6)
    orange = glow("axis", (1.0, 0.30, 0.04), 2.0)
    lines = [(curve("axis", 0.0006, orange, 2, 2), z, a, b) for z, a, b in ((0, -0.12, 0.40), (knee, 0.02, 0.47))]
    for ob, *_ in lines:
        ob.parent = root

    def spread(u):
        for ob, near, far, x, z, facing in moving:
            # outer parts leave first, so nothing passes through its neighbour
            lead = 0.45 * (1 - min(1.0, abs(far) / 0.445))
            e = ease(min(1.0, max(0.0, (u - lead) / (1 - 0.45))))
            ob.matrix_local = move(x, near + (far - near) * e, z) @ facing @ Matrix.Scale(MM, 4)
        for ob, z, a, b in lines:
            mid, e = 0.03 if z == 0 else 0.06, ease(u)
            set_curve(ob, [(0, mid + (a - mid) * e, z), (0, mid + (b - mid) * e, z)])
    return spread


def exploded():
    actuator()(1.0)
    studio(-0.07, turn=-60.4)
    camera((1.30, 0.74, 0.60), (0.0, -0.118, 0.262), 60, 0)


def print_plate():
    """One leg's links and small parts, placed on the 330 x 320 mm plate at true scale."""
    m = make_materials()
    flat_link = printed("flat link", (0.016, 0.017, 0.019), "Z", 0.48, fleck=0.03)
    flat_drum = printed("flat drum", (0.78, 0.17, 0.025), "Z", 0.40, lines=0.25)
    w, h = (v * MM for v in d.PRINTER_BED_MM[:2])
    pei = concrete("pei", (0.20, 0.125, 0.028), (0.27, 0.17, 0.04), 60, (0.45, 0.6), 0.8)
    box("plate", (w + 0.012, h + 0.012, 0.004), (0, 0, 0.998), pei, 0.002)
    box("bed", (w + 0.03, h + 0.03, 0.016), (0, 0, 0.987), m["alu"], 0.003)
    spots = [("thigh_link_x2", flat_link, 6, 10, 0), ("shank_link_x2", flat_link, 110, 12, 0), ("foot_x2", flat_link, 285, 8, 90),
             ("drive_drum_x6", flat_drum, 214, 186, 0), ("drive_drum_x6", flat_drum, 270, 186, 0), ("drive_drum_x6", flat_drum, 214, 242, 0)]
    spots += [("rope_tensioner_x12", flat_drum, 274 + 26 * (i % 2), 246 + 17 * (i // 2), 0) for i in range(6)]
    size = {}
    for name, mat, x, y, turn in spots:
        ob = place(CAD / "stl" / f"{name}.stl", mat)
        ob.matrix_world = move(x * MM - w / 2, y * MM - h / 2, 1.0) @ Matrix.Rotation(math.radians(turn), 4, "Z") @ Matrix.Scale(MM, 4)
        bpy.context.view_layer.update()
        c = [ob.matrix_world @ Vector(v) for v in ob.bound_box]
        lo, hi = [min(v[k] for v in c) for k in (0, 1)], [max(v[k] for v in c) for k in (0, 1)]
        if lo[0] < -w / 2 or hi[0] > w / 2 or lo[1] < -h / 2 or hi[1] > h / 2:
            raise SystemExit(f"{name} hangs off the plate")
        for other, (a, b) in size.items():
            if lo[0] < b[0] and a[0] < hi[0] and lo[1] < b[1] and a[1] < hi[1]:
                raise SystemExit(f"{name} overlaps {other}")
        size[f"{name} {x} {y}"] = (lo, hi)
    studio(0.975, (0.30, 0.295, 0.28), turn=-30)
    for ob in bpy.data.objects:
        if ob.type == "LIGHT":
            ob.location.z += 0.75
    camera((0.30, 0.50, 1.50), (0.0, 0.012, 0.995), 44, 11)


# ---------------------------------------------------------------- clips
def ease(u):
    return u * u * (3 - 2 * u)


CLIPS = {
    # name: (motion, first, last, lens, f-stop)
    "walk": ("walk", 40, 235, 38, 3.2),
    "knee": ("knee", 0, 96, 50, 5.6),
    "squat": ("squat", 0, 61, 40, 4.0),
    "hop": ("hop", 4, 94, 40, 4.0),
    "push": ("push", 18, 92, 38, 4.0),
    "fast_walk": ("fast_walk", 60, 215, 38, 4.0),
}


def view(name, u, x, z):
    """Camera position and target for progress u, following torso x and height z."""
    e = ease(u)
    if name == "walk":
        return (x + 1.45 - 0.95 * e, 1.62 + 0.22 * e, 0.40 + 0.26 * e), (x, 0, 0.425)
    if name == "knee":
        return (0.62 - 0.22 * e, 0.80 - 0.10 * e, 0.80 - 0.08 * e), (0.045, 0.16, 0.665)
    if name == "squat":
        return (1.15 - 0.14 * e, 1.55, 0.55), (0, 0.04, 0.38)
    if name == "hop":
        return (0.95, 1.65, 0.26 + 0.06 * e), (0, 0.04, 0.39)
    if name == "push":
        return (0.75 + 0.15 * e, 1.90, 0.52), (-0.04, 0, 0.425)
    return (x - 0.75 + 1.35 * e, 1.92, 0.30 + 0.16 * e), (x + 0.02, 0, 0.42)


def bay_view(u):
    """Camera position and target over the electronics tray, 0 closed to 1 open."""
    rise = ease(min(1, u / 0.85))
    a, reach = math.radians(44 + 12 * ease(u)), 0.95 - 0.46 * rise
    return (reach * math.cos(a), reach * math.sin(a), 0.86 + 0.25 * rise), (0.0, 0.0, 0.735 - 0.022 * rise)


def render_bay(width=1920, height=1080, samples=32, frames=90, only=None):
    """Lid lifts off the body while the camera rises over the electronics."""
    clear()
    scene = setup(width, height, samples)
    _, data, model, update = build("pose")
    pose(model, data, 0, update)
    lighting(0.0)
    cam = camera((1, 1, 1), (0, 0, 0), 50, 7)
    cords = [ob for ob in bpy.data.objects if ob.name.startswith("supply cable")]
    out = BUILD / "frames" / "bay"
    out.mkdir(parents=True, exist_ok=True)
    for i in (only if only is not None else range(frames)):
        path = out / f"{i:04d}.png"
        if path.exists() and only is None:
            continue
        u = i / (frames - 1)
        lift = ease(min(1, max(0, (u - 0.15) / 0.6)))
        model.lid.location = (0, 0, 0.62 * lift)
        for ob in cords:                                 # unplugged first
            ob.hide_render = u > 0.14
        aim(cam, *bay_view(u))
        scene.render.filepath = str(path)
        bpy.ops.render.render(write_still=True)
        print("FRAME bay", i, flush=True)


def render_explode(width=1600, height=1200, samples=48, frames=72, only=None):
    """Transparent frames of the actuator coming apart, for the website and the film."""
    clear()
    scene = setup(width, height, samples)
    scene.render.film_transparent = True
    scene.render.image_settings.color_mode = "RGBA"
    spread = actuator()
    studio(0.0, floor=False)
    cam = camera((1.30, 0.74, 0.62), (0.0, -0.125, 0.275), 64, 0)
    out = BUILD / "frames" / "explode"
    out.mkdir(parents=True, exist_ok=True)
    for i in (only if only is not None else range(frames)):
        path = out / f"{i:04d}.png"
        if path.exists() and only is None:
            continue
        u = i / (frames - 1)
        spread(u)
        e = ease(u)
        a = math.radians(52 - 22.4 * e)
        reach = 1.34 + 0.18 * e
        aim(cam, (reach * math.cos(a), reach * math.sin(a) - 0.02, 0.50 + 0.12 * e), (0.0, -0.27 + 0.145 * e, 0.285 - 0.01 * e))
        scene.render.filepath = str(path)
        bpy.ops.render.render(write_still=True)
        print("FRAME explode", i, flush=True)


def render_clip(name, width=1920, height=1080, samples=24, only=None):
    clear()
    clip, first, last, lens, fstop = CLIPS[name]
    scene = setup(width, height, samples)
    mats, data, model, update = build(clip)
    lighting(0.5 if clip in ("walk", "fast_walk") else 0.0)
    cam = camera((1, 1, 1), (0, 0, 0), lens, fstop)
    if name == "fast_walk":
        cam.data.shift_x = -0.13                         # robot right of centre, leaving room for a title
    if clip == "walk" or clip == "fast_walk":
        for ob in bpy.data.objects:                  # wider lights for a moving subject
            if ob.type == "LIGHT" and ob.name.split(".")[0] in ("key", "fill", "rim", "kick"):
                ob.data.size *= 1.8
                ob.data.energy *= 1.5
    pole = None
    if name == "push":
        pole = [rod("pole", 0.009, (-0.85, 0, 0), (-0.03, 0, 0), mats["alu"]), rod("pad", 0.03, (-0.03, 0, 0), (0, 0, 0), mats["tpu"])]
    for i in range(len(data["time"])):
        model.pose(data["names"], data["pos"][i], data["mat"][i], data["motor"][i], frame=i)
        x, z = data["pos"][i][0][0], data["pos"][i][0][2]
        u = min(1, max(0, (i - first) / (last - first)))
        smooth_x = float(np.mean(data["pos"][max(0, i - 8):i + 9, 0, 0]))
        at, target = view(name, u, smooth_x, z)
        aim(cam, at, target, frame=i)
    scene.render.use_motion_blur, scene.render.motion_blur_shutter = True, 0.4
    out = BUILD / "frames" / name
    out.mkdir(parents=True, exist_ok=True)
    for i in (only if only is not None else range(first, last)):
        path = out / f"{i:04d}.png"
        if path.exists() and only is None:
            continue
        scene.frame_set(i)
        pose(model, data, i, update)
        if pole:                                     # a padded stick delivers the push, then backs off
            t, hit = data["time"][i], 1.05
            gap = 0.0 if abs(t - hit) < 0.05 else min(0.5, (abs(t - hit) - 0.05) * 1.6)
            x, z = data["pos"][i][0][0], data["pos"][i][0][2]
            for ob, offset in zip(pole, (-0.44, -0.015)):
                ob.location = (x - 0.050 - gap + offset, 0.0, z + 0.14)
        scene.render.filepath = str(path)
        bpy.ops.render.render(write_still=True)
        print("FRAME", name, i, flush=True)


if __name__ == "__main__":
    kind, *names = sys.argv[1:]
    quick = "--quick" in names
    names = [n for n in names if not n.startswith("--")]
    special = {"bay": (render_bay, 90), "explode": (render_explode, 72)}
    for item in names:
        if kind == "still":
            render_still(item, *((960, 600, 48) if quick else ()))
        elif item in special:
            render, count = special[item]
            render(960, 540 if item == "bay" else 720, 24, only=[0, count // 2, count - 1]) if quick else render()
        elif quick:
            first, last = CLIPS[item][1:3]
            render_clip(item, 960, 540, 24, only=[first, (first + last) // 2, last - 1])
        else:
            render_clip(item)
