"""Export the CAD leg for the website's live 3D simulator, with baked ambient occlusion.

Run with Blender's Python: python media/export_web_model.py     (after cad/build_parts.py and cad/build_details.py)
Writes public/model/leg.glb and an occlusion and a normal map per moving group.
Then run media/build_site.py to shrink the maps.
"""
import sys
from pathlib import Path

import bpy
import numpy as np

sys.argv = sys.argv[:1]
sys.path.insert(0, str(Path(__file__).parent))
import blender_scene as scene  # noqa: E402

OUT = Path(__file__).parents[1] / "public" / "model"


def merge(name, objects, origin):
    """Join objects into one mesh in `origin`'s space, keeping one slot per material."""
    copies = []
    for ob in objects:
        data = ob.data.copy()
        data.transform(origin.matrix_world.inverted() @ ob.matrix_world)
        new = bpy.data.objects.new(name, data)
        bpy.context.collection.objects.link(new)
        copies.append(new)
    bpy.ops.object.select_all(action="DESELECT")
    for ob in copies:
        ob.select_set(True)
    bpy.context.view_layer.objects.active = copies[0]
    bpy.ops.object.join()
    ob = bpy.context.view_layer.objects.active
    ob.name = ob.data.name = f"part_{name}"
    return ob


def unwrap_and_bake(ob, size, others):
    bpy.ops.object.select_all(action="DESELECT")
    ob.select_set(True)
    bpy.context.view_layer.objects.active = ob
    for layer in list(ob.data.uv_layers):
        ob.data.uv_layers.remove(layer)
    ob.data.uv_layers.new(name="UVMap")
    bpy.ops.object.mode_set(mode="EDIT")
    bpy.ops.mesh.select_all(action="SELECT")
    bpy.ops.uv.smart_project(angle_limit=1.15, island_margin=0.0015, area_weight=0.3)
    bpy.ops.object.mode_set(mode="OBJECT")
    for other in others:
        other.hide_render = other is not ob                      # only its own group shades a moving part
    for kind, label in (("AO", ""), ("NORMAL", "_n")):
        image = bpy.data.images.new(f"{kind} {ob.name}", size, size, float_buffer=False)
        image.colorspace_settings.name = "Non-Color"
        for mat in ob.data.materials:
            node = mat.node_tree.nodes.new("ShaderNodeTexImage")
            node.image = image
            mat.node_tree.nodes.active = node
        bpy.context.scene.cycles.samples = 96 if kind == "AO" else 24
        bpy.ops.object.bake(type=kind, margin=6, use_clear=True)
        image.filepath_raw = str(OUT / f"{ob.name}{label}.png")
        image.file_format = "PNG"
        image.save()


def soften_edges():
    """Give every material rounded-looking edges and a fine moulded grain, to be baked into the normal maps."""
    for mat in bpy.data.materials:
        tree = mat.node_tree
        shader = next((n for n in tree.nodes if n.type == "BSDF_PRINCIPLED"), None) if tree else None
        if not shader:
            continue
        metal = shader.inputs["Metallic"].default_value > 0.5
        edge = tree.nodes.new("ShaderNodeBevel")
        edge.samples, edge.inputs["Radius"].default_value = 12, 0.0004 if metal else 0.0008
        normal = edge.outputs[0]
        if not metal:
            coord, noise, bump = (tree.nodes.new(f"ShaderNode{k}") for k in ("TexCoord", "TexNoise", "Bump"))
            noise.inputs["Scale"].default_value, noise.inputs["Detail"].default_value = 900, 3
            bump.inputs["Strength"].default_value, bump.inputs["Distance"].default_value = 0.10, 0.0002
            tree.links.new(coord.outputs["Object"], noise.inputs["Vector"])
            tree.links.new(noise.outputs[0], bump.inputs["Height"])
            tree.links.new(normal, bump.inputs["Normal"])
            normal = bump.outputs[0]
        tree.links.new(normal, shader.inputs["Normal"])


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    scene.clear()
    render = scene.setup(64, 64, 96)
    render.cycles.device = "CPU"                                # a film render may be using the GPU
    render.world = render.world or bpy.data.worlds.new("w")
    render.world.light_settings.distance = 0.06
    model = scene.RobotModel(["torso", "thigh_r", "shank_r", "foot_r"], scene.make_materials())
    bpy.context.view_layer.update()
    origins = {"thigh": model.bodies["thigh_r"], "rotor": model.rotors[1][0], "shank": model.bodies["shank_r"],
               "ankle_rotor": model.rotors[2][0], "foot": model.bodies["foot_r"]}
    owner = {o: n for n, o in origins.items()}
    groups = {n: [] for n in origins}
    for ob in list(bpy.data.objects):
        if ob.type != "MESH":
            continue
        up = ob.parent
        while up and up not in owner:
            up = up.parent
        if up:
            groups[owner[up]].append(ob)
    merged = [merge(n, parts, origins[n]) for n, parts in groups.items()]
    keep = set(merged)
    for ob in list(bpy.data.objects):
        if ob not in keep:
            bpy.data.objects.remove(ob)
    soften_edges()
    for ob in merged:
        unwrap_and_bake(ob, 3072 if ob.name in ("part_thigh", "part_shank", "part_foot") else 1536, merged)
        print("baked", ob.name, len(ob.data.polygons))
    for mat in bpy.data.materials:                               # the page builds its own materials by name
        mat.node_tree.nodes.clear() if mat.node_tree else None
    for ob in merged:
        ob.hide_render = False
    bpy.ops.export_scene.gltf(filepath=str(OUT / "leg.glb"), export_format="GLB", export_yup=False, export_materials="EXPORT",
                              export_draco_mesh_compression_enable=True, export_draco_mesh_compression_level=7,
                              export_draco_position_quantization=14, export_draco_normal_quantization=10, export_draco_texcoord_quantization=12)


if __name__ == "__main__":
    main()
