"""Find where boards and wires sit in the last frame of the electronics clip, so the website can label them.

Run with Blender's Python: python media/export_overlay.py      Writes public/media/bay.json (1920 x 1080 pixels).
"""
import json
import sys
from pathlib import Path

import bpy
import numpy as np
from bpy_extras.object_utils import world_to_camera_view
from mathutils import Vector

sys.argv = sys.argv[:1]
sys.path.insert(0, str(Path(__file__).parent))
import blender_scene as scene  # noqa: E402


def main():
    scene.clear()
    render = scene.setup(1920, 1080, 1)
    _, data, model, update = scene.build("pose")
    scene.pose(model, data, 0, update)
    model.lid.location = (0, 0, 0.62)
    for ob in bpy.data.objects:                          # the supply cord is unplugged in this shot
        if ob.name.startswith("supply cable"):
            ob.hide_viewport = True
    camera = scene.camera((1, 1, 1), (0, 0, 0), 50, 7)
    scene.aim(camera, *scene.bay_view(1.0))
    bpy.context.view_layer.update()
    body = model.bodies["torso"].matrix_world

    def spot(point):
        p = world_to_camera_view(render, camera, body @ Vector(point))
        return [round(p.x * 1920, 1), round((1 - p.y) * 1080, 1)]

    def seen(point):
        """True when nothing but the wire itself is between the camera and the point."""
        start, end = camera.matrix_world.translation, body @ Vector(point)
        hit, at, *_ = render.ray_cast(bpy.context.evaluated_depsgraph_get(), start, (end - start).normalized())
        return not hit or (at - end).length < 0.005

    def stretches(path):
        """Split a wire into the parts the camera can see."""
        found, run = [], []
        for p in path[::3]:
            if seen(p):
                run.append(spot(p))
            else:
                found, run = found + [run], []
        return [r for r in found + [run] if len(r) > 3]

    out = {"can": [stretches(path) for path in model.can_paths], "parts": {}}
    for name, at in {"hip": (0.046, 0.038, 0.270), "knee": (-0.008, 0.038, 0.270), "ankle": (-0.062, 0.038, 0.270),
                     "hip_l": (0.046, -0.038, 0.270), "pi": (0.024, 0.018, 0.300), "can": (-0.026, -0.019, 0.313),
                     "imu": (0.089, 0.018, 0.264), "converter": (0.0885, -0.028, 0.268), "motor_leads": (0.046, 0.080, 0.266)}.items():
        out["parts"][name] = spot(at)
    path = Path(__file__).parents[1] / "public" / "media" / "bay.json"
    path.write_text(json.dumps(out))
    print("overlay", {k: v for k, v in out["parts"].items()}, [len(p) for p in out["can"]])


if __name__ == "__main__":
    main()
