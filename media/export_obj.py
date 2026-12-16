"""Write the whole posed robot as one OBJ in millimetres. Run with Blender's Python: python media/export_obj.py"""
import sys
from pathlib import Path

import bpy

sys.argv = sys.argv[:1]
sys.path.insert(0, str(Path(__file__).parent))
import blender_scene as scene  # noqa: E402

ROOM = ("bench", "wall", "floor", "light", "rail", "tread", "shelf", "cabinet")


def main():
    scene.clear()
    scene.setup(640, 360, 1)
    bodies = set(bpy.data.objects)
    _, data, model, update = scene.build("pose")
    scene.pose(model, data, 0, update)
    bpy.context.view_layer.update()
    roots = set(model.bodies.values())

    def on_robot(ob):
        while ob:
            if ob in roots:
                return True
            ob = ob.parent
        return False

    bpy.ops.object.select_all(action="DESELECT")
    chosen = [ob for ob in bpy.data.objects if ob not in bodies and ob.type in ("MESH", "CURVE") and on_robot(ob)]
    for ob in chosen:
        ob.select_set(True)
    target = Path(__file__).parents[1] / "upload" / "18_robot.obj"
    target.parent.mkdir(exist_ok=True)
    bpy.ops.wm.obj_export(filepath=str(target), export_selected_objects=True, export_materials=False, export_uv=False,
                          export_normals=False, global_scale=1000, forward_axis="Y", up_axis="Z")
    print("robot", len(chosen), "objects", round(target.stat().st_size / 1e6, 1), "MB")


if __name__ == "__main__":
    main()
