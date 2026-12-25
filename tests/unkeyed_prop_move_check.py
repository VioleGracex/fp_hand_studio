"""Regression: set_prop_transform(save_key=False) on a prop bone that has keys must say the move will not survive a
frame change (PlumbRidiculous folio, 14 Dec). Run on a studio .blend whose prop bone is keyed:
blender -b --factory-startup <file.blend> --python tests/unkeyed_prop_move_check.py"""
import sys, os, bpy
sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "blender_addon"))
import fp_hand_studio as S
S.register() if not hasattr(bpy.types.Scene, "fphs") else None
rig = next(o for o in bpy.data.objects if o.type == "ARMATURE")
names = S.prop_bone_names(rig)
act = rig.animation_data.action if rig.animation_data else None
print("PROPS", names, "ACTION", act and act.name)
hit = None
for n in names:
    pb = rig.pose.bones[n]; w = (rig.matrix_world @ pb.matrix).translation
    r = S.dispatch_mcp_command("set_prop_transform", {"prop": n, "world_pos_m": [w.x, w.y, w.z + 0.01], "save_key": False})
    print("RESULT", n, r.get("unkeyed_on_animated"), (r.get("warning") or "")[:80])
    if r.get("unkeyed_on_animated"): hit = n
print("UNKEYED_WARNING", "OK" if hit else "NONE")
