"""Neutral (closed) finger rays never open wider than the hand's rest fan (2.3.7). blender -b <edit.blend> -P neutral_fan_check.py"""
import bpy, sys, os
D = os.path.dirname(os.path.dirname(os.path.abspath(__file__))); sys.path[:0] = [D, os.path.join(D, "blender_addon")]
import fp_hand_studio as F
if not hasattr(bpy.types.Scene, "fphs"): F.register()
F.dispatch_mcp_command("apply_hand_preset", {"preset": "Flat Hand (Fingers Together)", "side": "l", "save_key": False}); bpy.context.view_layer.update()
rig = bpy.data.objects["FP_Arms_Rig"]
def ray(f, h): return (h(f + "_02_l") - h(f + "_01_l")).normalized()
bad = 0
for f in ("index", "ring", "pinky"):
    now = ray(f, lambda n: rig.pose.bones[n].head).angle(ray("middle", lambda n: rig.pose.bones[n].head)); rest = ray(f, lambda n: rig.data.bones[n].head_local).angle(ray("middle", lambda n: rig.data.bones[n].head_local))
    ok = now <= rest + 0.07; bad += not ok; print("FAN", f, "closed %.1f rest %.1f" % (now * 57.2958, rest * 57.2958), "ok" if ok else "TOO WIDE")
print("NEUTRAL FAN", "FAIL" if bad else "PASS")
