"""Angles written with set_finger_angles must read back the same (2.3.6). blender -b <edit.blend> -P angle_round_trip_check.py
Before the fix the reader unpacked the knuckle in the wrong rotation order: spread 0 at 45 deg flexion read -2.2, and every
read-close-write pass of close_to_contact walked the finger further sideways."""
import os, sys
import bpy
H = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, os.path.join(H, "..")); sys.path.insert(0, os.path.join(H, "..", "blender_addon"))
import fp_hand_studio as F
if not hasattr(bpy.types.Scene, "fphs"): F.register()
import hand_kinematics as hk, contact_solver as cs
rig = next(o for o in bpy.data.objects if o.type == "ARMATURE" and "hand_r" in o.pose.bones); worst = (0, None)
for side in "lr":
    m = hk.get_hand_model(rig, side)
    for f in hk.FINGERS:
        for mcp in (0, 30, 60, 85):
            sl = hk.spread_limit(mcp) - .5
            for sp in (-min(sl, 8), 0, min(sl, 8)):
                a = {"spread": sp, "mcp": mcp, "pip": 30, "dip": 15}; cs.write_digit(rig, m, side, f, a); b = cs.read_angles(m, f)
                e = max(abs(a[k] - b[k]) for k in a)
                if e > worst[0]: worst = (e, (side, f, a, b))
print("ROUND_TRIP", "PASS" if worst[0] < .2 else "FAIL", round(worst[0], 2), worst[1])
# the joint-limit audit reads the knuckle the same way: legal poses stay clean, a finger pushed 12 deg past its limit is still caught
import math
from mathutils import Quaternion, Vector
false_alarm, missed, seen = [], [], 0
for side in "lr":
    m = hk.get_hand_model(rig, side)
    for f in hk.FINGERS:
        for mcp in (0, 30, 60, 85):
            for sg in (-1, 1):
                cs.write_digit(rig, m, side, f, {"spread": sg * (hk.spread_limit(mcp) - .5), "mcp": mcp, "pip": 30, "dip": 15})
                v = [x for x in m.measure_rom_violations() if x.startswith(f + "_" + side) and "spread" in x]; false_alarm += v; seen += 1
                qs = cs.digit_quats(m, f, {"spread": sg * hk.spread_limit(mcp), "mcp": mcp, "pip": 30, "dip": 15}); sz = m._spread_sign(f)
                q = Quaternion(Vector((0, 0, 1)), math.radians(12 * sg * sz)) @ qs[0]; b, ctrl = hk.resolve_digit_bone(rig, m.scheme, f, 1, side)
                hk.set_bone_quat(rig.pose.bones[b], q if ctrl else m.anat_to_deform_quat(m.chain[f][0], q), keyframe=False); bpy.context.view_layer.update()
                if not [x for x in m.measure_rom_violations() if x.startswith(f + "_" + side) and "spread" in x]: missed.append((side, f, mcp, sg))
                cs.write_digit(rig, m, side, f, {"spread": 0, "mcp": 0, "pip": 10, "dip": 5})
print("LIMIT_AUDIT", "PASS" if not false_alarm and not missed else "FAIL", "of", seen, "false alarms", len(false_alarm), false_alarm[:2], "missed", len(missed), missed[:3])
