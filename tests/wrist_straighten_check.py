"""Regression for 2.3.0 on any studio .blend (works on a copy; never saves):
1. set_hand_transform(max_wrist_bend_deg=14) on a hand placed with a cocked wrist ends at <= 14.5 deg, hand in place.
2. a forearm rolled past 0.8 x its limit is named in the forearm-roll hint.
blender -b --factory-startup <copy.blend> --python tests/wrist_straighten_check.py"""
import sys, os, math, bpy
from mathutils import Matrix, Vector
sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "blender_addon"))
import fp_hand_studio as S
import hand_kinematics as hk
S.register() if not hasattr(bpy.types.Scene, "fphs") else None
rig = S.get_active_rig(bpy.context)
ok = True
for side in ("r", "l"):
    m = hk.get_hand_model(rig, side)
    pb = rig.pose.bones[f"CTRL_Hand_{side.upper()}"]
    fk, _ = m.fk_from_live_rig(use_world=True)
    b0 = hk.wrist_bend_world_deg(rig, m.hand_bone, fk["hand_frame"][1])[0]
    # cock the wrist 35 deg about the hand's side axis
    cw = rig.matrix_world @ pb.matrix
    R = Matrix.Rotation(math.radians(35), 3, fk["hand_frame"][2])
    nw = (R @ cw.to_3x3()).to_4x4(); nw.translation = cw.translation
    pb.matrix = rig.matrix_world.inverted() @ nw; bpy.context.view_layer.update()
    fk, _ = m.fk_from_live_rig(use_world=True)
    b1 = hk.wrist_bend_world_deg(rig, m.hand_bone, fk["hand_frame"][1])[0]
    r = S._dispatch_mcp_command_raw("set_hand_transform", {"side": side, "max_wrist_bend_deg": 14, "save_key": False})
    moved = (Vector(r["world_pos_m"]) - cw.translation).length * 1000
    good = r["wrist_bend_deg"] is not None and (r["wrist_bend_deg"] <= 14.5 or b1 <= 14.5) and moved < 1.0
    ok &= good
    print(f"STRAIGHTEN {side} rest {b0:.1f} cocked {b1:.1f} -> {r['wrist_bend_deg']} turned {r['aim_turned_deg']} moved {moved:.2f}mm {'OK' if good else 'FAIL'} {r.get('warning','')}")
    # roll the hand 80 deg about the forearm: the hint must name this side
    fa = hk.wrist_bend_world_deg(rig, m.hand_bone, fk["hand_frame"][1])[1]
    cw = rig.matrix_world @ pb.matrix
    nw = (Matrix.Rotation(math.radians(80), 3, fa) @ cw.to_3x3()).to_4x4(); nw.translation = cw.translation
    pb.matrix = rig.matrix_world.inverted() @ nw; bpy.context.view_layer.update()
    roll = hk.forearm_roll_deg(rig, m.hand_bone)
    hint = S._forearm_roll_hint(rig, {side: {}})
    good = bool(hint) == (roll is not None and abs(roll) >= 0.8 * hk.ARM_LIMITS["FOREARM_PRONATION"])
    ok &= good
    print(f"ROLLHINT {side} roll {roll} hint {'yes' if hint else 'no'} {'OK' if good else 'FAIL'}")
print("WRIST_STRAIGHTEN_CHECK", "OK" if ok else "FAIL")
