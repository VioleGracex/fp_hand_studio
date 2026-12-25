"""Regression for the 2.3.0 patch of 17 Dec (CopperShutter): set_hand_transform with a look_basis the arm cannot take
is either REFUSED (look check or safety gate) with the pose unchanged, or reached within LOOK_TOL_DEG: never
success with a wrong frame (the bug: 109-149 deg off answered as success). A reachable basis (the hand's own
frame turned 10 deg) must still pass within the tolerance. Works on a copy of any studio .blend; never saves.
blender -b --factory-startup <copy.blend> --python tests/look_basis_refuse_check.py"""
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
    _, F, Sd, P = fk["hand_frame"]
    pos = list((rig.matrix_world @ pb.matrix).translation)
    before = {b.name: b.matrix_basis.copy() for b in rig.pose.bones}
    # 1. reachable: the current frame turned 10 deg about the palm normal
    R = Matrix.Rotation(math.radians(10), 3, P)
    r = S.dispatch_mcp_command("set_hand_transform", {"side": side, "world_pos_m": pos, "save_key": False,
                                                           "look_basis": {"F": list(R @ F), "P": list(P)}})
    good = r.get("look_error_deg") is not None and r["look_error_deg"] <= S.LOOK_TOL_DEG
    ok &= good
    print(f"REACHABLE {side} err {r.get('look_error_deg')} {'OK' if good else 'FAIL'}")
    # 2. unreachable: palm turned 170 deg about the forearm (far past the forearm roll limit)
    for b in rig.pose.bones:
        b.matrix_basis = before[b.name]
    bpy.context.view_layer.update()
    R = Matrix.Rotation(math.radians(170), 3, F)
    refused = False; answered_ok = False
    try:
        r = S.dispatch_mcp_command("set_hand_transform", {"side": side, "world_pos_m": pos, "save_key": False,
                                                               "look_basis": {"F": list(F), "P": list(R @ P)}})
        roll_now = hk.forearm_roll_deg(rig, m.hand_bone)
        # reached, and inside the anatomical roll range (a flip to the far side of the limit must be refused)
        answered_ok = (r.get("look_error_deg") is not None and r["look_error_deg"] <= S.LOOK_TOL_DEG
                       and (roll_now is None or abs(roll_now) <= hk.ARM_LIMITS["FOREARM_PRONATION"] + 1.0))
        print(f"  answered {r.get('look_error_deg')} (forearm roll {hk.forearm_roll_deg(rig, m.hand_bone)} from thumb-up)")
    except RuntimeError as e:
        refused = "REFUSED" in str(e)
    bpy.context.view_layer.update()
    moved = max((b.matrix_basis.to_translation() - before[b.name].to_translation()).length for b in rig.pose.bones) * 1000
    good = (refused and moved < 0.5) or answered_ok   # never: success with the hand off the asked frame
    ok &= good
    print(f"UNREACHABLE {side} refused {refused} pose moved {moved:.2f} mm {'OK' if good else 'FAIL'}")
print("LOOK_BASIS_REFUSE_CHECK", "OK" if ok else "FAIL")
