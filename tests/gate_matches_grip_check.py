"""2.3.0 patch regression (AshenBrazier, 17 Dec): the safety gate, the capsule measure and check_grip_contact must read the same
prop depth from the same pose. Run on a COPY of a studio .blend whose right hand can reach a held prop:
  blender -b <copy.blend> --python tests/gate_matches_grip_check.py -- <prop> <cx> <cy> <cz> <xx> <xy> <xz> <zx> <zy> <zz>
(prop box centre and its x/z axes in world metres, a spot where the curled hand presses into the prop).
1. Un-keyed finger curls survive a REFUSED command (the restore re-applied the old keys: the next check read a straight
   hand, 56.9 mm instead of 5.9 mm).
2. The gate's prop depth >= the grip check's deepest skin sink (the capsules missed knuckle-crease skin 4-10 mm outside
   them: gate 0.0 mm while check_grip_contact read 5.2 mm).
Prints PASS/FAIL per test."""
import sys, bpy
sys.path.insert(0, r"D:/UnrealProjects/_tools/fp_hand_studio/blender_addon")
import fp_hand_studio as F
F.register() if not hasattr(bpy.types.Scene, 'fphs') else None
import hand_kinematics as hk, tactile_physics as tp
a = [x for x in sys.argv[sys.argv.index("--") + 1:] if x != "--ab"]
prop = a[0]; c = [float(x) for x in a[1:4]]; X = [float(x) for x in a[4:7]]; Z = [float(x) for x in a[7:10]]
D, R = F.dispatch_mcp_command, F._dispatch_mcp_command_raw
AWAY = {"prop": prop, "center_world_m": [0.6, -0.6, 0.6], "axes_world": {"x": [1, 0, 0], "z": [0, 0, 1]}, "save_key": False}
SPOT = {"prop": prop, "center_world_m": c, "axes_world": {"x": X, "z": Z}, "save_key": False}
D("set_prop_transform", AWAY)
if "--ab" in sys.argv:  # AshenBrazier edit blend: the carry hand placement
    D("set_hand_transform", {"side": "r", "world_pos_m": [-0.16, -0.3, 1.3], "look_basis": {"F": [0.2, -0.97, -0.1], "P": [0.3, 0, -0.95]},
                             "elbow_offset_cm": [14, 22, -16], "max_wrist_bend_deg": 14, "save_key": False})
for f in ("index", "middle", "ring", "pinky"):
    D("set_finger_angles", {"side": "r", "finger": f, "angles": {"splay": 0, "mcp": 15, "pip": 85, "dip": 55}, "save_key": False})
rig = bpy.data.objects["FP_Arms_Rig"]; m = hk.get_hand_model(rig, "r")
curl = {b: rig.pose.bones[b].matrix_basis.copy() for b in ("index_02_r", "middle_02_r")}
try:
    D("set_prop_transform", SPOT); refused = False
except RuntimeError:
    refused = True
kept = all((rig.pose.bones[b].matrix_basis.to_quaternion().rotation_difference(q.to_quaternion())).angle < 1e-3 for b, q in curl.items())
print("TEST1 refused" if refused else "TEST1 (not refused: pick a spot that presses in)", "PASS" if kept else "FAIL: un-keyed curls lost after the refusal")
R("set_prop_transform", SPOT); bpy.context.view_layer.update()
gate = F._pose_safety_state(rig)["r"]["prop_mm"]
r = D("check_grip_contact", {"side": "r", "grip_type": "hold", "target_prop_name": prop})
ph = r.get("physics", r)
skin = max([ph.get("max_pen_mm", 0.0)] + [ph.get("palm", {}).get("max_pen_mm", 0.0) or 0.0])
ok = gate + 0.3 >= skin
print(f"TEST2 gate {gate:.2f} mm, grip-check skin {skin:.2f} mm", "PASS" if ok else "FAIL: the gate reads the hand clear where the skin sinks")
