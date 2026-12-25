"""Regression test for FP Hand Studio 2.2.9: joint distance / dislocation, bone stretch/scale,
wrist bend/twist, and deformed skin edge stretch (SKIN WARP).

Run via heavy_lock:
  python D:/UnrealProjects/_tools/heavy_lock.py --game <Game> -- "C:/Program Files/Blender Foundation/Blender 5.3/blender.exe" -b -P D:/UnrealProjects/_tools/fp_hand_studio/tests/joint_distance_check.py
"""
import os
import sys
import bpy
from mathutils import Vector

STUDIO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(STUDIO, "blender_addon"))
sys.path.insert(0, STUDIO)

import hand_kinematics as hk
import tactile_physics as tp

# Folder with the two test arms files (they are not in this repo): set FPHS_TEST_BLENDS.
BLEND_DIR = os.environ.get("FPHS_TEST_BLENDS", "")
BLEND_BAD = os.path.join(BLEND_DIR, "OCArms_HBMHold7.blend")
BLEND_REST = os.path.join(BLEND_DIR, "OCArms_HBM.blend")

assert os.path.isfile(BLEND_BAD), f"Missing reproducer blend: {BLEND_BAD}"
assert os.path.isfile(BLEND_REST), f"Missing rest blend: {BLEND_REST}"

# 1. Clean rest pose: 0 joint-distance violations on both sides
bpy.ops.wm.open_mainfile(filepath=BLEND_REST)
rig = bpy.data.objects["OCArms_Rig"]
rig.data.pose_position = "POSE"
for pb in rig.pose.bones:
    pb.matrix_basis.identity()
bpy.context.view_layer.update()
for s in ("l", "r"):
    v = hk.measure_joint_distance_violations(rig, s)
    assert not v, f"Clean rest pose had joint-distance violations on {s}: {v}"
print("PASS 1: clean rest pose has 0 joint-distance violations")

# 2. Synthetic dislocation (translate hand_r 15 mm away) -> must be caught
pb_h = rig.pose.bones["hand_r"]
old_loc = pb_h.location.copy()
pb_h.location = Vector((0.0, 0.015, 0.0))
bpy.context.view_layer.update()
v_dis = hk.measure_joint_distance_violations(rig, "r")
assert any("hand_r joint_dist_mm" in x or "hand_r joint_gap_mm" in x for x in v_dis), f"Dislocation missed: {v_dis}"
pb_h.location = old_loc
bpy.context.view_layer.update()
print("PASS 2: synthetic wrist dislocation caught:", v_dis[:2])

# 3. Synthetic bone scale (scale lowerarm_r by 1.15) -> must be caught
pb_la = rig.pose.bones["lowerarm_r"]
pb_la.scale = Vector((1.0, 1.15, 1.0))
bpy.context.view_layer.update()
v_sc = hk.measure_joint_distance_violations(rig, "r")
assert any("lowerarm_r scale_err" in x for x in v_sc), f"Scale error missed: {v_sc}"
pb_la.scale = Vector((1.0, 1.0, 1.0))
bpy.context.view_layer.update()
print("PASS 3: synthetic bone scale error caught:", v_sc[:2])

# 4. Synthetic finger MCP separation (translate index_01_r 10 mm) -> must be caught
pb_i = rig.pose.bones["index_01_r"]
pb_i.location = Vector((0.010, 0.0, 0.0))
bpy.context.view_layer.update()
v_mcp = hk.measure_joint_distance_violations(rig, "r")
assert any("mcp_dist_mm" in x or "index_01_r joint_dist_mm" in x for x in v_mcp), f"MCP separation missed: {v_mcp}"
pb_i.location = Vector((0.0, 0.0, 0.0))
bpy.context.view_layer.update()
print("PASS 4: synthetic MCP separation caught:", v_mcp[:2])

# 5. Reproducer OCArms_HBMHold7.blend right hand -> must FAIL on SKIN WARP and WRIST BEND
bpy.ops.wm.open_mainfile(filepath=BLEND_BAD)
rig = bpy.data.objects["OCArms_Rig"]
hk.clear_model_cache()
res_r = tp.verify_tactile_physics(rig, "r", grip_type="hold", target_prop_name="SM_OC_RopeSeg")
fails_r = res_r.get("failures") or []
assert not res_r["passed"], f"HBMHold7 right wrist should FAIL, got PASS! {res_r}"
assert any("SKIN WARP" in f for f in fails_r), f"Expected SKIN WARP failure on HBMHold7 right wrist: {fails_r}"
assert any("WRIST BEND" in f for f in fails_r), f"Expected WRIST BEND failure on HBMHold7 right wrist: {fails_r}"
print("PASS 5: HBMHold7 warped right wrist caught:", [f for f in fails_r if "SKIN WARP" in f or "WRIST BEND" in f or "ARM ROM" in f])
print("ALL JOINT_DISTANCE_CHECK TESTS PASSED")
