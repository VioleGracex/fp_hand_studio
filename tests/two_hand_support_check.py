"""2.4.1 regression: a load carried between two hands. Run on a studio-readable .blend where both hands press one item:
  blender -b --factory-startup <file.blend> --python tests/two_hand_support_check.py -- <PropMesh> [frame]
1. both hands on it: no NO SUPPORT on either side, and at least one hand is carried by the other (support_from_both_hands).
2. the other hand taken away: the hand that needed it is refused with NO SUPPORT again.
3. the other hand drawn off until it hardly touches (fewer than 2 contacts of its own): refused as well.
Prints TWO-HANDS PASS or FAIL; exit code 1 on FAIL."""
import os, sys, bpy
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import tactile_physics as tp
from mathutils import Matrix, Vector
a = sys.argv[sys.argv.index("--") + 1:]; prop = a[0]; bpy.context.scene.frame_set(int(a[1]) if len(a) > 1 else 0); bpy.context.view_layer.update()
rig = next(o for o in bpy.data.objects if o.type == "ARMATURE")
def ask(s):
    r = tp.verify_tactile_physics(rig, s, grip_type="hold", target_prop_name=prop, check_environment=False)
    return any("NO SUPPORT" in f for f in r["failures"]), r["support_from_both_hands"]
def touches(s): return len(tp.verify_tactile_physics(rig, s, grip_type="hold", target_prop_name=prop, check_environment=False)["active_contacts"])
light = []
both = {s: ask(s) for s in "lr"}; lean = [s for s in "lr" if both[s][1]]; bad = [f"{s}: refused with both hands on" for s in "lr" if both[s][0]]
if not lean: bad.append("neither hand needed the other: use an item held between two palms")
if rig.animation_data: rig.animation_data.action = None
for s in lean:
    o = "r" if s == "l" else "l"; pb = rig.pose.bones["hand_" + o]; keep = pb.matrix.copy()
    pb.matrix = Matrix.Translation((0, 0, -0.6 / max(1e-6, rig.matrix_world.to_scale().z))) @ keep; bpy.context.view_layer.update()
    if not ask(s)[0]: bad.append(f"{s}: passed alone")
    pb.matrix = keep; bpy.context.view_layer.update()
    # 3: draw the other hand off by half millimetres, straight away from the item
    sc = 1.0 / max(1e-6, rig.matrix_world.to_scale().z); it = bpy.data.objects[prop]; mid = sum((it.matrix_world @ Vector(c) for c in it.bound_box), Vector()) / 8
    off = (rig.matrix_world.inverted().to_3x3() @ ((rig.matrix_world @ keep).translation - mid)); off.normalize(); seen = 0
    for k in range(1, 41):
        pb.matrix = Matrix.Translation(off * (0.0005 * k * sc)) @ keep; bpy.context.view_layer.update()
        n = touches(o)
        if n >= 2: continue
        seen += n == 1; light.append((s, k * 0.5, n))
        if not ask(s)[0]: bad.append(f"{s}: passed although the other hand has {n} contact(s), {k * 0.5} mm off")
        if n == 0: break
    if not seen: print("NOTE", s, "the other hand went from 2 or more contacts to none in one half-millimetre step")
    pb.matrix = keep; bpy.context.view_layer.update()
print("LIGHT TOUCH (hand, mm off, contacts of the other):", light)
print("TWO-HANDS", "FAIL " + "; ".join(bad) if bad else f"PASS (carried by the other hand: {', '.join(lean)})", both); sys.stdout.flush(); os._exit(1 if bad else 0)
