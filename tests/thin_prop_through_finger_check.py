"""2.3.0 patch regression: a thin prop (ring, wire handle) through a finger. Run on a COPY of a studio .blend with a held
prop: blender -b --factory-startup <copy.blend> --python tests/thin_prop_through_finger_check.py
Prints arm-vs-prop triangle crossings per finger bone now, and after re-posing the ring finger deeper (edit the angles
and the prop/mesh names for your rig). Crossings on a squeezed finger mean the squeeze or the grip check let a prop
through the skin. AshenBrazier: 26 crossings on ring_02/03 after the old squeeze, none after the fix."""
import sys, bpy
sys.path.insert(0, r"D:/UnrealProjects/_tools/fp_hand_studio/blender_addon")
import fp_hand_studio as F
F.register() if not hasattr(bpy.types.Scene, 'fphs') else None
import hand_kinematics as hk
from mathutils.bvhtree import BVHTree
rig = bpy.data.objects["FP_Arms_Rig"]; arm = bpy.data.objects["FP_Arms_Mesh"]; prop = bpy.data.objects["SM_Brazier"]
m = hk.get_hand_model(rig, "r")
def setf(f, mcp, pip, dip):
    sp = m.capture_pose_from_rig()["fingers"][f]["spread"]
    qs = m.finger_quats_anat(f, sp, mcp, pip, dip, spread_ref="closed"); sc = hk.detect_scheme(rig)
    for i, dn in enumerate(m.chain[f], 1):
        b, ctrl = hk.resolve_digit_bone(rig, sc, f, i, "r")
        if b: hk.set_bone_quat(rig.pose.bones[b], qs[i-1] if ctrl else m.anat_to_deform_quat(dn, qs[i-1]))
    bpy.context.view_layer.update()
def tri_hits():
    dg = bpy.context.evaluated_depsgraph_get()
    def world_bvh(o):
        e = o.evaluated_get(dg); me = e.to_mesh(); W = o.matrix_world
        v = [W @ x.co for x in me.vertices]; t = [tuple(p.vertices) for p in me.polygons]
        bv = BVHTree.FromPolygons(v, t); e.to_mesh_clear(); return bv, v, t
    a, av, at = world_bvh(arm); p, pv, pt = world_bvh(prop)
    pairs = a.overlap(p)
    # which arm vertices groups: count pairs whose arm polygon sits on a ring_* bone group
    vg = {g.index: g.name for g in arm.vertex_groups}
    me = arm.data; names = {}
    for ai, _pi in pairs:
        best = None
        for vi in at[ai]:
            for g in me.vertices[vi].groups:
                if best is None or g.weight > best[1]: best = (vg[g.group], g.weight)
        names[best[0]] = names.get(best[0], 0) + 1
    return len(pairs), names
print("CURRENT", tri_hits())
setf("ring", 28.6, 81.8, 55.4)
print("OLD_SQUEEZE", tri_hits())
