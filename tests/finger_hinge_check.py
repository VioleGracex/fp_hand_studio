# Finger anatomy regression (2.1.7): for each finger preset on each hand, from the LIVE posed bones:
#  - hinge skew: angle between the PIP hinge (segment 2 curl axis) and the MCP's own flexion hinge (segment 1), and
#    DIP vs PIP. A real finger curls in one plane; only the small coupled MCP axial rotation may tilt it (< 12 deg).
#  - crossing: neighbouring fingers' capsules overlapping (studio capsule radii), mm
#  - convergence (CLENCH): flexed middle-phalanx lines of index and pinky, projected on the palm plane, must lean
#    toward each other (cascade sign: fingers point at the scaphoid tubercle), deg > 0
#  - ROM violations from measure_rom_violations
# Run: blender -b <edit.blend> -P tests/finger_hinge_check.py -- <out.json>
import bpy, sys, os, json, math
from mathutils import Vector
HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(HERE, "blender_addon")); sys.path.insert(0, HERE)
import fp_hand_studio as F
import hand_kinematics as hk
if not hasattr(bpy.types.Scene, "fphs"): F.register()
OUT = sys.argv[sys.argv.index("--") + 1]
if os.environ.get("AXIAL_SCALE"):   # experiment: scale the coupled axial table
    k_ = float(os.environ["AXIAL_SCALE"]); hk.LIMITS["AXIAL_AT_90"] = {f: v * k_ for f, v in hk.LIMITS["AXIAL_AT_90"].items()}
STAGES = os.environ.get("STAGES", "STRAIGHT,SPREAD_OUT,RELAXED,HOLD,GRIP,CLENCH").split(",")
SIDES = os.environ.get("SIDES", "r,l").split(",")
rig = F.get_active_rig(bpy.context) or next(o for o in bpy.data.objects if o.type == "ARMATURE")
W = rig.matrix_world; PB = rig.pose.bones
FING = ["index", "middle", "ring", "pinky"]
def seg_axes(m, f):
    out = []
    for b in m.chain[f]:
        M = (W @ PB[b].matrix).to_3x3() @ m.B_anat[b]
        out.append((M.col[0].normalized(), M.col[1].normalized(), (W @ PB[b].head)))
    return out
def ang(a, b): return math.degrees(a.angle(b)) if a.length and b.length else 0.0
def seg_dist(a0, a1, b0, b1):
    p, q = hk.seg_seg_closest(a0, a1, b0, b1)[:2] if len(hk.seg_seg_closest(a0, a1, b0, b1)) >= 2 else (a0, b0)
    return (p - q).length
rep = {"version": F.bl_info["version"], "limits_source": hk.LIMITS.get("_source"), "stages": {}}
for s in SIDES:
    for pre in STAGES:
        for f in FING: F.apply_preset_to_single_finger(rig, s, f, pre, keyframe=False)
        bpy.context.view_layer.update()
        m = hk.get_hand_model(rig, s)
        r = {"skew_pip": {}, "skew_dip": {}, "cross_mm": {}}
        segs = {}
        for f in FING:
            a = seg_axes(m, f)
            r["skew_pip"][f] = round(ang(a[0][0], a[1][0]), 1); r["skew_dip"][f] = round(ang(a[1][0], a[2][0]), 1)
            segs[f] = [(a[k][2], a[k][2] + a[k][1] * m.seg_len[m.chain[f][k]], m.radii[m.chain[f][k]]) for k in range(3)]
        for f1, f2 in zip(FING, FING[1:]):
            worst = 0.0
            for (p0, p1, ra) in segs[f1]:
                for (q0, q1, rb) in segs[f2]:
                    c = hk.seg_seg_closest(p0, p1, q0, q1); d = (c[0] - c[1]).length
                    worst = max(worst, (ra + rb) - d)
            r["cross_mm"][f1 + "-" + f2] = round(worst * 1000, 1)
        kn = (W @ PB[m.chain["index"][0]].head - W @ PB[m.chain["pinky"][0]].head).length
        tp = (W @ PB[m.chain["index"][2]].head - W @ PB[m.chain["pinky"][2]].head).length
        r["converge_ratio"] = round(tp / kn, 3)   # DIP spacing / knuckle spacing: < 1 = tips converge
        r["rom"] = m.measure_rom_violations()
        rep["stages"][s + "_" + pre] = r
        print("HC", s, pre, "skewPIP", r["skew_pip"], "cross", r["cross_mm"], "conv", r["converge_ratio"], "rom", r["rom"][:4])
json.dump(rep, open(OUT, "w"), indent=1)
print("HINGE CHECK done", OUT)
