"""Regression for the 2.3.0 patch (17 Dec, CopperShutter): forearm roll is measured from the ANATOMICAL neutral (thumb up,
palm to the thigh), not from the bind pose. On a T-pose palms-down rig the old bind-relative sum read +-85 at the
builder's default pose and a 170 deg palm flip passed the gate.
A. Exact geometry (hand_kinematics.anatomical_roll_from_points): neutral 0, thumb toward the body +90 (pronation), away
   -90, a 170 deg flip reads 170, both sides give the same sign, the same arm turned anywhere in space reads the same,
   a straight arm answers None.
B. On the open .blend (never saved): the live measure equals the pure one, and the gate fails forearm roll past
   FOREARM_PRONATION exactly when the measure is past it.
blender -b --factory-startup <copy.blend> --python tests/anatomical_roll_check.py"""
import sys, os, math, bpy
from mathutils import Matrix, Vector, Euler
sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "blender_addon"))
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import hand_kinematics as hk
ok = True


def arm(side, thumb_deg, R=Matrix.Identity(3), bend_deg=90.0):
    """Upper arm hanging, forearm bent bend_deg forward; the thumb turned thumb_deg from up toward the body."""
    sx = -1.0 if side == "r" else 1.0                    # right arm on -X (character faces -Y)
    sh = Vector((0.15 * sx, 0, 1.40)); el = sh + Vector((0, 0, -0.28))
    b = math.radians(bend_deg)
    f = Vector((0, -math.sin(b), -math.cos(b)))           # 0 deg = straight down, 90 = forward
    wr = el + f * 0.26
    up = Vector((0, 0, 1)); t0 = (up - f * up.dot(f)).normalized()
    med = Vector((-sx, 0, 0)); med = (med - f * med.dot(f) - t0 * med.dot(t0)).normalized()
    a = math.radians(thumb_deg)
    r = t0 * math.cos(a) + med * math.sin(a)
    kn = wr + f * 0.08
    pts = [sh, el, wr, kn + r * 0.03, kn - r * 0.03, Vector((-0.15 * sx, 0, 1.40))]
    return [R @ p for p in pts]


for side in ("r", "l"):
    for want in (0.0, 45.0, 90.0, -60.0, -90.0, 170.0):
        for R in (Matrix.Identity(3), Euler((0.3, -0.7, 1.9)).to_matrix()):
            got = hk.anatomical_roll_from_points(*arm(side, want, R))
            good = got is not None and abs(got - want) < 0.5
            ok &= good
            if not good:
                print(f"GEOM {side} want {want} got {got} FAIL")
    got = hk.anatomical_roll_from_points(*arm(side, 30.0, bend_deg=5.0))
    good = got is None
    ok &= good
    print(f"GEOM {side}: 0/45/90/-60/-90/170 and a turned copy {'OK' if ok else 'FAIL'}; straight arm -> {got} {'OK' if good else 'FAIL'}")

# B. live rig
try:
    import fp_hand_studio as S
    S.register() if not hasattr(bpy.types.Scene, "fphs") else None
    rig = S.get_active_rig(bpy.context)
except Exception as e:
    rig = None
    print("LIVE skipped:", e)
if rig is not None:
    W = rig.matrix_world
    P = rig.pose.bones
    cap = hk.ARM_LIMITS["FOREARM_PRONATION"]
    for side in ("r", "l"):
        m = hk.get_hand_model(rig, side)
        lower, upper = hk._arm_chain(rig, m.hand_bone)
        o_upper = hk._arm_chain(rig, hk.get_hand_model(rig, "l" if side == "r" else "r").hand_bone)[1]
        pure = hk.anatomical_roll_from_points(W @ P[upper].head, W @ P[lower].head, W @ P[m.hand_bone].head,
                                              W @ P[m.chain["index"][0]].head, W @ P[m.chain["pinky"][0]].head,
                                              W @ P[o_upper].head)
        live = hk.forearm_roll_deg(rig, m.hand_bone)
        flagged = any(v.startswith(f"forearm_{side} roll") for v in hk.measure_arm_violations(rig, side, m.hand_bone))
        good = (live is None and pure is None) or (live is not None and abs(live - pure) < 0.01 and flagged == (abs(live) > cap + 1.0))
        ok &= good
        print(f"LIVE {side} roll {live} (bind-relative {hk.forearm_twist_bind_deg(rig, m.hand_bone):.1f}) gate {'fails' if flagged else 'passes'} {'OK' if good else 'FAIL'}")
print("ANATOMICAL_ROLL_CHECK", "OK" if ok else "FAIL")
