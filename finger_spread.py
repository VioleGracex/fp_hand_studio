"""Finger spread and gap check, shared by FP Hand Studio (check_hand_collisions) and _tools/anatomy_gate (clips).

ANATOMY_MISTAKES row 92: curled fingers fanned apart "like someone cut between them". Collateral ligaments lock the
knuckle's sideways play as it bends: 20 deg straight, 3 deg at 90 deg flexion, linear (_reference/JOINT_LIMITS.md).
Everything comes from world joint positions, never from bone axes.
"""
import math
from mathutils import Vector

FINGERS = ("index", "middle", "ring", "pinky")
SPREAD_STRAIGHT, SPREAD_AT_90 = 20.0, 3.0   # JOINT_LIMITS.md "finger MCP spread"
GAP_MAX_M = 0.010                            # curled neighbours: skin to skin
CURLED_DEG = 40.0                            # knuckle + middle joint: from here a finger counts as curled


def limit(flex_deg):
    t = max(0.0, min(1.0, flex_deg / 90.0))
    return SPREAD_STRAIGHT + (SPREAD_AT_90 - SPREAD_STRAIGHT) * t


def _seg_dist(p1, q1, p2, q2):
    """Shortest distance between two segments."""
    d1, d2, r = q1 - p1, q2 - p2, p1 - p2
    a, e, f = d1.dot(d1), d2.dot(d2), d2.dot(r)
    if a < 1e-12 or e < 1e-12: return (p1 - p2).length
    c, b = d1.dot(r), d1.dot(d2)
    den = a * e - b * b
    s = max(0.0, min(1.0, (b * f - c * e) / den)) if den > 1e-12 else 0.0
    t = (b * s + f) / e
    if t < 0.0: t, s = 0.0, max(0.0, min(1.0, -c / a))
    elif t > 1.0: t, s = 1.0, max(0.0, min(1.0, (b - c) / a))
    return ((p1 + d1 * s) - (p2 + d2 * t)).length


def measure(wrist, joints, radii, metre=1.0):
    """joints: finger -> [knuckle, middle joint, end joint, tip] (world). radii: finger -> skin radius per section.
    metre: world units per metre. Returns one dict per neighbouring pair: spread, flex, limit, gap_cm, curled, faults."""
    have = [f for f in FINGERS if f in joints and len(joints[f]) >= 4]
    if len(have) < 3: return []
    across = (joints[have[-1]][0] - joints[have[0]][0]).normalized()
    ahead = sum((joints[f][0] for f in have), Vector()) / len(have) - wrist
    ahead = (ahead - across * ahead.dot(across)).normalized()
    palm = across.cross(ahead)
    curl = sum(((joints[f][3] - joints[f][1]).normalized() - (joints[f][1] - joints[f][0]).normalized() for f in have), Vector())
    if curl.dot(palm) < 0: palm = -palm
    st = {}
    for f in have:
        a, b, c = joints[f][0], joints[f][1], joints[f][2]
        d, e = (b - a).normalized(), (c - b).normalized()
        st[f] = (math.degrees(math.atan2(d.dot(palm), d.dot(ahead))), math.degrees(math.asin(max(-1.0, min(1.0, d.dot(across))))),
                 math.degrees(d.angle(e)))
    out = []
    for f, n in zip(FINGERS, FINGERS[1:]):
        if f not in st or n not in st: continue
        flex = max(0.0, min(st[f][0], st[n][0]))   # the straighter knuckle still has its sideways play
        spread = st[n][1] - st[f][1]                # sideways angle between the two first sections; + = fanned apart
        lim = limit(flex)
        curled = all(max(0.0, st[x][0]) + st[x][2] >= CURLED_DEG for x in (f, n))
        gap = min(_seg_dist(joints[f][i], joints[f][i + 1], joints[n][k], joints[n][k + 1]) - radii[f][i] - radii[n][k]
                  for i in (1, 2) for k in (1, 2)) / metre
        faults = []
        if abs(spread) > lim + 0.5:
            faults.append("%s and %s spread %.0f degrees at %.0f flexion, limit %.0f" % (f, n, abs(spread), flex, lim))
        if curled and gap > GAP_MAX_M:
            faults.append("curled %s and %s stand %.1f cm apart, limit 1.0 cm" % (f, n, gap * 100))
        out.append(dict(pair="%s-%s" % (f, n), spread_deg=round(spread, 1), flex_deg=round(flex, 1), limit_deg=round(lim, 1),
                        gap_cm=round(gap * 100, 2), curled=curled, faults=faults))
    return out
