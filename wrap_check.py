"""Wrap coverage for a power ("hold") grip on a slender prop (rope, pole, handle).

A hold whose fingers only touch one side of a slender prop passes the contact check while the hand plainly does not
close round it (RopeExample rope hold, 10 Dec: 180 and 250 deg, palm 2 cm off the rope). This measures how far
round the prop's long axis the hand's own skin reaches, within the prop radius + NEAR_MM, as the union of 10-degree arcs round each vertex (rotation-invariant), inside
the band of the prop's length the hand covers.
"""
import math
import bpy
from mathutils import Vector

NEAR_MM = 12.0
MIN_WRAP_DEG = 300.0   # a hold on a slender prop fails under this; callers may set wrap_check.MIN_WRAP_DEG = 0 to skip
SLENDER = 4.0          # long axis at least this many times the larger cross axis
HAND_KEYS = ("hand", "thumb", "index", "middle", "ring", "pinky")


def _axes(pts):
    c = sum(pts, Vector()) / len(pts)
    xs = [p - c for p in pts]
    cov = [[sum(v[i] * v[j] for v in xs) / len(xs) for j in range(3)] for i in range(3)]
    # power iteration for the main axis
    a = Vector((1.0, 0.3, 0.2)).normalized()
    for _ in range(40):
        a = Vector([sum(cov[i][j] * a[j] for j in range(3)) for i in range(3)])
        if a.length < 1e-12:
            return c, None, 0, 0
        a.normalize()
    proj = [v.dot(a) for v in xs]
    length = max(proj) - min(proj)
    rad = sorted((v - a * v.dot(a)).length for v in xs)
    return c, a, length, rad[int(len(rad) * 0.9)]   # outer surface (twisted rope: strand crests)


def wrap_coverage(rig, side, prop_name):
    prop = bpy.data.objects.get(prop_name or "")
    if prop is None or prop.type != "MESH":
        return None
    dg = bpy.context.evaluated_depsgraph_get()
    pm = prop.evaluated_get(dg).to_mesh()
    M = prop.matrix_world
    pts = [M @ v.co for v in pm.vertices]
    prop.evaluated_get(dg).to_mesh_clear()
    if len(pts) < 8:
        return None
    c, ax, length, r = _axes(pts)
    if ax is None or length < SLENDER * 2 * r:
        return {"slender": False}
    skin = next((o for o in bpy.data.objects if o.type == "MESH" and o.find_armature() == rig and len(o.data.vertices) > 200), None)
    if skin is None:
        return None
    gname = {g.index: g.name for g in skin.vertex_groups}
    em = skin.evaluated_get(dg).to_mesh()
    A = skin.matrix_world
    ref = ax.orthogonal().normalized(); ref2 = ax.cross(ref)
    bins, near, inside = set(), 0, 0
    suf = "_" + side.lower()
    for i, v in enumerate(em.vertices):
        gs = [(g.weight, gname.get(g.group, "")) for g in skin.data.vertices[i].groups]
        if not gs:
            continue
        w, b = max(gs)
        bl = b.lower()
        if not bl.endswith(suf) or not any(k in bl for k in HAND_KEYS):
            continue
        d = (A @ v.co) - c
        rv = d - ax * d.dot(ax)
        if rv.length < r + NEAR_MM / 1000.0:
            near += 1
            bins.add(math.degrees(math.atan2(rv.dot(ref2), rv.dot(ref))) % 360)
            if rv.length < r - 0.001:
                inside += 1
    skin.evaluated_get(dg).to_mesh_clear()
    # covered arc = union of 10 deg arcs centred on each near vertex's angle. Independent of the reference direction: the
    # old fixed 10 deg bins started at ax.orthogonal(), which turns with the prop's world orientation, so rotating the whole
    # hand moved the bin edges and flipped a grip between 290 and 300 deg (TerracottaTail clips, 14 Dec).
    ang = sorted(bins)
    if not ang: cover = 0.0
    elif len(ang) == 1: cover = 10.0
    else: cover = sum(min((ang[(k + 1) % len(ang)] - a) % 360, 10.0) for k, a in enumerate(ang))
    return {"slender": True, "radius_mm": round(r * 1000, 1), "wrap_deg": int(round(cover)), "near_verts": near, "inside_verts": inside}
