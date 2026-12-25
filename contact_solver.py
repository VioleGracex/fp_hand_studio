"""Joint-by-joint contact solver on the deformed skin (v2.1 tools: close_to_contact, thumb_to_face, rest_curl).

close_to_contact  Bends one digit's joints in order (fingers MCP, then PIP, then DIP; thumb MCP, then IP). Each
                  joint closes in small steps, clamped to hand_kinematics.LIMITS (the one limits table), until the
                  skin distal to that joint touches the held prop within grip_limits.PEN_MAX_MM. A joint that
                  reaches its limit first stops there and reports the gap in mm; nothing is forced past a limit.
                  A step that would push the digit into another digit or the palm (capsule model) is undone.
thumb_to_face     The 5-DOF thumb solver aims the thumb pad at a point on a prop face (pad facing into it), then
                  closes MCP and IP to contact with close_to_contact.
rest_curl         Fingers that hold nothing curl in a natural cascade (MCP <= PIP, DIP = 0.66 PIP) until they touch
                  a neighbouring finger or the palm (capsule model), never passing into a held prop.

Every angle goes through HandModel.finger_quats_anat / thumb_quats_anat (clamped to LIMITS) and is written to the
digit bones exactly as the addon's set_finger_angles does. Run these through fp_hand_studio.dispatch_mcp_command so
the safety gate checks the result (joint limits, collisions) and rolls it back if it is worse.
"""
import bpy
from mathutils import Vector
from mathutils.bvhtree import BVHTree
import hand_kinematics as hk
import grip_limits as gl
import tactile_physics as tp

TOUCH_MM = 0.4          # skin this close to the surface (or pressing) counts as touching for the solver
SELF_MAX_MM = 0.3       # a step may not push a digit more than this into another digit or the palm (capsules)
STEP_DEG = 2.0
# Tendon coupling: the DIP cannot flex actively while the PIP stays straight (one flexor drives both), so a finger's
# DIP never closes past its PIP plus this much. Stricter than the joint table, never looser.
DIP_OVER_PIP_DEG = 10.0
JOINTS = {"finger": ("mcp", "pip", "dip"), "thumb": ("mcp", "ip")}
# skin that must touch for each joint to lock: the segments distal to it (0 proximal, 1 middle, 2 distal)
SEGS = {"finger": {"mcp": (0, 1, 2), "pip": (1, 2), "dip": (2,)}, "thumb": {"mcp": (1, 2), "ip": (2,)}}

_SEG_CACHE = {}


def _limits(digit, joint):
    if digit == "thumb":
        lo, hi = hk.LIMITS["THUMB_MCP" if joint == "mcp" else "THUMB_IP"]
    else:
        lo, hi = hk.LIMITS[joint.upper()]
    return lo + 0.5, hi - 0.5  # stay inside the checker's round-off band


def segment_vertex_sets(rig, mesh_obj, side):
    """{digit: [proximal verts, middle verts, distal verts]} by each vertex's dominant bone."""
    key = (rig.name, mesh_obj.name, side, len(mesh_obj.data.vertices))
    if key in _SEG_CACHE:
        return _SEG_CACHE[key]
    m = hk.get_hand_model(rig, side)
    owner = {b: (d, k) for d in hk.ALL_DIGITS for k, b in enumerate(m.chain[d])}
    vg = {g.index: g.name for g in mesh_obj.vertex_groups}
    out = {d: [[], [], []] for d in hk.ALL_DIGITS}
    for v in mesh_obj.data.vertices:
        if not v.groups:
            continue
        g = max(v.groups, key=lambda x: x.weight)
        if g.weight < 0.35:
            continue
        hit = owner.get(vg.get(g.group, ""))
        if hit:
            out[hit[0]][hit[1]].append(v.index)
    _SEG_CACHE[key] = out
    return out


def held_props(names):
    """BVHs of the held prop meshes (object space) with their world matrices and local boxes."""
    dg = bpy.context.evaluated_depsgraph_get()
    out = []
    for n in names:
        obj = bpy.context.view_layer.objects.get(n)
        if obj is None or obj.type != "MESH":
            raise ValueError(f"Held prop mesh '{n}' is not in this view layer.")
        lbb = [Vector(c) for c in obj.bound_box]
        mn = Vector((min(v.x for v in lbb), min(v.y for v in lbb), min(v.z for v in lbb)))
        mx = Vector((max(v.x for v in lbb), max(v.y for v in lbb), max(v.z for v in lbb)))
        out.append((n, BVHTree.FromObject(obj, dg), obj.matrix_world.copy(), obj.matrix_world.inverted(), (mn, mx)))
    return out


def skin_gap_mm(mesh_obj, vidx, held):
    """Smallest signed distance (mm) from these deformed skin vertices to the held props (negative = inside)."""
    dg = bpy.context.evaluated_depsgraph_get()
    ev = mesh_obj.evaluated_get(dg)
    me = ev.to_mesh()
    W = ev.matrix_world
    best = 999.0
    try:
        for vi in vidx:
            p = W @ me.vertices[vi].co
            for (_n, bvh, Wo, Woi, laabb) in held:
                sd, _p, _nn = tp._query_bvh_signed(bvh, p, Wo, Woi, laabb, False)
                if sd * 1000.0 < best:
                    best = sd * 1000.0
    finally:
        ev.to_mesh_clear()
    return best


def read_angles(m, digit):
    cur = m.capture_pose_from_rig()
    return dict(cur["thumb"]) if digit == "thumb" else dict(cur["fingers"][digit])


def digit_quats(m, digit, a):
    if digit == "thumb":
        return m.thumb_quats_anat(a["palmar_abd"], a["opp_adduct"], a["pronation_roll"], a["mcp"], a["ip"])
    return m.finger_quats_anat(digit, a["spread"], a["mcp"], a["pip"], a["dip"], spread_ref="closed")


def write_digit(rig, m, side, digit, a, keyframe=False):
    """Write a digit pose through the clamped anatomical quaternions (same writer as set_finger_angles)."""
    qs = digit_quats(m, digit, a)
    for idx, dname in enumerate(m.chain[digit], start=1):
        bname, is_ctrl = hk.resolve_digit_bone(rig, m.scheme, digit, idx, side)
        if not bname:
            continue
        q = qs[idx - 1] if is_ctrl else m.anat_to_deform_quat(dname, qs[idx - 1])
        hk.set_bone_quat(rig.pose.bones[bname], q, keyframe=keyframe)
    bpy.context.view_layer.update()


def self_overlap_mm(m, digit):
    fk, _ = m.fk_from_live_rig(use_world=False)
    ov, hit = m.check_collisions(fk, moving_digit=digit, prop_obbs=[], margin=0.0003)
    return ov * 1000.0, (hit["blocker"] if hit else None)


def close_to_contact(rig, side, digit, target_prop_name, extra_held=None, joints=None, step_deg=STEP_DEG,
                     touch_mm=TOUCH_MM, keyframe=False):
    """Close one digit joint by joint until its skin touches the held prop. Returns a per-joint report."""
    side = side.lower()
    digit = digit.lower()
    if digit not in hk.ALL_DIGITS:
        raise ValueError(f"Unknown digit '{digit}'.")
    if not target_prop_name:
        raise ValueError("target_prop_name is required: name the mesh this hand is holding.")
    kind = "thumb" if digit == "thumb" else "finger"
    joints = [j.lower() for j in (joints or JOINTS[kind])]
    m = hk.get_hand_model(rig, side)
    mesh_obj = tp.find_rig_mesh(rig)
    segsets = segment_vertex_sets(rig, mesh_obj, side)[digit]
    held = held_props([target_prop_name] + list(extra_held or []))
    pen_max = gl.PEN_MAX_MM
    a = read_angles(m, digit)
    ov0, _ = self_overlap_mm(m, digit)
    self_cap = max(SELF_MAX_MM, ov0 + 0.1)
    report = []
    for j in joints:
        if j not in SEGS[kind]:
            raise ValueError(f"Joint '{j}' is not one of {list(SEGS[kind])} for the {digit}.")
        lo, hi = _limits(digit, j)
        coupled = False
        if kind == "finger" and j == "dip" and a["pip"] + DIP_OVER_PIP_DEG < hi:
            hi, coupled = max(lo, a["pip"] + DIP_OVER_PIP_DEG), True
        a[j] = hk.clamp(a[j], lo, hi)
        write_digit(rig, m, side, digit, a)
        vidx = [vi for k in SEGS[kind][j] for vi in segsets[k]]
        g = skin_gap_mm(mesh_obj, vidx, held)
        status, blocker = None, None
        if g < -pen_max:
            # already sunk in deeper than the press limit: open this joint (never past its lower limit)
            while a[j] > lo and g < -pen_max:
                a[j] = max(lo, a[j] - step_deg)
                write_digit(rig, m, side, digit, a)
                g = skin_gap_mm(mesh_obj, vidx, held)
            status = "contact" if g >= -pen_max else "blocked_at_lower_limit"
        elif g <= touch_mm:
            status = "contact"
        else:
            while status is None:
                if a[j] >= hi - 1e-6:
                    status = "coupled_to_pip" if coupled else "limit"
                    break
                prev = a[j]
                a[j] = min(hi, a[j] + step_deg)
                write_digit(rig, m, side, digit, a)
                ov, who = self_overlap_mm(m, digit)
                if ov > self_cap:
                    a[j] = prev
                    write_digit(rig, m, side, digit, a)
                    g = skin_gap_mm(mesh_obj, vidx, held)
                    status, blocker = "self_blocked", who
                    break
                g2 = skin_gap_mm(mesh_obj, vidx, held)
                if g2 < -pen_max:
                    # overshot: bisect between the outside angle and the sunk one, keep the deepest legal press
                    ok_a, bad_a, ok_g = prev, a[j], g
                    for _ in range(7):
                        mid = 0.5 * (ok_a + bad_a)
                        a[j] = mid
                        write_digit(rig, m, side, digit, a)
                        gm = skin_gap_mm(mesh_obj, vidx, held)
                        if gm < -pen_max:
                            bad_a = mid
                        else:
                            ok_a, ok_g = mid, gm
                            if gm <= touch_mm:
                                break
                    a[j], g = ok_a, ok_g
                    write_digit(rig, m, side, digit, a)
                    status = "contact"
                elif g2 <= touch_mm:
                    g = g2
                    status = "contact"
                else:
                    g = g2
        report.append({
            "joint": j, "angle": round(a[j], 2), "limit": [round(lo, 1), round(hi, 1)],
            "gap_mm": round(g, 2), "status": status, "blocker": blocker,
        })
    write_digit(rig, m, side, digit, a, keyframe=keyframe)
    return {"side": side, "digit": digit, "angles": {k: round(v, 2) for k, v in a.items()}, "joints": report,
            "touching": any(r["status"] == "contact" for r in report)}


def thumb_to_face(rig, side, target_prop_name, point_world, normal_world, extra_held=None, gap_mm=0.3,
                  keyframe=False):
    """Aim the thumb pad at point_world on a prop face (normal_world points out of the face), then close MCP and IP."""
    side = side.lower()
    m = hk.get_hand_model(rig, side)
    _fk, anat_q = m.fk_from_live_rig(use_world=False)
    Ri = rig.matrix_world.inverted()
    n_a = (Ri.to_3x3() @ Vector(normal_world)).normalized()
    p_a = Ri @ Vector(point_world) + n_a * (gap_mm * 0.001)
    hand_m = rig.pose.bones[m.hand_bone].matrix.copy()
    params, met = m.solve_thumb_to_target(p_a, -n_a, anat_q, hand_matrix=hand_m, iters=45)
    a = {"palmar_abd": params["palmar_abd"], "opp_adduct": params["opp_adduct"],
         "pronation_roll": params["pronation_roll"], "mcp": params["mcp"], "ip": params["ip"]}
    write_digit(rig, m, side, "thumb", a)
    closed = close_to_contact(rig, side, "thumb", target_prop_name, extra_held=extra_held, keyframe=keyframe)
    return {"side": side, "solver": met, "solved_angles": params, "close": closed}


def rest_curl(rig, side, fingers, avoid_props=None, step_deg=STEP_DEG, keyframe=False):
    """Curl idle fingers (MCP 0.85 c, PIP c, DIP 0.66 c) until a neighbour or the palm is touched."""
    side = side.lower()
    m = hk.get_hand_model(rig, side)
    mesh_obj = tp.find_rig_mesh(rig)
    held = held_props(avoid_props) if avoid_props else []
    segsets = segment_vertex_sets(rig, mesh_obj, side)
    out = {}
    for f in fingers:
        f = f.lower()
        if f not in hk.FINGERS:
            raise ValueError(f"rest_curl takes fingers only, got '{f}'.")
        a = read_angles(m, f)
        ov0, _ = self_overlap_mm(m, f)
        cap = max(SELF_MAX_MM, ov0 + 0.1)
        mcp_hi = _limits(f, "mcp")[1]
        pip_hi = _limits(f, "pip")[1]
        dip_hi = _limits(f, "dip")[1]
        vidx = [vi for s in segsets[f] for vi in s]

        def pose(c):
            a.update(mcp=min(0.85 * c, mcp_hi), pip=min(c, pip_hi), dip=min(0.66 * c, dip_hi))
            write_digit(rig, m, side, f, a)

        c, why, blocker = 0.0, "limit", None
        pose(c)
        while c + step_deg <= pip_hi:
            pose(c + step_deg)
            ov, who = self_overlap_mm(m, f)
            if ov > cap:
                why, blocker = "touched", who
                break
            if held and skin_gap_mm(mesh_obj, vidx, held) < 0.0:
                why, blocker = "prop", "held prop"
                break
            c += step_deg
        pose(c)
        write_digit(rig, m, side, f, a, keyframe=keyframe)
        out[f] = {"curl": round(c, 1), "mcp": round(a["mcp"], 1), "pip": round(a["pip"], 1), "dip": round(a["dip"], 1),
                  "stopped": why, "blocker": blocker}
    return {"side": side, "fingers": out}


def finger_to_point(rig, side, finger, target_prop_name, point_world, normal_world, extra_held=None, keyframe=False):
    """Aim one finger's pad at a point on a prop face (v2.2.3), e.g. the index on a trigger.

    Searches spread / MCP / PIP inside hand_kinematics.LIMITS (DIP tendon-coupled to the PIP) for the pad closest to
    the point with the pad facing into the face, skipping poses that push the finger into another digit or the palm,
    then closes the finger to contact with close_to_contact. Reports the remaining pad miss in mm."""
    side, finger = side.lower(), finger.lower()
    if finger not in hk.FINGERS:
        raise ValueError(f"finger_to_point takes a finger, not '{finger}' (thumb: thumb_to_face).")
    m = hk.get_hand_model(rig, side)
    tgt = Vector(point_world)
    n = Vector(normal_world).normalized()
    a0 = read_angles(m, finger)
    lo_m, hi_m = _limits(finger, "mcp")
    lo_p, hi_p = _limits(finger, "pip")
    best = None
    for sp in (a0["spread"] - 10.0, a0["spread"] - 5.0, a0["spread"], a0["spread"] + 5.0, a0["spread"] + 10.0):
        for mcp in range(int(max(lo_m, 0)), int(hi_m) + 1, 6):
            for pip in range(int(max(lo_p, 0)), int(hi_p) + 1, 8):
                a = dict(a0, spread=sp, mcp=float(mcp), pip=float(pip),
                         dip=hk.clamp(pip * 0.66, *_limits(finger, "dip")))
                write_digit(rig, m, side, finger, a)
                ov, _who = self_overlap_mm(m, finger)
                if ov > SELF_MAX_MM:
                    continue
                fk, _ = m.fk_from_live_rig(use_world=True)
                d = (fk["pad_p"][finger] - tgt).length * 1000.0
                sc = d - 6.0 * fk["pad_n"][finger].dot(-n)
                if best is None or sc < best[0]:
                    best = (sc, a, d)
    if best is None:
        write_digit(rig, m, side, finger, a0)
        raise RuntimeError(f"finger_to_point: every pose of the {finger} hits another digit or the palm.")
    write_digit(rig, m, side, finger, best[1])
    rep = close_to_contact(rig, side, finger, target_prop_name, extra_held=extra_held, keyframe=keyframe)
    fk, _ = m.fk_from_live_rig(use_world=True)
    if keyframe:
        write_digit(rig, m, side, finger, read_angles(m, finger), keyframe=True)
    return {"finger": finger, "pad_miss_mm": round((fk["pad_p"][finger] - tgt).length * 1000.0, 1),
            "angles": {k: round(v, 1) for k, v in read_angles(m, finger).items()}, "close": rep}


def dispatch(rig, cmd, args):
    """Entry point used by the addon's dispatch_mcp_command (which applies the safety gate)."""
    side = str(args.get("side", "r")).lower()
    key = bool(args.get("save_key", True))
    if cmd == "close_to_contact":
        return close_to_contact(rig, side, str(args.get("finger", "index")), args.get("target_prop_name"),
                                extra_held=args.get("extra_held"), joints=args.get("joints"),
                                step_deg=float(args.get("step_deg", STEP_DEG)), keyframe=key)
    if cmd == "thumb_to_face":
        return thumb_to_face(rig, side, args.get("target_prop_name"), args["point_world"], args["normal_world"],
                             extra_held=args.get("extra_held"), gap_mm=float(args.get("gap_mm", 0.3)), keyframe=key)
    if cmd == "finger_to_point":
        return finger_to_point(rig, side, str(args.get("finger", "index")), args.get("target_prop_name"),
                               args["point_world"], args["normal_world"], extra_held=args.get("extra_held"), keyframe=key)
    if cmd == "rest_curl":
        return rest_curl(rig, side, args.get("fingers") or ["ring", "pinky"], avoid_props=args.get("avoid_props"),
                         step_deg=float(args.get("step_deg", STEP_DEG)), keyframe=key)
    raise ValueError(f"contact_solver: unknown command {cmd}")
