"""Skin-contact and clipping check for a posed hand holding a prop (BVH on the deformed mesh).

This is a GEOMETRY check, not a physics simulation: it knows nothing about mass, torque or
balance. It tells you where the skin touches, where it sinks in, and whether the contact
directions could plausibly carry the prop. Limits live in grip_limits.py.
"""
import math
import bpy
from mathutils import Vector, Matrix
from mathutils.bvhtree import BVHTree
import hand_kinematics as hk
import grip_limits as gl

_CLASSIFY_CACHE = {}


def find_rig_mesh(rig):
    """Find the primary skinned MESH object driven by `rig`."""
    best = None
    best_verts = -1
    for obj in bpy.data.objects:
        if obj.type != "MESH" or obj.hide_viewport:
            continue
        if obj.name.startswith("WGT_"):
            continue
        # 2.1.8: a mesh parented to one bone (a held prop) is not the skinned hand, however many vertices it has:
        # the BlossomVolley hero matchlock (5.6k verts, child of gun_r) was taken for the hand mesh
        uses_rig = any(m.type == "ARMATURE" and m.object == rig for m in obj.modifiers) or (
            obj.parent == rig and obj.parent_type != "BONE" and len(obj.vertex_groups) > 0
        )
        if uses_rig and len(obj.data.vertices) > best_verts:
            best = obj
            best_verts = len(obj.data.vertices)
    return best


def classify_hand_vertices(rig, mesh_obj, side):
    """Classify rest-pose vertices of `mesh_obj` for `side` ('l' or 'r') into:
      - volar[digit]: list of (vert_idx, area_mm2) on the soft INNER gripping surface
      - dorsal[digit]: list of (vert_idx, area_mm2) on back/nail/side
      - limb_verts: list of (vert_idx, bone_name) for palm & forearm collision checks
      - side_vert_set: set of all vertex indices belonging to `side`
    Cached per (rig, mesh, side, vert_count).
    """
    key = (rig.name, mesh_obj.name, side, len(mesh_obj.data.vertices))
    if key in _CLASSIFY_CACHE:
        return _CLASSIFY_CACHE[key]

    m = hk.get_hand_model(rig, side)
    vg_names = {vg.index: vg.name for vg in mesh_obj.vertex_groups}

    # Build map of bone_name -> (digit, volar_dir_mesh_space)
    W_mesh_to_arm = rig.matrix_world.inverted() @ mesh_obj.matrix_world
    R_arm_to_mesh = W_mesh_to_arm.to_3x3().inverted()

    bone_to_digit = {}
    bone_volar_mesh = {}
    for d in hk.ALL_DIGITS:
        for bname in m.chain[d]:
            bone_to_digit[bname] = d
            # Rest volar pad normal in armature space is B_anat col 2 (+Z)
            db = rig.data.bones[bname]
            pad_arm = (db.matrix_local.to_3x3() @ m.B_anat[bname] @ Vector((0, 0, 1))).normalized()
            bone_volar_mesh[bname] = (R_arm_to_mesh @ pad_arm).normalized()

    hand_bname = m.hand_bone
    side_suffix = f"_{side}"
    limb_bone_names = {
        hand_bname,
        f"lowerarm_{side}",
        f"lowerarm_twist_01_{side}",
        f"lowerarm_twist_02_{side}",
        f"upperarm_{side}",
    }
    if m.scheme.get("limbs"):  # rigs named by a bone map (e.g. "Bip01 L Forearm")
        limb_bone_names.update(m.scheme["limbs"](side))

    # Precompute approximate area per vertex (mm^2) from adjacent faces
    mesh = mesh_obj.data
    vert_area = [0.0] * len(mesh.vertices)
    for poly in mesh.polygons:
        n_v = len(poly.vertices)
        if n_v > 0:
            share = (poly.area / n_v) * 1e6  # m^2 -> mm^2
            for vi in poly.vertices:
                vert_area[vi] += share

    volar = {d: [] for d in hk.ALL_DIGITS}
    distal_volar = {d: [] for d in hk.ALL_DIGITS}
    distal_all = {d: set() for d in hk.ALL_DIGITS}
    palm = []  # (vert_idx, area_mm2, is_gripping_side)
    palm_dir_mesh = (R_arm_to_mesh @ m.P_arm).normalized()
    dorsal = {d: [] for d in hk.ALL_DIGITS}
    limb_verts = []
    side_vert_set = set()
    distal_bones = {d: m.chain[d][-1] for d in hk.ALL_DIGITS}

    for v in mesh.vertices:
        if not v.groups:
            continue
        best_g = max(v.groups, key=lambda g: g.weight)
        if best_g.weight < 0.35:
            continue
        bname = vg_names.get(best_g.group, "")
        if bname in bone_to_digit:
            d = bone_to_digit[bname]
            side_vert_set.add(v.index)
            dot_v = v.normal.dot(bone_volar_mesh[bname])
            area = max(vert_area[v.index], 0.5)
            if bname == distal_bones[d]:
                distal_all[d].add(v.index)
            # Inner gripping surface: volar normal dot >= 0.20 (includes rounded fingertip pad!)
            if dot_v >= 0.20:
                volar[d].append((v.index, area))
                if bname == distal_bones[d] and dot_v >= 0.45:
                    distal_volar[d].append((v.index, area))
            else:
                dorsal[d].append((v.index, area))
        elif bname in limb_bone_names or bname.endswith(side_suffix):
            side_vert_set.add(v.index)
            if bname == hand_bname or ("metacarp" in bname.lower() and bname.endswith(side_suffix)):
                palm.append((v.index, max(vert_area[v.index], 0.5), v.normal.dot(palm_dir_mesh) >= 0.20))
            if bname in limb_bone_names:
                # Subsample dense sleeve/palm verts slightly for speed (every 2nd vert)
                if (v.index % 2) == 0:
                    limb_verts.append((v.index, bname))

    data = {
        "volar": volar,
        "distal_volar": distal_volar,
        "distal_all": distal_all,
        "palm": palm,
        "dorsal": dorsal,
        "limb_verts": limb_verts,
        "side_vert_set": side_vert_set,
    }
    _CLASSIFY_CACHE[key] = data
    return data


def _build_opposite_hand_bvh(eval_mesh, W_mesh, other_vert_set):
    """Build a world-space BVHTree of triangles belonging to the opposite hand/arm."""
    if not other_vert_set:
        return None
    verts_w = [W_mesh @ v.co for v in eval_mesh.vertices]
    polys = []
    for p in eval_mesh.polygons:
        if all(vi in other_vert_set for vi in p.vertices):
            polys.append(tuple(p.vertices))
    if not polys:
        return None
    return BVHTree.FromPolygons(verts_w, polys)


def _query_bvh_signed(bvh, pt_w, W_obj, W_obj_inv, local_aabb=None, is_world_bvh=False):
    """Return (signed_dist_m, hit_point_w, hit_normal_w). Negative signed_dist = inside mesh."""
    if is_world_bvh:
        loc, norm, _idx, dist = bvh.find_nearest(pt_w)
        if loc is None:
            return 999.0, pt_w, Vector((0, 0, 1))
        diff = pt_w - loc
        sgn = 1.0 if diff.dot(norm) >= 0.0 else -1.0
        # Same rule as for props below: a point outside the surface's bounding box can never be inside it
        # (the face-normal sign is unreliable where the nearest feature is an edge, e.g. far from the other hand).
        if local_aabb is not None:
            mn, mx = local_aabb
            if (pt_w.x < mn.x or pt_w.x > mx.x or pt_w.y < mn.y or pt_w.y > mx.y
                    or pt_w.z < mn.z or pt_w.z > mx.z):
                sgn = 1.0
        return sgn * dist, loc, norm.normalized()

    pt_l = W_obj_inv @ pt_w
    loc_l, norm_l, _idx, dist_l = bvh.find_nearest(pt_l)
    if loc_l is None:
        return 999.0, pt_w, Vector((0, 0, 1))
    loc_w = W_obj @ loc_l
    norm_w = (W_obj.to_3x3().inverted().transposed() @ norm_l).normalized()
    diff_w = pt_w - loc_w
    dist_w = diff_w.length
    # Open-ended shells (like a hollow matchbox sleeve) have inward-facing inner walls:
    # a point strictly outside the object's local AABB can NEVER be inside the mesh!
    outside_aabb = False
    if local_aabb is not None:
        mn, mx = local_aabb
        if (
            pt_l.x < mn.x or pt_l.x > mx.x
            or pt_l.y < mn.y or pt_l.y > mx.y
            or pt_l.z < mn.z or pt_l.z > mx.z
        ):
            outside_aabb = True
    sgn = 1.0 if (outside_aabb or diff_w.dot(norm_w) >= 0.0) else -1.0
    return sgn * dist_w, loc_w, norm_w


def _held_and_obstacles(rig, mesh_obj, depsgraph, hand_c, target_prop_name, extra_held, check_environment):
    """Split nearby scene meshes into the held prop(s) and obstacles."""
    wanted = [target_prop_name] + list(extra_held or [])
    for name in wanted:
        obj = bpy.context.view_layer.objects.get(name)
        if obj is None or obj.type != "MESH":
            raise ValueError(f"Held prop mesh '{name}' is not in this view layer.")
        if obj == mesh_obj:
            raise ValueError("The hand mesh cannot be its own held prop.")
        if obj.hide_viewport or obj.hide_get():
            raise ValueError(f"Held prop '{name}' is hidden. Unhide it before checking the grip.")

    held, env = [], []
    for obj in bpy.context.view_layer.objects:
        if obj.type != "MESH" or obj == mesh_obj or obj.name.startswith("WGT_"):
            continue
        is_target = obj.name in wanted
        if not is_target:
            if not check_environment or obj.hide_viewport or obj.hide_get():
                continue
        bb = [obj.matrix_world @ Vector(c) for c in obj.bound_box]
        oc = sum(bb, Vector()) / 8.0
        rad = max((c - oc).length for c in bb)
        if not is_target and (oc - hand_c).length > rad + 0.35:
            continue
        lbb = [Vector(c) for c in obj.bound_box]
        l_mn = Vector((min(v.x for v in lbb), min(v.y for v in lbb), min(v.z for v in lbb)))
        l_mx = Vector((max(v.x for v in lbb), max(v.y for v in lbb), max(v.z for v in lbb)))
        bvh = BVHTree.FromObject(obj, depsgraph)
        entry = (obj.name, bvh, obj.matrix_world.copy(), obj.matrix_world.inverted(), (l_mn, l_mx), False)
        (held if is_target else env).append(entry)
    return held, env


def verify_tactile_physics(
    rig,
    side,
    grip_type=None,
    target_prop_name=None,
    check_environment=True,
    extra_held=None,
    extended_ok=None,
    orient=None,
):
    """Check skin contact and clipping between one posed hand and the prop it holds.

    orient (optional, 2.2.0): {"palm_dir": [x,y,z], "thumb_dir": [x,y,z], "tol_deg": 35, "space": "prop"|"world"}.
    palm_dir is where the palm faces (out of the palm skin), thumb_dir the side the thumb lies on (pinky->index),
    both in the held prop's local axes by default. A grip whose palm or thumb points elsewhere fails with
    WRONG GRIP ORIENTATION (BlossomVolley: right hand palm-down over a rifle wrist passed on contact alone).

    grip_type ("pinch" or "hold") and target_prop_name are required: there is no safe guess.
    `passed` is only True when the surroundings were checked too.

    Returns passed, support_ok, pad_alignment_ok, opposing_dot, active_contacts, max_pen_mm,
    palm, per_digit, environment_collisions, failures and hud_dots.
    """
    side = side.lower()
    other_side = "r" if side == "l" else "l"
    if grip_type not in gl.GRIP_TYPES:
        raise ValueError(f"grip_type is required and must be one of {gl.GRIP_TYPES}, got {grip_type!r}.")
    if not target_prop_name:
        raise ValueError("target_prop_name is required: name the mesh this hand is holding.")

    mesh_obj = find_rig_mesh(rig)
    if not mesh_obj:
        raise RuntimeError(f"No skinned mesh found for rig '{rig.name}'.")

    cls = classify_hand_vertices(rig, mesh_obj, side)
    cls_other = classify_hand_vertices(rig, mesh_obj, other_side)

    depsgraph = bpy.context.evaluated_depsgraph_get()
    eval_obj = mesh_obj.evaluated_get(depsgraph)
    eval_mesh = eval_obj.to_mesh()
    W_hand = eval_obj.matrix_world.copy()
    N3_hand = W_hand.to_3x3().inverted().transposed()

    try:
        v_pos_w = {}
        v_nrm_w = {}
        for vi in cls["side_vert_set"]:
            ev = eval_mesh.vertices[vi]
            v_pos_w[vi] = W_hand @ ev.co
            v_nrm_w[vi] = (N3_hand @ ev.normal).normalized()

        m_hk = hk.get_hand_model(rig, side)
        fk_w, _ = m_hk.fk_from_live_rig(use_world=True)
        hand_c = fk_w["hand_frame"][0] + fk_w["hand_frame"][1] * 0.07

        held_objs, env_objs = _held_and_obstacles(
            rig, mesh_obj, depsgraph, hand_c, target_prop_name, extra_held, check_environment
        )
        if check_environment:
            # the other HAND only (digits + palm): an arm sleeve is often a solidified open shell whose inner faces
            # point inward, which flips the signed distance and reports a far upper arm as hundreds of mm "inside"
            opp_set = {vi for d in hk.ALL_DIGITS for grp in (cls_other["volar"][d], cls_other["dorsal"][d]) for (vi, _a) in grp}
            opp_set |= {vi for (vi, _a, _g) in cls_other["palm"]}
            opp_bvh = _build_opposite_hand_bvh(eval_mesh, W_hand, opp_set or cls_other["side_vert_set"])
            if opp_bvh is not None:
                opp_w = [W_hand @ eval_mesh.vertices[vi].co for vi in cls_other["side_vert_set"]]
                opp_box = (Vector((min(p.x for p in opp_w), min(p.y for p in opp_w), min(p.z for p in opp_w))),
                           Vector((max(p.x for p in opp_w), max(p.y for p in opp_w), max(p.z for p in opp_w))))
                env_objs.append((f"OppositeHand_{other_side.upper()}", opp_bvh, Matrix.Identity(4), Matrix.Identity(4), opp_box, True))

        hud_touch, hud_clip, failures = [], [], []

        def probe(vi):
            """Nearest held surface for one skin vertex: (signed_mm, outward_surface_normal)."""
            best = (999.0, Vector((0.0, 0.0, 1.0)))
            for (_n, bvh, Wo, Woi, laabb, is_w) in held_objs:
                sd_m, _p, hit_n = _query_bvh_signed(bvh, v_pos_w[vi], Wo, Woi, laabb, is_w)
                if sd_m * 1000.0 < best[0]:
                    best = (sd_m * 1000.0, hit_n)
            return best

        def dot_at(target, vi):
            if len(target) < 160:
                target.append([round(c, 4) for c in v_pos_w[vi]])

        def normal_of(vec):
            return vec.normalized() if vec.length > 1e-6 else Vector((0.0, 0.0, 0.0))

        # 1. Digits against the held prop
        per_digit = {}
        contacts = []  # (name, push_direction_on_prop_side)
        pad_alignment_ok = True
        max_pen_all_mm = 0.0
        for d in hk.ALL_DIGITS:
            min_gap_mm, max_pen_mm, dorsal_clip_mm = 999.0, 0.0, 0.0
            touch_count, touch_area = 0, 0.0
            push_sum = Vector((0.0, 0.0, 0.0))
            tip_push = Vector((0.0, 0.0, 0.0))   # every fingertip vertex near the prop: pad, side or nail
            tip_near = 0
            for is_volar, group in ((True, cls["volar"][d]), (False, cls["dorsal"][d])):
                for (vi, area) in group:
                    sd_mm, hit_n = probe(vi)
                    pen = max(0.0, -sd_mm)
                    if is_volar:
                        min_gap_mm = min(min_gap_mm, sd_mm)
                        max_pen_mm = max(max_pen_mm, pen)
                    else:
                        dorsal_clip_mm = max(dorsal_clip_mm, pen)
                    if pen > gl.PEN_MAX_MM:
                        dot_at(hud_clip, vi)
                        continue
                    if sd_mm > gl.TOUCH_GAP_MM:
                        continue
                    facing = v_nrm_w[vi].dot(-hit_n)
                    if vi in cls["distal_all"][d] and facing >= 0.20:
                        tip_push += (-hit_n) * area
                        tip_near += 1
                    if is_volar and facing >= 0.20:
                        touch_count += 1
                        touch_area += area
                        push_sum += (-hit_n) * area
                        dot_at(hud_touch, vi)

            worst = max(max_pen_mm, dorsal_clip_mm)
            max_pen_all_mm = max(max_pen_all_mm, worst)
            touching = (touch_count >= gl.MIN_TOUCH_VERTS or touch_area >= gl.MIN_TOUCH_AREA_MM2) and worst <= gl.PEN_MAX_MM
            n_push = normal_of(push_sum)

            # Pad direction: judged from EVERY fingertip contact, so a nail or side press is not filtered out
            pad_n = Vector((0.0, 0.0, 0.0))
            for (vi, area) in (cls["distal_volar"].get(d) or cls["volar"][d]):
                pad_n += v_nrm_w[vi] * area
            pad_n = normal_of(pad_n)
            n_tip = normal_of(tip_push)
            tip_used = tip_near >= gl.MIN_TOUCH_VERTS and pad_n.length > 0.5 and n_tip.length > 0.5
            pad_dot = float(pad_n.dot(-n_tip)) if tip_used else None
            pad_aligned = pad_dot is None or pad_dot <= gl.PAD_ALIGN_DOT
            if not pad_aligned:
                pad_alignment_ok = False
                failures.append(
                    f"PAD ORIENTATION FAIL: {d} fingertip presses with its side or nail "
                    f"(dot={pad_dot:.2f}, need <= {gl.PAD_ALIGN_DOT}; adjust pronation_roll or wrist roll)"
                )
            if touching:
                contacts.append((d, n_push))
            if worst > gl.PEN_MAX_MM:
                failures.append(f"CLIPPING: {d} sinks {worst:.1f} mm into the held prop (limit {gl.PEN_MAX_MM} mm)")

            per_digit[d] = {
                "touching": touching,
                "volar_verts_touching": touch_count,
                "contact_area_mm2": round(touch_area, 1),
                "min_gap_mm": round(max(0.0, min_gap_mm), 2) if min_gap_mm < 900 else 999.0,
                "max_pen_mm": round(max_pen_mm, 2),
                "dorsal_clip_mm": round(dorsal_clip_mm, 2),
                "push_normal": [round(v, 3) for v in n_push],
                "pad_align_dot": None if pad_dot is None else round(pad_dot, 3),
                "pad_aligned": pad_aligned,
            }

        # 2. Palm against the held prop: it can clip, and it can carry weight
        palm_pen, palm_count, palm_area = 0.0, 0, 0.0
        palm_push = Vector((0.0, 0.0, 0.0))
        for (vi, area, grips) in cls["palm"]:
            sd_mm, hit_n = probe(vi)
            pen = max(0.0, -sd_mm)
            palm_pen = max(palm_pen, pen)
            if pen > gl.PALM_PEN_MAX_MM:
                dot_at(hud_clip, vi)
            elif grips and sd_mm <= gl.TOUCH_GAP_MM and v_nrm_w[vi].dot(-hit_n) >= 0.20:
                palm_count += 1
                palm_area += area
                palm_push += (-hit_n) * area
                dot_at(hud_touch, vi)
        palm_touching = (
            (palm_count >= gl.MIN_TOUCH_VERTS or palm_area >= gl.MIN_TOUCH_AREA_MM2)
            and palm_pen <= gl.PALM_PEN_MAX_MM
        )
        if palm_touching:
            contacts.append(("palm", normal_of(palm_push)))
        if palm_pen > gl.PALM_PEN_MAX_MM:
            failures.append(f"CLIPPING: palm sinks {palm_pen:.1f} mm into the held prop (limit {gl.PALM_PEN_MAX_MM} mm)")
        max_pen_all_mm = max(max_pen_all_mm, palm_pen)

        # 3. Everything else nearby, and the other hand
        env_hits = {}
        if check_environment and env_objs:
            test_verts = [(vi, f"{d}_{side}") for d in hk.ALL_DIGITS
                          for grp in (cls["volar"][d], cls["dorsal"][d]) for (vi, _a) in grp]
            test_verts += [(vi, f"palm_{side}") for (vi, _a, _g) in cls["palm"]]
            test_verts += list(cls["limb_verts"])
            for (oname, bvh, Wo, Woi, laabb, is_w) in env_objs:
                for (vi, bname) in test_verts:
                    sd_m, _p, _n = _query_bvh_signed(bvh, v_pos_w[vi], Wo, Woi, laabb, is_w)
                    pen_mm = -sd_m * 1000.0
                    if pen_mm > gl.ENV_PEN_MAX_MM:
                        k = (bname, oname)
                        if k not in env_hits or pen_mm > env_hits[k]["penetration_mm"]:
                            env_hits[k] = {
                                "source_bone": bname,
                                "hit_object": oname,
                                "penetration_mm": round(pen_mm, 2),
                                "hit_point_world": [round(c, 4) for c in v_pos_w[vi]],
                            }
                        dot_at(hud_clip, vi)
        env_collisions = sorted(env_hits.values(), key=lambda x: -x["penetration_mm"])
        for ec in env_collisions[:5]:
            failures.append(f"ENV COLLISION: {ec['source_bone']} clips '{ec['hit_object']}' by {ec['penetration_mm']:.1f} mm")
        if not check_environment:
            failures.append("ENVIRONMENT NOT CHECKED: run with check_environment=true before calling this a pass")

        # 3b. The held prop against the arms: this hand's forearm and upper arm, and the other arm.
        #     The hands themselves may touch the prop; the rest of the arm may not pass through it.
        m_other = hk.get_hand_model(rig, other_side)
        arm_verts = [(vi, b) for (vi, b) in cls["limb_verts"] if b != m_hk.hand_bone]
        arm_verts += [(vi, b) for (vi, b) in cls_other["limb_verts"] if b != m_other.hand_bone]
        held_limb_hits, held_limb_clear_mm = {}, 999.0
        for (vi, bname) in arm_verts:
            pw = v_pos_w.get(vi)
            if pw is None:
                pw = W_hand @ eval_mesh.vertices[vi].co
            for (oname, bvh, Wo, Woi, laabb, is_w) in held_objs:
                sd_m, _p, _n = _query_bvh_signed(bvh, pw, Wo, Woi, laabb, is_w)
                sd_mm = sd_m * 1000.0
                held_limb_clear_mm = min(held_limb_clear_mm, sd_mm)
                if -sd_mm > gl.HELD_LIMB_PEN_MAX_MM:
                    k = (bname, oname)
                    if k not in held_limb_hits or -sd_mm > held_limb_hits[k]["penetration_mm"]:
                        held_limb_hits[k] = {"limb_bone": bname, "held_prop": oname,
                                             "penetration_mm": round(-sd_mm, 2),
                                             "hit_point_world": [round(c, 4) for c in pw]}
                    if len(hud_clip) < 160:
                        hud_clip.append([round(c, 4) for c in pw])
        held_vs_limbs = sorted(held_limb_hits.values(), key=lambda x: -x["penetration_mm"])
        for hl in held_vs_limbs[:5]:
            failures.append(f"PROP THROUGH ARM: '{hl['held_prop']}' passes {hl['penetration_mm']:.1f} mm "
                            f"into {hl['limb_bone']} (limit {gl.HELD_LIMB_PEN_MAX_MM} mm)")

        # 4. Could these contacts carry the prop?
        names = [c[0] for c in contacts]
        pair_dots = [float(contacts[i][1].dot(contacts[j][1]))
                     for i in range(len(contacts)) for j in range(i + 1, len(contacts))]
        opposing_dot = min(pair_dots) if pair_dots else 1.0
        if grip_type == "pinch":
            push = dict(contacts)
            thumb_pairs = [float(push["thumb"].dot(push[f])) for f in hk.FINGERS
                           if "thumb" in push and f in push]
            support_ok = bool(thumb_pairs) and min(thumb_pairs) <= gl.OPPOSE_DOT
            if "thumb" not in push:
                failures.append(f"NO THUMB TOUCH: thumb gap={per_digit['thumb']['min_gap_mm']} mm")
            elif not thumb_pairs:
                failures.append("NO FINGER TOUCH: a pinch needs the thumb and at least one finger")
            elif not support_ok:
                failures.append(f"WEAK PINCH ANGLE: thumb against finger dot={min(thumb_pairs):.2f} (need <= {gl.OPPOSE_DOT})")
        else:
            upward = any(c[1].z >= gl.SUPPORT_Z for c in contacts)
            support_ok = len(contacts) >= 2 and (upward or opposing_dot <= gl.OPPOSE_DOT)
            # a hold that passes on two digits while the others stay straight looks broken in game
            # (FangsInFourFour baton: index and ring at 0.5 deg passed). Name deliberate ones in extended_ok.
            touched = {n for n, _ in contacts}
            curls = hk.get_hand_model(rig, side).capture_pose_from_rig()["fingers"]
            for f in hk.FINGERS:
                if f in touched or f in (extended_ok or ()):
                    continue
                c = curls.get(f, {})
                tot = float(c.get("mcp", 0.0)) + float(c.get("pip", 0.0)) + float(c.get("dip", 0.0))
                if tot < gl.HOLD_FINGER_CURL_MIN_DEG:
                    failures.append(f"STRAIGHT FINGER: {f} curls {tot:.0f} deg and touches nothing "
                                    f"(need >= {gl.HOLD_FINGER_CURL_MIN_DEG:.0f}, or list it in extended_ok)")
            if len(contacts) < 2:
                failures.append(f"INSUFFICIENT CONTACTS: {names}, a hold needs 2 or more")
            elif not support_ok:
                failures.append(
                    f"NO SUPPORT: no contact carries the prop from below (z >= {gl.SUPPORT_Z}) "
                    f"and none squeeze against each other (dot <= {gl.OPPOSE_DOT})"
                )

        orient_res = None
        if orient:
            _, Fw, Sw, Pw = fk_w["hand_frame"]
            tol = float(orient.get("tol_deg", 35.0))
            if str(orient.get("space", "prop")) == "world" or not held_objs:
                R = Matrix.Identity(3)
            else:
                R = bpy.data.objects[target_prop_name].matrix_world.to_3x3().normalized()
            orient_res = {"tol_deg": tol}
            for key, have in (("palm_dir", -Pw), ("thumb_dir", -Sw)):   # hand_frame P is the BACK of the hand (palm skin normals point -P)
                want = orient.get(key)
                if want is None:
                    continue
                wv = (R @ Vector(want)).normalized()
                ang = math.degrees(math.acos(max(-1.0, min(1.0, have.normalized().dot(wv)))))
                orient_res[key.replace("_dir", "_err_deg")] = round(ang, 1)
                if ang > tol:
                    failures.append(f"WRONG GRIP ORIENTATION: {key.split('_')[0]} is {ang:.0f} deg off the asked "
                                    f"direction (limit {tol:.0f})")

        return {
            "passed": support_ok and not failures,
            "orientation": orient_res,
            "check": "skin contact and clipping (geometry only: no mass, torque or balance)",
            "side": side,
            "grip_type": grip_type,
            "held_props": [h[0] for h in held_objs],
            "environment_checked": bool(check_environment),
            "checked_env_objects": [e[0] for e in env_objs],
            "support_ok": support_ok,
            "pad_alignment_ok": pad_alignment_ok,
            "active_contacts": names,
            "opposing_dot": round(opposing_dot, 3),
            "max_pen_mm": round(max_pen_all_mm, 2),
            "palm": {"touching": palm_touching, "contact_area_mm2": round(palm_area, 1),
                     "max_pen_mm": round(palm_pen, 2), "verts_tested": len(cls["palm"])},
            "per_digit": per_digit,
            "environment_collisions": env_collisions,
            "held_vs_limbs": {"hits": held_vs_limbs, "arm_verts_tested": len(arm_verts),
                              "min_clearance_mm": round(held_limb_clear_mm, 1) if held_limb_clear_mm < 900 else None},
            "failures": failures,
            "hud_dots": {"touch": hud_touch, "clip": hud_clip},
        }
    finally:
        eval_obj.to_mesh_clear()


def squeeze_fingers_to_surface(rig, side, fingers=None, pinch_strength=0.55, target_prop_name=None,
                               grip_type="hold", keyframe=False):
    """Curl fingers until their inner skin touches the held prop, backing off if they sink in.

    pinch_strength (0..1) only sets how deep the soft skin is allowed to press, always within
    grip_limits.PEN_MAX_MM. The thumb is not curled here: use Snap Thumb or set its angles.
    """
    side = side.lower()
    if not target_prop_name:
        raise ValueError("target_prop_name is required: name the mesh this hand is holding.")
    pinch_strength = hk.clamp(float(pinch_strength), 0.0, 1.0)
    requested = [f.lower() for f in (fingers or ["index", "middle"])]
    scheme = hk.detect_scheme(rig)
    m = hk.get_hand_model(rig, side)
    deepest_mm = 0.25 + (gl.PEN_MAX_MM - 0.25) * pinch_strength

    def check(environment):
        return verify_tactile_physics(
            rig, side, grip_type=grip_type, target_prop_name=target_prop_name,
            check_environment=environment,
        )

    results = {}
    for f in requested:
        if f not in hk.FINGERS:
            continue
        cur = m.capture_pose_from_rig()["fingers"][f]
        sp, mcp, pip, dip = cur["spread"], cur["mcp"], cur["pip"], cur["dip"]

        def pose(c):
            quats = m.finger_quats_anat(f, sp, c[0], c[1], c[2], spread_ref="closed")
            for idx, dname in enumerate(m.chain[f], start=1):
                bname, is_ctrl = hk.resolve_digit_bone(rig, scheme, f, idx, side)
                if bname:
                    pb = rig.pose.bones[bname]
                    q = quats[idx - 1] if is_ctrl else m.anat_to_deform_quat(dname, quats[idx - 1])
                    hk.set_bone_quat(pb, q, keyframe=keyframe)
            bpy.context.view_layer.update()

        def state(c):
            pose(c)
            fd = check(False)["per_digit"][f]
            return fd["touching"], max(fd["max_pen_mm"], fd["dorsal_clip_mm"])

        # Curl along one path (MCP:PIP:DIP = 3.5:4.5:2.5) and bisect between the last pose that was clear and the
        # first that sank too deep. Fixed steps used to jump straight over the 0..PEN_MAX window, bounce for 18 steps
        # and leave the last, unchecked pose (FangsInFourFour baton: 3.3 mm into the handle).
        lim = (88.0, 98.0, 75.0)
        rate = (3.5, 4.5, 2.5)
        def at(t):
            return tuple(hk.clamp(v + r * t, 0.0, mx) for v, r, mx in zip((mcp, pip, dip), rate, lim))
        reached, best = False, None
        touching, deepest = state(at(0.0))
        if touching and deepest <= deepest_mm:
            reached, best = True, at(0.0)
        else:
            lo, hi = (0.0, None) if deepest <= deepest_mm else (None, 0.0)
            t = 0.0
            for _step in range(24):                       # walk out to find the bracket
                if lo is not None and hi is not None:
                    break
                t = t + 1.0 if hi is None else t - 1.0
                touching, deepest = state(at(t))
                if touching and deepest <= deepest_mm:
                    reached, best = True, at(t)
                    break
                if deepest > deepest_mm:
                    hi = t
                else:
                    lo = t
                if at(t) in (at(t - 1.0), at(t + 1.0)) and hi is None:
                    break                                 # every joint at its limit, still clear: nothing to touch
            if not reached and lo is not None and hi is not None:
                for _step in range(10):                   # bisect: keep the clear side
                    mid = 0.5 * (lo + hi)
                    touching, deepest = state(at(mid))
                    if touching and deepest <= deepest_mm:
                        reached, best = True, at(mid)
                        break
                    if deepest > deepest_mm:
                        hi = mid
                    else:
                        lo = mid
            if best is None:
                best = at(lo) if lo is not None else at(0.0)  # never leave a pose that sank too deep
        pose(best)
        mcp, pip, dip = best
        results[f] = {"mcp": round(mcp, 1), "pip": round(pip, 1), "dip": round(dip, 1), "reached_contact": reached}

    skipped = [f for f in requested if f not in hk.FINGERS]
    return {"adjusted_fingers": results, "skipped": skipped, "physics": check(True)}
