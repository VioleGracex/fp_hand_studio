"""Tactile Inner-Surface Vertex Sensing, Pinch Strength & Full-Scene BVH Physics Engine.

Uses Blender's native C++ mathutils.bvhtree.BVHTree on real evaluated (skinned) meshes:
  - Classifies every hand mesh vertex into VOLAR (inner gripping pad) vs NON_VOLAR (nail/back/side).
  - Tests real deformed inner-surface vertices against held props, ALL surrounding scene items,
    and the opposite hand's mesh in < 5 ms.
  - Maps Pinch Strength (0.0..1.0) to realistic soft-tissue compression, contact area (mm^2),
    and Coulomb friction holding force (N).
  - Outputs 3D world points (green=touch, red=clip) for the live Blender viewport HUD overlay.
"""
import math
import bpy
from mathutils import Vector, Matrix
from mathutils.bvhtree import BVHTree
import hand_kinematics as hk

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
        uses_rig = (obj.parent == rig) or any(
            m.type == "ARMATURE" and m.object == rig for m in obj.modifiers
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
            # Inner gripping surface: volar normal dot >= 0.20 (includes rounded fingertip pad!)
            if dot_v >= 0.20:
                volar[d].append((v.index, area))
                if bname == distal_bones[d] and dot_v >= 0.45:
                    distal_volar[d].append((v.index, area))
            else:
                dorsal[d].append((v.index, area))
        elif bname in limb_bone_names or bname.endswith(side_suffix):
            side_vert_set.add(v.index)
            if bname in limb_bone_names:
                # Subsample dense sleeve/palm verts slightly for speed (every 2nd vert)
                if (v.index % 2) == 0:
                    limb_verts.append((v.index, bname))

    data = {
        "volar": volar,
        "distal_volar": distal_volar,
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


def verify_tactile_physics(
    rig,
    side,
    prop_type=None,
    pinch_strength=0.55,
    check_environment=True,
    target_prop_name=None,
    mu=0.65,
):
    """Full deformed-mesh tactile inner-surface physics & scene-wide collision verification.

    Returns dict with:
      - passed, holds_under_gravity, pinch_strength, holding_force_N, opposing_dot
      - per_digit: {touching, volar_verts_touching, contact_area_mm2, min_gap_mm, max_pen_mm, dorsal_clip_mm}
      - environment_collisions: list of collisions against surrounding items, trays, or opposite hand
      - hud_dots: {'touch': [[x,y,z], ...], 'clip': [[x,y,z], ...]} for live 3D Blender viewport overlay
      - failures: human-readable failure reasons
    """
    side = side.lower()
    other_side = "r" if side == "l" else "l"
    pinch_strength = hk.clamp(float(pinch_strength), 0.0, 1.0)
    if prop_type is None:
        prop_type = "box" if side == "l" else "match"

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
        # Evaluate world pos & normal for all classified vertices of this side
        v_pos_w = {}
        v_nrm_w = {}
        for vi in cls["side_vert_set"]:
            ev = eval_mesh.vertices[vi]
            v_pos_w[vi] = W_hand @ ev.co
            v_nrm_w[vi] = (N3_hand @ ev.normal).normalized()

        # Approximate hand center for 35cm proximity filter
        m_hk = hk.get_hand_model(rig, side)
        fk_w, _ = m_hk.fk_from_live_rig(use_world=True)
        hand_c = fk_w["hand_frame"][0] + fk_w["hand_frame"][1] * 0.07

        # Identify target held prop + ALL nearby scene meshes
        target_bone = "box_l" if side == "l" else "match_r"
        held_objs = []
        env_objs = []
        for obj in bpy.context.view_layer.objects:
            if obj.type != "MESH" or obj == mesh_obj or obj.hide_viewport or obj.hide_get():
                continue
            if obj.name.startswith("WGT_"):
                continue
            # Distance check via world AABB center
            bb = [obj.matrix_world @ Vector(c) for c in obj.bound_box]
            oc = sum(bb, Vector()) / 8.0
            rad = max((c - oc).length for c in bb)
            if (oc - hand_c).length > rad + 0.35:
                continue

            is_target = False
            if target_prop_name:
                is_target = (obj.name == target_prop_name)
            elif obj.parent == rig and obj.parent_type == "BONE" and obj.parent_bone == target_bone:
                is_target = True
            elif obj.parent and obj.parent.parent == rig and obj.parent.parent_bone == target_bone:
                # Child mesh like SM_MatchboxTray: treat as held prop if closed, or environment obstacle if open!
                is_target = (obj.location.length < 0.002)

            lbb = [Vector(c) for c in obj.bound_box]
            l_mn = Vector((min(v.x for v in lbb), min(v.y for v in lbb), min(v.z for v in lbb)))
            l_mx = Vector((max(v.x for v in lbb), max(v.y for v in lbb), max(v.z for v in lbb)))
            bvh = BVHTree.FromObject(obj, depsgraph)
            entry = (obj.name, bvh, obj.matrix_world.copy(), obj.matrix_world.inverted(), (l_mn, l_mx), False)
            if is_target:
                held_objs.append(entry)
            elif check_environment:
                env_objs.append(entry)

        # Also add opposite hand deformed mesh as an environment obstacle!
        if check_environment:
            opp_bvh = _build_opposite_hand_bvh(eval_mesh, W_hand, cls_other["side_vert_set"])
            if opp_bvh is not None:
                env_objs.append((f"OppositeHand_{other_side.upper()}", opp_bvh, Matrix.Identity(4), Matrix.Identity(4), None, True))

        # Pinch Strength biomechanical thresholds
        allowed_squish_mm = 0.25 + 1.25 * pinch_strength  # 0.25mm (feather) -> 1.50mm (firm)
        touch_band_mm = 1.65                              # inner skin within 1.65mm of surface counts as touching
        clip_limit_mm = allowed_squish_mm + 0.90          # deeper than squish + 0.9mm = real clipping

        per_digit = {}
        active_contacts = []
        hud_touch = []
        hud_clip = []
        failures = []
        max_pen_all_mm = 0.0
        total_holding_N = 0.0
        pad_alignment_ok = True

        for d in hk.ALL_DIGITS:
            min_gap_mm = 999.0
            max_pen_mm = 0.0
            dorsal_clip_mm = 0.0
            touch_count = 0
            touch_area_mm2 = 0.0
            push_sum = Vector((0.0, 0.0, 0.0))

            # 1. Test inner-surface (VOLAR) vertices against held prop(s)
            for (vi, area) in cls["volar"][d]:
                pw = v_pos_w[vi]
                nw = v_nrm_w[vi]
                for (oname, bvh, Wo, Woi, laabb, is_w) in held_objs:
                    sd_m, _hit_p, hit_n = _query_bvh_signed(bvh, pw, Wo, Woi, laabb, is_w)
                    sd_mm = sd_m * 1000.0
                    if sd_mm < min_gap_mm:
                        min_gap_mm = sd_mm
                    pen_mm = max(0.0, -sd_mm)
                    if pen_mm > max_pen_mm:
                        max_pen_mm = pen_mm
                    # Inner surface vertex facing prop surface: nw · (-hit_n) >= 0.20
                    facing = nw.dot(-hit_n)
                    if -clip_limit_mm <= sd_mm <= touch_band_mm and facing >= 0.20:
                        touch_count += 1
                        touch_area_mm2 += area
                        push_sum += (-hit_n) * area
                        if len(hud_touch) < 120:
                            hud_touch.append([round(pw.x, 4), round(pw.y, 4), round(pw.z, 4)])
                    elif pen_mm > clip_limit_mm:
                        if len(hud_clip) < 120:
                            hud_clip.append([round(pw.x, 4), round(pw.y, 4), round(pw.z, 4)])

            # 2. Test NON-VOLAR (nail/back/side) vertices against held prop(s) -> catches bad rotations & clipping!
            for (vi, _area) in cls["dorsal"][d]:
                pw = v_pos_w[vi]
                for (oname, bvh, Wo, Woi, laabb, is_w) in held_objs:
                    sd_m, _hit_p, _hit_n = _query_bvh_signed(bvh, pw, Wo, Woi, laabb, is_w)
                    pen_mm = max(0.0, -sd_m * 1000.0)
                    if pen_mm > dorsal_clip_mm:
                        dorsal_clip_mm = pen_mm
                    if pen_mm > clip_limit_mm and len(hud_clip) < 120:
                        hud_clip.append([round(pw.x, 4), round(pw.y, 4), round(pw.z, 4)])

            worst_d_pen = max(max_pen_mm, dorsal_clip_mm)
            if worst_d_pen > max_pen_all_mm:
                max_pen_all_mm = worst_d_pen

            # Require >= 2 inner vertices (or >= 4 mm^2 area) for a genuine tactile touch
            is_touching = (touch_count >= 2 or touch_area_mm2 >= 4.0) and (worst_d_pen <= clip_limit_mm)
            n_push = push_sum.normalized() if push_sum.length > 1e-6 else Vector((0.0, 0.0, 0.0))

            # Per-digit normal force scaled by pinch_strength & real contact area
            area_factor = min(1.0, touch_area_mm2 / 35.0) if is_touching else 0.0
            digit_force_N = (0.5 + 21.5 * pinch_strength) * area_factor

            if is_touching:
                active_contacts.append((d, n_push, touch_area_mm2, digit_force_N))
                total_holding_N += digit_force_N * mu

            # Compute distal inner volar pad mean normal N_pad in world space
            pad_n_sum = Vector((0.0, 0.0, 0.0))
            for (vi, area) in cls.get("distal_volar", {}).get(d, []):
                pad_n_sum += v_nrm_w[vi] * area
            if pad_n_sum.length <= 1e-6:
                for (vi, area) in cls["volar"][d]:
                    pad_n_sum += v_nrm_w[vi] * area
            n_pad = pad_n_sum.normalized() if pad_n_sum.length > 1e-6 else Vector((0.0, 0.0, 0.0))

            # Pad-Alignment Gate: N_prop = -n_push; soft inner pad must face into prop (dot <= -0.70)
            pad_align_dot = float(n_pad.dot(-n_push)) if (is_touching and n_pad.length > 1e-6 and n_push.length > 1e-6) else 0.0
            pad_aligned = (not is_touching) or (pad_align_dot <= -0.70)
            if is_touching and not pad_aligned:
                pad_alignment_ok = False
                failures.append(
                    f"PAD ORIENTATION FAIL: {d} pressing with side/nail (dot={pad_align_dot:.2f}, need <= -0.70; adjust pronation_roll or wrist roll)"
                )

            per_digit[d] = {
                "touching": is_touching,
                "volar_verts_touching": touch_count,
                "contact_area_mm2": round(touch_area_mm2, 1),
                "min_gap_mm": round(max(0.0, min_gap_mm), 2) if min_gap_mm < 900 else 999.0,
                "max_pen_mm": round(max_pen_mm, 2),
                "dorsal_clip_mm": round(dorsal_clip_mm, 2),
                "push_normal": [round(v, 3) for v in n_push],
                "pad_normal": [round(v, 3) for v in n_pad],
                "pad_align_dot": round(pad_align_dot, 3),
                "pad_aligned": pad_aligned,
                "force_N": round(digit_force_N, 2),
            }

            if worst_d_pen > clip_limit_mm:
                failures.append(f"CLIPPING: {d} penetrates held prop by {worst_d_pen:.1f} mm (limit {clip_limit_mm:.1f} mm)")

        # 3. Full-Scene Environment & Opposite-Hand Collision Check!
        env_hits_by_key = {}
        if check_environment and env_objs:
            # Check all digit vertices + palm/forearm vertices against every nearby non-held object
            test_verts = []
            for d in hk.ALL_DIGITS:
                for (vi, _) in cls["volar"][d][::2]:
                    test_verts.append((vi, f"{d}_{side}"))
                for (vi, _) in cls["dorsal"][d][::2]:
                    test_verts.append((vi, f"{d}_{side}"))
            for (vi, bname) in cls["limb_verts"]:
                test_verts.append((vi, bname))

            for (oname, bvh, Wo, Woi, laabb, is_w) in env_objs:
                for (vi, bname) in test_verts:
                    pw = v_pos_w[vi]
                    sd_m, _hit_p, _hit_n = _query_bvh_signed(bvh, pw, Wo, Woi, laabb, is_w)
                    pen_mm = -sd_m * 1000.0
                    if pen_mm > 1.8:  # genuine collision with surrounding item / opposite hand
                        k = (bname, oname)
                        prev = env_hits_by_key.get(k)
                        if prev is None or pen_mm > prev["penetration_mm"]:
                            env_hits_by_key[k] = {
                                "source_bone": bname,
                                "hit_object": oname,
                                "penetration_mm": round(pen_mm, 2),
                                "hit_point_world": [round(pw.x, 4), round(pw.y, 4), round(pw.z, 4)],
                            }
                        if len(hud_clip) < 160:
                            hud_clip.append([round(pw.x, 4), round(pw.y, 4), round(pw.z, 4)])

        env_collisions = sorted(env_hits_by_key.values(), key=lambda x: -x["penetration_mm"])
        for ec in env_collisions[:5]:
            failures.append(
                f"ENV COLLISION: {ec['source_bone']} clips '{ec['hit_object']}' by {ec['penetration_mm']:.1f} mm"
            )

        # 4. Opposing Force-Closure & Gravity Equilibrium Verdict
        opposing_dot = 1.0
        for i in range(len(active_contacts)):
            for j in range(i + 1, len(active_contacts)):
                dt = float(active_contacts[i][1].dot(active_contacts[j][1]))
                if dt < opposing_dot:
                    opposing_dot = dt

        active_names = [a[0] for a in active_contacts]
        has_upward = any(a[1].z >= 0.35 for a in active_contacts)
        strong_pinch = (opposing_dot <= -0.60) and (len(active_names) >= 2)
        min_force_req = 0.4 if prop_type == "match" else 1.0  # N needed against gravity + strike force

        if not held_objs:
            holds_gravity = False
            failures.append(f"NO HELD PROP: no target mesh found for side '{side}'")
        elif prop_type == "match":
            th_ok = per_digit["thumb"]["touching"]
            ix_ok = per_digit["index"]["touching"]
            if not th_ok:
                failures.append(f"NO THUMB TOUCH: thumb gap={per_digit['thumb']['min_gap_mm']}mm, verts={per_digit['thumb']['volar_verts_touching']}")
            if not ix_ok:
                failures.append(f"NO INDEX TOUCH: index gap={per_digit['index']['min_gap_mm']}mm, verts={per_digit['index']['volar_verts_touching']}")
            if th_ok and ix_ok and opposing_dot > -0.45:
                failures.append(f"WEAK PINCH ANGLE: opposing_dot={opposing_dot:.2f} (need <= -0.45)")
            if th_ok and ix_ok and total_holding_N < min_force_req:
                failures.append(f"LOW PINCH STRENGTH: holding_force={total_holding_N:.2f}N < {min_force_req}N (increase pinch_strength)")
            holds_gravity = th_ok and ix_ok and (opposing_dot <= -0.45) and (total_holding_N >= min_force_req)
        else:
            if not (has_upward or strong_pinch):
                failures.append("GRAVITY FAIL: box needs upward bottom support OR strong opposing pinch (dot <= -0.60)")
            if len(active_names) < 2:
                failures.append(f"INSUFFICIENT CONTACTS: only {len(active_names)} inner-surface contacts ({active_names}), need >= 2")
            if total_holding_N < min_force_req:
                failures.append(f"LOW GRIP FORCE: holding_force={total_holding_N:.2f}N < {min_force_req}N (increase pinch_strength or contact area)")
            holds_gravity = (has_upward or strong_pinch) and (len(active_names) >= 2) and (total_holding_N >= min_force_req)

        passed = holds_gravity and (len(failures) == 0)
        return {
            "passed": passed,
            "side": side,
            "prop_type": prop_type,
            "held_props": [h[0] for h in held_objs],
            "checked_env_objects": [e[0] for e in env_objs],
            "pinch_strength": round(pinch_strength, 2),
            "allowed_squish_mm": round(allowed_squish_mm, 2),
            "holds_under_gravity": holds_gravity,
            "pad_alignment_ok": pad_alignment_ok,
            "holding_force_N": round(total_holding_N, 2),
            "active_contacts": active_names,
            "opposing_dot": round(opposing_dot, 3),
            "max_pen_mm": round(max_pen_all_mm, 2),
            "per_digit": per_digit,
            "environment_collisions": env_collisions,
            "failures": failures,
            "hud_dots": {"touch": hud_touch, "clip": hud_clip},
        }
    finally:
        eval_obj.to_mesh_clear()


def squeeze_fingers_to_surface(rig, side, fingers=None, pinch_strength=0.55, target_prop_name=None, keyframe=False):
    """Curl requested finger(s) smoothly until their real inner-surface vertices touch the held prop
    at the compression depth corresponding to `pinch_strength` (0.0..1.0), stopping before clipping!
    """
    side = side.lower()
    pinch_strength = hk.clamp(float(pinch_strength), 0.0, 1.0)
    fingers = [f.lower() for f in (fingers or ["index", "middle"])]
    scheme = hk.detect_scheme(rig)
    m = hk.get_hand_model(rig, side)
    allowed_squish_mm = 0.25 + 1.25 * pinch_strength
    target_pen_mm = 0.1 + 0.7 * pinch_strength  # desired light skin compression

    results = {}
    for f in fingers:
        if f not in hk.FINGERS:
            continue
        cur = m.capture_pose_from_rig()["fingers"][f]
        sp, mcp, pip, dip = cur["spread"], cur["mcp"], cur["pip"], cur["dip"]
        best_state = (mcp, pip, dip)

        for _step in range(18):
            res = verify_tactile_physics(
                rig, side, pinch_strength=pinch_strength,
                check_environment=False, target_prop_name=target_prop_name,
            )
            fd = res["per_digit"][f]
            if fd["touching"] and fd["max_pen_mm"] >= target_pen_mm * 0.5 and fd["max_pen_mm"] <= allowed_squish_mm:
                best_state = (mcp, pip, dip)
                break
            if fd["max_pen_mm"] > allowed_squish_mm or fd["dorsal_clip_mm"] > allowed_squish_mm:
                # Back off gently
                mcp = max(0.0, mcp - 3.0)
                pip = max(0.0, pip - 4.0)
                dip = max(0.0, dip - 2.0)
            else:
                # Curl gently toward surface
                mcp = min(88.0, mcp + 3.5)
                pip = min(98.0, pip + 4.5)
                dip = min(75.0, dip + 2.5)
            quats = m.finger_quats_anat(f, sp, mcp, pip, dip, spread_ref="closed")
            for idx, dname in enumerate(m.chain[f], start=1):
                bname, is_ctrl = hk.resolve_digit_bone(rig, scheme, f, idx, side)
                if bname:
                    pb = rig.pose.bones[bname]
                    q = quats[idx - 1] if is_ctrl else m.anat_to_deform_quat(dname, quats[idx - 1])
                    hk.set_bone_quat(pb, q, keyframe=keyframe)
            bpy.context.view_layer.update()
            best_state = (mcp, pip, dip)

        results[f] = {"mcp": round(best_state[0], 1), "pip": round(best_state[1], 1), "dip": round(best_state[2], 1)}

    final_res = verify_tactile_physics(
        rig, side, pinch_strength=pinch_strength,
        check_environment=True, target_prop_name=target_prop_name,
    )
    return {"adjusted_fingers": results, "physics": final_res}
