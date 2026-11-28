"""Biomechanical Speed Lock, Euler-Unwrap & Quaternion-Continuity Guard for FP Hand Studio.

Prevents frantic wrist movement, 360-degree Euler wrap-around spins, and impossible
joint velocities across all frames (keyframes + in-betweens).
"""
import math
import bpy


def iter_action_fcurves(act):
    """Yield all FCurves in an Action (supports both legacy Blender 4.x and 5.x layered Actions)."""
    if not act:
        return
    if hasattr(act, "fcurves"):
        for fc in act.fcurves:
            yield fc
    if hasattr(act, "layers"):
        for layer in act.layers:
            for strip in layer.strips:
                for bag in getattr(strip, "channelbags", []):
                    for fc in bag.fcurves:
                        yield fc


def unwrap_action_eulers(act, smooth=True):
    """Unwrap rotation_euler F-Curves (|Δ| <= pi) and enforce quaternion hemisphere continuity.
    Eliminates 360-degree wrap-around spins between keyframes.
    """
    quat_groups = {}
    euler_fixed = 0
    quat_fixed = 0

    for fc in iter_action_fcurves(act):
        dp = fc.data_path or ""
        kps = sorted(fc.keyframe_points, key=lambda k: k.co[0])
        if not kps:
            continue

        if dp.endswith("rotation_euler"):
            prev = kps[0].co[1]
            for kp in kps[1:]:
                val = kp.co[1]
                while val - prev > math.pi:
                    val -= 2.0 * math.pi
                    euler_fixed += 1
                while val - prev < -math.pi:
                    val += 2.0 * math.pi
                    euler_fixed += 1
                if abs(val - kp.co[1]) > 1e-6:
                    kp.co[1] = val
                prev = val
        elif dp.endswith("rotation_quaternion"):
            quat_groups.setdefault(dp, {})[fc.array_index] = kps

        if smooth:
            for kp in kps:
                kp.interpolation = "BEZIER"
                kp.handle_left_type = "AUTO_CLAMPED"
                kp.handle_right_type = "AUTO_CLAMPED"

        fc.update()

    # Hemisphere continuity for quaternion-mode bones (e.g. finger bones)
    for dp, idx_map in quat_groups.items():
        if len(idx_map) != 4:
            continue
        n_keys = min(len(idx_map[i]) for i in range(4))
        if n_keys < 2:
            continue
        prev_q = [idx_map[i][0].co[1] for i in range(4)]
        for k in range(1, n_keys):
            cur_q = [idx_map[i][k].co[1] for i in range(4)]
            dot = sum(prev_q[i] * cur_q[i] for i in range(4))
            if dot < 0.0:
                for i in range(4):
                    cur_q[i] = -cur_q[i]
                    idx_map[i][k].co[1] = cur_q[i]
                quat_fixed += 1
            prev_q = cur_q

    for fc in iter_action_fcurves(act):
        fc.update()

    return {"euler_wraps_fixed": euler_fixed, "quat_flips_fixed": quat_fixed}


def _in_windows(frame, windows):
    if not windows:
        return False
    return any(a <= frame <= b for a, b in windows)


def audit_motion_speed(
    rig,
    f0,
    f1,
    fps=30.0,
    fast_windows=None,
    calm_linear_max=0.45,
    calm_angular_max=180.0,
    calm_finger_max=240.0,
    fast_linear_max=1.20,
    fast_angular_max=320.0,
    fast_finger_max=300.0,
):
    """Evaluate every single frame f0..f1 and enforce human biomechanical speed caps."""
    scene = bpy.context.scene
    W = rig.matrix_world
    dt = 1.0 / float(fps)

    wrist_bones = [b for b in ("hand_l", "hand_r") if b in rig.pose.bones]
    if not wrist_bones:
        wrist_bones = [b for b in ("CTRL_Hand_L", "CTRL_Hand_R") if b in rig.pose.bones]

    finger_bones = []
    for side in ("l", "r"):
        for fname in ("thumb", "index", "middle", "ring", "pinky"):
            for idx in ("01", "02", "03"):
                bn = f"{fname}_{idx}_{side}"
                if bn in rig.pose.bones:
                    finger_bones.append(bn)

    prev_pos = {}
    prev_rot = {}
    prev_frot = {}
    violations = []
    max_lin = 0.0
    max_ang = 0.0
    max_fng = 0.0

    for fr in range(f0, f1 + 1):
        scene.frame_set(fr)
        bpy.context.view_layer.update()
        is_fast = _in_windows(fr, fast_windows)
        lin_cap = fast_linear_max if is_fast else calm_linear_max
        ang_cap = fast_angular_max if is_fast else calm_angular_max
        fng_cap = fast_finger_max if is_fast else calm_finger_max

        for bn in wrist_bones:
            mw = W @ rig.pose.bones[bn].matrix
            pos = mw.translation.copy()
            rot = mw.to_quaternion()
            if bn in prev_pos:
                lin_v = (pos - prev_pos[bn]).length / dt
                r_cmp = -rot if rot.dot(prev_rot[bn]) < 0.0 else rot
                ang_v = math.degrees(r_cmp.rotation_difference(prev_rot[bn]).angle) / dt
                max_lin = max(max_lin, lin_v)
                max_ang = max(max_ang, ang_v)
                if lin_v > lin_cap:
                    violations.append({
                        "frame": fr, "bone": bn, "metric": "linear_m_s",
                        "value": round(lin_v, 3), "cap": lin_cap, "fast": is_fast,
                    })
                if ang_v > ang_cap:
                    violations.append({
                        "frame": fr, "bone": bn, "metric": "angular_deg_s",
                        "value": round(ang_v, 1), "cap": ang_cap, "fast": is_fast,
                    })
            prev_pos[bn] = pos
            prev_rot[bn] = rot

        for bn in finger_bones:
            pb = rig.pose.bones[bn]
            rel_m = pb.parent.matrix.inverted() @ pb.matrix if pb.parent else pb.matrix
            q = rel_m.to_quaternion()
            if bn in prev_frot:
                q_cmp = -q if q.dot(prev_frot[bn]) < 0.0 else q
                fv = math.degrees(q_cmp.rotation_difference(prev_frot[bn]).angle) / dt
                max_fng = max(max_fng, fv)
                if fv > fng_cap:
                    violations.append({
                        "frame": fr, "bone": bn, "metric": "finger_deg_s",
                        "value": round(fv, 1), "cap": fng_cap, "fast": is_fast,
                    })
            prev_frot[bn] = q

    return {
        "passed": len(violations) == 0,
        "frames_checked": (f1 - f0 + 1),
        "max_linear_m_s": round(max_lin, 3),
        "max_angular_deg_s": round(max_ang, 1),
        "max_finger_deg_s": round(max_fng, 1),
        "violations": violations,
    }


def audit_collision_sweep(rig, f0, f1, tp_mod, step=2, r_target_fn=None, l_pen_max=1.2):
    """Run tactile & hand-to-hand collision audit across every `step` frames."""
    scene = bpy.context.scene
    worst_l = 0.0
    sleeve_hits = 0
    hand_hits = 0
    warnings = []

    frames = list(range(f0, f1 + 1, step))
    if frames[-1] != f1:
        frames.append(f1)

    for fr in frames:
        scene.frame_set(fr)
        bpy.context.view_layer.update()
        pl = tp_mod.verify_tactile_physics(rig, "l", prop_type="box", pinch_strength=0.6, check_environment=True)
        target_r = r_target_fn(fr) if r_target_fn else "SM_Match"
        pr = tp_mod.verify_tactile_physics(
            rig, "r", prop_type="box", pinch_strength=0.6, check_environment=True, target_prop_name=target_r
        )
        worst_l = max(worst_l, pl["max_pen_mm"])
        r_sleeve = [e for e in pr["environment_collisions"] if e["hit_object"] == "SM_MatchboxSleeve"]
        r_hand = [
            e for e in pr["environment_collisions"]
            if any(k in e["hit_object"].lower() for k in ("hand", "ruth", "arm"))
        ]
        sleeve_hits += len(r_sleeve)
        hand_hits += len(r_hand)
        if pl["max_pen_mm"] > l_pen_max or r_sleeve or r_hand:
            warnings.append({
                "frame": fr,
                "L_pen_mm": round(pl["max_pen_mm"], 2),
                "R_vs_Sleeve": len(r_sleeve),
                "R_vs_Hand": len(r_hand),
                "details": r_sleeve + r_hand,
            })

    return {
        "passed": (worst_l <= l_pen_max and sleeve_hits == 0 and hand_hits == 0),
        "frames_checked": len(frames),
        "worst_L_pen_mm": round(worst_l, 2),
        "R_vs_Sleeve_hits": sleeve_hits,
        "R_vs_Hand_hits": hand_hits,
        "warnings": warnings,
    }


def audit_prop_motion(prop_obj, f0, f1, fps=30.0, max_lin_cap=0.35, max_ang_cap=120.0):
    """Audit world-space linear & angular velocity of a prop (e.g. SM_MatchboxSleeve) on every frame."""
    scene = bpy.context.scene
    prev_p = None
    prev_q = None
    max_lin = 0.0
    max_ang = 0.0
    violations = []

    for fr in range(f0, f1 + 1):
        scene.frame_set(fr)
        bpy.context.view_layer.update()
        W = prop_obj.matrix_world
        p = W.translation.copy()
        q = W.to_quaternion()
        if prev_p is not None:
            if q.dot(prev_q) < 0.0:
                q.negate()
            lin = (p - prev_p).length * fps
            ang = math.degrees(prev_q.rotation_difference(q).angle) * fps
            max_lin = max(max_lin, lin)
            max_ang = max(max_ang, ang)
            if lin > max_lin_cap:
                violations.append({"frame": fr, "metric": "prop_linear_m_s", "value": round(lin, 3), "cap": max_lin_cap})
            if ang > max_ang_cap:
                violations.append({"frame": fr, "metric": "prop_angular_deg_s", "value": round(ang, 1), "cap": max_ang_cap})
        prev_p = p
        prev_q = q

    return {
        "passed": len(violations) == 0,
        "frames_checked": (f1 - f0 + 1),
        "max_linear_m_s": round(max_lin, 3),
        "max_angular_deg_s": round(max_ang, 1),
        "violations": violations,
    }


def audit_palm_and_wall_penetration(
    rig, sleeve, f0, f1, side="l", step=1, palm_pen_max=1.2, wall_pen_max=0.5, tray=None
):
    """Check deformed palm, thenar, & index-finger skin vertices against SM_MatchboxSleeve & SM_MatchboxTray."""
    scene = bpy.context.scene
    mesh_obj = next((o for o in rig.children if o.type == "MESH"), None)
    if not mesh_obj:
        raise RuntimeError("No child mesh found under rig")
    if tray is None:
        tray = bpy.data.objects.get("SM_MatchboxTray")

    suf = f"_{side.lower()}"
    palm_grp_names = {
        f"hand{suf}", f"def-hand.{side.lower()}",
        f"thumb_01{suf}", f"thumb_02{suf}", f"thumb_03{suf}",
        f"middle_01{suf}", f"middle_02{suf}", f"middle_03{suf}",
        f"ring_01{suf}", f"ring_02{suf}", f"ring_03{suf}",
        f"pinky_01{suf}", f"pinky_02{suf}", f"pinky_03{suf}",
    }
    idx_grp_names = {f"index_01{suf}", f"index_02{suf}", f"index_03{suf}"}

    vgroups = mesh_obj.vertex_groups
    palm_gids = {g.index for g in vgroups if g.name.lower() in palm_grp_names}
    idx_gids = {g.index for g in vgroups if g.name.lower() in idx_grp_names}

    palm_verts = []
    idx_verts = []
    for v in mesh_obj.data.vertices:
        pw = sum(g.weight for g in v.groups if g.group in palm_gids)
        iw = sum(g.weight for g in v.groups if g.group in idx_gids)
        if pw >= 0.45:
            palm_verts.append(v.index)
        if iw >= 0.35:
            idx_verts.append(v.index)

    worst_palm = 0.0
    worst_wall = 0.0
    worst_palm_fr = f0
    worst_wall_fr = f0
    bad_frames = []

    frames = list(range(f0, f1 + 1, step))
    if frames[-1] != f1:
        frames.append(f1)

    for fr in frames:
        scene.frame_set(fr)
        bpy.context.view_layer.update()
        deps = bpy.context.evaluated_depsgraph_get()
        eval_obj = mesh_obj.evaluated_get(deps)
        eval_me = eval_obj.to_mesh()
        W_inv = sleeve.matrix_world.inverted() @ eval_obj.matrix_world
        T_inv = (tray.matrix_world.inverted() @ eval_obj.matrix_world) if tray else None

        fr_palm = 0.0
        for vi in palm_verts:
            co = eval_me.vertices[vi].co
            p = W_inv @ co
            if -0.018 <= p.x <= 0.018 and -0.0275 <= p.y <= 0.0275 and 0.0 <= p.z <= 0.015:
                depth = min(0.018 - abs(p.x), 0.0275 - abs(p.y), p.z, 0.015 - p.z) * 1000.0
                if depth > fr_palm:
                    fr_palm = depth
            if T_inv is not None:
                pt = T_inv @ co
                if -0.0171 <= pt.x <= 0.0171 and -0.0270 <= pt.y <= 0.0270 and 0.0009 <= pt.z <= 0.0141:
                    depth_t = min(0.0171 - abs(pt.x), 0.0270 - abs(pt.y), pt.z - 0.0009, 0.0141 - pt.z) * 1000.0
                    if depth_t > fr_palm:
                        fr_palm = depth_t

        fr_wall = 0.0
        for vi in idx_verts:
            p = W_inv @ eval_me.vertices[vi].co
            if -0.0275 <= p.y <= 0.0275 and -0.0180 <= p.x <= 0.0180 and 0.0 <= p.z <= 0.0150:
                # Inside sleeve OBB: check the 4 cardboard wall slabs (~0.8mm thick)
                if p.z >= 0.0142:
                    fr_wall = max(fr_wall, min((p.z - 0.0142), (0.0150 - p.z)) * 1000.0)
                elif p.z <= 0.0008:
                    fr_wall = max(fr_wall, min((0.0008 - p.z), p.z) * 1000.0)
                if p.x <= -0.0172:
                    fr_wall = max(fr_wall, min((p.x - (-0.0180)), ((-0.0172) - p.x)) * 1000.0)
                elif p.x >= 0.0172:
                    fr_wall = max(fr_wall, min((0.0180 - p.x), (p.x - 0.0172)) * 1000.0)

        eval_obj.to_mesh_clear()

        if fr_palm > worst_palm:
            worst_palm, worst_palm_fr = fr_palm, fr
        if fr_wall > worst_wall:
            worst_wall, worst_wall_fr = fr_wall, fr
        if fr_palm > palm_pen_max or fr_wall > wall_pen_max:
            bad_frames.append({"frame": fr, "palm_pen_mm": round(fr_palm, 2), "wall_pen_mm": round(fr_wall, 2)})

    return {
        "passed": (worst_palm <= palm_pen_max and worst_wall <= wall_pen_max),
        "frames_checked": len(frames),
        "worst_palm_pen_mm": round(worst_palm, 2),
        "worst_palm_frame": worst_palm_fr,
        "worst_wall_pen_mm": round(worst_wall, 2),
        "worst_wall_frame": worst_wall_fr,
        "bad_frames": bad_frames,
    }
