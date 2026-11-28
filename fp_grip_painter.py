"""Interactive Paint-to-Grip Surface Contact System for FP Hand Studio.

Allows an artist (via 3D Viewport raycast brush) or AI (via MCP) to paint target grip zones
directly onto any prop mesh, assign which hand surface should hold each zone
(Thumb Pad, Index Pad, Middle Pad, Ring Pad, Pinky Pad), visualize them as color-coded
glowing patches in 3D, and 1-click solve the hand's wrist + fingers onto those painted zones.
"""
import json
import math
import bpy
from mathutils import Vector, Matrix
from mathutils.bvhtree import BVHTree
from bpy_extras import view3d_utils
import gpu
from gpu_extras.batch import batch_for_shader
import hand_kinematics as hk
import tactile_physics as tp

SURFACE_COLORS = {
    "thumb":  (1.00, 0.52, 0.10, 0.95),  # Orange
    "index":  (0.95, 0.22, 0.22, 0.95),  # Red
    "middle": (0.20, 0.92, 0.35, 0.95),  # Green
    "ring":   (0.22, 0.55, 1.00, 0.95),  # Blue
    "pinky":  (0.75, 0.30, 0.98, 0.95),  # Purple
}

PROP_KEY = "fphs_grip_zones"


def get_prop_zones(obj):
    if not obj or PROP_KEY not in obj:
        return []
    try:
        return json.loads(obj[PROP_KEY])
    except Exception:
        return []


def set_prop_zones(obj, zones):
    obj[PROP_KEY] = json.dumps(zones)


def clear_prop_zones(obj, side=None, surface=None):
    if not obj:
        return 0
    zones = get_prop_zones(obj)
    if side is None and surface is None:
        n = len(zones)
        set_prop_zones(obj, [])
        return n
    kept = [
        z for z in zones
        if not ((side is None or z["side"] == side) and (surface is None or z["surface"] == surface))
    ]
    removed = len(zones) - len(kept)
    set_prop_zones(obj, kept)
    return removed


def add_painted_point(obj, side, surface, local_pt, local_norm):
    """Append a painted surface contact point in prop-local space and update zone center/normal."""
    side = side.lower()
    surface = surface.lower()
    zones = get_prop_zones(obj)
    target = None
    for z in zones:
        if z["side"] == side and z["surface"] == surface:
            target = z
            break
    if target is None:
        target = {
            "side": side,
            "surface": surface,
            "local_points": [],
            "local_normals": [],
            "local_center": [0.0, 0.0, 0.0],
            "local_normal": [0.0, 0.0, 1.0],
        }
        zones.append(target)

    p_list = [round(float(v), 5) for v in local_pt]
    n_list = [round(float(v), 5) for v in local_norm.normalized()]
    # Deduplicate points closer than 1.5 mm
    if not any((Vector(p) - Vector(p_list)).length < 0.0015 for p in target["local_points"]):
        target["local_points"].append(p_list)
        target["local_normals"].append(n_list)
        if len(target["local_points"]) > 64:
            target["local_points"] = target["local_points"][-64:]
            target["local_normals"] = target["local_normals"][-64:]

    pts = [Vector(p) for p in target["local_points"]]
    nrms = [Vector(n) for n in target["local_normals"]]
    c = sum(pts, Vector()) / len(pts)
    n_avg = sum(nrms, Vector())
    n_avg = n_avg.normalized() if n_avg.length > 1e-6 else Vector((0, 0, 1))
    target["local_center"] = [round(v, 5) for v in c]
    target["local_normal"] = [round(v, 5) for v in n_avg]
    set_prop_zones(obj, zones)
    return target


def paint_zone_by_side(obj, side, surface, face_side="left", world_point=None):
    """Programmatically paint a grip zone on `obj` (for MCP / AI workflows).
    `face_side` can be 'left', 'right', 'top', 'bottom', 'front', 'back' in camera/world directions,
    or pass an explicit `world_point` [x, y, z] which snaps to the nearest surface triangle!
    """
    depsgraph = bpy.context.evaluated_depsgraph_get()
    bvh = BVHTree.FromObject(obj, depsgraph)
    W = obj.matrix_world
    W_inv = W.inverted()
    N3_inv = W.to_3x3().inverted()

    bb_w = [W @ Vector(c) for c in obj.bound_box]
    c_w = sum(bb_w, Vector()) / 8.0
    rad = max((p - c_w).length for p in bb_w) + 0.05

    if world_point is not None:
        pt_l = W_inv @ Vector(world_point)
        loc_l, norm_l, _idx, _dist = bvh.find_nearest(pt_l)
        if loc_l is None:
            raise RuntimeError(f"Could not find surface on '{obj.name}'.")
        clear_prop_zones(obj, side=side, surface=surface)
        z = add_painted_point(obj, side, surface, loc_l, norm_l)
        return z

    # Raycast from outside the prop toward center along requested camera/world direction
    cam = bpy.context.scene.camera or bpy.data.objects.get("FP_Camera")
    if cam:
        cm3 = cam.matrix_world.to_3x3()
        fwd = (cm3 @ Vector((0, 0, -1))).normalized()
        right = (cm3 @ Vector((1, 0, 0))).normalized()
        up = (cm3 @ Vector((0, 1, 0))).normalized()
    else:
        fwd, right, up = Vector((0, -1, 0)), Vector((-1, 0, 0)), Vector((0, 0, 1))

    dir_map = {
        "left": -right,
        "right": right,
        "top": up,
        "bottom": -up,
        "front": -fwd,
        "back": fwd,
    }
    out_dir = dir_map.get(str(face_side).lower(), -right)
    ray_orig_w = c_w + out_dir * rad
    ray_dir_w = -out_dir

    orig_l = W_inv @ ray_orig_w
    dir_l = (N3_inv @ ray_dir_w).normalized()
    loc_l, norm_l, _idx, _dist = bvh.ray_cast(orig_l, dir_l)
    if loc_l is None:
        loc_l, norm_l, _idx, _dist = bvh.find_nearest(W_inv @ (c_w + out_dir * (rad * 0.5)))
    if loc_l is None:
        raise RuntimeError(f"Raycast missed prop '{obj.name}'.")

    clear_prop_zones(obj, side=side, surface=surface)
    z = add_painted_point(obj, side, surface, loc_l, norm_l)
    return z


def raycast_paint_from_mouse(context, event, side, surface):
    """Raycast from mouse cursor in 3D viewport onto visible prop meshes and paint a point."""
    region = context.region
    rv3d = context.region_data
    coord = (event.mouse_region_x, event.mouse_region_y)
    ray_orig_w = view3d_utils.region_2d_to_origin_3d(region, rv3d, coord)
    ray_dir_w = view3d_utils.region_2d_to_vector_3d(region, rv3d, coord).normalized()

    depsgraph = context.evaluated_depsgraph_get()
    rig = None
    for o in bpy.data.objects:
        if o.type == "ARMATURE":
            rig = o
            break
    rig_mesh = tp.find_rig_mesh(rig) if rig else None

    best_hit = None
    for obj in context.view_layer.objects:
        if obj.type != "MESH" or obj == rig_mesh or obj.hide_viewport or obj.hide_get():
            continue
        if obj.name.startswith("WGT_"):
            continue
        W = obj.matrix_world
        W_inv = W.inverted()
        orig_l = W_inv @ ray_orig_w
        dir_l = (W_inv.to_3x3() @ ray_dir_w).normalized()
        bvh = BVHTree.FromObject(obj, depsgraph)
        loc_l, norm_l, _idx, dist_l = bvh.ray_cast(orig_l, dir_l)
        if loc_l is not None:
            hit_w = W @ loc_l
            dist_w = (hit_w - ray_orig_w).length
            if best_hit is None or dist_w < best_hit[0]:
                best_hit = (dist_w, obj, loc_l, norm_l)

    if best_hit is None:
        return None, None
    _, hit_obj, loc_l, norm_l = best_hit
    zone = add_painted_point(hit_obj, side, surface, loc_l, norm_l)
    return hit_obj, zone


def draw_painted_zones_3d():
    """Draw color-coded glowing painted grip zones & outward normal indicators in 3D view."""
    shader = gpu.shader.from_builtin("UNIFORM_COLOR")
    gpu.state.blend_set("ALPHA")
    gpu.state.depth_test_set("NONE")

    for obj in bpy.data.objects:
        if obj.type != "MESH" or obj.hide_viewport or PROP_KEY not in obj:
            continue
        zones = get_prop_zones(obj)
        if not zones:
            continue
        W = obj.matrix_world
        N3 = W.to_3x3().inverted().transposed()
        for z in zones:
            col = SURFACE_COLORS.get(z["surface"], (1.0, 1.0, 1.0, 0.9))
            pts_w = [W @ Vector(p) for p in z.get("local_points", [])]
            c_w = W @ Vector(z["local_center"])
            n_w = (N3 @ Vector(z["local_normal"])).normalized()
            if pts_w:
                gpu.state.point_size_set(9.0)
                shader.bind()
                shader.uniform_float("color", col)
                batch = batch_for_shader(shader, "POINTS", {"pos": pts_w})
                batch.draw(shader)
                gpu.state.point_size_set(1.0)
            # Draw outward normal stem (1.2 cm) from painted zone center
            gpu.state.line_width_set(2.5)
            shader.bind()
            shader.uniform_float("color", col)
            batch_l = batch_for_shader(shader, "LINE_STRIP", {"pos": [c_w, c_w + n_w * 0.012]})
            batch_l.draw(shader)
            gpu.state.line_width_set(1.0)

    gpu.state.depth_test_set("LESS_EQUAL")
    gpu.state.blend_set("NONE")


def solve_painted_grip(rig, side, prop_obj, grip_type=None, keyframe=True):
    """Solve wrist + painted fingers on `side` to grip the painted zones on `prop_obj`."""
    side = side.lower()
    S = side.upper()
    if grip_type not in tp.gl.GRIP_TYPES:
        raise ValueError(f"grip_type is required and must be one of {tp.gl.GRIP_TYPES}.")
    zones = [z for z in get_prop_zones(prop_obj) if z["side"] == side and z["surface"] in hk.ALL_DIGITS]
    if not zones:
        raise RuntimeError(f"No painted grip zones found on '{prop_obj.name}' for side '{side.upper()}'.")

    W = prop_obj.matrix_world
    N3 = W.to_3x3().inverted().transposed()
    targets = {}
    for z in zones:
        c_w = W @ Vector(z["local_center"])
        n_w = (N3 @ Vector(z["local_normal"])).normalized()
        targets[z["surface"]] = (c_w, n_w)

    scheme = hk.detect_scheme(rig)
    m = hk.get_hand_model(rig, side)
    pb_ctrl = rig.pose.bones.get(f"CTRL_Hand_{S}")

    # 1. Translate wrist (damped closed-loop) so average of painted digit pads lands on average of painted zone centers
    painted_digits = [d for d in hk.ALL_DIGITS if d in targets]
    if pb_ctrl and painted_digits:
        avg_target = sum((targets[d][0] for d in painted_digits), Vector()) / len(painted_digits)
        for _ in range(6):
            fk_w, _ = m.fk_from_live_rig(use_world=True)
            avg_pad = sum((fk_w["pad_p"][d] for d in painted_digits), Vector()) / len(painted_digits)
            err = avg_target - avg_pad
            if err.length < 0.0008:
                break
            cur_w = rig.matrix_world @ pb_ctrl.matrix
            cur_w.translation += err * 0.55
            pb_ctrl.matrix = rig.matrix_world.inverted() @ cur_w
            pb_ctrl.scale = (1.0, 1.0, 1.0)
            bpy.context.view_layer.update()
        if keyframe:  # the moved wrist must be keyed too, or the next frame change drops it
            pb_ctrl.keyframe_insert(data_path="location")
            rot_path = "rotation_quaternion" if pb_ctrl.rotation_mode == "QUATERNION" else "rotation_euler"
            pb_ctrl.keyframe_insert(data_path=rot_path)

    # 2. Solve each painted non-thumb finger (curl/splay search toward its painted (c_w, n_w))
    for f in hk.FINGERS:
        if f not in targets:
            continue
        tgt_p, tgt_n = targets[f]
        cur = m.capture_pose_from_rig()["fingers"][f]
        best = None
        for mcp in (18.0, 32.0, 46.0, 60.0):
            for pip in (32.0, 48.0, 64.0):
                for sp in (cur["spread"] - 8.0, cur["spread"], cur["spread"] + 8.0):
                    dip = hk.clamp(pip * 0.55, 8.0, 55.0)
                    quats = m.finger_quats_anat(f, sp, mcp, pip, dip, spread_ref="closed")
                    for idx, dname in enumerate(m.chain[f], start=1):
                        bname, is_ctrl = hk.resolve_digit_bone(rig, scheme, f, idx, side)
                        if bname:
                            pb = rig.pose.bones[bname]
                            q = quats[idx - 1] if is_ctrl else m.anat_to_deform_quat(dname, quats[idx - 1])
                            hk.set_bone_quat(pb, q, keyframe=False)
                    bpy.context.view_layer.update()
                    fk_w, _ = m.fk_from_live_rig(use_world=True)
                    pad_p = fk_w["pad_p"][f]
                    pad_n = fk_w["pad_n"][f]
                    dist_mm = (pad_p - tgt_p).length * 1000.0
                    align = pad_n.dot(-tgt_n)
                    score = -dist_mm * 2.0 + align * 8.0
                    if best is None or score > best[0]:
                        best = (score, sp, mcp, pip, dip)
        _, b_sp, b_mcp, b_pip, b_dip = best
        quats = m.finger_quats_anat(f, b_sp, b_mcp, b_pip, b_dip, spread_ref="closed")
        for idx, dname in enumerate(m.chain[f], start=1):
            bname, is_ctrl = hk.resolve_digit_bone(rig, scheme, f, idx, side)
            if bname:
                pb = rig.pose.bones[bname]
                q = quats[idx - 1] if is_ctrl else m.anat_to_deform_quat(dname, quats[idx - 1])
                hk.set_bone_quat(pb, q, keyframe=keyframe)
        bpy.context.view_layer.update()

    # 3. Solve painted Thumb toward its painted (c_w, n_w) using HandModel.solve_thumb_to_target!
    if "thumb" in targets:
        tgt_p, tgt_n = targets["thumb"]
        _, anat_cur = m.fk_from_live_rig(use_world=False)
        hand_m_w = rig.matrix_world @ rig.pose.bones[m.hand_bone].matrix
        params, _metrics = m.solve_thumb_to_target(
            tgt_p + tgt_n * 0.0005, -tgt_n, anat_cur, hand_matrix=hand_m_w
        )
        q_th = m.thumb_quats_anat(
            params["palmar_abd"], params["opp_adduct"], params["pronation_roll"], params["mcp"], params["ip"]
        )
        for idx, dname in enumerate(m.chain["thumb"], start=1):
            bname, is_ctrl = hk.resolve_digit_bone(rig, scheme, "thumb", idx, side)
            if bname:
                pb = rig.pose.bones[bname]
                q = q_th[idx - 1] if is_ctrl else m.anat_to_deform_quat(dname, q_th[idx - 1])
                hk.set_bone_quat(pb, q, keyframe=keyframe)
        bpy.context.view_layer.update()

    # 4. Skin contact and clipping check
    phys = tp.verify_tactile_physics(
        rig, side, grip_type=grip_type, check_environment=True, target_prop_name=prop_obj.name
    )
    return {
        "side": side,
        "prop": prop_obj.name,
        "solved_surfaces": list(targets.keys()),
        "physics": phys,
    }
