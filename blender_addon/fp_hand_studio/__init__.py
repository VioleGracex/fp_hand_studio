bl_info = {
    "name": "FP Hand Studio",
    "author": "Ouiki",
    "version": (2, 3, 9),
    "blender": (5, 0, 0),
    "location": "View3D > Sidebar (N) > FP Hand Studio",
    "description": "Contact-solved 20-pose hand library, right-click per-finger presets, live Snap Thumb to Pinch, Interactive Collision Guard (blocks overlap & guides which finger to move), clamped wrist sliders, Unity gizmos, and 1-click UE5 FBX bake & export.",
    "category": "Animation",
}

import bpy
import blf
import gpu
from gpu_extras.batch import batch_for_shader
import os
import sys
import json
import math
import socket
import threading
import queue
import tempfile
from mathutils import Vector, Euler, Matrix, Quaternion



def _resolve_studio_dir():
    """The folder holding the shared modules: env var, the repo around this file, or studio_dir.txt."""
    here = os.path.dirname(os.path.abspath(__file__))
    candidates = [os.environ.get("FPHS_STUDIO_DIR", ""), os.path.dirname(os.path.dirname(here))]
    pointer = os.path.join(here, "studio_dir.txt")  # written by install_addon.py
    if os.path.isfile(pointer):
        with open(pointer, "r", encoding="utf-8") as fh:
            candidates.append(fh.read().strip())
    for path in candidates:
        if path and os.path.isfile(os.path.join(path, "hand_kinematics.py")):
            return path
    raise ImportError(
        "FP Hand Studio: shared modules not found. Run install_addon.py from the repo, "
        "or set FPHS_STUDIO_DIR to the fp_hand_studio folder."
    )


STUDIO_DIR = _resolve_studio_dir()
DEFAULT_LIBRARY_PATH = os.path.join(STUDIO_DIR, "hand_poses_library.json")

# Load shared hand_kinematics (local copy inside addon folder OR shared STUDIO_DIR)
for _p in (os.path.dirname(__file__), STUDIO_DIR):
    if _p and _p not in sys.path:
        sys.path.insert(0, _p)
import hand_kinematics as hk
import tactile_physics as tp
import fp_camera_rig as fcam
import fp_grip_painter as gp
import render_pose_thumbnails as rthumb
import bpy.utils.previews

# Global state for Collision Guard, Tactile Vertex HUD, Pose Gallery Previews & Viewport Draw
_UPDATING_SLIDERS = False
_GUARD_BUSY = False
_LAST_SAFE_QUATS = {}    # (rig_name, bone_name) -> Quaternion
_COLLISION_ALERT = None  # dict or None: {hint, blocker, blocker_bone, point_world, overlap_mm}
_TACTILE_DOTS = {"touch": [], "clip": []}
_PAINT_MODE_ACTIVE = False
_PREVIEW_COLL = None
_DRAW_HANDLE_2D = None


def _get_pose_icon_id(pose_name):
    global _PREVIEW_COLL
    if _PREVIEW_COLL is None:
        _PREVIEW_COLL = bpy.utils.previews.new()
    slug = rthumb.pose_slug(pose_name)
    if slug not in _PREVIEW_COLL:
        img_path = os.path.join(rthumb.THUMB_DIR, f"{slug}.png")
        if os.path.isfile(img_path):
            _PREVIEW_COLL.load(slug, img_path, "IMAGE")
    return _PREVIEW_COLL[slug].icon_id if slug in _PREVIEW_COLL else 0
_DRAW_HANDLE_3D = None
_MCP_PORT = 9877
_MCP_SERVER_SOCK = None
_MCP_STOP_EVENT = None
_MCP_QUEUE = queue.Queue()


def get_library_path():
    scene = getattr(bpy.context, "scene", None)
    if scene:
        sp = scene.get("fp_hand_library_path", "")
        if sp and os.path.exists(sp):
            return sp
    if os.path.exists(DEFAULT_LIBRARY_PATH):
        return DEFAULT_LIBRARY_PATH
    return os.path.join(os.path.dirname(__file__), "hand_poses_library.json")


def load_library():
    path = get_library_path()
    if not os.path.exists(path):
        return {"version": 3, "poses": {}}
    with open(path, "r", encoding="utf-8") as f:
        return json.load(f)


def save_library(data):
    path = get_library_path()
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w", encoding="utf-8") as f:
        json.dump(data, f, indent=2)


def get_active_rig(context):
    obj = context.active_object
    if obj and obj.type == "ARMATURE":
        return obj
    for o in context.scene.objects:
        if o.type == "ARMATURE":
            return o
    return None


def detect_scheme(rig):
    return hk.detect_scheme(rig)


def measure_hand_frame(rig, scheme, side):
    m = hk.get_hand_model(rig, side)
    return m.F_arm, m.S_arm, m.P_arm


def _rig_tag(rig):
    # Only engage SK_RuthArmsMH overrides for Ruth rigs (never other UE5 rigs like CleanerArms_Rig!)
    if rig and "ruth" in rig.name.lower() and "hand_l" in rig.data.bones and "thumb_03_l" in rig.data.bones:
        return "SK_RuthArmsMH"
    return None


def _true_arm_length(rig, side):
    """Joint-to-joint rest arm length in world meters (immune to disconnected FBX stub tails)."""
    bones = rig.data.bones
    ub = bones.get(f"upperarm_{side}")
    lb = bones.get(f"lowerarm_{side}")
    hb = bones.get(f"hand_{side}")
    if ub and lb and hb:
        w = rig.matrix_world
        return ((w @ lb.head_local) - (w @ ub.head_local)).length + ((w @ hb.head_local) - (w @ lb.head_local)).length
    return 0.55


def apply_pose_to_hand(rig, pose_dict, side, blend=1.0, keyframe=False, digits=None):
    global _GUARD_BUSY, _COLLISION_ALERT
    _GUARD_BUSY = True
    try:
        scheme = hk.detect_scheme(rig)
        if not scheme:
            return False, "No recognized hand bone naming scheme found."
        m = hk.get_hand_model(rig, side)
        anat_quats = m.pose_dict_to_anat_quats(pose_dict, rig_tag=_rig_tag(rig))
        for d in (digits or hk.ALL_DIGITS):
            for idx, dname in enumerate(m.chain[d], start=1):
                bname, is_ctrl = hk.resolve_digit_bone(rig, scheme, d, idx, side)
                if not bname:
                    continue
                pb = rig.pose.bones[bname]
                tgt_q = anat_quats[d][idx - 1] if is_ctrl else m.anat_to_deform_quat(dname, anat_quats[d][idx - 1])
                if blend < 0.999:
                    cur_q = hk.get_bone_quat(pb)
                    if cur_q.dot(tgt_q) < 0.0:
                        tgt_q = -tgt_q
                    final_q = cur_q.slerp(tgt_q, blend).normalized()
                else:
                    final_q = tgt_q
                hk.set_bone_quat(pb, final_q, keyframe=keyframe)
                _LAST_SAFE_QUATS[(rig.name, bname)] = final_q.copy()
        _COLLISION_ALERT = None
        return True, "OK"
    finally:
        _GUARD_BUSY = False


def capture_pose_from_hand(rig, side):
    scheme = hk.detect_scheme(rig)
    if not scheme:
        return None
    m = hk.get_hand_model(rig, side)
    out = m.capture_pose_from_rig()
    out["category"] = "Custom"
    return out


def _is_arm_or_hand_bone(name):
    low = name.lower()
    return any(k in low for k in ("hand", "arm", "clavicle", "metacarp", "thumb", "index", "middle", "ring_", "pinky"))


def prop_meshes_on_bones(rig):
    """Meshes parented to a non-arm bone of this rig: the held props, whatever the game calls them."""
    return [
        o for o in bpy.data.objects
        if o.type == "MESH" and o.parent == rig and o.parent_type == "BONE"
        and not o.name.startswith("WGT_") and not _is_arm_or_hand_bone(o.parent_bone)
    ]


def prop_bone_names(rig):
    """Prop bones: those carrying a prop mesh, plus any the rig builder listed from the game config."""
    names = {o.parent_bone for o in prop_meshes_on_bones(rig)}
    scene = getattr(bpy.context, "scene", None)
    if scene and scene.get("fphs_prop_bones"):
        names.update(json.loads(scene["fphs_prop_bones"]))
    return sorted(n for n in names if n in rig.pose.bones)


def get_control_bones(rig):
    """Return user-facing control bones (wrists, elbows, props, and digit controls — never hidden offsets)."""
    out = []
    ctrl_digits = {hk.ctrl_digit_name(d, i, s) for d in hk.ALL_DIGITS for i in (1, 2, 3) for s in ("l", "r")}
    has_ctrl_digits = any(n in rig.pose.bones for n in ctrl_digits)
    props = set(prop_bone_names(rig))
    for pb in rig.pose.bones:
        n = pb.name
        if n.startswith(("CTRL_Wrist_Limit_", "CTRL_Hand_Offset_")) or "_Offset_" in n:
            continue
        if n.startswith(("CTRL_Hand_", "CTRL_Elbow_", "CTRL_Bicep_")) or n in props:
            out.append(pb)
        elif has_ctrl_digits and n in ctrl_digits:
            out.append(pb)
        elif not has_ctrl_digits and any(n.startswith(p) for p in ("thumb_", "index_", "middle_", "ring_", "pinky_", "f_thumb", "f_index", "f_middle", "f_ring", "f_pinky")):
            out.append(pb)
    return out if out else list(rig.pose.bones)


def key_all_controls(rig, frame):
    bones = get_control_bones(rig)
    for pb in bones:
        if not all(pb.lock_location):
            pb.keyframe_insert(data_path="location", frame=frame)
        if pb.rotation_mode == "QUATERNION":
            pb.keyframe_insert(data_path="rotation_quaternion", frame=frame)
        else:
            pb.keyframe_insert(data_path="rotation_euler", frame=frame)
    return len(bones)


# ------------------------------------------------------------------ Single-Finger Right-Click Presets (9 items)
# Per-digit biomechanical curves (all strictly inside AAOS hand_limits.py, using CLOSED_ALPHA!)
FINGER_PRESETS = {
    "STRAIGHT": {
        "label": "Straight / Open (0%)",
        "spread_ref": "rest",
        "fingers": {"index": (0, 0, 0, 0), "middle": (0, 0, 0, 0), "ring": (0, 0, 0, 0), "pinky": (0, 0, 0, 0)},
        "thumb": (0.0, 0.0, 0.0, 0.0, 0.0),
    },
    "RELAXED": {
        "label": "Relaxed Curve (25%)",
        "spread_ref": "closed",
        "fingers": {"index": (1, 20, 26, 14), "middle": (1, 26, 33, 18), "ring": (2, 32, 41, 22), "pinky": (3, 38, 47, 24)},
        "thumb": (12.0, 16.0, 16.0, 12.0, 10.0),
    },
    "HOLD": {
        "label": "Hold / Cradle (50%)",
        "spread_ref": "closed",
        "fingers": {"index": (0, 42, 48, 26), "middle": (0, 46, 52, 28), "ring": (0, 50, 56, 30), "pinky": (0, 54, 60, 32)},
        "thumb": (12.0, 24.0, 28.0, 16.0, 14.0),
    },
    "PINCH": {
        "label": "Pinch Arch (Tip-to-Pad)",
        "spread_ref": "closed",
        "fingers": {"index": (-3, 42, 54, 42), "middle": (0, 46, 56, 40), "ring": (0, 52, 60, 38), "pinky": (0, 58, 62, 36)},
        "thumb": (16.0, 22.0, 36.0, 18.0, 26.0),
        "auto_snap_if_pair": True,
    },
    "GRIP": {
        "label": "Handle Grip (75%)",
        "spread_ref": "closed",
        "fingers": {"index": (0, 58, 68, 42), "middle": (0, 62, 72, 46), "ring": (0, 66, 76, 48), "pinky": (0, 70, 78, 50)},
        "thumb": (18.0, 30.0, 40.0, 24.0, 28.0),
    },
    "HOOK": {
        "label": "Hook Curl (PIP/DIP Ledge)",
        "spread_ref": "closed",
        "fingers": {"index": (0, 18, 80, 54), "middle": (0, 20, 82, 56), "ring": (0, 22, 84, 58), "pinky": (0, 24, 84, 58)},
        "thumb": (6.0, 16.0, 14.0, 10.0, 8.0),
    },
    "CLENCH": {
        "label": "Tight Clench / Fist (95%)",
        "spread_ref": "closed",
        "fingers": {"index": (0, 80, 90, 62), "middle": (0, 82, 92, 64), "ring": (0, 84, 92, 66), "pinky": (0, 84, 92, 66)},
        "thumb": (26.0, 28.0, 42.0, 32.0, 42.0),
    },
    "SPREAD_OUT": {
        "label": "Spread Out (Abduct)",
        "spread_only": "out",
    },
    "SPREAD_IN": {
        "label": "Close Together (Adduct)",
        "spread_only": "in",
    },
}


def detect_selected_fingers(context):
    found = set()
    bones = list(context.selected_pose_bones or [])
    if context.active_pose_bone and context.active_pose_bone not in bones:
        bones.append(context.active_pose_bone)
    for pb in bones:
        low = pb.name.lower()
        side = hk.side_from_name(pb.name)
        for fname in hk.ALL_DIGITS:
            if fname in low:
                found.add((side, fname))
                break
    return sorted(found)


def _apply_anat_to_single_digit(rig, m, scheme, side, digit, quats_3, keyframe=False):
    for idx, dname in enumerate(m.chain[digit], start=1):
        bname, is_ctrl = hk.resolve_digit_bone(rig, scheme, digit, idx, side)
        if not bname:
            continue
        pb = rig.pose.bones[bname]
        q = quats_3[idx - 1] if is_ctrl else m.anat_to_deform_quat(dname, quats_3[idx - 1])
        hk.set_bone_quat(pb, q, keyframe=keyframe)
        _LAST_SAFE_QUATS[(rig.name, bname)] = q.copy()


def apply_preset_to_single_finger(rig, side, fname, preset_key, keyframe=False):
    global _GUARD_BUSY
    _GUARD_BUSY = True
    try:
        scheme = hk.detect_scheme(rig)
        if not scheme:
            return False
        m = hk.get_hand_model(rig, side)
        pdata = FINGER_PRESETS.get(preset_key)
        if not pdata:
            return False

        if "spread_only" in pdata:
            mode = pdata["spread_only"]
            cur = m.capture_pose_from_rig()
            if fname == "thumb":
                td = cur["thumb"]
                if mode == "out":
                    quats = m.thumb_quats_anat(-22.0, 10.0, 10.0, td["mcp"], td["ip"])
                else:
                    quats = m.thumb_quats_anat(10.0, 14.0, 12.0, td["mcp"], td["ip"])
                _apply_anat_to_single_digit(rig, m, scheme, side, "thumb", quats, keyframe=keyframe)
            else:
                fd = cur["fingers"][fname]
                if mode == "out":
                    fan = {"index": -14.0, "middle": 0.0, "ring": 12.0, "pinky": 16.0}[fname]
                    quats = m.finger_quats_anat(fname, fan, fd["mcp"], fd["pip"], fd["dip"], spread_ref="closed")
                else:
                    quats = m.finger_quats_anat(fname, 0.0, fd["mcp"], fd["pip"], fd["dip"], spread_ref="closed")
                _apply_anat_to_single_digit(rig, m, scheme, side, fname, quats, keyframe=keyframe)
            return True

        if fname == "thumb":
            quats = m.thumb_quats_anat(*pdata["thumb"])
            _apply_anat_to_single_digit(rig, m, scheme, side, "thumb", quats, keyframe=keyframe)
        else:
            sp, mcp, pip, dip = pdata["fingers"][fname]
            quats = m.finger_quats_anat(fname, sp, mcp, pip, dip, spread_ref=pdata.get("spread_ref", "closed"))
            _apply_anat_to_single_digit(rig, m, scheme, side, fname, quats, keyframe=keyframe)
        return True
    finally:
        _GUARD_BUSY = False


# ------------------------------------------------------------------ Interactive Collision Guard + 3D/2D Viewport HUD
def _collect_prop_obbs(rig, side):
    """World-space boxes of the visible held props, for the optional Collision Guard."""
    props_out = []
    for obj in prop_meshes_on_bones(rig):
        if obj.hide_viewport:
            continue
        bb = [Vector(c) for c in obj.bound_box]
        mn = Vector((min(v.x for v in bb), min(v.y for v in bb), min(v.z for v in bb)))
        mx = Vector((max(v.x for v in bb), max(v.y for v in bb), max(v.z for v in bb)))
        c_loc = (mn + mx) * 0.5
        half = ((mx.x - mn.x) * 0.5, (mx.y - mn.y) * 0.5, (mx.z - mn.z) * 0.5)
        W = obj.matrix_world
        m3 = W.to_3x3()
        axes = (
            (m3 @ Vector((1, 0, 0))).normalized(),
            (m3 @ Vector((0, 1, 0))).normalized(),
            (m3 @ Vector((0, 0, 1))).normalized(),
        )
        props_out.append((obj.name, (W @ c_loc, axes, half)))
    return props_out


PROP_SOFT_PRESS_M = 0.0012  # same soft-press allowance the box test uses


def _digit_vs_prop_mesh(fk, prop_names, moving_digit=None):
    """Finger capsules against the props' real triangles (signed BVH distance), not their bounding boxes.

    One measure for the gate, the squeeze and the grip check: tactile_physics.digit_capsules_vs_mesh (2.3.0 patch)."""
    import tactile_physics as tp
    return tp.digit_capsules_vs_mesh(fk, prop_names, moving_digit, PROP_SOFT_PRESS_M)


def _hand_overlap(m, fk, prop_obbs, moving_digit=None, margin=0.0003):
    """Worst overlap of one hand: digit-digit / palm capsules, and props tested on their real mesh.

    Boxes stay as the cheap broad phase: only a prop whose box is touched gets the mesh test."""
    ov, hit = m.check_collisions(fk, moving_digit=moving_digit, prop_obbs=prop_obbs, margin=margin)
    names = {n for n, _ in (prop_obbs or [])}
    if not hit or hit["blocker"] not in names:
        return ov, hit
    self_ov, self_hit = m.check_collisions(fk, moving_digit=moving_digit, prop_obbs=[], margin=margin)
    mesh_ov, mesh_hit = _digit_vs_prop_mesh(fk, sorted(names), moving_digit)
    return (mesh_ov, mesh_hit) if mesh_ov > self_ov else (self_ov, self_hit)


def _blocker_to_bone_name(rig, scheme, side, blocker_label):
    for obj in prop_meshes_on_bones(rig):
        if obj.name.lower() == blocker_label.lower():
            return obj.parent_bone
    low = blocker_label.lower()
    for d in hk.ALL_DIGITS:
        if low == d:
            bname, _ = hk.resolve_digit_bone(rig, scheme, d, 1, side)
            return bname
    return None


def run_collision_guard_step(rig, active_pb, mode="BLOCK", include_props=True):
    """Testable single-step collision check & SLERP binary-search contact stop.
    Returns hit dict if collision detected, else None.
    """
    global _COLLISION_ALERT
    scheme = hk.detect_scheme(rig)
    if not scheme or not active_pb:
        return None
    low = active_pb.name.lower()
    moving_digit = next((d for d in hk.ALL_DIGITS if d in low), None)
    if not moving_digit:
        return None
    side = hk.side_from_name(active_pb.name)
    m = hk.get_hand_model(rig, side)
    prop_obbs = _collect_prop_obbs(rig, side) if include_props else []

    fk_now, _ = m.fk_from_live_rig(use_world=True)
    ov_now, hit_now = _hand_overlap(m, fk_now, prop_obbs, moving_digit=moving_digit)
    key = (rig.name, active_pb.name)
    cur_q = hk.get_bone_quat(active_pb)

    if ov_now <= 0.0003 or hit_now is None:
        _LAST_SAFE_QUATS[key] = cur_q.copy()
        _COLLISION_ALERT = None
        return None

    # Collision detected!
    blocker_bone = _blocker_to_bone_name(rig, scheme, side, hit_now["blocker"])
    alert = {
        "moving": moving_digit.capitalize(),
        "blocker": hit_now["blocker"],
        "blocker_bone": blocker_bone,
        "overlap_mm": hit_now["overlap_mm"],
        "point_world": hit_now["point"].copy(),
        "hint": hit_now["hint"],
    }

    if mode == "BLOCK" and key in _LAST_SAFE_QUATS:
        safe_q = _LAST_SAFE_QUATS[key]
        # Only binary-search if the user actually moved away from safe_q
        if safe_q.rotation_difference(cur_q).angle > 1e-4:
            # Verify safe_q itself is still clear (otherwise hold safe_q)
            q_a = safe_q.copy()
            q_b = cur_q.copy()
            if q_a.dot(q_b) < 0.0:
                q_b = -q_b
            lo, hi = 0.0, 1.0
            best_q = q_a
            for _ in range(6):
                mid = 0.5 * (lo + hi)
                q_try = q_a.slerp(q_b, mid).normalized()
                hk.set_bone_quat(active_pb, q_try, keyframe=False)
                fk_try, _ = m.fk_from_live_rig(use_world=True)
                ov_try, _ = _hand_overlap(m, fk_try, prop_obbs, moving_digit=moving_digit)
                if ov_try <= 0.0003:
                    lo = mid
                    best_q = q_try
                else:
                    hi = mid
            hk.set_bone_quat(active_pb, best_q, keyframe=False)
            _LAST_SAFE_QUATS[key] = best_q.copy()

    _COLLISION_ALERT = alert
    return alert


def _on_depsgraph_update(scene, depsgraph):
    global _GUARD_BUSY
    if _GUARD_BUSY or not hasattr(scene, "fphs"):
        return
    props = scene.fphs
    if props.collision_guard == "OFF":
        return
    ctx = bpy.context
    if not ctx or ctx.mode != "POSE":
        return
    scr = getattr(ctx, "screen", None)
    if scr and scr.is_animation_playing:
        return
    rig = get_active_rig(ctx)
    active_pb = ctx.active_pose_bone
    if not rig or not active_pb:
        return
    _GUARD_BUSY = True
    try:
        alert = run_collision_guard_step(rig, active_pb, mode=props.collision_guard, include_props=props.guard_props)
        if alert:
            props.last_status = alert["hint"]
    finally:
        _GUARD_BUSY = False


def _draw_collision_hud_2d():
    ctx = bpy.context
    if not ctx or not hasattr(ctx.scene, "fphs"):
        return
    reg = ctx.region
    if not reg:
        return

    # 1. Paint-to-Grip Active Mode Banner (unmistakable visual indicator!)
    if _PAINT_MODE_ACTIVE:
        props = ctx.scene.fphs
        text = f"PAINT MODE: {props.paint_side.upper()} {props.paint_surface.upper()} PAD  |  Click Item to Paint  |  Right-Click / ESC to Exit"
        font_id = 0
        blf.size(font_id, 16)
        tw, th = blf.dimensions(font_id, text)
        pad_x, pad_y = 18, 9
        cx = reg.width * 0.5
        top_y = reg.height - 48
        x0, y0 = cx - tw * 0.5 - pad_x, top_y - pad_y
        x1, y1 = cx + tw * 0.5 + pad_x, top_y + th + pad_y
        col = gp.SURFACE_COLORS.get(props.paint_surface, (1.0, 0.55, 0.15, 0.95))
        shader = gpu.shader.from_builtin("UNIFORM_COLOR")
        gpu.state.blend_set("ALPHA")
        batch = batch_for_shader(shader, "TRIS", {"pos": ((x0, y0), (x1, y0), (x1, y1), (x0, y1))}, indices=((0, 1, 2), (0, 2, 3)))
        shader.bind()
        shader.uniform_float("color", (0.06, 0.09, 0.14, 0.92))
        batch.draw(shader)
        border = ((x0, y0), (x1, y0), (x1, y1), (x0, y1), (x0, y0))
        gpu.state.line_width_set(2.5)
        batch_b = batch_for_shader(shader, "LINE_STRIP", {"pos": border})
        shader.uniform_float("color", col)
        batch_b.draw(shader)
        gpu.state.line_width_set(1.0)
        gpu.state.blend_set("NONE")
        blf.position(font_id, cx - tw * 0.5, top_y, 0)
        blf.color(font_id, col[0], col[1], col[2], 1.0)
        blf.draw(font_id, text)
        return

    if not _COLLISION_ALERT or ctx.scene.fphs.collision_guard == "OFF":
        return
    text = _COLLISION_ALERT["hint"]
    font_id = 0
    blf.size(font_id, 18)
    tw, th = blf.dimensions(font_id, text)
    pad_x, pad_y = 18, 10
    cx = reg.width * 0.5
    top_y = reg.height - 54
    x0, y0 = cx - tw * 0.5 - pad_x, top_y - pad_y
    x1, y1 = cx + tw * 0.5 + pad_x, top_y + th + pad_y

    # Semi-transparent dark amber/red toast banner
    shader = gpu.shader.from_builtin("UNIFORM_COLOR")
    verts = ((x0, y0), (x1, y0), (x1, y1), (x0, y1))
    indices = ((0, 1, 2), (0, 2, 3))
    gpu.state.blend_set("ALPHA")
    batch = batch_for_shader(shader, "TRIS", {"pos": verts}, indices=indices)
    shader.bind()
    shader.uniform_float("color", (0.14, 0.05, 0.04, 0.88))
    batch.draw(shader)
    # Crisp amber border
    border = ((x0, y0), (x1, y0), (x1, y1), (x0, y1), (x0, y0))
    b_batch = batch_for_shader(shader, "LINE_STRIP", {"pos": border})
    shader.uniform_float("color", (1.0, 0.55, 0.15, 0.95))
    b_batch.draw(shader)
    gpu.state.blend_set("NONE")

    blf.position(font_id, cx - tw * 0.5, top_y, 0)
    blf.color(font_id, 1.0, 0.88, 0.55, 1.0)
    blf.draw(font_id, text)


def _draw_collision_marker_3d():
    ctx = bpy.context
    if not ctx or not hasattr(ctx.scene, "fphs"):
        return
    props = ctx.scene.fphs
    shader = gpu.shader.from_builtin("UNIFORM_COLOR")
    gpu.state.blend_set("ALPHA")
    gpu.state.depth_test_set("NONE")

    # 1. Tactile Inner-Surface Vertex Dots (Green = clean volar touch, Red = mesh clipping / env collision)
    if getattr(props, "show_tactile_dots", True):
        touch_pts = _TACTILE_DOTS.get("touch") or []
        clip_pts = _TACTILE_DOTS.get("clip") or []
        if touch_pts or clip_pts:
            gpu.state.point_size_set(6.5)
            shader.bind()
            if touch_pts:
                shader.uniform_float("color", (0.15, 0.95, 0.42, 0.92))
                batch = batch_for_shader(shader, "POINTS", {"pos": [Vector(p) for p in touch_pts]})
                batch.draw(shader)
            if clip_pts:
                shader.uniform_float("color", (1.0, 0.18, 0.15, 0.95))
                batch = batch_for_shader(shader, "POINTS", {"pos": [Vector(p) for p in clip_pts]})
                batch.draw(shader)
            gpu.state.point_size_set(1.0)

    # 2. Collision Guard Crosshair Ring
    if _COLLISION_ALERT and props.collision_guard != "OFF":
        pt = _COLLISION_ALERT["point_world"]
        r = 0.008
        ring_xy = [pt + Vector((r * math.cos(a), r * math.sin(a), 0.0)) for a in [i * math.pi / 8 for i in range(17)]]
        ring_xz = [pt + Vector((r * math.cos(a), 0.0, r * math.sin(a))) for a in [i * math.pi / 8 for i in range(17)]]
        ring_yz = [pt + Vector((0.0, r * math.cos(a), r * math.sin(a))) for a in [i * math.pi / 8 for i in range(17)]]
        gpu.state.line_width_set(2.5)
        shader.bind()
        shader.uniform_float("color", (1.0, 0.25, 0.12, 0.95))
        for ring in (ring_xy, ring_xz, ring_yz):
            batch = batch_for_shader(shader, "LINE_STRIP", {"pos": ring})
            batch.draw(shader)
        gpu.state.line_width_set(1.0)

    gpu.state.depth_test_set("LESS_EQUAL")
    gpu.state.blend_set("NONE")

    # 3. Painted Paint-to-Grip Surface Zones (color-coded per hand surface)
    gp.draw_painted_zones_3d()


# ------------------------------------------------------------------ Wrist Sliders
def _wrist_signs_and_straight(rig, side):
    S_UP = side.upper()
    la_name = f"lowerarm_{side}"
    wl_name = f"CTRL_Wrist_Limit_{S_UP}"
    if la_name not in rig.pose.bones or wl_name not in rig.pose.bones:
        return None
    m = hk.get_hand_model(rig, side)
    wl_rest = rig.data.bones[wl_name].matrix_local
    la_rest = rig.data.bones[la_name].matrix_local
    wl_m3 = wl_rest.to_3x3()
    wl_x = (wl_m3 @ Vector((1, 0, 0))).normalized()
    wl_y = (wl_m3 @ Vector((0, 1, 0))).normalized()
    wl_z = (wl_m3 @ Vector((0, 0, 1))).normalized()
    sx = 1.0 if wl_x.dot(wl_y.cross(m.P_arm)) >= 0.0 else -1.0
    sz = 1.0 if wl_z.dot(wl_y.cross(-m.S_arm)) >= 0.0 else -1.0
    m_straight = rig.pose.bones[la_name].matrix @ (la_rest.inverted() @ wl_rest)
    return sx, sz, m_straight


def _apply_wrist_sliders(self, context):
    global _UPDATING_SLIDERS, _GUARD_BUSY
    if _UPDATING_SLIDERS:
        return
    rig = get_active_rig(context)
    if not rig:
        return
    side = self.arm_side
    ch_name = f"CTRL_Hand_{side.upper()}"
    if ch_name not in rig.pose.bones:
        return
    info = _wrist_signs_and_straight(rig, side)
    if not info:
        return
    sx, sz, m_straight = info
    flex = math.radians(self.wrist_flex) * sx
    roll = math.radians(self.wrist_roll)
    wave = math.radians(self.wrist_wave) * sz
    rot_local = Euler((flex, roll, wave), "XYZ").to_matrix().to_4x4()
    m_target = m_straight @ rot_local
    pb_ch = rig.pose.bones[ch_name]
    cur_pos = pb_ch.matrix.translation.copy()
    m_new = m_target.to_3x3().to_4x4()
    m_new.translation = cur_pos
    _GUARD_BUSY = True
    try:
        pb_ch.matrix = m_new
        pb_ch.scale = (1.0, 1.0, 1.0)
        if context.scene.tool_settings.use_keyframe_insert_auto:
            dp = "rotation_quaternion" if pb_ch.rotation_mode == "QUATERNION" else "rotation_euler"
            pb_ch.keyframe_insert(data_path=dp)
    finally:
        _GUARD_BUSY = False


def _sync_sliders_from_rig(props, context):
    global _UPDATING_SLIDERS
    rig = get_active_rig(context)
    if not rig:
        return
    side = props.arm_side
    wl_name = f"CTRL_Wrist_Limit_{side.upper()}"
    info = _wrist_signs_and_straight(rig, side)
    if not info or wl_name not in rig.pose.bones:
        return
    sx, sz, m_straight = info
    rel = (m_straight.inverted() @ rig.pose.bones[wl_name].matrix).to_euler("XYZ")
    _UPDATING_SLIDERS = True
    try:
        props.wrist_flex = hk.clamp(math.degrees(rel.x) * sx, -55.0, 70.0)
        props.wrist_roll = hk.clamp(math.degrees(rel.y), -85.0, 85.0)
        props.wrist_wave = hk.clamp(math.degrees(rel.z) * sz, -30.0, 20.0)
    finally:
        _UPDATING_SLIDERS = False


def _on_arm_side_change(self, context):
    _sync_sliders_from_rig(self, context)


def _apply_forearm_swivel(rig, side, angle_deg, keyframe=False):
    """Swing ONLY the forearm & elbow around the shoulder->wrist axis while keeping wrist & hand locked in place."""
    side = side.lower()
    other = "r" if side == "l" else "l"
    S = side.upper()
    pb_u = rig.pose.bones.get(f"upperarm_{side}")
    pb_uo = rig.pose.bones.get(f"upperarm_{other}")
    pb_ch = rig.pose.bones.get(f"CTRL_Hand_{S}")
    pb_ce = rig.pose.bones.get(f"CTRL_Elbow_{S}")
    if not (pb_u and pb_ch and pb_ce):
        return False
    W = rig.matrix_world
    sh = W @ pb_u.head
    wr = W @ pb_ch.head
    axis = wr - sh
    if axis.length < 1e-4:
        return False
    axis.normalize()
    mid = (sh + wr) * 0.5

    out_raw = (sh - (W @ pb_uo.head)) if pb_uo else Vector((1.0 if side == "l" else -1.0, 0.0, 0.0))
    out_dir = out_raw - axis * out_raw.dot(axis)
    if out_dir.length < 1e-4:
        out_dir = Vector((1.0 if side == "l" else -1.0, 0.0, 0.0))
    out_dir.normalize()

    down_raw = Vector((0.0, 0.0, -1.0))
    down_dir = down_raw - axis * down_raw.dot(axis)
    down_dir = down_dir - out_dir * down_dir.dot(out_dir)
    if down_dir.length < 1e-4:
        down_dir = axis.cross(out_dir)
    down_dir.normalize()

    rad = math.radians(hk.clamp(float(angle_deg), -45.0, 95.0))
    pole_w = mid + (down_dir * math.cos(rad) + out_dir * math.sin(rad)) * 0.42
    pm_w = W @ pb_ce.matrix
    pm_w.translation = pole_w
    pb_ce.matrix = W.inverted() @ pm_w
    pb_ce.scale = (1.0, 1.0, 1.0)
    if keyframe:
        pb_ce.keyframe_insert(data_path="location", frame=bpy.context.scene.frame_current)
    return True


def _on_forearm_swivel_update(props, context):
    if _UPDATING_SLIDERS:
        return
    rig = get_active_rig(context)
    if not rig:
        return
    auto_k = bool(context.scene.tool_settings.use_keyframe_insert_auto)
    _apply_forearm_swivel(rig, props.arm_side, props.forearm_swivel, keyframe=auto_k)
    bpy.context.view_layer.update()


# ------------------------------------------------------------------ Properties
class FPHandStudioProps(bpy.types.PropertyGroup):
    collision_guard: bpy.props.EnumProperty(
        name="Collision Guard",
        description="Prevent manual finger movement from overlapping other fingers, palm, or held props",
        items=[
            ("BLOCK", "Block & Warn", "Stop finger smoothly at 0.0 mm skin contact and show which blocker to move"),
            ("WARN", "Warn Only", "Allow pass-through while displaying the collision point and warning"),
            ("OFF", "Off", "Disable live collision checks"),
        ],
        default="BLOCK",
    )
    guard_props: bpy.props.BoolProperty(
        name="Include Props",
        description="Also block fingers from passing through held props",
        default=True,
    )
    snap_finger: bpy.props.EnumProperty(
        name="Pinch Target",
        items=[("index", "Index", ""), ("middle", "Middle", ""), ("ring", "Ring", ""), ("pinky", "Pinky", "")],
        default="index",
    )
    snap_gap_mm: bpy.props.FloatProperty(
        name="Gap (mm)",
        description="Skin-to-skin distance (0.3 mm = bare kiss, 2.5 mm = matchstick)",
        default=0.3,
        min=0.0,
        max=15.0,
        precision=1,
    )
    show_tactile_dots: bpy.props.BoolProperty(
        name="Show Tactile Dots",
        description="Highlight inner-surface touching vertices (green) and clipping/env collisions (red) in 3D view",
        default=True,
    )
    paint_side: bpy.props.EnumProperty(
        name="Paint Side",
        items=[("l", "Left", "Left hand"), ("r", "Right", "Right hand")],
        default="r",
    )
    paint_surface: bpy.props.EnumProperty(
        name="Hand Surface",
        description="Which inner hand surface should grip the painted zone on the item",
        items=[
            ("thumb", "Thumb Pad", "Inner volar pad of Thumb (Orange)"),
            ("index", "Index Pad", "Inner volar pad of Index (Red)"),
            ("middle", "Middle Pad", "Inner volar pad of Middle (Green)"),
            ("ring", "Ring Pad", "Inner volar pad of Ring (Blue)"),
            ("pinky", "Pinky Pad", "Inner volar pad of Pinky (Purple)"),
        ],
        default="thumb",
    )
    grip_type: bpy.props.EnumProperty(
        name="Grip",
        description="What the contact check expects from this hold",
        items=[
            ("hold", "Hold", "2+ contacts that carry the item from below or squeeze it"),
            ("pinch", "Pinch", "Thumb and a finger squeezing against each other"),
        ],
        default="hold",
    )
    paint_prop: bpy.props.StringProperty(
        name="Held Item",
        description="Mesh the hand is holding (set by painting, or pick it here)",
        default="",
    )
    arm_side: bpy.props.EnumProperty(
        name="Arm Side",
        items=[("l", "Left Arm", "Control Left wrist & arm"), ("r", "Right Arm", "Control Right wrist & arm")],
        default="r",
        update=_on_arm_side_change,
    )
    wrist_flex: bpy.props.FloatProperty(
        name="Wrist Flex / Ext", default=0.0, min=-55.0, max=70.0, step=100, precision=1, update=_apply_wrist_sliders
    )
    wrist_roll: bpy.props.FloatProperty(
        name="Forearm Roll", default=0.0, min=-85.0, max=85.0, step=100, precision=1, update=_apply_wrist_sliders
    )
    wrist_wave: bpy.props.FloatProperty(
        name="Wrist Wave", default=0.0, min=-30.0, max=20.0, step=100, precision=1, update=_apply_wrist_sliders
    )
    pose_category: bpy.props.EnumProperty(
        name="Category",
        items=[
            ("ALL", "All (20)", "Show all presets"),
            ("Base", "Base", "Open & relaxed poses"),
            ("Precision", "Pinch", "Pinch & fine precision grips"),
            ("Hold", "Hold", "Box, cylinder, weapon, prop grips"),
            ("Action", "Action", "Fist, hook, reach"),
            ("Gesture", "Gesture", "Point, push/spread"),
            ("Custom", "Custom", "Your saved poses"),
        ],
        default="ALL",
    )
    side: bpy.props.EnumProperty(
        name="Side",
        items=[("l", "Left", ""), ("r", "Right", ""), ("both", "Both", "")],
        default="both",
    )
    blend: bpy.props.FloatProperty(
        name="Blend", default=1.0, min=0.05, max=1.0, subtype="FACTOR"
    )
    beat_step: bpy.props.IntProperty(name="Beat Step", default=6, min=1, max=30)
    new_pose_name: bpy.props.StringProperty(name="Pose Name", default="My Custom Grip")
    save_side: bpy.props.EnumProperty(name="From Hand", items=[("l", "Left", ""), ("r", "Right", "")], default="r")
    last_status: bpy.props.StringProperty(default="Ready")
    forearm_swivel: bpy.props.FloatProperty(
        name="Forearm Swivel (Elbow)",
        description="Swing ONLY the forearm & elbow wider/tighter while keeping wrist & hand locked in place",
        default=25.0,
        min=-45.0,
        max=95.0,
        step=100,
        precision=0,
        update=_on_forearm_swivel_update,
    )


# ------------------------------------------------------------------ Operators
class FPHS_OT_ApplyPose(bpy.types.Operator):
    bl_idname = "fphs.apply_pose"
    bl_label = "Apply Hand Pose"
    bl_options = {"REGISTER", "UNDO"}

    pose_name: bpy.props.StringProperty()

    def execute(self, context):
        rig = get_active_rig(context)
        if not rig:
            self.report({"WARNING"}, "No armature found.")
            return {"CANCELLED"}
        lib = load_library()
        pose = lib.get("poses", {}).get(self.pose_name)
        if not pose:
            self.report({"WARNING"}, f"Pose '{self.pose_name}' not found.")
            return {"CANCELLED"}
        props = context.scene.fphs
        sides = ("l", "r") if props.side == "both" else (props.side,)
        auto_k = context.scene.tool_settings.use_keyframe_insert_auto
        for s in sides:
            ok, msg = apply_pose_to_hand(rig, pose, s, blend=props.blend, keyframe=auto_k)
            if not ok:
                self.report({"WARNING"}, msg)
                return {"CANCELLED"}
        props.last_status = f"Applied '{self.pose_name}' ({props.side.upper()})"
        return {"FINISHED"}


class FPHS_OT_SnapThumbPinch(bpy.types.Operator):
    bl_idname = "fphs.snap_thumb_pinch"
    bl_label = "Snap Thumb to Pinch"
    bl_description = "Solve thumb pad cleanly onto the selected fingertip pad with 0.0 mm overlap"
    bl_options = {"REGISTER", "UNDO"}

    def execute(self, context):
        global _GUARD_BUSY, _COLLISION_ALERT
        rig = get_active_rig(context)
        if not rig:
            return {"CANCELLED"}
        props = context.scene.fphs
        scheme = hk.detect_scheme(rig)
        sides = ("l", "r") if props.side == "both" else (props.side,)
        auto_k = context.scene.tool_settings.use_keyframe_insert_auto
        gap_m = props.snap_gap_mm * 0.001
        tgt_f = props.snap_finger

        _GUARD_BUSY = True
        try:
            msgs = []
            for s in sides:
                m = hk.get_hand_model(rig, s)
                fk_live, anat_q = m.fk_from_live_rig(use_world=False)
                ih, it, ir, _ = fk_live["segments"][tgt_f][2]
                iy = (it - ih).normalized()
                # Distal fingertip dome normal
                w_y = 0.55 if gap_m < 0.0015 else 0.40
                w_p = math.sqrt(max(0.01, 1.0 - w_y * w_y))
                i_n = (fk_live["pad_n"][tgt_f] * w_p + iy * w_y).normalized()
                frac = 0.82 if gap_m < 0.0015 else 0.74
                i_p = ih + iy * (m.tip_len[tgt_f] * frac) + i_n * (m.pad_r[tgt_f] * 0.94)
                # The gate tests finger capsules, which are fatter than the pads on thick hands (gloves): pads at
                # gap_m left the capsules 4.7 mm inside each other and every snap was REFUSED (BatonExample glove,
                # 8 Dec). Open the pad gap until the two distal capsules only kiss (0.3 mm, under the gate's 0.5 mm).
                t_r = fk_live["segments"]["thumb"][2][2]
                caps_gap = (ir + t_r) - (m.pad_r[tgt_f] * 0.94 + m.pad_r["thumb"]) - 0.0003
                tgt_p = i_p + i_n * max(gap_m, caps_gap)

                hand_m = rig.pose.bones[m.hand_bone].matrix.copy()
                tp, met = m.solve_thumb_to_target(tgt_p, -i_n, anat_q, hand_matrix=hand_m, ignore_digits=(), iters=45)  # target finger counted too: the thumb used to pass through its middle section
                t_quats = m.thumb_quats_anat(tp["palmar_abd"], tp["opp_adduct"], tp["pronation_roll"], tp["mcp"], tp["ip"])
                _apply_anat_to_single_digit(rig, m, scheme, s, "thumb", t_quats, keyframe=auto_k)
                msgs.append(f"{s.upper()}:{met['gap_mm']:.1f}mm")
            _COLLISION_ALERT = None
            props.last_status = f"Snapped Thumb -> {tgt_f.capitalize()} ({', '.join(msgs)})"
        finally:
            _GUARD_BUSY = False
        return {"FINISHED"}


class FPHS_OT_SelectBlocker(bpy.types.Operator):
    bl_idname = "fphs.select_blocker"
    bl_label = "Select Blocking Finger"
    bl_description = "Jump straight to selecting the finger or prop blocking your movement so you can move it out of the way"
    bl_options = {"REGISTER", "UNDO"}

    def execute(self, context):
        global _COLLISION_ALERT
        if not _COLLISION_ALERT or not _COLLISION_ALERT.get("blocker_bone"):
            return {"CANCELLED"}
        rig = get_active_rig(context)
        bname = _COLLISION_ALERT["blocker_bone"]
        if not rig or bname not in rig.pose.bones:
            return {"CANCELLED"}
        bpy.ops.pose.select_all(action="DESELECT")
        rig.pose.bones[bname].select = True
        rig.data.bones.active = rig.data.bones[bname]
        context.scene.fphs.last_status = f"Selected blocker: {bname} — move it clear!"
        _COLLISION_ALERT = None
        return {"FINISHED"}


class FPHS_OT_SaveCustomPose(bpy.types.Operator):
    bl_idname = "fphs.save_custom_pose"
    bl_label = "Save Current Hand Pose"
    bl_options = {"REGISTER", "UNDO"}

    def execute(self, context):
        rig = get_active_rig(context)
        props = context.scene.fphs
        name = props.new_pose_name.strip()
        if not rig or not name:
            return {"CANCELLED"}
        captured = capture_pose_from_hand(rig, props.save_side)
        if not captured:
            return {"CANCELLED"}
        lib = load_library()
        lib.setdefault("poses", {})[name] = captured
        save_library(lib)
        props.last_status = f"Saved '{name}' to shared library!"
        self.report({"INFO"}, f"Saved '{name}' to {get_library_path()}")
        return {"FINISHED"}


class FPHS_OT_MirrorHand(bpy.types.Operator):
    bl_idname = "fphs.mirror_hand"
    bl_label = "Mirror Hand Pose"
    bl_options = {"REGISTER", "UNDO"}

    direction: bpy.props.EnumProperty(items=[("l2r", "L -> R", ""), ("r2l", "R -> L", "")])

    def execute(self, context):
        rig = get_active_rig(context)
        if not rig:
            return {"CANCELLED"}
        src, dst = ("l", "r") if self.direction == "l2r" else ("r", "l")
        pose = capture_pose_from_hand(rig, src)
        if not pose:
            return {"CANCELLED"}
        apply_pose_to_hand(rig, pose, dst, blend=1.0, keyframe=context.scene.tool_settings.use_keyframe_insert_auto)
        context.scene.fphs.last_status = f"Mirrored {src.upper()} -> {dst.upper()}"
        return {"FINISHED"}


class FPHS_OT_SaveKeyAll(bpy.types.Operator):
    bl_idname = "fphs.save_key_all"
    bl_label = "Save Key (All Controls)"
    bl_options = {"REGISTER", "UNDO"}

    def execute(self, context):
        rig = get_active_rig(context)
        if not rig:
            return {"CANCELLED"}
        f = context.scene.frame_current
        n = key_all_controls(rig, f)
        context.scene.fphs.last_status = f"Saved key at Frame {f} ({n} controls)"
        self.report({"INFO"}, f"Saved keyframe at Frame {f} ({n} controls)")
        return {"FINISHED"}


class FPHS_OT_StepBeat(bpy.types.Operator):
    bl_idname = "fphs.step_beat"
    bl_label = "Step Beat"
    bl_options = {"REGISTER", "UNDO"}

    delta: bpy.props.IntProperty(default=1)
    copy_pose: bpy.props.BoolProperty(default=False)

    def execute(self, context):
        global _GUARD_BUSY
        rig = get_active_rig(context)
        scene = context.scene
        step = scene.fphs.beat_step * self.delta
        _GUARD_BUSY = True
        try:
            if self.copy_pose and rig:
                key_all_controls(rig, scene.frame_current)
                snap = {
                    pb.name: (pb.location.copy(), hk.get_bone_quat(pb))
                    for pb in get_control_bones(rig)
                }
                new_f = max(1, scene.frame_current + step)
                if new_f > scene.frame_end:
                    scene.frame_end = new_f
                scene.frame_set(new_f)
                for bname, (loc, quat) in snap.items():
                    pb = rig.pose.bones[bname]
                    if not all(pb.lock_location):
                        pb.location = loc
                    hk.set_bone_quat(pb, quat, keyframe=False)
                key_all_controls(rig, new_f)
                scene.fphs.last_status = f"Copied pose -> Frame {new_f}"
            else:
                new_f = max(1, scene.frame_current + step)
                scene.frame_set(new_f)
                scene.fphs.last_status = f"Frame {new_f}"
        finally:
            _GUARD_BUSY = False
        return {"FINISHED"}


class FPHS_OT_SetGizmoMode(bpy.types.Operator):
    bl_idname = "fphs.set_gizmo_mode"
    bl_label = "Set Unity Gizmo Mode"
    bl_options = {"REGISTER"}

    mode: bpy.props.EnumProperty(items=[("MOVE", "Move", ""), ("ROTATE", "Rotate", ""), ("BOTH", "Both", "")])

    def execute(self, context):
        for area in context.screen.areas:
            if area.type == "VIEW_3D":
                sp = area.spaces.active
                sp.show_gizmo = True
                sp.show_gizmo_object_translate = self.mode in ("MOVE", "BOTH")
                sp.show_gizmo_object_rotate = self.mode in ("ROTATE", "BOTH")
                sp.show_gizmo_object_scale = False
        context.scene.transform_orientation_slots[0].type = "LOCAL"
        context.scene.fphs.last_status = f"Gizmo: {self.mode} (Local)"
        return {"FINISHED"}


class FPHS_OT_SelectControl(bpy.types.Operator):
    bl_idname = "fphs.select_control"
    bl_label = "Select Control Bone"
    bl_options = {"REGISTER", "UNDO"}

    bone_name: bpy.props.StringProperty()

    def execute(self, context):
        rig = get_active_rig(context)
        if not rig or self.bone_name not in rig.pose.bones:
            return {"CANCELLED"}
        if context.mode != "POSE":
            bpy.ops.object.select_all(action="DESELECT")
            rig.select_set(True)
            context.view_layer.objects.active = rig
            bpy.ops.object.mode_set(mode="POSE")
        bpy.ops.pose.select_all(action="DESELECT")
        rig.pose.bones[self.bone_name].select = True
        rig.data.bones.active = rig.data.bones[self.bone_name]
        context.scene.fphs.last_status = f"Selected: {self.bone_name}"
        return {"FINISHED"}


class FPHS_OT_ResetWristStraight(bpy.types.Operator):
    bl_idname = "fphs.reset_wrist_straight"
    bl_label = "Reset Wrist Straight"
    bl_options = {"REGISTER", "UNDO"}

    def execute(self, context):
        props = context.scene.fphs
        global _UPDATING_SLIDERS
        _UPDATING_SLIDERS = True
        try:
            props.wrist_flex = 0.0
            props.wrist_roll = 0.0
            props.wrist_wave = 0.0
        finally:
            _UPDATING_SLIDERS = False
        _apply_wrist_sliders(props, context)
        props.last_status = f"Reset {props.arm_side.upper()} wrist straight"
        return {"FINISHED"}


class FPHS_OT_ResetArmFull(bpy.types.Operator):
    bl_idname = "fphs.reset_arm_full"
    bl_label = "Reset Straight Hand & Open Fingers"
    bl_options = {"REGISTER", "UNDO"}

    def execute(self, context):
        rig = get_active_rig(context)
        props = context.scene.fphs
        if not rig:
            return {"CANCELLED"}
        bpy.ops.fphs.reset_wrist_straight()
        lib = load_library().get("poses", {})
        if "Open Palm (Flat)" in lib:
            apply_pose_to_hand(rig, lib["Open Palm (Flat)"], props.arm_side, blend=1.0, keyframe=context.scene.tool_settings.use_keyframe_insert_auto)
        props.last_status = f"Reset {props.arm_side.upper()} wrist + open fingers"
        return {"FINISHED"}


class FPHS_OT_SyncSliders(bpy.types.Operator):
    bl_idname = "fphs.sync_sliders"
    bl_label = "Sync Sliders"
    bl_options = {"REGISTER"}

    def execute(self, context):
        _sync_sliders_from_rig(context.scene.fphs, context)
        context.scene.fphs.last_status = "Synced sliders from rig"
        return {"FINISHED"}


class FPHS_OT_ApplyFingerPreset(bpy.types.Operator):
    bl_idname = "fphs.apply_finger_preset"
    bl_label = "Apply Finger Preset"
    bl_options = {"REGISTER", "UNDO"}

    preset: bpy.props.StringProperty()

    def execute(self, context):
        rig = get_active_rig(context)
        if not rig:
            return {"CANCELLED"}
        targets = detect_selected_fingers(context)
        if not targets:
            self.report({"WARNING"}, "Select at least one finger or thumb bone first.")
            return {"CANCELLED"}
        auto_k = context.scene.tool_settings.use_keyframe_insert_auto
        for side, fname in targets:
            apply_preset_to_single_finger(rig, side, fname, self.preset, keyframe=auto_k)

        # If user selected BOTH thumb + index and clicked PINCH, auto-snap thumb pad cleanly onto index pad!
        if self.preset == "PINCH":
            for s in ("l", "r"):
                if (s, "thumb") in targets and (s, "index") in targets:
                    old_side, old_f, old_g = context.scene.fphs.side, context.scene.fphs.snap_finger, context.scene.fphs.snap_gap_mm
                    context.scene.fphs.side = s
                    context.scene.fphs.snap_finger = "index"
                    context.scene.fphs.snap_gap_mm = 0.3
                    bpy.ops.fphs.snap_thumb_pinch()
                    context.scene.fphs.side, context.scene.fphs.snap_finger, context.scene.fphs.snap_gap_mm = old_side, old_f, old_g

        label = FINGER_PRESETS[self.preset]["label"]
        names = ", ".join(f"{f}_{s}" for s, f in targets)
        context.scene.fphs.last_status = f"{label} -> {names}"
        return {"FINISHED"}


class VIEW3D_MT_FPHSFingerPresets(bpy.types.Menu):
    bl_label = "Finger Presets (FP Hand Studio)"
    bl_idname = "VIEW3D_MT_fphs_finger_presets"

    def draw(self, context):
        layout = self.layout
        for key, pdata in FINGER_PRESETS.items():
            op = layout.operator("fphs.apply_finger_preset", text=pdata["label"])
            op.preset = key


def _draw_pose_context_menu(self, context):
    if detect_selected_fingers(context):
        layout = self.layout
        layout.menu("VIEW3D_MT_fphs_finger_presets", icon="VIEW_PAN")
        layout.separator()


class FPHS_OT_BakeExportUE5(bpy.types.Operator):
    bl_idname = "fphs.bake_export_ue5"
    bl_label = "Bake & Export to UE5 FBX"
    bl_options = {"REGISTER"}

    export_all: bpy.props.BoolProperty(default=False)

    def execute(self, context):
        global _GUARD_BUSY
        rig = get_active_rig(context)
        scene = context.scene
        out_dir = scene.get("fp_export_dir", "")
        if not rig or not out_dir:
            self.report({"WARNING"}, "Set scene['fp_export_dir'] (created automatically by fp_rig_builder.py).")
            return {"CANCELLED"}
        os.makedirs(out_dir, exist_ok=True)

        _GUARD_BUSY = True
        try:
            if context.mode != "OBJECT":
                bpy.ops.object.mode_set(mode="OBJECT")
            if self.export_all:
                acts = [a for a in bpy.data.actions if a.name.startswith(("A_", "Base_Hold_Edit"))]
            else:
                acts = [rig.animation_data.action] if (rig.animation_data and rig.animation_data.action) else []
            if not acts:
                self.report({"WARNING"}, "No active action to export.")
                return {"CANCELLED"}

            exported = []
            orig_act = rig.animation_data.action if rig.animation_data else None
            orig_start, orig_end = scene.frame_start, scene.frame_end

            for act in acts:
                tmp_rig = rig.copy()
                tmp_rig.data = rig.data.copy()
                tmp_rig.name = rig.name + "_BakeTmp"
                scene.collection.objects.link(tmp_rig)
                if not tmp_rig.animation_data:
                    tmp_rig.animation_data_create()
                tmp_rig.animation_data.action = act
                if hasattr(tmp_rig.animation_data, "action_slot") and act.slots:
                    tmp_rig.animation_data.action_slot = act.slots[0]

                f0 = int(round(act.frame_range[0]))
                f1 = max(f0, int(round(act.frame_range[1])))
                scene.frame_start, scene.frame_end = f0, f1

                bpy.ops.object.select_all(action="DESELECT")
                tmp_rig.select_set(True)
                context.view_layer.objects.active = tmp_rig
                bpy.ops.object.mode_set(mode="POSE")
                # Blender 5: PoseBone.select no longer selects the bone, so only_selected=True baked nothing but bones
                # that already had keys: the arms came out in their rest pose (AshenBrazier A_AB_Idle, 17 Dec). Bake every
                # bone (the CTRL_ bones are deleted below anyway), from a clean basis.
                for pb in tmp_rig.pose.bones:
                    if not pb.name.startswith("CTRL_") and not (act and any(f'"{pb.name}"' in c.data_path for c in _action_fcurves(act))):
                        pb.matrix_basis = Matrix.Identity(4)
                bpy.ops.nla.bake(
                    frame_start=f0,
                    frame_end=f1,
                    only_selected=False,
                    visual_keying=True,
                    clear_constraints=True,
                    bake_types={"POSE"},
                )
                bpy.ops.object.mode_set(mode="EDIT")
                for eb in list(tmp_rig.data.edit_bones):
                    if eb.name.startswith("CTRL_"):
                        tmp_rig.data.edit_bones.remove(eb)
                bpy.ops.object.mode_set(mode="OBJECT")
                if scene.get("fp_export_cm_rig"):
                    # 2.3.0 patch: give the baked rig back the source FBX's cm layout (bones x100, object scale 0.01),
                    # so a clip matches a cm skeleton without any unit or root scale in UE. All heads and tails are
                    # read before any is written: writing a connected child's head moves its parent's tail.
                    K = 100.0
                    bpy.ops.object.mode_set(mode="EDIT")
                    ht = {eb.name: (eb.head * K, eb.tail * K, eb.roll) for eb in tmp_rig.data.edit_bones}
                    for eb in tmp_rig.data.edit_bones:
                        eb.use_connect = False
                    for eb in tmp_rig.data.edit_bones:
                        eb.head, eb.tail, eb.roll = ht[eb.name]
                    bpy.ops.object.mode_set(mode="OBJECT")
                    for fc in _action_fcurves(tmp_rig.animation_data.action):
                        if fc.data_path.endswith(".location"):
                            for kp in fc.keyframe_points:
                                kp.co.y *= K
                                kp.handle_left.y *= K
                                kp.handle_right.y *= K
                            fc.update()
                    tmp_rig.scale = tuple(v / K for v in tmp_rig.scale)
                out_path = os.path.join(out_dir, f"{act.name}.fbx")
                bpy.ops.object.select_all(action="DESELECT")
                tmp_rig.select_set(True)
                context.view_layer.objects.active = tmp_rig
                # The armature node in the FBX keeps the source rig's name, so the clip's root matches the
                # skeleton it was made for (a Bip01 rig named "Bip01" exports a root called "Bip01").
                # 2.3.0 patch: the node takes the arms FBX's own armature name, recorded by fp_rig_builder ("Armature" for
                # a Blender export). UE folds that node and its unit scale into the root; under the rig's name the node
                # was dropped with its x100 and every clip played 100x too small (AshenBrazier, 17 Dec).
                src_name = rig.name
                out_name = str(scene.get("fp_export_armature_name", src_name))
                held = bpy.data.objects.get(out_name)
                if held is not None and held not in (rig, tmp_rig):
                    held.name = out_name + "__fphs_hold"
                rig.name = src_name + "__fphs_src"
                tmp_rig.name = out_name
                bpy.ops.export_scene.fbx(
                    filepath=out_path,
                    use_selection=True,
                    add_leaf_bones=False,
                    bake_anim=True,
                    bake_anim_use_all_actions=False,
                    bake_anim_use_nla_strips=False,
                    bake_anim_force_startend_keying=True,
                    bake_anim_simplify_factor=0.0,
                    # a cm rig the builder normalised to metres: bake the unit scale into the bone data, so the clip
                    # carries no x100 node scale (UE put it on every bone: arms 100x, AshenBrazier, 17 Dec)
                    apply_scale_options=str(scene.get("fp_export_scale_options", "FBX_SCALE_NONE")),
                    global_scale=float(scene.get("fp_export_global_scale", 1.0)),
                )
                tmp_rig.name = src_name + "_BakeTmp"
                rig.name = src_name
                if held is not None:
                    held.name = out_name
                exported.append(out_path)

                baked_act = tmp_rig.animation_data.action if tmp_rig.animation_data else None
                arm_data = tmp_rig.data
                bpy.data.objects.remove(tmp_rig, do_unlink=True)
                bpy.data.armatures.remove(arm_data, do_unlink=True)
                if baked_act and baked_act != act and baked_act.users == 0:
                    bpy.data.actions.remove(baked_act)

            scene.frame_start, scene.frame_end = orig_start, orig_end
            bpy.ops.object.select_all(action="DESELECT")
            rig.select_set(True)
            context.view_layer.objects.active = rig
            if orig_act and rig.animation_data:
                rig.animation_data.action = orig_act
                if hasattr(rig.animation_data, "action_slot") and orig_act.slots:
                    rig.animation_data.action_slot = orig_act.slots[0]
            bpy.ops.object.mode_set(mode="POSE")
            scene.fphs.last_status = f"Exported {len(exported)} UE5 FBX clip(s)!"
        finally:
            _GUARD_BUSY = False
        return {"FINISHED"}


# ------------------------------------------------------------------ Studio Camera, Visual Pose Gallery & Paint-to-Grip Operators
def _action_fcurves(act):
    """All F-curves of an action, layered (Blender 5) or flat."""
    if hasattr(act, "layers") and act.layers:
        return [c for l in act.layers for st in l.strips for cb in st.channelbags for c in cb.fcurves]
    return list(getattr(act, "fcurves", []))


class FPHS_OT_SetForearmStance(bpy.types.Operator):
    bl_idname = "fphs.set_forearm_stance"
    bl_label = "Set Forearm Stance"
    bl_description = "Swing forearm(s) to Tight, Natural, Wide, or High while keeping wrists & hands locked in place"
    bl_options = {"REGISTER", "UNDO"}

    angle_deg: bpy.props.FloatProperty(default=25.0)
    label: bpy.props.StringProperty(default="Natural")
    apply_both: bpy.props.BoolProperty(default=True)

    def execute(self, context):
        global _UPDATING_SLIDERS
        rig = get_active_rig(context)
        if not rig:
            return {"CANCELLED"}
        props = context.scene.fphs
        auto_k = bool(context.scene.tool_settings.use_keyframe_insert_auto)
        sides = ("l", "r") if self.apply_both else (props.arm_side,)
        for s in sides:
            _apply_forearm_swivel(rig, s, self.angle_deg, keyframe=auto_k)
        _UPDATING_SLIDERS = True
        try:
            props.forearm_swivel = self.angle_deg
        finally:
            _UPDATING_SLIDERS = False
        bpy.context.view_layer.update()
        props.last_status = f"Forearms -> {self.label} ({int(self.angle_deg)}°)"
        return {"FINISHED"}


class FPHS_OT_SetStudioCamera(bpy.types.Operator):
    bl_idname = "fphs.set_studio_camera"
    bl_label = "Set Studio Camera"
    bl_description = "Switch 3D viewport instantly to a studio angle (FP, Front, Back, Left, Right, Top, Bottom, 3/4, Focus)"
    view_id: bpy.props.StringProperty(default="fp")

    def execute(self, context):
        rig = get_active_rig(context)
        fcam.set_studio_view(context, self.view_id, rig=rig)
        context.scene.fphs.last_status = f"Camera -> {self.view_id.upper()}"
        return {"FINISHED"}


class FPHS_OT_OrbitStudioCamera(bpy.types.Operator):
    bl_idname = "fphs.orbit_studio_camera"
    bl_label = "Orbit / Zoom Studio Camera"
    yaw_deg: bpy.props.FloatProperty(default=0.0)
    pitch_deg: bpy.props.FloatProperty(default=0.0)
    zoom_factor: bpy.props.FloatProperty(default=1.0)

    def execute(self, context):
        fcam.orbit_studio_view(context, yaw_deg=self.yaw_deg, pitch_deg=self.pitch_deg, zoom_factor=self.zoom_factor)
        return {"FINISHED"}


class FPHS_OT_OpenPoseGallery(bpy.types.Operator):
    bl_idname = "fphs.open_pose_gallery"
    bl_label = "Visual Hand Pose Gallery"
    bl_description = "Open standalone visual grid of first-person both-hands pose thumbnails and names"

    def invoke(self, context, event):
        return context.window_manager.invoke_props_dialog(self, width=780)

    def draw(self, context):
        layout = self.layout
        props = context.scene.fphs
        row = layout.row(align=True)
        row.prop(props, "side", expand=True)
        row.prop(props, "blend", slider=True)
        row = layout.row(align=True)
        row.prop(props, "pose_category", expand=True)

        lib = load_library().get("poses", {})
        cat = props.pose_category
        items = [(k, v) for k, v in lib.items() if cat == "ALL" or v.get("category", "Custom") == cat]
        grid = layout.grid_flow(row_major=True, columns=4, even_columns=True, even_rows=True, align=False)
        for pname, _pdata in items:
            card = grid.box()
            icon_id = _get_pose_icon_id(pname)
            if icon_id:
                card.template_icon(icon_value=icon_id, scale=6.0)
            op = card.operator("fphs.apply_pose", text=pname)
            op.pose_name = pname

    def execute(self, context):
        return {"FINISHED"}


class FPHS_OT_PaintGripZone(bpy.types.Operator):
    bl_idname = "fphs.paint_grip_zone"
    bl_label = "Paint Grip Zone on Item"
    bl_description = "Toggle 3D Paint-to-Grip brush on items (Right-Click, ESC, Enter, Space, or click Stop Painting to exit)"

    _painting = False

    def _finish(self, context):
        global _PAINT_MODE_ACTIVE
        _PAINT_MODE_ACTIVE = False
        self._painting = False
        try:
            context.window.cursor_modal_restore()
        except Exception:
            pass
        context.workspace.status_text_set(None)
        context.scene.fphs.last_status = "Exited Paint Mode"
        for area in context.screen.areas:
            if area.type == "VIEW_3D":
                area.tag_redraw()
        return {"FINISHED"}

    def _in_view3d_canvas(self, context, event):
        for area in context.screen.areas:
            if area.type == "VIEW_3D":
                for reg in area.regions:
                    if reg.type == "WINDOW":
                        if (reg.x <= event.mouse_x <= reg.x + reg.width) and (reg.y <= event.mouse_y <= reg.y + reg.height):
                            return area, reg
        return None, None

    def modal(self, context, event):
        global _PAINT_MODE_ACTIVE
        if not _PAINT_MODE_ACTIVE:
            return self._finish(context)

        if event.type in {"RIGHTMOUSE", "ESC", "RET", "NUMPAD_ENTER", "SPACE"} and event.value == "PRESS":
            return self._finish(context)

        # Pass through ANY click outside the 3D Viewport canvas so sidebar buttons & menus still work!
        area, reg = self._in_view3d_canvas(context, event)
        if area is None:
            if event.type == "LEFTMOUSE" and event.value == "RELEASE":
                self._painting = False
            return {"PASS_THROUGH"}

        if event.type == "LEFTMOUSE":
            if event.value == "PRESS":
                self._painting = True
                self._do_paint(context, area, reg, event)
                return {"RUNNING_MODAL"}
            elif event.value == "RELEASE":
                self._painting = False
                return {"RUNNING_MODAL"}

        if event.type == "MOUSEMOVE" and self._painting:
            self._do_paint(context, area, reg, event)
            return {"RUNNING_MODAL"}

        return {"PASS_THROUGH"}

    def _do_paint(self, context, area, reg, event):
        props = context.scene.fphs
        # Compute local coordinates relative to the 3D WINDOW region
        class _LocalEvent:
            pass
        le = _LocalEvent()
        le.mouse_region_x = event.mouse_x - reg.x
        le.mouse_region_y = event.mouse_y - reg.y
        with context.temp_override(area=area, region=reg):
            hit_obj, _zone = gp.raycast_paint_from_mouse(context, le, props.paint_side, props.paint_surface)
        if hit_obj:
            props.paint_prop = hit_obj.name
            props.last_status = f"Painted {props.paint_side.upper()} {props.paint_surface.upper()} on {hit_obj.name}"
            area.tag_redraw()

    def invoke(self, context, event):
        global _PAINT_MODE_ACTIVE
        # Clicking the button while already in Paint Mode cleanly toggles it OFF!
        if _PAINT_MODE_ACTIVE:
            _PAINT_MODE_ACTIVE = False
            try:
                context.window.cursor_modal_restore()
            except Exception:
                pass
            context.workspace.status_text_set(None)
            context.scene.fphs.last_status = "Exited Paint Mode"
            for area in context.screen.areas:
                if area.type == "VIEW_3D":
                    area.tag_redraw()
            return {"FINISHED"}

        self._painting = False
        _PAINT_MODE_ACTIVE = True
        props = context.scene.fphs
        try:
            context.window.cursor_modal_set("PAINT_BRUSH")
        except Exception:
            pass
        context.workspace.status_text_set(
            f"PAINT MODE ({props.paint_side.upper()} {props.paint_surface.upper()}): Click item to paint | Right-Click / ESC to Exit"
        )
        context.window_manager.modal_handler_add(self)
        for area in context.screen.areas:
            if area.type == "VIEW_3D":
                area.tag_redraw()
        return {"RUNNING_MODAL"}


class FPHS_OT_ClearGripZones(bpy.types.Operator):
    bl_idname = "fphs.clear_grip_zones"
    bl_label = "Clear Painted Zones"
    clear_all: bpy.props.BoolProperty(default=False)

    def execute(self, context):
        props = context.scene.fphs
        removed = 0
        for obj in bpy.data.objects:
            if obj.type == "MESH" and gp.PROP_KEY in obj:
                if self.clear_all:
                    removed += gp.clear_prop_zones(obj)
                elif not props.paint_prop or obj.name == props.paint_prop:
                    removed += gp.clear_prop_zones(obj, side=props.paint_side, surface=props.paint_surface)
        props.last_status = f"Cleared {removed} painted zone(s)"
        for area in context.screen.areas:
            if area.type == "VIEW_3D":
                area.tag_redraw()
        return {"FINISHED"}


class FPHS_OT_SolvePaintedGrip(bpy.types.Operator):
    bl_idname = "fphs.solve_painted_grip"
    bl_label = "Solve Hand to Painted Zones"
    bl_description = "Align the wrist and fingers onto the painted finger zones, then run the contact check"

    def execute(self, context):
        global _TACTILE_DOTS
        rig = get_active_rig(context)
        if not rig:
            self.report({"WARNING"}, "No active rig found.")
            return {"CANCELLED"}
        props = context.scene.fphs
        prop_obj = bpy.data.objects.get(props.paint_prop) if props.paint_prop else None
        if not prop_obj:
            for o in bpy.data.objects:
                if o.type == "MESH" and any(z["side"] == props.paint_side for z in gp.get_prop_zones(o)):
                    prop_obj = o
                    break
        if not prop_obj:
            self.report({"WARNING"}, f"No painted zones found for {props.paint_side.upper()} hand.")
            return {"CANCELLED"}
        try:
            res = gp.solve_painted_grip(rig, props.paint_side, prop_obj, grip_type=props.grip_type, keyframe=True)
        except (ValueError, RuntimeError) as exc:
            self.report({"WARNING"}, str(exc))
            return {"CANCELLED"}
        _TACTILE_DOTS = res["physics"].pop("hud_dots", {"touch": [], "clip": []})
        tag = "PASS" if res["physics"]["passed"] else "CHECK"
        props.last_status = f"Solved {props.paint_side.upper()} -> {prop_obj.name} (contact check: {tag})"
        for area in context.screen.areas:
            if area.type == "VIEW_3D":
                area.tag_redraw()
        return {"FINISHED"}


# ------------------------------------------------------------------ Modular Collapsible UI Sub-Panels (Decluttered!)
class VIEW3D_PT_FPHS_Cameras(bpy.types.Panel):
    bl_label = "1. Studio Cameras"
    bl_idname = "VIEW3D_PT_fphs_cameras"
    bl_space_type = "VIEW_3D"
    bl_region_type = "UI"
    bl_category = "FP Hand Studio"

    def draw(self, context):
        layout = self.layout
        row = layout.row(align=True)
        row.scale_y = 1.15
        op = row.operator("fphs.set_studio_camera", text="First Person", icon="CAMERA_DATA"); op.view_id = "fp"
        op = row.operator("fphs.set_studio_camera", text="Front"); op.view_id = "front"
        op = row.operator("fphs.set_studio_camera", text="Back"); op.view_id = "back"
        row = layout.row(align=True)
        op = row.operator("fphs.set_studio_camera", text="Left"); op.view_id = "left"
        op = row.operator("fphs.set_studio_camera", text="Right"); op.view_id = "right"
        op = row.operator("fphs.set_studio_camera", text="3/4 Audit"); op.view_id = "three_quarter"
        row = layout.row(align=True)
        op = row.operator("fphs.set_studio_camera", text="Top"); op.view_id = "top"
        op = row.operator("fphs.set_studio_camera", text="Bottom"); op.view_id = "bottom"
        op = row.operator("fphs.set_studio_camera", text="Focus L"); op.view_id = "focus_l"
        op = row.operator("fphs.set_studio_camera", text="Focus R"); op.view_id = "focus_r"
        row = layout.row(align=True)
        op = row.operator("fphs.orbit_studio_camera", text="-30°", icon="LOOP_BACK"); op.yaw_deg = -30.0
        op = row.operator("fphs.orbit_studio_camera", text="+30°", icon="LOOP_FORWARDS"); op.yaw_deg = 30.0
        op = row.operator("fphs.orbit_studio_camera", text="Zoom+"); op.zoom_factor = 0.8
        op = row.operator("fphs.orbit_studio_camera", text="Zoom-"); op.zoom_factor = 1.25
        if context.space_data and hasattr(context.space_data, "lock_camera"):
            row.prop(context.space_data, "lock_camera", text="", icon="LOCKVIEW_ON")
        if context.space_data and hasattr(context.space_data, "overlay"):
            ov = context.space_data.overlay
            row = layout.row(align=True)
            row.prop(ov, "show_overlays", text="Show Rig & Bones" if ov.show_overlays else "Clean View (Bones Hidden)", toggle=True, icon="HIDE_OFF" if ov.show_overlays else "HIDE_ON")


class VIEW3D_PT_FPHS_Poses(bpy.types.Panel):
    bl_label = "2. Poses & Keying"
    bl_idname = "VIEW3D_PT_fphs_poses"
    bl_space_type = "VIEW_3D"
    bl_region_type = "UI"
    bl_category = "FP Hand Studio"

    def draw(self, context):
        layout = self.layout
        scene = context.scene
        props = scene.fphs
        rig = get_active_rig(context)

        act_name = rig.animation_data.action.name if (rig and rig.animation_data and rig.animation_data.action) else "None"
        layout.label(text=f"Clip: {act_name}  |  Frame {scene.frame_current}", icon="ARMATURE_DATA")
        layout.label(text=props.last_status, icon="INFO")

        # Standalone Visual Pose Gallery Button (with rendered thumbnails + names!)
        row = layout.row()
        row.scale_y = 1.45
        row.operator("fphs.open_pose_gallery", text="Open Visual Pose Gallery", icon="IMAGE_DATA")

        row = layout.row(align=True)
        row.prop(props, "side", expand=True)
        layout.prop(props, "blend", slider=True)

        # Compact Keying & Beat Stepper
        kbox = layout.box()
        row = kbox.row(align=True)
        row.scale_y = 1.25
        row.operator("fphs.save_key_all", text="Save Key (All Controls)", icon="KEY_HLT")
        row = kbox.row(align=True)
        row.prop(scene.tool_settings, "use_keyframe_insert_auto", text="Auto-Key", toggle=True, icon="REC")
        row.prop(props, "beat_step", text="Step")
        row = kbox.row(align=True)
        op = row.operator("fphs.step_beat", text="Prev", icon="TRIA_LEFT"); op.delta = -1; op.copy_pose = False
        op = row.operator("fphs.step_beat", text="Next", icon="TRIA_RIGHT"); op.delta = 1; op.copy_pose = False
        op = row.operator("fphs.step_beat", text="Copy->Next", icon="DUPLICATE"); op.delta = 1; op.copy_pose = True


class VIEW3D_PT_FPHS_PaintGrip(bpy.types.Panel):
    bl_label = "3. Paint-to-Grip (Surface Contact)"
    bl_idname = "VIEW3D_PT_fphs_paint_grip"
    bl_space_type = "VIEW_3D"
    bl_region_type = "UI"
    bl_category = "FP Hand Studio"
    bl_options = {"DEFAULT_CLOSED"}

    def draw(self, context):
        layout = self.layout
        props = context.scene.fphs
        row = layout.row(align=True)
        row.prop(props, "paint_side", expand=True)
        layout.prop(props, "paint_surface", text="Surface")

        row = layout.row(align=True)
        row.scale_y = 1.35
        row.alert = _PAINT_MODE_ACTIVE
        row.operator(
            "fphs.paint_grip_zone",
            text="STOP PAINTING (ESC / Right-Click)" if _PAINT_MODE_ACTIVE else "Paint Zone on Item",
            icon="CANCEL" if _PAINT_MODE_ACTIVE else "BRUSH_DATA",
        )
        op = row.operator("fphs.clear_grip_zones", text="", icon="X"); op.clear_all = False

        # List active painted zones
        zone_count = 0
        for obj in bpy.data.objects:
            if obj.type == "MESH" and gp.PROP_KEY in obj:
                zs = gp.get_prop_zones(obj)
                if zs:
                    zone_count += len(zs)
                    names = ", ".join(f"{z['side'].upper()}:{z['surface']}" for z in zs)
                    layout.label(text=f"{obj.name}: {names}", icon="OBJECT_DATAMODE")

        row = layout.row(align=True)
        row.scale_y = 1.3
        row.operator("fphs.solve_painted_grip", text="Solve Hand to Painted Zones", icon="PLAY")
        if zone_count > 0:
            op = row.operator("fphs.clear_grip_zones", text="Clear All", icon="TRASH"); op.clear_all = True


class VIEW3D_PT_FPHS_ControlsPhysics(bpy.types.Panel):
    bl_label = "4. Wrist, Pinch & Contact Check"
    bl_idname = "VIEW3D_PT_fphs_controls_physics"
    bl_space_type = "VIEW_3D"
    bl_region_type = "UI"
    bl_category = "FP Hand Studio"
    bl_options = {"DEFAULT_CLOSED"}

    def draw(self, context):
        layout = self.layout
        scene = context.scene
        props = scene.fphs

        # Collision Guard
        cbox = layout.box()
        row = cbox.row(align=True)
        row.prop(props, "collision_guard", expand=True)
        cbox.prop(props, "guard_props")
        if _COLLISION_ALERT:
            abox = cbox.box()
            abox.alert = True
            abox.label(text=f"Blocked by {_COLLISION_ALERT['blocker']} ({_COLLISION_ALERT['overlap_mm']:.1f} mm)", icon="ERROR")
            if _COLLISION_ALERT.get("blocker_bone"):
                abox.operator("fphs.select_blocker", text=f"Select {_COLLISION_ALERT['blocker']}", icon="RESTRICT_SELECT_OFF")

        # Gizmos & Quick Select
        gbox = layout.box()
        row = gbox.row(align=True)
        op = row.operator("fphs.set_gizmo_mode", text="Move"); op.mode = "MOVE"
        op = row.operator("fphs.set_gizmo_mode", text="Rotate"); op.mode = "ROTATE"
        op = row.operator("fphs.set_gizmo_mode", text="Both"); op.mode = "BOTH"
        row = gbox.row(align=True)
        op = row.operator("fphs.select_control", text="L Wrist"); op.bone_name = "CTRL_Hand_L"
        op = row.operator("fphs.select_control", text="R Wrist"); op.bone_name = "CTRL_Hand_R"
        op = row.operator("fphs.select_control", text="L Elbow"); op.bone_name = "CTRL_Elbow_L"
        op = row.operator("fphs.select_control", text="R Elbow"); op.bone_name = "CTRL_Elbow_R"
        row = gbox.row(align=True)
        op = row.operator("fphs.select_control", text="L Bicep"); op.bone_name = "CTRL_Bicep_L"
        op = row.operator("fphs.select_control", text="R Bicep"); op.bone_name = "CTRL_Bicep_R"
        rig = get_active_rig(context)
        held_bones = prop_bone_names(rig) if rig else []
        if held_bones:
            row = gbox.row(align=True)
            for bone in held_bones:
                op = row.operator("fphs.select_control", text=bone); op.bone_name = bone

        # Forearm Stance & Swivel (Moves ONLY forearm while wrist stays locked!)
        fbox = layout.box()
        fbox.label(text="Forearm Angle (Wrist Stays Locked)", icon="OUTLINER_OB_ARMATURE")
        row = fbox.row(align=True)
        op = row.operator("fphs.set_forearm_stance", text="Tight"); op.angle_deg = -15.0; op.label = "Tight"
        op = row.operator("fphs.set_forearm_stance", text="Natural"); op.angle_deg = 22.0; op.label = "Natural"
        op = row.operator("fphs.set_forearm_stance", text="Wide"); op.angle_deg = 52.0; op.label = "Wide"
        op = row.operator("fphs.set_forearm_stance", text="High"); op.angle_deg = 82.0; op.label = "High"
        fbox.prop(props, "forearm_swivel", slider=True)

        # Clamped Wrist Sliders
        wbox = layout.box()
        row = wbox.row(align=True)
        row.prop(props, "arm_side", expand=True)
        wbox.prop(props, "wrist_flex", slider=True)
        wbox.prop(props, "wrist_roll", slider=True)
        wbox.prop(props, "wrist_wave", slider=True)
        row = wbox.row(align=True)
        row.operator("fphs.reset_wrist_straight", text="Reset Wrist", icon="LOOP_BACK")
        row.operator("fphs.reset_arm_full", text="Reset + Open", icon="ARMATURE_DATA")
        row.operator("fphs.sync_sliders", text="", icon="FILE_REFRESH")

        # Pinch Strength & Tactile Surface Physics
        tbox = layout.box()
        row = tbox.row(align=True)
        row.prop(props, "snap_finger", text="")
        row.prop(props, "snap_gap_mm", text="Gap")
        tbox.operator("fphs.snap_thumb_pinch", text="Snap Thumb to Fingertip", icon="CON_TRACKTO")
        tbox.prop_search(props, "paint_prop", bpy.data, "objects", text="Held Item")
        tbox.prop(props, "grip_type", expand=False)
        row = tbox.row(align=True)
        row.operator("fphs.verify_tactile_physics", text="Check Grip Contact & Clipping", icon="CHECKMARK")
        row.prop(props, "show_tactile_dots", text="", icon="HIDE_OFF")


class VIEW3D_PT_FPHS_Export(bpy.types.Panel):
    bl_label = "5. Mirror, Custom & UE5 Export"
    bl_idname = "VIEW3D_PT_fphs_export"
    bl_space_type = "VIEW_3D"
    bl_region_type = "UI"
    bl_category = "FP Hand Studio"
    bl_options = {"DEFAULT_CLOSED"}

    def draw(self, context):
        layout = self.layout
        props = context.scene.fphs
        row = layout.row(align=True)
        op = row.operator("fphs.mirror_hand", text="Mirror L -> R"); op.direction = "l2r"
        op = row.operator("fphs.mirror_hand", text="Mirror R -> L"); op.direction = "r2l"
        layout.prop(props, "new_pose_name", text="")
        row = layout.row(align=True)
        row.prop(props, "save_side", expand=True)
        row.operator("fphs.save_custom_pose", text="+ Save Pose", icon="ADD")
        layout.separator()
        layout.operator("fphs.normalize_imported_rig", text="Fix / Normalize Imported FP Rig", icon="ARMATURE_DATA")
        op = layout.operator("fphs.bake_export_ue5", text="Bake & Export Active Clip (UE5)", icon="EXPORT"); op.export_all = False
        op = layout.operator("fphs.bake_export_ue5", text="Bake & Export All Clips (UE5)", icon="FILE_FOLDER"); op.export_all = True


def _pole_inward_reach(rig, s):
    """Pole-local x of the shoulder (upperarm head) seen from the elbow pole's rest: the inward pole bound."""
    # 2.1.8: the body midline (shoulder midpoint), not the shoulder: the pole lies on the ray from the shoulder-wrist
    # line through the elbow, so with the wrist across the chest (rifle stock, two-hand hold) a down-pointing elbow puts
    # the pole inboard of the shoulder; the old bound refused every such hold. Crossing the midline is still refused.
    cb = rig.data.bones[f"CTRL_Elbow_{s.upper()}"]; xa = cb.matrix_local.to_3x3().col[0].normalized()
    mid = (rig.data.bones["upperarm_l"].head_local + rig.data.bones["upperarm_r"].head_local) * 0.5
    return (mid - cb.head_local).dot(xa)


def widen_elbow_pole_ranges(rig):
    """Apply the 2.1.6 inward pole bound to a rig built before it (edit blends keep the old constraint values)."""
    out = {}
    for s in ("l", "r"):
        pb = rig.pose.bones.get(f"CTRL_Elbow_{s.upper()}")
        c = pb.constraints.get("Elbow_Pole_Range") if pb else None
        if not c: continue
        lat = _pole_inward_reach(rig, s)
        # the inward side is the side the midline lies on (2.1.8; deciding by max_x > 0.3 picked the wrong side once a
        # bound had already been widened, so the right pole stayed at the shoulder line)
        if lat < 0: c.min_x = min(c.min_x, lat)
        else: c.max_x = max(c.max_x, lat)
        out[s] = (round(c.min_x, 3), round(c.max_x, 3))
    return out


class FPHS_OT_NormalizeImportedRig(bpy.types.Operator):
    bl_idname = "fphs.normalize_imported_rig"
    bl_label = "Fix / Normalize Imported FP Rig"
    bl_description = "Normalize imported FP hand rig to Scale 1.0, fix disconnected IK tails, align knuckle-line finger rolls & ROM limits, and enter Pose Mode"

    def execute(self, context):
        rig = get_active_rig(context)
        if not rig:
            self.report({"WARNING"}, "No active armature found.")
            return {"CANCELLED"}

        prev_mode = rig.mode
        if prev_mode != "OBJECT":
            bpy.ops.object.mode_set(mode="OBJECT")

        # 1. Apply non-unit object scale (e.g. 0.01 UE5 cm FBX) to 1.000 on rig + skinned meshes
        if max(abs(x - 1.0) for x in rig.scale) > 1e-4:
            bpy.ops.object.select_all(action="DESELECT")
            rig.select_set(True)
            for obj in bpy.data.objects:
                if obj.type == "MESH" and (obj.parent == rig or any(m.type == "ARMATURE" and m.object == rig for m in obj.modifiers)):
                    obj.select_set(True)
            context.view_layer.objects.active = rig
            bpy.ops.object.transform_apply(location=False, rotation=False, scale=True)
            context.view_layer.update()

        saved_act = rig.animation_data.action if rig.animation_data else None
        if rig.animation_data:
            rig.animation_data.action = None
        for pb in rig.pose.bones:
            pb.location = (0, 0, 0)
            pb.rotation_quaternion = (1, 0, 0, 0)
            pb.rotation_euler = (0, 0, 0)
            pb.scale = (1, 1, 1)
        context.view_layer.update()

        bpy.ops.object.select_all(action="DESELECT")
        rig.select_set(True)
        context.view_layer.objects.active = rig
        bpy.ops.object.mode_set(mode="EDIT")
        eb = rig.data.edit_bones
        needs_bridge = {}
        arm_lengths = {}
        elbow_rest_flex = {}
        _sh_mid = ((eb["upperarm_l"].head + eb["upperarm_r"].head) * 0.5) if ("upperarm_l" in eb and "upperarm_r" in eb) else Vector()
        for s in ("l", "r"):
            S = s.upper()
            if f"upperarm_{s}" not in eb or f"lowerarm_{s}" not in eb or f"hand_{s}" not in eb:
                continue
            ub, lb, hb = eb[f"upperarm_{s}"], eb[f"lowerarm_{s}"], eb[f"hand_{s}"]
            arm_lengths[s] = (lb.head - ub.head).length + (hb.head - lb.head).length
            needs_bridge[s] = True
            u_dir = (lb.head - ub.head).normalized()
            l_dir = (hb.head - lb.head).normalized()
            z_flex_u = (l_dir - u_dir * l_dir.dot(u_dir))
            z_flex_u = z_flex_u.normalized() if z_flex_u.length > 1e-3 else Vector((0.0, -1.0, 0.0))
            z_flex_l = ((-u_dir) - l_dir * (-u_dir).dot(l_dir))
            z_flex_l = z_flex_l.normalized() if z_flex_l.length > 1e-3 else z_flex_u
            elbow_rest_flex[s] = math.degrees(math.acos(hk.clamp(u_dir.dot(l_dir), -1.0, 1.0)))

            sa = eb.get(f"Shoulder_Anchor_{S}") or eb.new(f"Shoulder_Anchor_{S}")
            sa.head = ub.head.copy()
            sa.tail = ub.head + u_dir * 0.04
            sa.parent = ub.parent
            sa.use_deform = False

            cb = eb.get(f"CTRL_Bicep_{S}") or eb.new(f"CTRL_Bicep_{S}")
            cb.head = ub.head.copy()
            cb.tail = lb.head.copy()
            cb.align_roll(z_flex_u)
            cb.parent = sa
            cb.use_deform = False

            iku = eb.get(f"IK_Upper_{S}") or eb.new(f"IK_Upper_{S}")
            iku.head = ub.head.copy()
            iku.tail = lb.head.copy()
            iku.align_roll(z_flex_u)
            iku.parent = cb
            iku.use_deform = False

            ikl = eb.get(f"IK_Lower_{S}") or eb.new(f"IK_Lower_{S}")
            ikl.head = lb.head.copy()
            ikl.tail = hb.head.copy()
            ikl.align_roll(z_flex_l)
            ikl.parent = iku
            ikl.use_connect = True
            ikl.use_deform = False

            for db_ref, ik_par, m_name in ((ub, iku, f"IK_Upper_Match_{S}"), (lb, ikl, f"IK_Lower_Match_{S}")):
                mb = eb.get(m_name) or eb.new(m_name)
                mb.head = db_ref.head.copy()
                mb.tail = db_ref.tail.copy()
                mb.roll = db_ref.roll
                mb.parent = ik_par
                mb.use_deform = False

            # Align CTRL_<Digit> rolls from knuckle line S_w (immune to pre-curled rest poses)
            if f"middle_01_{s}" in eb and f"index_01_{s}" in eb and f"pinky_01_{s}" in eb:
                F_w = (eb[f"middle_01_{s}"].head - hb.head).normalized()
                S_w = eb[f"pinky_01_{s}"].head - eb[f"index_01_{s}"].head
                S_w = (S_w - F_w * S_w.dot(F_w)).normalized()
                P_w = (-F_w.cross(S_w) if s == "l" else F_w.cross(S_w)).normalized()
                thumb_pad = (S_w * 0.85 + P_w * 0.52).normalized()
                X_curl = S_w if s == "l" else -S_w
                for d in hk.ALL_DIGITS:
                    b1 = eb.get(f"{d}_01_{s}")
                    b2 = eb.get(f"{d}_02_{s}")
                    b3 = eb.get(f"{d}_03_{s}")
                    if not (b1 and b2 and b3):
                        continue
                    seg_tails = {1: b2.head.copy(), 2: b3.head.copy(), 3: b3.head + (b3.head - b2.head) * 0.75}
                    for idx in (1, 2, 3):
                        dname = f"{d}_0{idx}_{s}"
                        cname = hk.ctrl_digit_name(d, idx, s)
                        oname = f"CTRL_{d.capitalize()}_Offset_0{idx}_{S}"
                        if dname in eb and cname in eb:
                            db, cd = eb[dname], eb[cname]
                            cd.head = db.head.copy()
                            cd.tail = seg_tails[idx]
                            yw = (cd.tail - cd.head).normalized()
                            if d == "thumb":
                                zw = (thumb_pad - yw * thumb_pad.dot(yw)).normalized()
                            else:
                                xc = X_curl - yw * X_curl.dot(yw)
                                zw = xc.normalized().cross(yw).normalized() if xc.length > 1e-6 else (P_w - yw * P_w.dot(yw)).normalized()
                            cd.align_roll(zw)
                            if oname in eb:
                                co = eb[oname]
                                co.head, co.tail, co.roll = db.head.copy(), db.tail.copy(), db.roll

        bpy.ops.object.mode_set(mode="OBJECT")
        context.view_layer.update()

        # Wire IK bridge & update reach clamps + ROM limits
        for s in ("l", "r"):
            S = s.upper()
            if s not in arm_lengths:
                continue
            pb_ch = rig.pose.bones.get(f"CTRL_Hand_{S}")
            if pb_ch:
                ld = pb_ch.constraints.get("Clamp_Reach_90pct")
                if ld:
                    if needs_bridge.get(s) and f"Shoulder_Anchor_{S}" in rig.pose.bones:
                        ld.subtarget = f"Shoulder_Anchor_{S}"
                    ld.distance = arm_lengths[s] * 0.90
            if needs_bridge.get(s) and f"IK_Lower_{S}" in rig.pose.bones:
                pb_l = rig.pose.bones[f"lowerarm_{s}"]
                old_ik = pb_l.constraints.get(f"Arm_IK_{S}")
                pole_ang = old_ik.pole_angle if old_ik else 0.0
                if old_ik:
                    pb_l.constraints.remove(old_ik)
                pb_iku = rig.pose.bones[f"IK_Upper_{S}"]
                pb_iku.use_ik_limit_x = pb_iku.use_ik_limit_y = pb_iku.use_ik_limit_z = True
                pb_iku.ik_min_x, pb_iku.ik_max_x = math.radians(-65.0), math.radians(120.0)
                pb_iku.ik_min_y, pb_iku.ik_max_y = math.radians(-85.0), math.radians(85.0)
                pb_iku.ik_min_z, pb_iku.ik_max_z = math.radians(-65.0), math.radians(95.0)
                pb_iku.ik_stiffness_y = 0.25

                pb_ikl = rig.pose.bones[f"IK_Lower_{S}"]
                pb_ikl.lock_ik_x = False
                pb_ikl.lock_ik_y = True
                pb_ikl.lock_ik_z = True
                pb_ikl.use_ik_limit_x = True
                rf = elbow_rest_flex.get(s, 0.0)
                pb_ikl.ik_min_x = math.radians(12.0 - rf)
                pb_ikl.ik_max_x = math.radians(145.0 - rf)
                if f"Arm_IK_{S}" not in pb_ikl.constraints:
                    ik = pb_ikl.constraints.new("IK")
                    ik.name = f"Arm_IK_{S}"
                    ik.target = rig
                    ik.subtarget = f"CTRL_Hand_{S}"
                    ik.pole_target = rig
                    ik.pole_subtarget = f"CTRL_Elbow_{S}"
                    ik.chain_count = 2
                    ik.use_stretch = False
                    ik.pole_angle = pole_ang
                pb_cb = rig.pose.bones.get(f"CTRL_Bicep_{S}")
                if pb_cb:
                    pb_cb.rotation_mode = "YXZ"
                    pb_cb.lock_location = (True, True, True)
                    pb_cb.lock_scale = (True, True, True)
                    pb_cb.color.palette = "THEME04" if s == "l" else "THEME01"
                    lr_b = pb_cb.constraints.get("Bicep_ROM_Limit") or pb_cb.constraints.new("LIMIT_ROTATION")
                    lr_b.name = "Bicep_ROM_Limit"
                    lr_b.owner_space = "LOCAL"
                    lr_b.euler_order = "YXZ"
                    lr_b.use_transform_limit = True
                    lr_b.use_limit_x = lr_b.use_limit_y = lr_b.use_limit_z = True
                    lr_b.min_x, lr_b.max_x = math.radians(-45.0), math.radians(120.0)
                    lr_b.min_y, lr_b.max_y = math.radians(-85.0), math.radians(85.0)
                    lr_b.min_z, lr_b.max_z = math.radians(-45.0), math.radians(95.0)
                pb_ce = rig.pose.bones.get(f"CTRL_Elbow_{S}")
                if pb_ce:
                    ll_e = pb_ce.constraints.get("Elbow_Pole_Range") or pb_ce.constraints.new("LIMIT_LOCATION")
                    ll_e.name = "Elbow_Pole_Range"
                    ll_e.owner_space = "LOCAL"
                    ll_e.use_transform_limit = True
                    ll_e.use_min_x = ll_e.use_max_x = ll_e.use_min_y = ll_e.use_max_y = ll_e.use_min_z = ll_e.use_max_z = True
                    _lat = _pole_inward_reach(rig, s)   # 2.1.6: inward bound at the shoulder line, not 0.14 m off the outboard rest
                    if (rig.data.bones[f"upperarm_{s}"].head_local.x - _sh_mid.x) >= 0.0:
                        ll_e.min_x, ll_e.max_x = min(-0.14, _lat), 0.45
                    else:
                        ll_e.min_x, ll_e.max_x = -0.45, max(0.14, _lat)
                    ll_e.min_y, ll_e.max_y = -0.45, 0.35
                    ll_e.min_z, ll_e.max_z = -0.45, 0.25
                rig.data.bones[f"lowerarm_{s}"].use_inherit_rotation = False
                for deform_n, match_n in ((f"upperarm_{s}", f"IK_Upper_Match_{S}"), (f"lowerarm_{s}", f"IK_Lower_Match_{S}")):
                    pb_d = rig.pose.bones[deform_n]
                    if f"Copy_{match_n}" not in pb_d.constraints:
                        con_m = pb_d.constraints.new("COPY_ROTATION")
                        con_m.name = f"Copy_{match_n}"
                        con_m.target = rig
                        con_m.subtarget = match_n
                        con_m.target_space = "POSE"
                        con_m.owner_space = "POSE"
            for d in hk.FINGERS:
                for idx, mx in ((1, 90.0), (2, 100.0), (3, 80.0)):
                    pb_f = rig.pose.bones.get(hk.ctrl_digit_name(d, idx, s))
                    if pb_f:
                        lr = pb_f.constraints.get("Anatomy_Limit")
                        if lr:
                            lr.min_x = min(lr.min_x, math.radians(-30.0))
                            lr.max_x = max(lr.max_x, math.radians(mx))

        # Ensure internal/bridge bones stay hidden in 99_Deform_Internal
        col_def = rig.data.collections.get("99_Deform_Internal")
        if col_def:
            for b in rig.data.bones:
                if b.name.startswith(("IK_", "Shoulder_Anchor_")):
                    col_def.assign(b)
            col_def.is_visible = False

        if rig.animation_data and saved_act:
            rig.animation_data.action = saved_act
            if hasattr(rig.animation_data, "action_slot") and saved_act.slots:
                rig.animation_data.action_slot = saved_act.slots[0]

        bpy.ops.object.mode_set(mode="POSE")
        context.view_layer.update()
        context.scene.fphs.last_status = "Normalized FP Rig (Scale=1.0, IK, Rolls, ROM, Pose Mode)"
        self.report({"INFO"}, "FP Rig normalized cleanly.")
        return {"FINISHED"}


class FPHS_OT_VerifyTactilePhysics(bpy.types.Operator):
    bl_idname = "fphs.verify_tactile_physics"
    bl_label = "Check Grip Contact & Clipping"
    bl_description = "Test skin contact and clipping against the held item, other objects and the other hand (geometry only)"

    def execute(self, context):
        global _TACTILE_DOTS
        rig = get_active_rig(context)
        if not rig:
            self.report({"WARNING"}, "No active rig found.")
            return {"CANCELLED"}
        props = context.scene.fphs
        sides = ("l", "r") if props.side == "both" else (props.side,)
        all_touch, all_clip, summaries = [], [], []
        for s in sides:
            try:
                res = tp.verify_tactile_physics(
                    rig, s, grip_type=props.grip_type, target_prop_name=props.paint_prop, check_environment=True
                )
            except ValueError as exc:
                self.report({"WARNING"}, str(exc))
                props.last_status = str(exc)
                return {"CANCELLED"}
            all_touch.extend(res["hud_dots"]["touch"])
            all_clip.extend(res["hud_dots"]["clip"])
            tag = "PASS" if res["passed"] else f"FAIL({len(res['failures'])})"
            summaries.append(f"{s.upper()}:{tag} contacts={len(res['active_contacts'])} env={len(res['environment_collisions'])}")
            for line in res["failures"][:4]:
                self.report({"WARNING"}, line)
        _TACTILE_DOTS = {"touch": all_touch, "clip": all_clip}
        props.last_status = " | ".join(summaries)
        for area in context.screen.areas:
            if area.type == "VIEW_3D":
                area.tag_redraw()
        return {"FINISHED"}


CLASSES = (
    FPHandStudioProps,
    FPHS_OT_ApplyPose,
    FPHS_OT_SnapThumbPinch,
    FPHS_OT_VerifyTactilePhysics,
    FPHS_OT_SetForearmStance,
    FPHS_OT_SetStudioCamera,
    FPHS_OT_OrbitStudioCamera,
    FPHS_OT_OpenPoseGallery,
    FPHS_OT_PaintGripZone,
    FPHS_OT_ClearGripZones,
    FPHS_OT_SolvePaintedGrip,
    FPHS_OT_SelectBlocker,
    FPHS_OT_SaveCustomPose,
    FPHS_OT_MirrorHand,
    FPHS_OT_SaveKeyAll,
    FPHS_OT_StepBeat,
    FPHS_OT_SetGizmoMode,
    FPHS_OT_SelectControl,
    FPHS_OT_ResetWristStraight,
    FPHS_OT_ResetArmFull,
    FPHS_OT_SyncSliders,
    FPHS_OT_ApplyFingerPreset,
    VIEW3D_MT_FPHSFingerPresets,
    FPHS_OT_NormalizeImportedRig,
    FPHS_OT_BakeExportUE5,
    VIEW3D_PT_FPHS_Cameras,
    VIEW3D_PT_FPHS_Poses,
    VIEW3D_PT_FPHS_PaintGrip,
    VIEW3D_PT_FPHS_ControlsPhysics,
    VIEW3D_PT_FPHS_Export,
)


# ------------------------------------------------------------------ Pose Safety Gate (every MCP / headless change)
# The live Collision Guard only runs from the depsgraph handler in an open window (Pose mode,
# active bone). Scripted and headless calls never trigger it, so every pose-changing command
# is checked here instead and refused (pose and keys rolled back) if it makes the hand worse.
POSE_CHANGING_COMMANDS = {
    "apply_hand_preset", "apply_finger_preset", "set_wrist_sliders", "move_wrist",
    "snap_thumb_pinch", "set_hand_transform", "set_prop_transform", "set_finger_angles",
    "squeeze_to_contact", "solve_painted_grip",
}
CONTACT_SOLVER_COMMANDS = {"close_to_contact", "thumb_to_face", "rest_curl", "finger_to_point"}  # contact_solver.py (v2.1)
POSE_CHANGING_COMMANDS |= CONTACT_SOLVER_COMMANDS
GATE_WORSEN_MM = 0.2  # a fault already present may not grow by more than this


def _pose_safety_state(rig):
    """Per side: finger-finger/palm overlap, deepest prop overlap, and joint-limit / joint-distance violations."""
    import grip_limits as gl
    import tactile_physics as tp
    mesh_obj = tp.find_rig_mesh(rig)
    out = {}
    for s in ("l", "r"):
        try:
            m = hk.get_hand_model(rig, s)
        except Exception:
            continue
        fk_w, _ = m.fk_from_live_rig(use_world=True)
        self_ov, self_hit = m.check_collisions(fk_w, prop_obbs=[], margin=0.0003)
        prop_obbs = _collect_prop_obbs(rig, s)
        prop_ov, prop_hit = (0.0, None)
        if prop_obbs:
            # the depth that counts is against the prop's real triangles, never its bounding box
            prop_ov, prop_hit = _digit_vs_prop_mesh(fk_w, sorted(n for n, _ in prop_obbs))
            # the skin, read by the same probe as check_grip_contact: flesh outside the capsules counts too
            skin_ov, skin_hit = tp.skin_vs_props(rig, s, sorted(n for n, _ in prop_obbs), mesh_obj)
            if skin_ov > prop_ov:
                prop_ov, prop_hit = skin_ov, skin_hit
        out[s] = {
            "self_mm": self_ov * 1000.0,
            "self_hint": self_hit["hint"] if self_hit else None,
            "prop_mm": prop_ov * 1000.0,
            "prop_hint": prop_hit["hint"] if prop_hit else None,
            "rom": (
                set(m.measure_rom_violations())
                | set(hk.measure_arm_violations(rig, s, m.hand_bone, mesh_obj=mesh_obj))
                | set(hk.measure_joint_distance_violations(rig, s))
            ),
        }
    out["_limits"] = (gl.ENV_PEN_MAX_MM, gl.PEN_MAX_MM)
    return out


def _forearm_roll_hint(rig, state):
    """2.3.0: a forearm already rolled near or past its limit makes every later grip fail on ARM ROM before the fingers
    can close, and the refusal named only the finger or joint (TerracottaTail: the arm rig left each forearm at 85 deg).
    Name the cause when it is there."""
    hints = []
    cap = hk.ARM_LIMITS["FOREARM_PRONATION"]
    for s in ("l", "r"):
        if s not in state:
            continue
        try:
            roll = hk.forearm_roll_deg(rig, hk.get_hand_model(rig, s).hand_bone)
        except Exception:
            roll = None
        if roll is not None and abs(roll) >= 0.8 * cap:
            hints.append(f"forearm_{s} is already rolled {roll:.0f} deg (limit {cap:.0f}) before this command: grips on "
                         f"this hand will keep failing until the forearm is rolled back toward 0-30 deg from thumb-up (turn the hand "
                         f"control about the forearm with set_hand_transform look_basis, or fix the rig's rest roll)")
    return hints


def _forearm_roll_report(rig):
    out = {}
    for s in ("l", "r"):
        try:
            r = hk.forearm_roll_deg(rig, hk.get_hand_model(rig, s).hand_bone)
        except Exception:
            r = None
        if r is not None:
            out[s] = round(r, 1)
    return out


def _rom_by_label(viols):
    """'index_l MCP 95.3' -> {'index_l MCP': 95.3}; strings without a trailing number keep None.

    Keyed by joint, so a joint already over its limit may still be improved, but not pushed further."""
    out = {}
    for v in viols:
        head, _, tail = v.rpartition(" ")
        try:
            out[head] = float(tail)
        except ValueError:
            out[v] = None
    return out


def _pose_safety_faults(before, after):
    self_max, prop_max = after["_limits"]
    faults = []
    for s in ("l", "r"):
        if s not in after:
            continue
        a = after[s]
        b = before.get(s, {"self_mm": 0.0, "prop_mm": 0.0, "rom": set()})
        if a["self_mm"] > self_max and a["self_mm"] > b["self_mm"] + GATE_WORSEN_MM:
            faults.append(f"{s.upper()} hand: {a['self_hint']} ({a['self_mm']:.1f} mm, was {b['self_mm']:.1f})")
        if a["prop_mm"] > prop_max and a["prop_mm"] > b["prop_mm"] + GATE_WORSEN_MM:
            faults.append(f"{s.upper()} hand into prop: {a['prop_hint']} ({a['prop_mm']:.1f} mm, limit {prop_max})")
        for label, val in sorted(_rom_by_label(a["rom"]).items()):
            prev = _rom_by_label(b["rom"]).get(label, "absent")
            if prev == "absent":
                faults.append(f"{s.upper()} joint limit: {label} {val if val is not None else ''}".rstrip())
            elif val is not None and prev is not None and (abs(val) > abs(prev) + 1.0 or (val * prev < 0.0 and abs(val - prev) > 2.0)):
                # 2.3.0 patch (17 Dec): a signed limit crossed to the other side (a forearm flipped from 85 supinated to
                # 85 pronated) is a new violation, not the old one held; equal size used to pass it.
                faults.append(f"{s.upper()} joint limit worse: {label} {prev:.1f} -> {val:.1f}")
    return faults


LOOK_TOL_DEG = 5.0   # set_hand_transform look_basis: refuse beyond this (2.3.0 patch, 17 Dec)


def _snapshot_pose(rig):
    snap = {pb.name: pb.matrix_basis.copy() for pb in rig.pose.bones}
    ad = rig.animation_data
    act = ad.action if ad else None
    slot_id = None
    if act is not None and hasattr(ad, "action_slot") and ad.action_slot is not None:
        slot_id = ad.action_slot.identifier
    backup = act.copy() if act is not None else None
    if backup is not None:
        backup.use_fake_user = False
    return snap, act, backup, slot_id


def _restore_pose(rig, snapshot):
    snap, act, backup, slot_id = snapshot
    if act is not None:
        try:
            act.name
        except ReferenceError:
            # a nested refused command already rolled back and freed this action (set_hand_transform's inner
            # tries, AshenBrazier pit-fall clip, 17 Dec): roll back from the action the rig holds now
            act = rig.animation_data.action if rig.animation_data else None
    if backup is not None and act is not None:
        name = act.name
        backup.use_fake_user = act.use_fake_user
        act.use_fake_user = False
        act.name = name + "__fphs_refused"  # free the name before the backup takes it
        rig.animation_data.action = backup
        if slot_id and hasattr(rig.animation_data, "action_slot"):
            for sl in backup.slots:
                if sl.identifier == slot_id:
                    rig.animation_data.action_slot = sl
                    break
        if act.users == 0:
            bpy.data.actions.remove(act)
        backup.name = name
    for pb in rig.pose.bones:
        if pb.name in snap:
            pb.matrix_basis = snap[pb.name]
    bpy.context.view_layer.update()
    # Swapping the action back tags the animation: that update re-applied the keys over the pose just restored, so
    # every un-keyed change before the refused command was lost (save_key=False curls snapped straight and the next
    # check read a 56 mm "overlap" on the old pose; AshenBrazier, 17 Dec). The tag is spent now: set the pose again.
    for pb in rig.pose.bones:
        if pb.name in snap:
            pb.matrix_basis = snap[pb.name]
    bpy.context.view_layer.update()


def _drop_snapshot(snapshot):
    backup = snapshot[2]
    if backup is not None and backup.users == 0:
        bpy.data.actions.remove(backup)


def dispatch_mcp_command(cmd, args=None):
    """Run a command; pose-changing ones pass the safety gate or are rolled back and refused."""
    args = args or {}
    if cmd == "grip_sequence":
        return _grip_sequence(args)
    if cmd not in POSE_CHANGING_COMMANDS:
        return _dispatch_mcp_command_raw(cmd, args)
    ctx = bpy.context
    if args.get("frame") is not None:
        ctx.scene.frame_set(int(args["frame"]))
    rig = get_active_rig(ctx)
    if not rig:
        return _dispatch_mcp_command_raw(cmd, args)
    global _GUARD_BUSY
    snapshot = _snapshot_pose(rig)
    before = _pose_safety_state(rig)
    _GUARD_BUSY = True  # keep the live handler from fighting the scripted change
    try:
        res = _dispatch_mcp_command_raw(cmd, args)
        bpy.context.view_layer.update()
        after = _pose_safety_state(rig)
    except Exception:
        _restore_pose(rig, snapshot)
        raise
    finally:
        _GUARD_BUSY = False
    faults = _pose_safety_faults(before, after)
    if faults:
        _restore_pose(rig, snapshot)
        msg = f"REFUSED '{cmd}': pose and keys rolled back. " + "; ".join(faults)
        hint = _forearm_roll_hint(rig, before)
        if hint:
            msg += " HINT: " + "; ".join(hint)
        ctx.scene.fphs.last_status = msg[:250]
        raise RuntimeError(msg)
    _drop_snapshot(snapshot)
    if isinstance(res, dict):
        res["safety_gate"] = {
            s: {"self_overlap_mm": round(after[s]["self_mm"], 2),
                "prop_overlap_mm": round(after[s]["prop_mm"], 2),
                "rom_violations": len(after[s]["rom"])}
            for s in ("l", "r") if s in after
        }
        rolls = _forearm_roll_report(rig)
        for s_, r_ in rolls.items():
            if s_ in res["safety_gate"]:
                res["safety_gate"][s_]["forearm_roll_deg"] = r_
    return res



def _grip_sequence(args):
    """Run several pose commands as ONE gated change (v2.2.3).

    A wrap grip is reached through in-between poses (hand placed open, fingers then closed onto the prop) that may
    touch the prop while the fingers are still straight; gating each step refused every approach to a correct grip.
    Here only the finished pose is judged against the pose before the first step, with the same limits; on a fault
    every step is rolled back. args: {"steps": [{"cmd": ..., "args": {...}}, ...], "frame": optional}"""
    steps = list(args.get("steps") or [])
    if not steps:
        raise ValueError("grip_sequence needs 'steps'.")
    for st in steps:
        if st.get("cmd") not in POSE_CHANGING_COMMANDS:
            raise ValueError(f"grip_sequence step '{st.get('cmd')}' is not a pose command.")
    ctx = bpy.context
    if args.get("frame") is not None:
        ctx.scene.frame_set(int(args["frame"]))
    rig = get_active_rig(ctx)
    if not rig:
        raise RuntimeError("No FP rig found.")
    global _GUARD_BUSY
    snapshot = _snapshot_pose(rig)
    before = _pose_safety_state(rig)
    results = []
    _GUARD_BUSY = True
    try:
        for st in steps:
            try:
                r = _dispatch_mcp_command_raw(st["cmd"], dict(st.get("args") or {}))
                results.append({"cmd": st["cmd"], "ok": True, "result": r if isinstance(r, (dict, list, str, int, float)) else str(r)})
            except Exception as ex:
                if st.get("optional"):
                    results.append({"cmd": st["cmd"], "ok": False, "error": str(ex)[:200]})
                    continue
                raise
            bpy.context.view_layer.update()
        after = _pose_safety_state(rig)
    except Exception:
        _restore_pose(rig, snapshot)
        raise
    finally:
        _GUARD_BUSY = False
    faults = _pose_safety_faults(before, after)
    if faults:
        _restore_pose(rig, snapshot)
        msg = "REFUSED 'grip_sequence': pose and keys rolled back. " + "; ".join(faults)
        hint = _forearm_roll_hint(rig, before)
        if hint:
            msg += " HINT: " + "; ".join(hint)
        ctx.scene.fphs.last_status = msg[:250]
        raise RuntimeError(msg)
    _drop_snapshot(snapshot)
    return {"steps": results, "safety_gate": {
        s: {"self_overlap_mm": round(after[s]["self_mm"], 2), "prop_overlap_mm": round(after[s]["prop_mm"], 2),
            "rom_violations": len(after[s]["rom"])} for s in ("l", "r") if s in after}}

# ------------------------------------------------------------------ Shared MCP Command Dispatcher (Live + Headless)
def _dispatch_mcp_command_raw(cmd, args=None):
    """Execute an FP Hand Studio command on Blender's main thread (no safety gate; call dispatch_mcp_command)."""
    args = args or {}
    ctx = bpy.context
    scene = ctx.scene
    if args.get("frame") is not None:
        scene.frame_set(int(args["frame"]))
    rig = get_active_rig(ctx)

    if cmd == "ping":
        lib = load_library().get("poses", {})
        act = rig.animation_data.action.name if (rig and rig.animation_data and rig.animation_data.action) else None
        return {
            "mode": "headless" if bpy.app.background else "live",
            "blend_file": bpy.data.filepath,
            "rig_name": rig.name if rig else None,
            "active_clip": act,
            "frame": scene.frame_current,
            "presets_count": len(lib),
            "addon_version": ".".join(str(v) for v in bl_info["version"]),
            "addon_file": os.path.abspath(__file__),
        }

    if cmd == "list_hand_presets":
        lib = load_library().get("poses", {})
        by_cat = {}
        for pname, pdata in lib.items():
            cat = pdata.get("category", "Custom")
            by_cat.setdefault(cat, []).append(pname)
        return {
            "full_hand_presets": by_cat,
            "single_finger_presets": {k: v["label"] for k, v in FINGER_PRESETS.items()},
        }

    if not rig:
        raise RuntimeError("No armature found in the active Blender scene.")

    if cmd == "apply_hand_preset":
        preset = args.get("preset", "")
        side = str(args.get("side", "both")).lower()
        blend = float(args.get("blend", 1.0))
        save_key = bool(args.get("save_key", True))
        lib = load_library().get("poses", {})
        if preset not in lib:
            raise ValueError(f"Unknown preset '{preset}'. Call list_hand_presets to see valid names.")
        sides = ("l", "r") if side == "both" else (side,)
        thumb_blend = {}
        for s in sides:
            # 2.2.8: a preset solved on a slimmer hand can sink the thumb into the index on a thicker one (a refusal of
            # the whole preset). Apply it, and when the only fault is the thumb, ease the thumb back from the preset
            # toward the pose it had until it clears; the four fingers keep the full preset.
            pre = _snapshot_pose(rig); before = _pose_safety_state(rig)
            ok, msg = apply_pose_to_hand(rig, lib[preset], s, blend=blend, keyframe=False)
            if not ok:
                raise RuntimeError(msg)
            bpy.context.view_layer.update()
            fl = _pose_safety_faults(before, _pose_safety_state(rig))
            if fl and all("Thumb hit" in f for f in fl):
                m_ = hk.get_hand_model(rig, s); sch = hk.detect_scheme(rig)
                tb_names = [hk.resolve_digit_bone(rig, sch, "thumb", i, s)[0] for i in range(1, len(m_.chain["thumb"]) + 1)]
                full = {n: rig.pose.bones[n].matrix_basis.copy() for n in tb_names if n}
                for k in range(9, -1, -1):
                    t = k / 10.0
                    for n in full:
                        pb = rig.pose.bones[n]; q0 = pre[0][n].to_quaternion() if n in pre[0] else full[n].to_quaternion()
                        q1 = full[n].to_quaternion()
                        if q0.dot(q1) < 0: q1 = -q1
                        hk.set_bone_quat(pb, q0.slerp(q1, t).normalized(), keyframe=False)
                    bpy.context.view_layer.update()
                    if not _pose_safety_faults(before, _pose_safety_state(rig)):
                        thumb_blend[s] = t; break
                else:
                    thumb_blend[s] = 0.0
            _drop_snapshot(pre)
        if save_key:
            key_all_controls(rig, scene.frame_current)
        scene.fphs.last_status = f"MCP: Applied '{preset}' ({side.upper()})"
        return {"applied": preset, "side": side, "blend": blend, "thumb_eased": thumb_blend, "frame": scene.frame_current}

    if cmd == "apply_finger_preset":
        side = str(args.get("side", "r")).lower()
        finger = str(args.get("finger", "index")).lower()
        preset = str(args.get("preset", "PINCH")).upper()
        save_key = bool(args.get("save_key", True))
        if preset not in FINGER_PRESETS:
            raise ValueError(f"Unknown finger preset '{preset}'. Valid: {list(FINGER_PRESETS.keys())}")
        ok = apply_preset_to_single_finger(rig, side, finger, preset, keyframe=save_key)
        bpy.context.view_layer.update()
        return {"ok": ok, "side": side, "finger": finger, "preset": preset, "frame": scene.frame_current}

    if cmd == "set_wrist_sliders":
        side = str(args.get("side", "r")).lower()
        flex = float(args.get("flex", 0.0))
        roll = float(args.get("roll", 0.0))
        wave = float(args.get("wave", 0.0))
        save_key = bool(args.get("save_key", True))
        # 2.3.0 patch (17 Dec, LeadboundVigil strikes): carry_prop turns a held prop rigidly with the hand, as in
        # set_hand_transform; turning the wrist alone into the still prop was refused as "thumb hit".
        carry = None
        if args.get("carry_prop"):
            cobj = bpy.data.objects.get(str(args["carry_prop"]))
            hb = rig.pose.bones.get(f"hand_{side}")
            if cobj is None or hb is None or cobj.parent != rig or cobj.parent_type != "BONE":
                raise RuntimeError(f"carry_prop '{args['carry_prop']}' must be a bone-parented prop mesh. Nothing moved.")
            bpy.context.view_layer.update()
            carry = (cobj, rig.pose.bones[cobj.parent_bone], (rig.matrix_world @ hb.matrix).inverted() @ cobj.matrix_world, hb)
        props = scene.fphs
        global _UPDATING_SLIDERS
        _UPDATING_SLIDERS = True
        try:
            props.arm_side = side
            props.wrist_flex = hk.clamp(flex, -55.0, 70.0)
            props.wrist_roll = hk.clamp(roll, -85.0, 85.0)
            props.wrist_wave = hk.clamp(wave, -30.0, 20.0)
        finally:
            _UPDATING_SLIDERS = False
        ctrl_name = f"CTRL_Hand_{side.upper()}"
        if ctrl_name not in rig.pose.bones or not _wrist_signs_and_straight(rig, side):
            raise RuntimeError(f"Wrist sliders need '{ctrl_name}' and a built wrist limiter. Nothing moved.")
        _apply_wrist_sliders(props, ctx)
        bpy.context.view_layer.update()
        if carry is not None:
            cobj, cpb, rel, hb = carry
            W_des = (rig.matrix_world @ hb.matrix) @ rel
            delta_w = W_des @ cobj.matrix_world.inverted()
            cpb.matrix = rig.matrix_world.inverted() @ (delta_w @ (rig.matrix_world @ cpb.matrix))
            cpb.scale = (1.0, 1.0, 1.0)
            bpy.context.view_layer.update()
        if save_key:
            key_all_controls(rig, scene.frame_current)
        return {"side": side, "flex": props.wrist_flex, "roll": props.wrist_roll, "wave": props.wrist_wave, "frame": scene.frame_current}

    if cmd == "move_wrist":
        side = str(args.get("side", "r")).lower()
        dx = float(args.get("dx_cm", 0.0)) * 0.01
        dy = float(args.get("dy_cm", 0.0)) * 0.01
        dz = float(args.get("dz_cm", 0.0)) * 0.01
        save_key = bool(args.get("save_key", True))
        cname = f"CTRL_Hand_{side.upper()}"
        if cname not in rig.pose.bones:
            raise RuntimeError(f"Control bone '{cname}' not found.")
        pb = rig.pose.bones[cname]
        m = pb.matrix.copy()
        m.translation += Vector((dx, dy, dz))
        pb.matrix = m
        pb.scale = (1.0, 1.0, 1.0)
        bpy.context.view_layer.update()
        if save_key:
            key_all_controls(rig, scene.frame_current)
        wpos = rig.matrix_world @ pb.head
        return {"side": side, "world_pos_m": [round(v, 4) for v in wpos], "frame": scene.frame_current}

    if cmd == "snap_thumb_pinch":
        side = str(args.get("side", "r")).lower()
        target_finger = str(args.get("target_finger", "index")).lower()
        gap_mm = float(args.get("gap_mm", 0.3))
        save_key = bool(args.get("save_key", True))
        props = scene.fphs
        props.side = side
        props.snap_finger = target_finger
        props.snap_gap_mm = gap_mm
        if "FINISHED" not in bpy.ops.fphs.snap_thumb_pinch():
            raise RuntimeError("Snap Thumb to Pinch failed. Nothing was keyed.")
        bpy.context.view_layer.update()
        if save_key:
            key_all_controls(rig, scene.frame_current)
        return {"status": props.last_status, "side": side, "target_finger": target_finger, "gap_mm": gap_mm}

    if cmd == "check_hand_collisions":
        side = str(args.get("side", "r")).lower()
        include_props = bool(args.get("include_props", True))
        m = hk.get_hand_model(rig, side)
        fk_w, _ = m.fk_from_live_rig(use_world=True)
        prop_obbs = _collect_prop_obbs(rig, side) if include_props else []
        ov, hit = _hand_overlap(m, fk_w, prop_obbs, margin=0.0003)   # same mesh test as the safety gate (2.1.2)
        rom = m.measure_rom_violations()
        # 2.3.1 (row 92): curled fingers fanned apart passed every check; measured from joint positions, shared with the gate
        import finger_spread as fsp
        W = rig.matrix_world; jt, rad = {}, {}
        for f in fsp.FINGERS:
            c = [rig.pose.bones[b] for b in m.chain.get(f, ()) if b in rig.pose.bones]
            if len(c) < 3:
                continue
            jt[f] = [W @ b.head for b in c[:3]] + [W @ c[2].tail]
            rad[f] = [m.radii.get(b.name, 0.008) for b in c[:3]]
        pairs = fsp.measure(W @ rig.pose.bones[m.hand_bone].head, jt, rad)
        spread_faults = [x for q in pairs for x in q["faults"]]
        return {
            "side": side,
            "fingers_ok": not spread_faults,
            "finger_pairs": pairs,
            "finger_faults": spread_faults,
            "collision_free": ov <= 0.0003,
            "overlap_mm": round(ov * 1000.0, 2),
            "hit": {
                "moving": hit["moving"],
                "blocker": hit["blocker"],
                "hint": hit["hint"],
                "point_world": [round(v, 4) for v in hit["point"]],
            } if hit else None,
            "rom_violations": rom,
        }

    if cmd == "save_keyframe":
        frame = args.get("frame")
        if frame is not None:
            scene.frame_set(int(frame))
        n = key_all_controls(rig, scene.frame_current)
        step_next = bool(args.get("step_next", False))
        if step_next:
            scene.fphs.beat_step = int(args.get("beat_step", 6))
            bpy.ops.fphs.step_beat(delta=1, copy_pose=True)
        if args.get("save_blend", False) and bpy.data.filepath:
            bpy.ops.wm.save_mainfile()
        return {"saved_frame": scene.frame_current, "keyed_controls": n, "blend_saved": bool(args.get("save_blend", False))}

    if cmd == "render_hand_preview":
        angle = str(args.get("angle", "fp")).lower()
        side = str(args.get("side", "r")).lower()
        out_path = args.get("out_path") or os.path.join(tempfile.gettempdir(), f"fphs_preview_{angle}_{side}.png")
        os.makedirs(os.path.dirname(os.path.abspath(out_path)), exist_ok=True)
        cam = scene.camera or bpy.data.objects.get("FP_Camera")
        if not cam:
            raise RuntimeError("No camera found in scene.")
        orig_loc, orig_rot, orig_ang = cam.location.copy(), cam.rotation_euler.copy(), cam.data.angle
        orig_rx, orig_ry = scene.render.resolution_x, scene.render.resolution_y
        try:
            if angle in ("palm", "side"):
                m = hk.get_hand_model(rig, side)
                fk_w, _ = m.fk_from_live_rig(use_world=True)
                h_w, F_w, S_w, P_w = fk_w["hand_frame"]
                hand_c = h_w + F_w * 0.070 + P_w * 0.018
                pinch_c = (fk_w["pad_p"]["index"] + fk_w["pad_p"]["thumb"]) * 0.5
                if angle == "palm":
                    cam.data.angle = math.radians(42.0)
                    cam.location = hand_c + P_w * 0.16 - F_w * 0.10 - S_w * 0.11
                    cam.rotation_euler = (hand_c - cam.location).normalized().to_track_quat("-Z", "Y").to_euler()
                else:
                    cam.data.angle = math.radians(32.0)
                    cam.location = pinch_c - S_w * 0.15 + P_w * 0.02 - F_w * 0.02
                    cam.rotation_euler = (pinch_c - cam.location).normalized().to_track_quat("-Z", "Y").to_euler()
                scene.render.resolution_x, scene.render.resolution_y = 640, 640
            elif angle == "three_quarter":
                # 3/4 elevated close-up matching user viewport inspection angle (reveals depth gaps & thumb pad!)
                name = args.get("target_prop_name")
                held = bpy.data.objects.get(name) if name else None
                if name and not held:
                    raise ValueError(f"Prop object '{name}' not found.")
                if held:
                    target_c = held.matrix_world.translation.copy()
                else:
                    fk_w, _ = hk.get_hand_model(rig, side).fk_from_live_rig(use_world=True)
                    target_c = fk_w["hand_frame"][0] + fk_w["hand_frame"][1] * 0.07
                cm3 = cam.matrix_world.to_3x3()
                cam_r = (cm3 @ Vector((1, 0, 0))).normalized()
                cam_f = (cm3 @ Vector((0, 0, -1))).normalized()
                cam_u = (cm3 @ Vector((0, 1, 0))).normalized()
                cam.data.angle = math.radians(38.0)
                cam.location = target_c - cam_f * 0.24 + cam_r * 0.09 + cam_u * 0.10
                cam.rotation_euler = (target_c - cam.location).normalized().to_track_quat("-Z", "Y").to_euler()
                scene.render.resolution_x, scene.render.resolution_y = 960, 540
            else:
                scene.render.resolution_x, scene.render.resolution_y = 960, 540
            scene.render.engine = "BLENDER_EEVEE"
            scene.render.filepath = out_path
            bpy.ops.render.render(write_still=True)
        finally:
            cam.location, cam.rotation_euler, cam.data.angle = orig_loc, orig_rot, orig_ang
            scene.render.resolution_x, scene.render.resolution_y = orig_rx, orig_ry
        return {"image_path": out_path, "angle": angle, "side": side}

    if cmd == "bake_export_ue5":
        export_all = bool(args.get("export_all", False))
        if "FINISHED" not in bpy.ops.fphs.bake_export_ue5(export_all=export_all):
            raise RuntimeError(
                "Export did not run: it needs an armature, scene['fp_export_dir'] and an action to bake."
            )
        return {"status": scene.fphs.last_status, "export_dir": scene.get("fp_export_dir", "")}

    if cmd == "get_rig_state":
        cam = scene.camera or bpy.data.objects.get("FP_Camera")
        cam_info = None
        if cam:
            cm3 = cam.matrix_world.to_3x3()
            cam_info = {
                "name": cam.name,
                "location": [round(v, 5) for v in cam.matrix_world.translation],
                "forward": [round(v, 5) for v in (cm3 @ Vector((0, 0, -1))).normalized()],
                "right": [round(v, 5) for v in (cm3 @ Vector((1, 0, 0))).normalized()],
                "up": [round(v, 5) for v in (cm3 @ Vector((0, 1, 0))).normalized()],
                "fov_deg": round(math.degrees(cam.data.angle), 2),
            }
        hands = {}
        for s in ("l", "r"):
            S = s.upper()
            m = hk.get_hand_model(rig, s)
            fk_w, _ = m.fk_from_live_rig(use_world=True)
            h_w, F_w, S_w, P_w = fk_w["hand_frame"]
            pb_ctrl = rig.pose.bones.get(f"CTRL_Hand_{S}")
            pb_lim = rig.pose.bones.get(f"CTRL_Wrist_Limit_{S}")
            pb_ua = rig.pose.bones.get(f"upperarm_{s}")
            pb_la = rig.pose.bones.get(f"lowerarm_{s}")
            pb_ha = rig.pose.bones.get(f"hand_{s}")
            sh_w = rig.matrix_world @ pb_ua.head if pb_ua else Vector()
            el_w = rig.matrix_world @ pb_la.head if pb_la else Vector()
            ha_w = rig.matrix_world @ pb_ha.head if pb_ha else h_w
            arm_len = _true_arm_length(rig, s)
            reach_pct = (ha_w - sh_w).length / max(arm_len, 1e-4) * 100.0
            pb_cb = rig.pose.bones.get(f"CTRL_Bicep_{S}")
            bicep_roll_deg = round(math.degrees(pb_cb.rotation_euler.y), 2) if pb_cb else 0.0
            sh_other = rig.pose.bones.get(f"upperarm_{'r' if s == 'l' else 'l'}")
            sh_mid_w = ((sh_w + (rig.matrix_world @ sh_other.head)) * 0.5) if sh_other else Vector()
            side_out_w = Vector((sh_w.x - sh_mid_w.x, sh_w.y - sh_mid_w.y, 0.0))
            side_out_w = side_out_w.normalized() if side_out_w.length > 1e-4 else Vector((1.0 if s == "l" else -1.0, 0.0, 0.0))
            elbow_outward_m = round((el_w - sh_w).dot(side_out_w), 4)
            v1 = (sh_w - el_w).normalized()
            v2 = (ha_w - el_w).normalized()
            elbow_deg = math.degrees(math.acos(hk.clamp(v1.dot(v2), -1.0, 1.0)))
            forearm_dir = (ha_w - el_w).normalized()
            wrist_bend_deg = math.degrees(math.acos(hk.clamp(forearm_dir.dot(F_w), -1.0, 1.0)))
            pb_pole = rig.pose.bones.get(f"CTRL_Elbow_{S}")
            pole_w = (rig.matrix_world @ pb_pole.head) if pb_pole else el_w
            ctrl_w = (rig.matrix_world @ pb_ctrl.matrix) if pb_ctrl else Matrix.Identity(4)
            ctrl_eul = ctrl_w.to_euler("XYZ")
            lim_eul = pb_lim.rotation_euler if pb_lim else Euler((0, 0, 0))
            hands[s] = {
                "ctrl_pos_m": [round(v, 5) for v in ctrl_w.translation],
                "ctrl_euler_deg": [round(math.degrees(v), 2) for v in ctrl_eul],
                "shoulder_world_m": [round(v, 5) for v in sh_w],
                "elbow_world_m": [round(v, 5) for v in el_w],
                "elbow_pole_world_m": [round(v, 5) for v in pole_w],
                "forearm_dir": [round(v, 5) for v in forearm_dir],
                "wrist_bend_deg": round(wrist_bend_deg, 1),
                "hand_world_m": [round(v, 5) for v in ha_w],
                "arm_length_m": round(arm_len, 4),
                "reach_pct": round(reach_pct, 1),
                "elbow_angle_deg": round(elbow_deg, 1),
                "elbow_outward_m": elbow_outward_m,
                "bicep_roll_deg": bicep_roll_deg,
                "wrist_sliders_deg": {
                    "flex": round(math.degrees(lim_eul.x), 2),
                    "roll": round(math.degrees(lim_eul.y), 2),
                    "wave": round(math.degrees(lim_eul.z), 2),
                },
                "hand_frame": {
                    "origin": [round(v, 5) for v in h_w],
                    "F": [round(v, 5) for v in F_w],
                    "S": [round(v, 5) for v in S_w],
                    "P": [round(v, 5) for v in P_w],
                },
                "pad_p": {d: [round(v, 5) for v in p] for d, p in fk_w["pad_p"].items()},
                "tips": {d: [round(v, 5) for v in segs[-1][1]] for d, segs in fk_w["segments"].items()},
                "finger_angles": m.capture_pose_from_rig(),
            }
        props_info = {}
        on_bones = set(prop_meshes_on_bones(rig))
        listed = on_bones | {child for o in on_bones for child in o.children if child.type == "MESH"}
        for obj in bpy.data.objects:
            if obj.type != "MESH":
                continue
            if obj in listed:
                bb = [Vector(c) for c in obj.bound_box]
                mn = Vector((min(v.x for v in bb), min(v.y for v in bb), min(v.z for v in bb)))
                mx = Vector((max(v.x for v in bb), max(v.y for v in bb), max(v.z for v in bb)))
                c_loc = (mn + mx) * 0.5
                half = [(mx.x - mn.x) * 0.5, (mx.y - mn.y) * 0.5, (mx.z - mn.z) * 0.5]
                W = obj.matrix_world
                m3 = W.to_3x3()
                w_corners = [W @ v for v in bb]
                props_info[obj.name] = {
                    "parent_bone": obj.parent_bone if obj.parent == rig else (obj.parent.name if obj.parent else None),
                    "origin_world_m": [round(v, 5) for v in W.translation],
                    "center_world_m": [round(v, 5) for v in (W @ c_loc)],
                    "local_center_m": [round(v, 5) for v in c_loc],
                    "half_extents_m": [round(v, 5) for v in half],
                    "axes_world": {
                        "x": [round(v, 5) for v in (m3 @ Vector((1, 0, 0))).normalized()],
                        "y": [round(v, 5) for v in (m3 @ Vector((0, 1, 0))).normalized()],
                        "z": [round(v, 5) for v in (m3 @ Vector((0, 0, 1))).normalized()],
                    },
                    "world_aabb_min": [round(min(v[i] for v in w_corners), 5) for i in range(3)],
                    "world_aabb_max": [round(max(v[i] for v in w_corners), 5) for i in range(3)],
                }
        return {"frame": scene.frame_current, "camera": cam_info, "hands": hands, "props": props_info}

    if cmd == "set_hand_transform":
        side = str(args.get("side", "r")).lower()
        S = side.upper()
        save_key = bool(args.get("save_key", True))
        pb = rig.pose.bones.get(f"CTRL_Hand_{S}")
        if not pb:
            raise RuntimeError(f"Control bone 'CTRL_Hand_{S}' not found.")
        pre_look = _snapshot_pose(rig) if args.get("look_basis") is not None else None
        pb_ua = rig.pose.bones.get(f"upperarm_{side}")
        sh_w = rig.matrix_world @ pb_ua.head if pb_ua else Vector()
        max_reach = 0.90 * _true_arm_length(rig, side)
        # 2.3.0 patch: carry_prop moves a held prop rigidly with the hand (its frame relative to the hand bone is kept),
        # so moving a hand that holds something is checked as one move. Moving the hand alone into the still prop was
        # refused as "skin sinks" (AshenBrazier brazier moves, 17 Dec).
        carry = None
        if args.get("carry_prop"):
            cobj = bpy.data.objects.get(str(args["carry_prop"]))
            hb = rig.pose.bones.get(f"hand_{side}")
            if cobj is None or hb is None or cobj.parent != rig or cobj.parent_type != "BONE":
                raise RuntimeError(f"carry_prop '{args['carry_prop']}' must be a bone-parented prop mesh. Nothing moved.")
            bpy.context.view_layer.update()
            carry = (cobj, rig.pose.bones[cobj.parent_bone], (rig.matrix_world @ hb.matrix).inverted() @ cobj.matrix_world, hb)

        cur_w = rig.matrix_world @ pb.matrix
        target_pos = cur_w.translation.copy()
        if "world_pos_m" in args and args["world_pos_m"] is not None:
            target_pos = Vector(args["world_pos_m"])
        elif "cam_offset_cm" in args and args["cam_offset_cm"] is not None:
            cam = scene.camera or bpy.data.objects.get("FP_Camera")
            if not cam:
                raise RuntimeError("No camera found for cam_offset_cm.")
            rc, fc, uc = [float(v) * 0.01 for v in args["cam_offset_cm"]]
            cm3 = cam.matrix_world.to_3x3()
            target_pos = (
                cam.matrix_world.translation
                + (cm3 @ Vector((1, 0, 0))).normalized() * rc
                + (cm3 @ Vector((0, 0, -1))).normalized() * fc
                + (cm3 @ Vector((0, 1, 0))).normalized() * uc
            )

        # Clamp arm reach <= 90% so elbows stay visibly bent
        reach_vec = target_pos - sh_w
        clamped_reach = False
        if reach_vec.length > max_reach:
            target_pos = sh_w + reach_vec.normalized() * max_reach
            clamped_reach = True

        # Orientation update
        if "look_basis" in args and args["look_basis"] is not None:
            lb = args["look_basis"]
            F_t = Vector(lb["F"]).normalized()
            P_t = Vector(lb["P"])
            P_t = (P_t - F_t * P_t.dot(F_t)).normalized()
            # Ensure right-handed frame matching current hand handedness
            m_hk = hk.get_hand_model(rig, side)
            fk_w, _ = m_hk.fk_from_live_rig(use_world=True)
            _, F_cur, S_cur, P_cur = fk_w["hand_frame"]
            det_sign = 1.0 if F_cur.cross(S_cur).dot(P_cur) >= 0 else -1.0
            S_t = P_t.cross(F_t).normalized() if det_sign > 0 else F_t.cross(P_t).normalized()
            R_cur = Matrix((F_cur, S_cur, P_cur)).transposed()
            R_tgt = Matrix((F_t, S_t, P_t)).transposed()
            R_delta = R_tgt @ R_cur.inverted()
            new_rot = R_delta @ cur_w.to_3x3()
            new_w = new_rot.to_4x4()
            new_w.translation = target_pos
        elif "world_euler_deg" in args and args["world_euler_deg"] is not None:
            rx, ry, rz = [math.radians(float(v)) for v in args["world_euler_deg"]]
            new_w = Euler((rx, ry, rz), "XYZ").to_matrix().to_4x4()
            new_w.translation = target_pos
        else:
            new_w = cur_w.copy()
            new_w.translation = target_pos

        pb.matrix = rig.matrix_world.inverted() @ new_w
        pb.scale = (1.0, 1.0, 1.0)
        look_iter = None
        if "look_basis" in args and args["look_basis"] is not None:
            look_iter = (F_t, P_t, target_pos)
        pb_pole = rig.pose.bones.get(f"CTRL_Elbow_{S}")
        if pb_pole:
            pole_target = None
            if "elbow_pos_m" in args and args["elbow_pos_m"] is not None:
                pole_target = Vector(args["elbow_pos_m"])
            elif "elbow_offset_cm" in args and args["elbow_offset_cm"] is not None:
                cam = scene.camera or bpy.data.objects.get("FP_Camera")
                if cam:
                    rc, fc, uc = [float(v) * 0.01 for v in args["elbow_offset_cm"]]
                    cm3 = cam.matrix_world.to_3x3()
                    pole_target = (
                        target_pos
                        + (cm3 @ Vector((1, 0, 0))).normalized() * rc
                        + (cm3 @ Vector((0, 0, -1))).normalized() * fc
                        + (cm3 @ Vector((0, 1, 0))).normalized() * uc
                    )
            if pole_target is not None:
                pm_w = rig.matrix_world @ pb_pole.matrix
                pm_w.translation = pole_target
                pb_pole.matrix = rig.matrix_world.inverted() @ pm_w
                pb_pole.scale = (1.0, 1.0, 1.0)

        bpy.context.view_layer.update()
        # 2.2.2: the hand's rotation rides the IK forearm (copy-rotation through the offset bone), so one delta from the
        # current frame misses the asked basis by up to 70 deg once the elbow moves (musket example B-59). Re-apply the
        # remaining delta until the measured hand frame matches (<0.3 deg) or 8 rounds pass.
        look_err_deg = None
        if look_iter is not None:
            F_t, P_t, tpos = look_iter
            for _it in range(8):
                fk_w, _ = hk.get_hand_model(rig, side).fk_from_live_rig(use_world=True)
                _, F_cur, S_cur, P_cur = fk_w["hand_frame"]
                det_sign = 1.0 if F_cur.cross(S_cur).dot(P_cur) >= 0 else -1.0
                S_t = P_t.cross(F_t).normalized() if det_sign > 0 else F_t.cross(P_t).normalized()
                R_cur = Matrix((F_cur, S_cur, P_cur)).transposed()
                R_tgt = Matrix((F_t, S_t, P_t)).transposed()
                R_delta = R_tgt @ R_cur.inverted()
                look_err_deg = math.degrees(R_delta.to_quaternion().angle)
                if look_err_deg < 0.3:
                    break
                cw_ = rig.matrix_world @ pb.matrix
                nw_ = (R_delta @ cw_.to_3x3()).to_4x4(); nw_.translation = tpos
                pb.matrix = rig.matrix_world.inverted() @ nw_
                pb.scale = (1.0, 1.0, 1.0)
                bpy.context.view_layer.update()
        # 2.3.0 patch (17 Dec, CopperShutter): a basis the arm cannot take (the forearm's roll limit, the IK chain) left the
        # loop at 109-149 deg off and still answered success with a wrong pose keyed. Over LOOK_TOL_DEG the hand goes back
        # and the call is refused, so a pose that does not match the asked frame never passes.
        if look_err_deg is not None and look_err_deg > LOOK_TOL_DEG:
            _restore_pose(rig, pre_look); bpy.context.view_layer.update()
            raise RuntimeError(
                f"REFUSED: look_basis not reached ({look_err_deg:.1f} deg off after 8 rounds; limit {LOOK_TOL_DEG:.0f}). "
                "Nothing moved. HINT: the asked palm direction needs more forearm roll than the arm allows from this elbow: "
                "turn the prop to suit the hand's natural roll, or move the elbow pole (elbow_offset_cm) so the forearm "
                "points along the grip.")
        if pre_look is not None:
            _drop_snapshot(pre_look)
        # 2.3.0: optional wrist straightening. The hand takes exactly the aim it is given, so a far or low target leaves
        # the wrist cocked past the grip limit and no elbow change can fix it (PlumbRidiculous and TerracottaTail each
        # wrote their own search for this). Turn the hand's aim toward the forearm, about the wrist, by just enough to
        # bring the bend under the limit; the IK forearm follows, so re-measure and repeat.
        bend_before = bend_after = aim_turned = None
        lim = args.get("max_wrist_bend_deg")
        if lim is not None:
            lim = max(0.0, float(lim))
            m_hk = hk.get_hand_model(rig, side)
            for _it in range(12):
                fk_w, _ = m_hk.fk_from_live_rig(use_world=True)
                F_cur = fk_w["hand_frame"][1]
                wb = hk.wrist_bend_world_deg(rig, m_hk.hand_bone, F_cur)
                if wb is None:
                    break
                bend, fa = wb
                if bend_before is None:
                    bend_before = bend
                bend_after = bend
                if bend <= lim:
                    break
                axis = F_cur.cross(fa)
                if axis.length < 1e-6:
                    break
                step = math.radians(bend - lim + 0.3)
                Rz = Matrix.Rotation(step, 3, axis.normalized())
                cw_ = rig.matrix_world @ pb.matrix
                nw_ = (Rz @ cw_.to_3x3()).to_4x4(); nw_.translation = cw_.translation
                pb.matrix = rig.matrix_world.inverted() @ nw_
                pb.scale = (1.0, 1.0, 1.0)
                bpy.context.view_layer.update()
                aim_turned = (aim_turned or 0.0) + math.degrees(step)
            else:
                fk_w, _ = m_hk.fk_from_live_rig(use_world=True)
                wb = hk.wrist_bend_world_deg(rig, m_hk.hand_bone, fk_w["hand_frame"][1])
                bend_after = wb[0] if wb else bend_after
        if carry is not None:
            cobj, cpb, rel, hb = carry
            bpy.context.view_layer.update()
            W_des = (rig.matrix_world @ hb.matrix) @ rel
            delta_w = W_des @ cobj.matrix_world.inverted()
            cpb.matrix = rig.matrix_world.inverted() @ (delta_w @ (rig.matrix_world @ cpb.matrix))
            cpb.scale = (1.0, 1.0, 1.0)
            bpy.context.view_layer.update()
        if save_key:
            key_all_controls(rig, scene.frame_current)
        res_w = rig.matrix_world @ pb.matrix
        out = {
            "side": side,
            "world_pos_m": [round(v, 5) for v in res_w.translation],
            "look_error_deg": None if look_err_deg is None else round(look_err_deg, 2),
            "clamped_reach": clamped_reach,
            "frame": scene.frame_current,
        }
        if lim is not None:
            out["wrist_bend_before_deg"] = None if bend_before is None else round(bend_before, 1)
            out["wrist_bend_deg"] = None if bend_after is None else round(bend_after, 1)
            out["aim_turned_deg"] = round(aim_turned or 0.0, 1)
            if bend_after is not None and bend_after > lim + 0.5:
                out["warning"] = (f"wrist still bent {bend_after:.1f} deg (asked <= {lim:.0f}): move the hand target or the "
                                  "elbow pole; the aim alone cannot straighten it.")
        return out

    if cmd == "set_prop_transform":
        prop_bone = str(args.get("prop", ""))
        save_key = bool(args.get("save_key", True))
        named = bpy.data.objects.get(prop_bone)
        if prop_bone not in rig.pose.bones and named and named.parent == rig and named.parent_type == "BONE":
            prop_bone = named.parent_bone
        if prop_bone not in rig.pose.bones:
            raise RuntimeError(f"Prop '{prop_bone}' is not a bone or bone-parented mesh. Known: {prop_bone_names(rig)}")
        pb = rig.pose.bones[prop_bone]

        # Find mesh parented to this prop bone so we can place by exact mesh OBB center & axes
        mesh_obj = None
        for obj in bpy.data.objects:
            if obj.type == "MESH" and obj.parent == rig and obj.parent_type == "BONE" and obj.parent_bone == prop_bone:
                mesh_obj = obj
                break

        mesh_keys = [k for k in ("axes_world", "center_world_m", "world_euler_deg") if args.get(k) is not None]
        if mesh_keys and not mesh_obj:
            raise RuntimeError(f"{mesh_keys} need a mesh parented to bone '{prop_bone}'. Nothing moved.")
        if not mesh_keys and args.get("world_pos_m") is None and args.get("slide_cm") is None:
            raise ValueError("Nothing to do: pass center_world_m, axes_world, world_euler_deg, world_pos_m or slide_cm.")
        if mesh_obj:  # the builder parks props hidden; placing one brings it back
            for shown in (mesh_obj, *mesh_obj.children):
                shown.hide_viewport = False
                shown.hide_render = False
            bpy.context.view_layer.update()  # a hidden object's matrix_world is stale until evaluated
        if mesh_keys:
            bb = [Vector(c) for c in mesh_obj.bound_box]
            c_loc = Vector((
                (min(v.x for v in bb) + max(v.x for v in bb)) * 0.5,
                (min(v.y for v in bb) + max(v.y for v in bb)) * 0.5,
                (min(v.z for v in bb) + max(v.z for v in bb)) * 0.5,
            ))
            W_cur = mesh_obj.matrix_world.copy()
            # Desired mesh world rotation
            if "axes_world" in args and args["axes_world"] is not None:
                ax = args["axes_world"]
                if "x" in ax and "z" in ax:
                    X = Vector(ax["x"]).normalized()
                    Z = Vector(ax["z"])
                    Z = (Z - X * Z.dot(X)).normalized()
                    Y = Z.cross(X).normalized()
                    R_des = Matrix((X, Y, Z)).transposed()
                elif "y" in ax and "z" in ax:
                    Z = Vector(ax["z"]).normalized()
                    Y = Vector(ax["y"])
                    Y = (Y - Z * Y.dot(Z)).normalized()
                    X = Y.cross(Z).normalized()
                    R_des = Matrix((X, Y, Z)).transposed()
                else:
                    raise ValueError("axes_world requires ('x' and 'z') or ('y' and 'z').")
            elif "world_euler_deg" in args and args["world_euler_deg"] is not None:
                rx, ry, rz = [math.radians(float(v)) for v in args["world_euler_deg"]]
                R_des = Euler((rx, ry, rz), "XYZ").to_matrix()
            else:
                R_des = W_cur.to_3x3()

            center_des = Vector(args["center_world_m"]) if ("center_world_m" in args and args["center_world_m"] is not None) else (W_cur @ c_loc)
            W_des = R_des.to_4x4()
            W_des.translation = center_des - (R_des @ c_loc)
            # Propagate exact delta onto the driving pose bone: pb_world_new = W_des @ W_cur^-1 @ pb_world_old
            delta_w = W_des @ W_cur.inverted()
            pb_w_old = rig.matrix_world @ pb.matrix
            pb.matrix = rig.matrix_world.inverted() @ (delta_w @ pb_w_old)
            pb.scale = (1.0, 1.0, 1.0)
        elif "world_pos_m" in args and args["world_pos_m"] is not None:
            pb_w = rig.matrix_world @ pb.matrix
            pb_w.translation = Vector(args["world_pos_m"])
            pb.matrix = rig.matrix_world.inverted() @ pb_w
            pb.scale = (1.0, 1.0, 1.0)

        # Optional sliding part (a drawer, a lid, a tray): offset a named child mesh along one local axis
        if args.get("slide_cm") is not None:
            part = bpy.data.objects.get(str(args.get("slide_object", "")))
            if not part:
                raise ValueError(f"slide_object '{args.get('slide_object')}' not found.")
            axis = {"x": 0, "y": 1, "z": 2}[str(args.get("slide_axis", "x")).lower()]
            loc = part.location.copy()
            loc[axis] = float(args["slide_cm"]) * 0.01
            part.location = loc

        bpy.context.view_layer.update()
        if save_key:
            key_all_controls(rig, scene.frame_current)
        out = {"prop": prop_bone, "frame": scene.frame_current}
        # An unkeyed move on a prop bone that already has keys is undone by the next frame change (Blender re-reads the
        # action), so the move looked done but every later check measured the old place (PlumbRidiculous folio, 14 Dec).
        act = rig.animation_data.action if rig.animation_data else None
        if not save_key and act is not None:
            dp = f'pose.bones["{prop_bone}"]'
            curves = []
            try:
                curves = [fc for fc in act.fcurves if fc.data_path.startswith(dp)]
            except AttributeError:  # Blender 5.x layered actions keep curves in channelbags
                for layer in getattr(act, "layers", []):
                    for strip in getattr(layer, "strips", []):
                        for bag in getattr(strip, "channelbags", []):
                            curves += [fc for fc in bag.fcurves if fc.data_path.startswith(dp)]
            if curves:
                out["unkeyed_on_animated"] = True
                out["warning"] = (f"'{prop_bone}' has keys in '{act.name}' and this move was not keyed (save_key=False): the next "
                                  "frame change puts it back. Check it in this frame only, or pass save_key=True.")
        if mesh_obj:
            bb = [Vector(c) for c in mesh_obj.bound_box]
            c_loc = Vector((
                (min(v.x for v in bb) + max(v.x for v in bb)) * 0.5,
                (min(v.y for v in bb) + max(v.y for v in bb)) * 0.5,
                (min(v.z for v in bb) + max(v.z for v in bb)) * 0.5,
            ))
            out["center_world_m"] = [round(v, 5) for v in (mesh_obj.matrix_world @ c_loc)]
        return out

    if cmd == "set_finger_angles":
        global _GUARD_BUSY
        side = str(args.get("side", "r")).lower()
        finger = str(args.get("finger", "index")).lower()
        ang = args.get("angles") or {}
        save_key = bool(args.get("save_key", True))
        spread_ref = str(args.get("spread_ref", "closed"))
        scheme = hk.detect_scheme(rig)
        m = hk.get_hand_model(rig, side)
        cur = m.capture_pose_from_rig()
        _GUARD_BUSY = True
        try:
            if finger == "thumb":
                td = cur["thumb"]
                abd = float(ang.get("palmar_abd", ang.get("abd", td["palmar_abd"])))
                flx = float(ang.get("opp_adduct", ang.get("flex", td["opp_adduct"])))
                prn = float(ang.get("pronation_roll", ang.get("pron", td["pronation_roll"])))
                mcp = float(ang.get("mcp", td["mcp"]))
                ip = float(ang.get("ip", td["ip"]))
                quats = m.thumb_quats_anat(abd, flx, prn, mcp, ip)
                _apply_anat_to_single_digit(rig, m, scheme, side, "thumb", quats, keyframe=save_key)
                applied = {"palmar_abd": abd, "opp_adduct": flx, "pronation_roll": prn, "mcp": mcp, "ip": ip}
            else:
                if finger not in ("index", "middle", "ring", "pinky"):
                    raise ValueError(f"Unknown finger '{finger}'.")
                fd = cur["fingers"][finger]
                sp = float(ang.get("spread", ang.get("splay", fd["spread"])))
                mcp = float(ang.get("mcp", fd["mcp"]))
                pip = float(ang.get("pip", fd["pip"]))
                dip = float(ang.get("dip", fd["dip"]))
                quats = m.finger_quats_anat(finger, sp, mcp, pip, dip, spread_ref=spread_ref)
                _apply_anat_to_single_digit(rig, m, scheme, side, finger, quats, keyframe=save_key)
                applied = {"spread": sp, "mcp": mcp, "pip": pip, "dip": dip}
            bpy.context.view_layer.update()
        finally:
            _GUARD_BUSY = False
        fk_w, _ = m.fk_from_live_rig(use_world=True)
        return {
            "side": side,
            "finger": finger,
            "applied": applied,
            "pad_p_world": [round(v, 5) for v in fk_w["pad_p"][finger]],
            "frame": scene.frame_current,
        }

    if cmd == "check_grip_contact":
        global _TACTILE_DOTS
        side = str(args.get("side", "l")).lower()
        check_env = bool(args.get("check_environment", True))
        target_prop = args.get("target_prop_name")
        res = tp.verify_tactile_physics(
            rig,
            side,
            grip_type=args.get("grip_type"),
            check_environment=check_env,
            target_prop_name=target_prop,
            extra_held=args.get("extra_held"),
            extended_ok=args.get("extended_ok"),
            orient=args.get("orient"),
        )
        _TACTILE_DOTS = res.pop("hud_dots", {"touch": [], "clip": []})
        if "min_wrap_deg" in args:   # 2.2.7: the wrap check itself lives in tactile_physics / wrap_check
            res["min_wrap_deg_note"] = "set wrap_check.MIN_WRAP_DEG to change the limit"
        res["frame"] = scene.frame_current
        for area in getattr(ctx.screen, "areas", []):
            if area.type == "VIEW_3D":
                area.tag_redraw()
        return res

    if cmd == "squeeze_to_contact":
        side = str(args.get("side", "r")).lower()
        fingers = args.get("fingers") or ["index", "middle"]
        pinch_strength = float(args.get("pinch_strength", 0.55))
        target_prop = args.get("target_prop_name")
        save_key = bool(args.get("save_key", True))
        out = tp.squeeze_fingers_to_surface(
            rig, side, fingers=fingers, pinch_strength=pinch_strength,
            target_prop_name=target_prop, grip_type=str(args.get("grip_type", "hold")), keyframe=save_key,
        )
        _TACTILE_DOTS = out["physics"].pop("hud_dots", {"touch": [], "clip": []})
        if save_key:
            key_all_controls(rig, scene.frame_current)
        out["frame"] = scene.frame_current
        return out

    if cmd == "set_studio_camera":
        view = str(args.get("view", "fp")).lower()
        valid = ("fp", "front", "back", "left", "right", "top", "bottom", "three_quarter", "focus_l", "focus_r")
        if view not in valid:
            raise ValueError(f"Unknown view '{view}'. Valid: {valid}")
        if bpy.app.background or not fcam._find_view3d_region(ctx)[2]:
            raise RuntimeError("No 3D viewport to move (headless?). Use render_hand_preview instead.")
        res = fcam.set_studio_view(ctx, view, rig=rig)
        yaw = float(args.get("orbit_deg", 0.0))
        pitch = float(args.get("pitch_deg", 0.0))
        zoom = float(args.get("zoom_factor", 1.0))
        if abs(yaw) > 1e-4 or abs(pitch) > 1e-4 or abs(zoom - 1.0) > 1e-4:
            fcam.orbit_studio_view(ctx, yaw_deg=yaw, pitch_deg=pitch, zoom_factor=zoom)
        return res

    if cmd == "paint_grip_zone":
        prop_name = str(args.get("prop_name", ""))
        prop_obj = bpy.data.objects.get(prop_name)
        if not prop_obj:
            raise RuntimeError(f"Prop object '{prop_name}' not found.")
        side = str(args.get("side", "r")).lower()
        surface = str(args.get("surface", "thumb")).lower()
        if surface not in gp.SURFACE_COLORS:
            raise ValueError(f"surface must be one of {list(gp.SURFACE_COLORS)} (palm solving is not supported).")
        face_side = args.get("face_side", "left")
        world_point = args.get("world_point")
        zone = gp.paint_zone_by_side(prop_obj, side, surface, face_side=face_side, world_point=world_point)
        scene.fphs.paint_prop = prop_obj.name
        for area in getattr(ctx.screen, "areas", []):
            if area.type == "VIEW_3D":
                area.tag_redraw()
        return {"prop": prop_name, "zone": zone}

    if cmd == "solve_painted_grip":
        side = str(args.get("side", "r")).lower()
        prop_name = str(args.get("prop_name") or scene.fphs.paint_prop)
        prop_obj = bpy.data.objects.get(prop_name)
        if not prop_obj:
            raise RuntimeError(f"Prop object '{prop_name}' not found.")
        save_key = bool(args.get("save_key", True))
        out = gp.solve_painted_grip(rig, side, prop_obj, grip_type=args.get("grip_type"), keyframe=save_key)
        _TACTILE_DOTS = out["physics"].pop("hud_dots", {"touch": [], "clip": []})
        if save_key:
            key_all_controls(rig, scene.frame_current)
        for area in getattr(ctx.screen, "areas", []):
            if area.type == "VIEW_3D":
                area.tag_redraw()
        out["frame"] = scene.frame_current
        return out

    if cmd in CONTACT_SOLVER_COMMANDS:
        import contact_solver as cs
        out = cs.dispatch(rig, cmd, args)
        out["frame"] = scene.frame_current
        return out

    raise ValueError(f"Unknown MCP command: {cmd}")


_MCP_MAX_REQUEST = 1024 * 1024
_MCP_LOCK = threading.Lock()


def _mcp_handle_connection(conn):
    conn.settimeout(10.0)
    data = b""
    while b"\n" not in data:
        chunk = conn.recv(65536)
        if not chunk:
            break
        data += chunk
        if len(data) > _MCP_MAX_REQUEST:
            raise ValueError("Request too large.")
    if not data:
        return
    try:
        req = json.loads(data.decode("utf-8").strip())
        ev = threading.Event()
        box = {"started": False, "cancelled": False}
        _MCP_QUEUE.put((req, ev, box))
        ev.wait(timeout=25.0)
        with _MCP_LOCK:
            resp = box.get("resp")
            if resp is None:
                if box["started"]:
                    error = "Blender is still running this command. Do not send it again; check get_rig_state."
                else:
                    box["cancelled"] = True
                    error = "Blender was busy; the command was cancelled and did not run."
                resp = {"ok": False, "error": error}
    except Exception as exc:
        resp = {"ok": False, "error": str(exc)}
    conn.sendall((json.dumps(resp) + "\n").encode("utf-8"))


def _mcp_socket_loop(server_sock, stop_event):
    server_sock.settimeout(0.5)
    while not stop_event.is_set():
        try:
            conn, _ = server_sock.accept()
        except socket.timeout:
            continue
        except OSError:
            break
        # One bad client (idle, reset, oversized) must never end the listener thread
        try:
            with conn:
                _mcp_handle_connection(conn)
        except Exception as exc:
            print(f"FP Hand Studio MCP Bridge: dropped a connection ({exc})")


def _check_expected_blend(expected):
    if not expected:
        return
    opened = bpy.data.filepath

    def norm(path):
        return os.path.normcase(os.path.realpath(path)) if path else ""

    if norm(opened) != norm(expected):
        raise RuntimeError(
            f"Live Blender has '{opened or 'an unsaved file'}' open, not '{expected}'. Nothing was changed."
        )


def _poll_mcp_queue():
    while not _MCP_QUEUE.empty():
        try:
            req, ev, box = _MCP_QUEUE.get_nowait()
        except queue.Empty:
            break
        with _MCP_LOCK:
            if box["cancelled"]:
                continue
            box["started"] = True
        try:
            _check_expected_blend(req.get("expect_blend"))
            res = dispatch_mcp_command(req.get("cmd", ""), req.get("args", {}))
            resp = {"ok": True, "result": res}
        except Exception as exc:
            resp = {"ok": False, "error": str(exc)}
        with _MCP_LOCK:
            box["resp"] = resp
        ev.set()
    return 0.05


def _start_mcp_bridge():
    global _MCP_SERVER_SOCK, _MCP_STOP_EVENT
    if bpy.app.background or _MCP_SERVER_SOCK is not None:
        return
    try:
        sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        if hasattr(socket, "SO_EXCLUSIVEADDRUSE"):  # Windows: stop two Blenders sharing the port
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_EXCLUSIVEADDRUSE, 1)
        else:
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        sock.bind(("127.0.0.1", _MCP_PORT))
        sock.listen(4)
        _MCP_SERVER_SOCK = sock
        _MCP_STOP_EVENT = threading.Event()
        t = threading.Thread(target=_mcp_socket_loop, args=(sock, _MCP_STOP_EVENT), daemon=True)
        t.start()
        if not bpy.app.timers.is_registered(_poll_mcp_queue):
            bpy.app.timers.register(_poll_mcp_queue, first_interval=0.05, persistent=True)
        print(f"FP Hand Studio MCP Bridge listening on 127.0.0.1:{_MCP_PORT}")
    except OSError as exc:
        print(f"FP Hand Studio MCP Bridge skipped ({exc})")


def _stop_mcp_bridge():
    global _MCP_SERVER_SOCK, _MCP_STOP_EVENT
    if _MCP_STOP_EVENT is not None:
        _MCP_STOP_EVENT.set()
        _MCP_STOP_EVENT = None
    if _MCP_SERVER_SOCK is not None:
        try:
            _MCP_SERVER_SOCK.close()
        except OSError:
            pass
        _MCP_SERVER_SOCK = None
    if bpy.app.timers.is_registered(_poll_mcp_queue):
        bpy.app.timers.unregister(_poll_mcp_queue)


def register():
    global _DRAW_HANDLE_2D, _DRAW_HANDLE_3D
    for c in CLASSES:
        bpy.utils.register_class(c)
    bpy.types.Scene.fphs = bpy.props.PointerProperty(type=FPHandStudioProps)
    bpy.types.VIEW3D_MT_pose_context_menu.prepend(_draw_pose_context_menu)
    if _on_depsgraph_update not in bpy.app.handlers.depsgraph_update_post:
        bpy.app.handlers.depsgraph_update_post.append(_on_depsgraph_update)
    if not bpy.app.background:
        _DRAW_HANDLE_2D = bpy.types.SpaceView3D.draw_handler_add(_draw_collision_hud_2d, (), "WINDOW", "POST_PIXEL")
        _DRAW_HANDLE_3D = bpy.types.SpaceView3D.draw_handler_add(_draw_collision_marker_3d, (), "WINDOW", "POST_VIEW")
        _start_mcp_bridge()


def unregister():
    global _DRAW_HANDLE_2D, _DRAW_HANDLE_3D, _PREVIEW_COLL
    _stop_mcp_bridge()
    if _PREVIEW_COLL is not None:
        bpy.utils.previews.remove(_PREVIEW_COLL)
        _PREVIEW_COLL = None
    if _DRAW_HANDLE_2D is not None:
        bpy.types.SpaceView3D.draw_handler_remove(_DRAW_HANDLE_2D, "WINDOW")
        _DRAW_HANDLE_2D = None
    if _DRAW_HANDLE_3D is not None:
        bpy.types.SpaceView3D.draw_handler_remove(_DRAW_HANDLE_3D, "WINDOW")
        _DRAW_HANDLE_3D = None
    if _on_depsgraph_update in bpy.app.handlers.depsgraph_update_post:
        bpy.app.handlers.depsgraph_update_post.remove(_on_depsgraph_update)
    bpy.types.VIEW3D_MT_pose_context_menu.remove(_draw_pose_context_menu)
    del bpy.types.Scene.fphs
    for c in reversed(CLASSES):
        bpy.utils.unregister_class(c)


if __name__ == "__main__":
    register()
