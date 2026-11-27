"""1-Click Studio Camera System for FP Hand Studio.

Instant viewport switching without manual orbiting:
  - FP (First-Person eye camera)
  - Front / Back / Left / Right / Top / Bottom / 3/4 Depth Audit
  - Focus Left Hand / Focus Right Hand / Focus Both Hands
  - Quick Orbit (+-30 deg), Pitch (+-15 deg), Zoom In/Out, and Lock Camera to View
"""
import math
import bpy
from mathutils import Vector, Quaternion, Euler
import hand_kinematics as hk


def _get_fp_basis(scene):
    cam = scene.camera or bpy.data.objects.get("FP_Camera")
    if cam:
        m3 = cam.matrix_world.to_3x3()
        return (
            cam.matrix_world.translation.copy(),
            (m3 @ Vector((0, 0, -1))).normalized(),
            (m3 @ Vector((1, 0, 0))).normalized(),
            (m3 @ Vector((0, 1, 0))).normalized(),
        )
    return Vector((0, 0.24, 1.38)), Vector((0, -1, 0)), Vector((-1, 0, 0)), Vector((0, 0, 1))


def _compute_focus_target(rig, side="both"):
    scene = bpy.context.scene
    eye, fwd, right, up = _get_fp_basis(scene)
    if not rig:
        return eye + fwd * 0.42
    pts = []
    sides = ("l", "r") if side == "both" else (side,)
    for s in sides:
        try:
            m = hk.get_hand_model(rig, s)
            fk_w, _ = m.fk_from_live_rig(use_world=True)
            h_w, F_w, _, P_w = fk_w["hand_frame"]
            pts.append(h_w + F_w * 0.065 + P_w * 0.01)
        except Exception:
            pb = rig.pose.bones.get(f"hand_{s}")
            if pb:
                pts.append(rig.matrix_world @ pb.head)
    if not pts:
        return eye + fwd * 0.42
    return sum(pts, Vector()) / len(pts)


def _find_view3d_region(context):
    if context and context.area and context.area.type == "VIEW_3D":
        return context.area, context.space_data, context.region_data
    scr = getattr(context, "screen", None) or (bpy.context.window.screen if bpy.context.window else None)
    if scr:
        for area in scr.areas:
            if area.type == "VIEW_3D":
                sp = area.spaces.active
                return area, sp, sp.region_3d
    return None, None, None


def set_studio_view(context, view_id, rig=None):
    """Switch the active 3D viewport to a clean studio camera angle."""
    view_id = str(view_id).lower()
    scene = context.scene if context else bpy.context.scene
    area, space, r3d = _find_view3d_region(context)
    eye, fwd, right, up = _get_fp_basis(scene)

    if view_id == "fp":
        cam = scene.camera or bpy.data.objects.get("FP_Camera")
        if cam and scene.camera != cam:
            scene.camera = cam
        if r3d:
            r3d.view_perspective = "CAMERA"
        if area:
            area.tag_redraw()
        return {"view": "fp", "mode": "CAMERA"}

    if view_id == "focus_l":
        target = _compute_focus_target(rig, "l")
        offset_dir = (-fwd * 0.72 - right * 0.55 + up * 0.35).normalized()
        dist = 0.24
    elif view_id == "focus_r":
        target = _compute_focus_target(rig, "r")
        offset_dir = (-fwd * 0.72 + right * 0.55 + up * 0.35).normalized()
        dist = 0.24
    else:
        target = _compute_focus_target(rig, "both")
        dist = 0.42
        if view_id == "front":
            offset_dir = -fwd
        elif view_id == "back":
            offset_dir = fwd
        elif view_id == "left":
            offset_dir = -right
        elif view_id == "right":
            offset_dir = right
        elif view_id == "top":
            offset_dir = (up * 0.99 - fwd * 0.14).normalized()
            dist = 0.44
        elif view_id == "bottom":
            offset_dir = (-up * 0.99 - fwd * 0.14).normalized()
            dist = 0.44
        elif view_id == "three_quarter":
            offset_dir = (-fwd * 0.78 + right * 0.36 + up * 0.50).normalized()
            dist = 0.30
        else:
            offset_dir = -fwd

    cam_pos = target + offset_dir * dist
    look_dir = (target - cam_pos).normalized()
    q_rot = look_dir.to_track_quat("-Z", "Y")

    if r3d:
        r3d.view_perspective = "PERSP"
        r3d.view_location = target
        r3d.view_distance = dist
        r3d.view_rotation = q_rot
    if area:
        area.tag_redraw()
    return {
        "view": view_id,
        "target": [round(v, 4) for v in target],
        "distance_m": round(dist, 3),
    }


def orbit_studio_view(context, yaw_deg=0.0, pitch_deg=0.0, zoom_factor=1.0):
    """Incrementally orbit or zoom the active 3D viewport around its focus target."""
    area, space, r3d = _find_view3d_region(context)
    if not r3d:
        return {"ok": False, "error": "No 3D Viewport found."}
    if r3d.view_perspective == "CAMERA":
        r3d.view_perspective = "PERSP"
    if abs(yaw_deg) > 1e-4:
        q_yaw = Quaternion(Vector((0, 0, 1)), math.radians(yaw_deg))
        r3d.view_rotation = (q_yaw @ r3d.view_rotation).normalized()
    if abs(pitch_deg) > 1e-4:
        right_ax = r3d.view_rotation @ Vector((1, 0, 0))
        q_pitch = Quaternion(right_ax, math.radians(pitch_deg))
        r3d.view_rotation = (q_pitch @ r3d.view_rotation).normalized()
    if abs(zoom_factor - 1.0) > 1e-4:
        r3d.view_distance = max(0.06, min(3.0, r3d.view_distance * zoom_factor))
    if area:
        area.tag_redraw()
    return {"ok": True, "distance_m": round(r3d.view_distance, 3)}
