"""Render crisp 256x256 visual thumbnails for all poses in hand_poses_library.json.

Run headless:
  blender.exe -b RuthHands_Edit.blend --python render_pose_thumbnails.py
"""
import json
import math
import os
import re
import sys
import bpy
from mathutils import Vector

STUDIO_DIR = r"C:\Ouiki\UnrealProjects_Framework\_tools\fp_hand_studio"
THUMB_DIR = os.path.join(STUDIO_DIR, "pose_thumbnails")
LIB_PATH = os.path.join(STUDIO_DIR, "hand_poses_library.json")

for _p in (STUDIO_DIR, os.path.join(STUDIO_DIR, "blender_addon")):
    if _p not in sys.path:
        sys.path.insert(0, _p)


def pose_slug(name):
    return re.sub(r"[^a-z0-9]+", "_", name.lower()).strip("_")


def render_single_pose_thumbnail(rig, pose_name, side="r", out_dir=THUMB_DIR):
    import hand_kinematics as hk

    os.makedirs(out_dir, exist_ok=True)
    out_path = os.path.join(out_dir, f"{pose_slug(pose_name)}.png")
    scene = bpy.context.scene
    cam = scene.camera or bpy.data.objects.get("FP_Camera")
    if not cam:
        return None

    # Hide scene props during clean hand-pose thumbnail capture
    hidden_props = []
    for obj in bpy.data.objects:
        if obj.type == "MESH" and obj.name.startswith("SM_") and not obj.hide_render:
            obj.hide_render = True
            hidden_props.append(obj)

    orig_loc, orig_rot, orig_ang = cam.location.copy(), cam.rotation_euler.copy(), cam.data.angle
    orig_rx, orig_ry = scene.render.resolution_x, scene.render.resolution_y
    orig_eng = scene.render.engine
    orig_fp = scene.render.filepath
    try:
        m = hk.get_hand_model(rig, side)
        fk_w, _ = m.fk_from_live_rig(use_world=True)
        h_w, F_w, S_w, P_w = fk_w["hand_frame"]
        hand_c = h_w + F_w * 0.068 + P_w * 0.015
        # Clean 3/4 palm-facing framing so every grip silhouette reads at thumbnail size
        cam.data.angle = math.radians(36.0)
        cam.location = hand_c + P_w * 0.145 - S_w * 0.085 - F_w * 0.055
        up_ref = F_w
        cam.rotation_euler = (hand_c - cam.location).normalized().to_track_quat("-Z", "Y").to_euler()

        scene.render.engine = "BLENDER_EEVEE"
        scene.render.resolution_x = 256
        scene.render.resolution_y = 256
        scene.render.filepath = out_path
        bpy.ops.render.render(write_still=True)
    finally:
        for obj in hidden_props:
            obj.hide_render = False
        cam.location, cam.rotation_euler, cam.data.angle = orig_loc, orig_rot, orig_ang
        scene.render.resolution_x, scene.render.resolution_y = orig_rx, orig_ry
        scene.render.engine = orig_eng
        scene.render.filepath = orig_fp
    return out_path


def main():
    import fp_hand_studio as fphs

    if not hasattr(bpy.types.Scene, "fphs"):
        fphs.register()

    scene = bpy.context.scene
    scene.frame_set(1)
    rig = fphs.get_active_rig(bpy.context)
    if not rig:
        raise RuntimeError("No armature found.")

    with open(LIB_PATH, "r", encoding="utf-8") as f:
        lib = json.load(f).get("poses", {})

    orig_act = rig.animation_data.action if rig.animation_data else None
    if rig.animation_data:
        rig.animation_data.action = None

    os.makedirs(THUMB_DIR, exist_ok=True)
    rendered = []
    try:
        for pname, pdata in lib.items():
            fphs.apply_pose_to_hand(rig, pdata, "r", blend=1.0, keyframe=False)
            bpy.context.view_layer.update()
            out = render_single_pose_thumbnail(rig, pname, side="r", out_dir=THUMB_DIR)
            rendered.append(out)
            print(f"THUMB_OK: {pname} -> {os.path.basename(out)}")
    finally:
        if rig.animation_data and orig_act:
            rig.animation_data.action = orig_act
    print(f"RENDERED_ALL_THUMBS: {len(rendered)}/{len(lib)}")


if __name__ == "__main__":
    main()
