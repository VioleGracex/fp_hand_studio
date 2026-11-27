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


def render_single_pose_thumbnail(rig, pose_name, side="both", out_dir=THUMB_DIR):
    os.makedirs(out_dir, exist_ok=True)
    out_path = os.path.join(out_dir, f"{pose_slug(pose_name)}.png")
    scene = bpy.context.scene
    cam = scene.camera or bpy.data.objects.get("FP_Camera")
    if not cam:
        return None

    # Hide scene props during clean first-person both-hands thumbnail capture
    hidden_props = []
    for obj in bpy.data.objects:
        if obj.type == "MESH" and obj.name.startswith("SM_") and not obj.hide_render:
            obj.hide_render = True
            hidden_props.append(obj)

    orig_rx, orig_ry = scene.render.resolution_x, scene.render.resolution_y
    orig_eng = scene.render.engine
    orig_fp = scene.render.filepath
    orig_ang = cam.data.angle
    try:
        # First-Person Camera framing BOTH hands cleanly!
        cam.data.angle = math.radians(46.0)
        scene.render.engine = "BLENDER_EEVEE"
        scene.render.resolution_x = 320
        scene.render.resolution_y = 200
        scene.render.filepath = out_path
        bpy.ops.render.render(write_still=True)
    finally:
        for obj in hidden_props:
            obj.hide_render = False
        cam.data.angle = orig_ang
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
            fphs.apply_pose_to_hand(rig, pdata, "l", blend=1.0, keyframe=False)
            fphs.apply_pose_to_hand(rig, pdata, "r", blend=1.0, keyframe=False)
            bpy.context.view_layer.update()
            out = render_single_pose_thumbnail(rig, pname, side="both", out_dir=THUMB_DIR)
            rendered.append(out)
            print(f"THUMB_OK: {pname} -> {os.path.basename(out)}")
    finally:
        if rig.animation_data and orig_act:
            rig.animation_data.action = orig_act
    print(f"RENDERED_ALL_THUMBS: {len(rendered)}/{len(lib)}")


if __name__ == "__main__":
    main()
