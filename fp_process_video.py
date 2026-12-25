"""Step-by-step Blender 5.3 FP Hand Posing & Rigid-Body Physics Video Report.

Generates an MP4 video showing:
  1. Base Open-Palm Alignment (both hands open, mop parked)
  2. Underhand Open Palm + Prop Seating on Left Palm
  3. Final Posed Grip (3/4 orbit)
  4. Color-Coded Finger/Palm/Prop Contact & Penetration 360° Orbit
  5. Rigid-body drop illustration (72 frames): hand frozen, prop as a convex hull.
     It has no pass/fail and is NOT evidence that a grip is correct.

Usage:
  python _tools/heavy_lock.py --game LevelMinusTwo -- python _tools/fp_hand_studio/fp_process_video.py \
      --blend LevelMinusTwo/_work/hand_edit/LevelMinusTwo_FP_Edit.blend \
      --side l --prop <mesh> --out LevelMinusTwo/_work/hand_edit/process_report.mp4
"""
import argparse
import math
import os
import shutil
import subprocess
import sys
import tempfile

BLENDER_EXE = os.environ.get("BLENDER_EXE", r"C:\Program Files\Blender Foundation\Blender 5.3\blender.exe")


def _inside_blender(args):
    import bpy
    from mathutils import Vector, Matrix, Euler

    STUDIO_DIR = os.path.dirname(os.path.abspath(__file__))
    ADDON_PARENT = os.path.join(STUDIO_DIR, "blender_addon")
    for p in (STUDIO_DIR, ADDON_PARENT):
        if p not in sys.path:
            sys.path.insert(0, p)

    import hand_kinematics as hk
    import fp_hand_studio as fphs
    import fp_hand_audit_sheet as audit

    bpy.ops.wm.open_mainfile(filepath=os.path.abspath(args.blend))
    scene = bpy.context.scene
    scene.frame_set(args.frame)
    rig = next((o for o in bpy.data.objects if o.type == "ARMATURE"), None)
    if not rig:
        raise RuntimeError("No armature found in blend.")

    mesh_obj = hk.get_hand_model(rig, args.side).mesh
    prop_obj = bpy.data.objects.get(args.prop)
    if not prop_obj:
        raise RuntimeError(f"--prop '{args.prop}' not found in this file.")
    if prop_obj:
        prop_obj.hide_viewport = False
        prop_obj.hide_render = False

    # Ensure fast, crisp EEVEE/Workbench settings
    scene.render.resolution_x = args.width
    scene.render.resolution_y = args.height
    scene.render.resolution_percentage = 100
    scene.render.image_settings.file_format = "PNG"
    if hasattr(scene, "eevee"):
        scene.eevee.taa_render_samples = 8

    # Capture final posed state on frame
    bpy.context.view_layer.update()
    final_pose = {pb.name: pb.matrix_basis.copy() for pb in rig.pose.bones}
    final_action = rig.animation_data.action if rig.animation_data else None
    if rig.animation_data:
        rig.animation_data.action = None  # allow clean non-destructive step staging

    # Dedicated report camera
    cam_data = bpy.data.cameras.new("ProcessReportCam")
    cam_data.lens = 50.0
    cam_data.clip_start = 0.02
    cam_data.clip_end = 50.0
    cam_obj = bpy.data.objects.new("ProcessReportCam", cam_data)
    scene.collection.objects.link(cam_obj)
    scene.camera = cam_obj

    mb = rig.pose.bones.get(f"middle_01_{args.side}") or rig.pose.bones.get(f"hand_{args.side}")
    hand_center = (rig.matrix_world @ mb.head) if mb else Vector((0.0, -0.30, 1.20))
    both_mid = Vector((0.0, -0.26, 1.18))

    def _aim_cam(pos, target):
        cam_obj.location = pos
        cam_obj.rotation_euler = (target - pos).normalized().to_track_quat("-Z", "Y").to_euler()

    def _render_frame(idx, label, sublabel):
        fp = os.path.join(args.frames_dir, f"f_{idx:04d}.png")
        scene.render.filepath = fp
        bpy.ops.render.render(write_still=True)
        _stamp_hud(fp, label, sublabel, idx)

    def _stamp_hud(img_path, label, sublabel, idx):
        try:
            from PIL import Image, ImageDraw
            im = Image.open(img_path).convert("RGBA")
            draw = ImageDraw.Draw(im)
            w, h = im.size
            draw.rectangle([0, 0, w, 54], fill=(12, 16, 24, 210))
            draw.text((18, 10), f"STEP REPORT  |  {label}", fill=(255, 215, 110, 255))
            draw.text((18, 30), sublabel, fill=(215, 225, 240, 255))
            im.convert("RGB").save(img_path)
        except Exception:
            pass

    f_idx = 0

    # --- STEP 1: Base Open-Palm Pose (prop hidden, both palms open) ---
    if prop_obj:
        prop_obj.hide_render = True
    fphs.apply_pose_to_hand(rig, fphs.load_library()["poses"]["Open Palm (Flat)"], "l", blend=1.0, keyframe=False)
    fphs.apply_pose_to_hand(rig, fphs.load_library()["poses"]["Open Palm (Flat)"], "r", blend=1.0, keyframe=False)
    bpy.context.view_layer.update()
    for k in range(28):
        ang = math.radians(-25.0 + 50.0 * (k / 27.0))
        _aim_cam(both_mid + Vector((math.sin(ang) * 0.65, -math.cos(ang) * 0.65, 0.28)), both_mid)
        _render_frame(f_idx, "1/5  BASE OPEN PALMS (Zero Curl)", f"Rig Scale 1.000 | Straight wrists & open palms | Frame {f_idx}")
        f_idx += 1

    # --- STEP 2: Audited hand open with the prop in place ---
    if prop_obj:
        prop_obj.hide_render = False
    for pb in rig.pose.bones:
        pb.matrix_basis = final_pose[pb.name].copy()
    fphs.apply_pose_to_hand(rig, fphs.load_library()["poses"]["Open Palm (Flat)"], args.side, blend=1.0, keyframe=False)
    bpy.context.view_layer.update()
    for k in range(28):
        ang = math.radians(15.0 + 40.0 * (k / 27.0))
        _aim_cam(hand_center + Vector((math.sin(ang) * 0.36, -math.cos(ang) * 0.36, 0.16)), hand_center)
        _render_frame(f_idx, "2/5  SEAT PROP ON OPEN PALM", f"Side={args.side.upper()} open palm cradle before curling fingers | Frame {f_idx}")
        f_idx += 1

    # --- STEP 3: Curl Fingers & Thumb Into Posed Grip ---
    for k in range(36):
        t = min(1.0, k / 24.0)
        for pb in rig.pose.bones:
            pb.matrix_basis = final_pose[pb.name].copy()
        if t < 1.0:
            fphs.apply_pose_to_hand(rig, fphs.load_library()["poses"]["Open Palm (Flat)"], args.side, blend=(1.0 - t), keyframe=False)
        bpy.context.view_layer.update()
        ang = math.radians(55.0 - 95.0 * (k / 35.0))
        _aim_cam(hand_center + Vector((math.sin(ang) * 0.38, -math.cos(ang) * 0.38, 0.16)), hand_center)
        _render_frame(f_idx, "3/5  CURL FINGERS & THUMB INTO THE GRIP", f"Curl blend={t*100:.0f}% | 3/4 orbit inspection | Frame {f_idx}")
        f_idx += 1

    # --- STEP 4: Color-Coded Contact & Clipping Audit 360 Orbit ---
    for pb in rig.pose.bones:
        pb.matrix_basis = final_pose[pb.name].copy()
    bpy.context.view_layer.update()
    if mesh_obj:
        md = mesh_obj.data
        if "AuditCol" not in md.color_attributes:
            md.color_attributes.new(name="AuditCol", type="FLOAT_COLOR", domain="CORNER")
        ca = md.color_attributes["AuditCol"]
        vgs = {g.index: audit._classify_vg(g.name) for g in mesh_obj.vertex_groups}
        v_col = {}
        for v in md.vertices:
            best_w, best_c = 0.0, (0.76, 0.72, 0.68)
            for g in v.groups:
                if g.weight > best_w and g.group in vgs:
                    s_g, d_g, ph_g = vgs[g.group]
                    if d_g in audit.DIGIT_PALETTE:
                        pal = audit.DIGIT_PALETTE[d_g]
                        best_c = pal[min(ph_g, len(pal) - 1)]
                        best_w = g.weight
            v_col[v.index] = (*best_c, 1.0)
        for poly in md.polygons:
            for li in poly.loop_indices:
                ca.data[li].color = v_col[md.loops[li].vertex_index]
        cmat = bpy.data.materials.new("AuditHandColor")
        cmat.use_nodes = True
        nt = cmat.node_tree
        nt.nodes.clear()
        out_n = nt.nodes.new("ShaderNodeOutputMaterial")
        bsdf = nt.nodes.new("ShaderNodeBsdfPrincipled")
        attr_n = nt.nodes.new("ShaderNodeAttribute")
        attr_n.attribute_name = "AuditCol"
        nt.links.new(attr_n.outputs["Color"], bsdf.inputs["Base Color"])
        nt.links.new(bsdf.outputs["BSDF"], out_n.inputs["Surface"])
        md.materials.clear()
        md.materials.append(cmat)
    if prop_obj:
        pmat = bpy.data.materials.new("AuditPropCyan")
        pmat.use_nodes = True
        bsdf = pmat.node_tree.nodes.get("Principled BSDF")
        if bsdf:
            bsdf.inputs["Base Color"].default_value = (*audit.PROP_PALETTE[0], 1.0)
        prop_obj.data.materials.clear()
        prop_obj.data.materials.append(pmat)
    for k in range(60):
        ang = math.radians(360.0 * (k / 59.0))
        z_off = 0.08 * math.sin(ang * 2.0)
        _aim_cam(hand_center + Vector((math.sin(ang) * 0.28, -math.cos(ang) * 0.28, z_off)), hand_center)
        _render_frame(f_idx, "4/5  COLOR-CODED GRIP & CLIPPING AUDIT", "Red=Thumb  Yellow=Index  Green=Middle  Blue=Ring  Purple=Pinky  Grey=Palm  Cyan=Prop", )
        f_idx += 1

    # --- STEP 5: Real Blender Rigid-Body Gravity Physics Simulation ---
    # Illustration only: a frozen hand and a convex-hull prop show a rough drop, with no pass/fail
    if prop_obj and mesh_obj:
        deps = bpy.context.evaluated_depsgraph_get()
        # Freeze a passive copy of the posed hand mesh
        hand_eval = mesh_obj.evaluated_get(deps)
        hand_mesh_data = bpy.data.meshes.new_from_object(hand_eval)
        hand_rb = bpy.data.objects.new("Sim_Hand_Passive", hand_mesh_data)
        hand_rb.matrix_world = mesh_obj.matrix_world.copy()
        scene.collection.objects.link(hand_rb)

        # Duplicate prop as active rigid body
        prop_eval = prop_obj.evaluated_get(deps)
        prop_mesh_data = bpy.data.meshes.new_from_object(prop_eval)
        prop_rb = bpy.data.objects.new("Sim_Prop_Active", prop_mesh_data)
        prop_rb.matrix_world = prop_obj.matrix_world.copy()
        scene.collection.objects.link(prop_rb)
        # Copy cyan material so it renders clearly
        for m in prop_obj.data.materials:
            prop_rb.data.materials.append(m)

        # Hide original animated mesh & prop during physics playback
        mesh_obj.hide_render = True
        prop_obj.hide_render = True

        if not scene.rigidbody_world:
            bpy.ops.rigidbody.world_add()
        rbw = scene.rigidbody_world
        rbw.substeps_per_frame = 20
        rbw.solver_iterations = 20
        rbw.point_cache.frame_start = 1
        rbw.point_cache.frame_end = 72

        for obj_rb, rtype, shape, mass in (
            (hand_rb, "PASSIVE", "MESH", 0.0),
            (prop_rb, "ACTIVE", "CONVEX_HULL", args.mass_kg),
        ):
            bpy.context.view_layer.objects.active = obj_rb
            bpy.ops.rigidbody.object_add(type=rtype)
            rb = obj_rb.rigid_body
            rb.collision_shape = shape
            rb.friction = 0.65
            rb.restitution = 0.05
            rb.use_margin = True
            rb.collision_margin = 0.001
            if rtype == "ACTIVE":
                rb.mass = mass
                rb.linear_damping = 0.15
                rb.angular_damping = 0.25

        start_pos = prop_rb.matrix_world.translation.copy()
        scene.frame_start = 1
        scene.frame_end = 72
        for sim_f in range(1, 73):
            scene.frame_set(sim_f)
            bpy.context.view_layer.update()
            cur_pos = prop_rb.evaluated_get(bpy.context.evaluated_depsgraph_get()).matrix_world.translation
            disp_mm = (cur_pos - start_pos).length * 1000.0
            _aim_cam(both_mid + Vector((0.25, -0.58, 0.22)), both_mid)
            _render_frame(
                f_idx,
                "5/5  DROP ILLUSTRATION (NOT A GRIP TEST)",
                f"Sim Frame {sim_f}/72 | Friction=0.65 | Prop displacement: {disp_mm:.1f} mm",
            )
            f_idx += 1

    # Encode rendered PNG sequence to MP4 via Blender VSE (zero external ffmpeg required!)
    bpy.ops.wm.read_factory_settings(use_empty=True)
    vse_scene = bpy.context.scene
    vse_scene.sequence_editor_create()
    seq = vse_scene.sequence_editor
    strips = seq.strips if hasattr(seq, "strips") else seq.sequences
    pngs = sorted(f for f in os.listdir(args.frames_dir) if f.endswith(".png"))
    if not pngs:
        raise RuntimeError("No rendered frames found to encode.")
    strip = strips.new_image(
        name="ProcessReport",
        filepath=os.path.join(args.frames_dir, pngs[0]),
        channel=1,
        frame_start=1,
    )
    for fn in pngs[1:]:
        strip.elements.append(fn)

    vse_scene.frame_start = 1
    vse_scene.frame_end = len(pngs)
    vse_scene.render.fps = args.fps
    vse_scene.render.resolution_x = args.width
    vse_scene.render.resolution_y = args.height
    vse_scene.render.resolution_percentage = 100
    if hasattr(vse_scene.render.image_settings, "media_type"):
        vse_scene.render.image_settings.media_type = "VIDEO"
    else:
        vse_scene.render.image_settings.file_format = "FFMPEG"
    vse_scene.render.ffmpeg.format = "MPEG4"
    vse_scene.render.ffmpeg.codec = "H264"
    vse_scene.render.ffmpeg.constant_rate_factor = "MEDIUM"
    os.makedirs(os.path.dirname(os.path.abspath(args.out)), exist_ok=True)
    vse_scene.render.filepath = os.path.abspath(args.out)
    bpy.ops.render.render(animation=True)
    print("SAVED_VIDEO:", os.path.abspath(args.out))


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--blend", required=True)
    p.add_argument("--frame", type=int, default=1)
    p.add_argument("--side", default="l")
    p.add_argument("--prop", required=True)
    p.add_argument("--mass-kg", type=float, default=0.1, help="Prop mass used by the drop illustration.")
    p.add_argument("--out", required=True)
    p.add_argument("--width", type=int, default=960)
    p.add_argument("--height", type=int, default=540)
    p.add_argument("--fps", type=int, default=24)
    p.add_argument("--frames-dir", default="")
    p.add_argument("--inside-blender", action="store_true")
    args = p.parse_args(sys.argv[sys.argv.index("--") + 1:] if "--inside-blender" in sys.argv and "--" in sys.argv else None)

    if args.inside_blender:
        _inside_blender(args)
        return

    frames_dir = tempfile.mkdtemp(prefix="fp_proc_vid_")
    try:
        cmd = [
            BLENDER_EXE, "--background", "--python", os.path.abspath(__file__), "--",
            "--inside-blender", "--blend", os.path.abspath(args.blend),
            "--frame", str(args.frame), "--side", args.side, "--prop", args.prop, "--mass-kg", str(args.mass_kg),
            "--out", os.path.abspath(args.out),
            "--width", str(args.width), "--height", str(args.height), "--fps", str(args.fps),
            "--frames-dir", frames_dir,
        ]
        subprocess.run(cmd, check=True)
    finally:
        shutil.rmtree(frames_dir, ignore_errors=True)


if __name__ == "__main__":
    main()
