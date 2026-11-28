"""
FP Hand Studio — Color-Coded 6-Side Physics Audit Contact Sheet Generator.

Paints every finger a distinct high-contrast color (with phalanx brightness gradient
from proximal -> middle -> distal tip) from bone vertex weights, masks out the
opposite hand during close-up views so it never clips the camera, renders 6 close-up
sides around the target prop + the full FP view, and stitches a labeled contact sheet
with a color legend bar. Non-destructive (never modifies or saves the .blend file).

Usage (from system Python):
    python _tools/fp_hand_audit_sheet.py \
        --blend "C:/.../RuthHands_Edit.blend" \
        --frame 60 --side l --prop SM_MatchboxSleeve \
        --out "C:/.../audit_colored_sheet.png"
"""

import argparse
import json
import os
import subprocess
import sys
import tempfile

BLENDER_EXE = r"C:\Program Files\Blender Foundation\Blender 5.3\blender.exe"

# High-contrast linear-ish sRGB colors per digit (base -> mid -> distal tip)
DIGIT_PALETTE = {
    "thumb":  [(0.72, 0.08, 0.08), (0.90, 0.18, 0.14), (1.00, 0.34, 0.26)],  # Red
    "index":  [(0.78, 0.45, 0.02), (0.95, 0.68, 0.05), (1.00, 0.88, 0.18)],  # Yellow / Gold
    "middle": [(0.08, 0.50, 0.14), (0.16, 0.72, 0.24), (0.34, 0.92, 0.40)],  # Green
    "ring":   [(0.06, 0.28, 0.72), (0.12, 0.50, 0.92), (0.28, 0.72, 1.00)],  # Blue
    "pinky":  [(0.48, 0.10, 0.62), (0.68, 0.20, 0.82), (0.86, 0.42, 0.98)],  # Purple / Magenta
    "palm":   [(0.76, 0.72, 0.68)],                                           # Neutral Light Grey
    "arm":    [(0.22, 0.25, 0.30)],                                           # Dark Slate
}

LEGEND_ITEMS = [
    ("Thumb",  (235, 65, 55)),
    ("Index",  (248, 190, 28)),
    ("Middle", (55, 195, 78)),
    ("Ring",   (45, 145, 245)),
    ("Pinky",  (195, 85, 235)),
    ("Palm",   (200, 192, 184)),
    ("Prop 1", (0, 225, 245)),
    ("Prop 2", (255, 120, 20)),
    ("Other",  (255, 45, 145)),
]

# High-contrast prop colors (distinct from Red/Yellow/Green/Blue/Purple fingers)
PROP_PALETTE = [
    (0.00, 0.82, 0.92),  # Primary target prop: Bright Cyan
    (0.95, 0.32, 0.02),  # Secondary prop (e.g. tray): Bright Orange
    (0.95, 0.08, 0.45),  # Tertiary props (e.g. matches): Hot Pink
    (0.55, 0.92, 0.05),  # Extra prop 4: Chartreuse
    (0.05, 0.85, 0.65),  # Extra prop 5: Mint Teal
]


def _classify_vg(name: str):
    """Return (side, digit, phalanx_idx) from a vertex group name."""
    low = name.lower()
    side = None
    if low.endswith("_l") or low.endswith(".l") or "_l_" in low or "left" in low:
        side = "l"
    elif low.endswith("_r") or low.endswith(".r") or "_r_" in low or "right" in low:
        side = "r"

    phalanx = 1
    if "01" in low or "_1" in low or "prox" in low:
        phalanx = 0
    elif "02" in low or "_2" in low or "mid" in low:
        phalanx = 1
    elif "03" in low or "_3" in low or "dist" in low or "tip" in low:
        phalanx = 2

    for digit in ("thumb", "index", "middle", "ring", "pinky"):
        if digit in low:
            return side, digit, phalanx

    if "hand" in low or "palm" in low or "metacarp" in low:
        return side, "palm", 0
    return side, "arm", 0


def _run_inside_blender(args):
    import bpy
    from mathutils import Vector

    scene = bpy.context.scene
    if args.frame is not None:
        scene.frame_set(args.frame)

    scene.render.image_settings.media_type = "IMAGE"
    scene.render.image_settings.file_format = "PNG"
    scene.render.resolution_x = args.tile_w
    scene.render.resolution_y = args.tile_h
    scene.render.resolution_percentage = 100

    # Find rigged hand mesh(es)
    hand_meshes = [o for o in bpy.data.objects if o.type == "MESH" and len(o.vertex_groups) > 5]
    if not hand_meshes:
        raise RuntimeError("No rigged hand mesh with vertex groups found in scene.")

    # Build color-coded material using vertex color attribute "AuditFingerColor"
    mat = bpy.data.materials.new("M_AuditFingerColors")
    mat.use_nodes = True
    nt = mat.node_tree
    nt.nodes.clear()
    out_node = nt.nodes.new("ShaderNodeOutputMaterial")
    bsdf = nt.nodes.new("ShaderNodeBsdfPrincipled")
    bsdf.inputs["Roughness"].default_value = 0.62
    if "Specular IOR Level" in bsdf.inputs:
        bsdf.inputs["Specular IOR Level"].default_value = 0.25
    attr = nt.nodes.new("ShaderNodeAttribute")
    attr.attribute_name = "AuditFingerColor"

    if args.xray:
        if hasattr(mat, "surface_render_method"):
            mat.surface_render_method = "BLENDED"
        transp_h = nt.nodes.new("ShaderNodeBsdfTransparent")
        mix_h = nt.nodes.new("ShaderNodeMixShader")
        mix_h.inputs["Fac"].default_value = 0.72
        nt.links.new(attr.outputs["Color"], bsdf.inputs["Base Color"])
        nt.links.new(transp_h.outputs["BSDF"], mix_h.inputs[1])
        nt.links.new(bsdf.outputs["BSDF"], mix_h.inputs[2])
        nt.links.new(mix_h.outputs["Shader"], out_node.inputs["Surface"])
    elif args.wireframe:
        wf = nt.nodes.new("ShaderNodeWireframe")
        wf.use_pixel_size = True
        wf.inputs["Size"].default_value = 1.15
        mix = nt.nodes.new("ShaderNodeMix")
        mix.data_type = "RGBA"
        mix.inputs["B"].default_value = (0.03, 0.04, 0.06, 1.0)
        wf_mul = nt.nodes.new("ShaderNodeMath")
        wf_mul.operation = "MULTIPLY"
        wf_mul.inputs[1].default_value = 0.72
        nt.links.new(wf.outputs["Fac"], wf_mul.inputs[0])
        nt.links.new(wf_mul.outputs["Value"], mix.inputs["Factor"])
        nt.links.new(attr.outputs["Color"], mix.inputs["A"])
        nt.links.new(mix.outputs["Result"], bsdf.inputs["Base Color"])
        nt.links.new(bsdf.outputs["BSDF"], out_node.inputs["Surface"])
    else:
        nt.links.new(attr.outputs["Color"], bsdf.inputs["Base Color"])
        nt.links.new(bsdf.outputs["BSDF"], out_node.inputs["Surface"])

    # Pre-build exact local OBB of target prop (immune to open-ended sleeves / non-watertight shells)
    import bmesh
    deps = bpy.context.evaluated_depsgraph_get()
    prop_obj = bpy.data.objects.get(args.prop) if args.prop else None
    prop_inv_mat = None
    obb_min = None
    obb_max = None
    do_bvh = args.wireframe or args.xray
    if do_bvh and prop_obj and prop_obj.type == "MESH":
        prop_eval = prop_obj.evaluated_get(deps)
        prop_inv_mat = prop_eval.matrix_world.inverted()
        bb = [Vector(c) for c in prop_eval.bound_box]
        obb_min = Vector((min(c.x for c in bb), min(c.y for c in bb), min(c.z for c in bb)))
        obb_max = Vector((max(c.x for c in bb), max(c.y for c in bb), max(c.z for c in bb)))

    def _obb_signed_dist_mm(pt_world):
        """Exact signed distance (mm) to closed prop OBB: negative = inside (clipping), positive = outside."""
        p = prop_inv_mat @ pt_world
        dx_min, dx_max = p.x - obb_min.x, obb_max.x - p.x
        dy_min, dy_max = p.y - obb_min.y, obb_max.y - p.y
        dz_min, dz_max = p.z - obb_min.z, obb_max.z - p.z
        if dx_min > 0.0 and dx_max > 0.0 and dy_min > 0.0 and dy_max > 0.0 and dz_min > 0.0 and dz_max > 0.0:
            # Inside the box: penetration depth is the smallest distance to any of the 6 faces
            return -min(dx_min, dx_max, dy_min, dy_max, dz_min, dz_max) * 1000.0
        # Outside the box: Euclidean distance to clamped point on OBB
        cx = max(obb_min.x, min(obb_max.x, p.x))
        cy = max(obb_min.y, min(obb_max.y, p.y))
        cz = max(obb_min.z, min(obb_max.z, p.z))
        return (p - Vector((cx, cy, cz))).length * 1000.0

    palm_clip_verts = 0
    palm_max_pen_mm = 0.0
    finger_clip_verts = 0
    finger_max_pen_mm = 0.0
    contact_verts = 0
    clip_pts = []
    contact_pts = []

    # Optional: import tactile_physics to identify exact distal inner volar pad vertices & pad alignment
    volar_pad_verts = set()
    pad_align_ok = None
    pad_align_summary = {}
    studio_dir = r"C:\Ouiki\UnrealProjects_Framework\_tools\fp_hand_studio"
    if do_bvh and os.path.isdir(studio_dir):
        if studio_dir not in sys.path:
            sys.path.insert(0, studio_dir)
        try:
            import tactile_physics as tp
            arm_objs = [o for o in bpy.data.objects if o.type == "ARMATURE"]
            if arm_objs:
                rig = arm_objs[0]
                rmesh = tp.find_rig_mesh(rig)
                if rmesh:
                    cls = tp.classify_hand_vertices(rig, rmesh, args.side)
                    for d_verts in cls.get("distal_volar", {}).values():
                        for vi, _a in d_verts:
                            volar_pad_verts.add(vi)
                phys = tp.verify_tactile_physics(
                    rig, args.side,
                    prop_type="box" if args.side == "l" else "match",
                    check_environment=False,
                    target_prop_name=args.prop,
                )
                pad_align_ok = bool(phys.get("pad_alignment_ok", True))
                for d_name, d_info in phys.get("per_digit", {}).items():
                    if d_info.get("touching"):
                        pad_align_summary[d_name] = d_info.get("pad_align_dot", 0.0)
        except Exception:
            pass

    opp_side = "r" if args.side == "l" else "l"
    opp_mask_vgs = []

    for obj in hand_meshes:
        mesh = obj.data
        vg_map = {vg.index: _classify_vg(vg.name) for vg in obj.vertex_groups}

        # Evaluate deformed world-space vertex positions if running OBB penetration check
        eval_verts_world = None
        if prop_inv_mat is not None:
            h_eval = obj.evaluated_get(deps)
            h_mesh = h_eval.to_mesh()
            h_mat_w = h_eval.matrix_world
            if len(h_mesh.vertices) == len(mesh.vertices):
                eval_verts_world = [h_mat_w @ v.co for v in h_mesh.vertices]
            h_eval.to_mesh_clear()

        # Create vertex color attribute on POINT domain
        if "AuditFingerColor" in mesh.color_attributes:
            mesh.color_attributes.remove(mesh.color_attributes["AuditFingerColor"])
        col_attr = mesh.color_attributes.new(
            name="AuditFingerColor", type="BYTE_COLOR", domain="POINT"
        )

        # Create a vertex group for keeping only the target side during close-ups
        keep_vg = obj.vertex_groups.new(name="_AUDIT_KEEP_SIDE")
        keep_verts = []

        for v in mesh.vertices:
            best_w = -1.0
            best_info = (None, "arm", 0)
            side_w = {"l": 0.0, "r": 0.0}
            for g in v.groups:
                info = vg_map.get(g.group, (None, "arm", 0))
                if info[0] in side_w:
                    side_w[info[0]] += g.weight
                if g.weight > best_w:
                    best_w = g.weight
                    best_info = info

            v_side, digit, phalanx = best_info
            palette = DIGIT_PALETTE[digit]
            rgb = palette[min(phalanx, len(palette) - 1)]

            # Brighten inner distal volar pad (fingerprint pad) so pad-facing direction is unmistakable
            if args.xray and v.index in volar_pad_verts:
                rgb = (min(1.0, rgb[0] * 0.55 + 0.45), min(1.0, rgb[1] * 0.55 + 0.45), min(1.0, rgb[2] * 0.55 + 0.45))

            is_target_side = side_w[opp_side] <= side_w[args.side]
            if is_target_side:
                keep_verts.append(v.index)
                if eval_verts_world is not None and prop_inv_mat is not None:
                    vw = eval_verts_world[v.index]
                    sd_mm = _obb_signed_dist_mm(vw)
                    if sd_mm < 0.0:
                        pen_mm = -sd_mm
                        if digit in ("palm", "arm"):
                            palm_clip_verts += 1
                            if pen_mm > palm_max_pen_mm:
                                palm_max_pen_mm = pen_mm
                        else:
                            finger_clip_verts += 1
                            if pen_mm > finger_max_pen_mm:
                                finger_max_pen_mm = pen_mm
                        rgb = (1.0, 0.0, 0.35)  # Neon magenta-red penetration highlight
                        clip_pts.append(vw.copy())
                    elif sd_mm <= 1.5:
                        contact_verts += 1
                        contact_pts.append(vw.copy())

            col_attr.data[v.index].color = (rgb[0], rgb[1], rgb[2], 1.0)

        if keep_verts:
            keep_vg.add(keep_verts, 1.0, "REPLACE")
        opp_mask_vgs.append((obj, keep_vg))

        # Apply color material to all slots of the hand mesh
        if len(obj.data.materials) == 0:
            obj.data.materials.append(mat)
        else:
            for i in range(len(obj.data.materials)):
                obj.data.materials[i] = mat

    # Color-code all visible prop/scene meshes (excluding rig widgets WGT_*)
    hand_set = set(hand_meshes)
    prop_meshes = [
        o for o in bpy.data.objects
        if o.type == "MESH"
        and o not in hand_set
        and not o.name.startswith("WGT_")
        and not o.hide_render
    ]
    # Sort so target prop gets Prop 1 (Cyan), tray/secondary gets Prop 2 (Orange), etc.
    def _prop_sort_key(o):
        if args.prop and o.name == args.prop:
            return (0, o.name)
        if "tray" in o.name.lower() and "match_tray" not in o.name.lower():
            return (1, o.name)
        return (2, o.name)

    prop_meshes.sort(key=_prop_sort_key)
    prop_group_mats = {}
    for p_obj in prop_meshes:
        low = p_obj.name.lower()
        if args.prop and p_obj.name == args.prop:
            group_idx = 0
        elif "tray" in low and "match_tray" not in low:
            group_idx = 1
        elif "match" in low:
            group_idx = 2
        else:
            group_idx = 3 + (len(prop_group_mats) % (len(PROP_PALETTE) - 3))

        if group_idx not in prop_group_mats:
            rgb = PROP_PALETTE[group_idx % len(PROP_PALETTE)]
            pmat = bpy.data.materials.new(f"M_AuditProp_{group_idx}")
            pmat.use_nodes = True
            pnt = pmat.node_tree
            pnt.nodes.clear()
            pout = pnt.nodes.new("ShaderNodeOutputMaterial")
            if args.xray:
                # 12% transparent ghost surface + bright emissive edges so internal vertices show through
                if hasattr(pmat, "surface_render_method"):
                    pmat.surface_render_method = "BLENDED"
                if hasattr(pmat, "use_backface_culling"):
                    pmat.use_backface_culling = False
                transp = pnt.nodes.new("ShaderNodeBsdfTransparent")
                ghost_emit = pnt.nodes.new("ShaderNodeEmission")
                ghost_emit.inputs["Color"].default_value = (rgb[0], rgb[1], rgb[2], 1.0)
                ghost_emit.inputs["Strength"].default_value = 0.85
                edge_emit = pnt.nodes.new("ShaderNodeEmission")
                edge_emit.inputs["Color"].default_value = (min(1.0, rgb[0] + 0.15), min(1.0, rgb[1] + 0.15), min(1.0, rgb[2] + 0.15), 1.0)
                edge_emit.inputs["Strength"].default_value = 2.2
                pwf = pnt.nodes.new("ShaderNodeWireframe")
                pwf.use_pixel_size = True
                pwf.inputs["Size"].default_value = 1.8
                mix_ghost = pnt.nodes.new("ShaderNodeMixShader")
                mix_ghost.inputs["Fac"].default_value = 0.12
                pnt.links.new(transp.outputs["BSDF"], mix_ghost.inputs[1])
                pnt.links.new(ghost_emit.outputs["Emission"], mix_ghost.inputs[2])
                mix_edge = pnt.nodes.new("ShaderNodeMixShader")
                pnt.links.new(pwf.outputs["Fac"], mix_edge.inputs["Fac"])
                pnt.links.new(mix_ghost.outputs["Shader"], mix_edge.inputs[1])
                pnt.links.new(edge_emit.outputs["Emission"], mix_edge.inputs[2])
                pnt.links.new(mix_edge.outputs["Shader"], pout.inputs["Surface"])
            else:
                pbsdf = pnt.nodes.new("ShaderNodeBsdfPrincipled")
                pbsdf.inputs["Roughness"].default_value = 0.45
                if "Specular IOR Level" in pbsdf.inputs:
                    pbsdf.inputs["Specular IOR Level"].default_value = 0.35
                if args.wireframe:
                    pwf = pnt.nodes.new("ShaderNodeWireframe")
                    pwf.use_pixel_size = True
                    pwf.inputs["Size"].default_value = 1.2
                    pmix = pnt.nodes.new("ShaderNodeMix")
                    pmix.data_type = "RGBA"
                    pmix.inputs["A"].default_value = (rgb[0], rgb[1], rgb[2], 1.0)
                    pmix.inputs["B"].default_value = (0.04, 0.05, 0.08, 1.0)
                    pmul = pnt.nodes.new("ShaderNodeMath")
                    pmul.operation = "MULTIPLY"
                    pmul.inputs[1].default_value = 0.78
                    pnt.links.new(pwf.outputs["Fac"], pmul.inputs[0])
                    pnt.links.new(pmul.outputs["Value"], pmix.inputs["Factor"])
                    pnt.links.new(pmix.outputs["Result"], pbsdf.inputs["Base Color"])
                else:
                    pbsdf.inputs["Base Color"].default_value = (rgb[0], rgb[1], rgb[2], 1.0)
                pnt.links.new(pbsdf.outputs["BSDF"], pout.inputs["Surface"])
            prop_group_mats[group_idx] = pmat

        pmat = prop_group_mats[group_idx]
        if len(p_obj.data.materials) == 0:
            p_obj.data.materials.append(pmat)
        else:
            for i in range(len(p_obj.data.materials)):
                p_obj.data.materials[i] = pmat

    # Build glowing dot meshes for --xray mode (Neon Red = clip, Neon Green = contact)
    def _spawn_dot_cloud(name, pts, radius, rgb, strength):
        if not pts:
            return
        from mathutils import Matrix
        bm = bmesh.new()
        for pt in pts:
            bmesh.ops.create_icosphere(bm, subdivisions=1, radius=radius, matrix=Matrix.Translation(pt))
        dmesh = bpy.data.meshes.new(name)
        bm.to_mesh(dmesh)
        bm.free()
        dobj = bpy.data.objects.new(name, dmesh)
        scene.collection.objects.link(dobj)
        dmat = bpy.data.materials.new("M_" + name)
        dmat.use_nodes = True
        dnt = dmat.node_tree
        dnt.nodes.clear()
        dout = dnt.nodes.new("ShaderNodeOutputMaterial")
        demit = dnt.nodes.new("ShaderNodeEmission")
        demit.inputs["Color"].default_value = (rgb[0], rgb[1], rgb[2], 1.0)
        demit.inputs["Strength"].default_value = strength
        dnt.links.new(demit.outputs["Emission"], dout.inputs["Surface"])
        dobj.data.materials.append(dmat)

    if args.xray:
        _spawn_dot_cloud("_AuditContactDots", contact_pts, 0.0009, (0.08, 1.0, 0.28), 2.8)
        _spawn_dot_cloud("_AuditClipDots", clip_pts, 0.0013, (1.0, 0.02, 0.25), 4.0)

    os.makedirs(args.tiles_dir, exist_ok=True)
    if do_bvh:
        stats = {
            "palm_clip_verts": palm_clip_verts,
            "palm_max_pen_mm": round(palm_max_pen_mm, 2),
            "finger_clip_verts": finger_clip_verts,
            "finger_max_pen_mm": round(finger_max_pen_mm, 2),
            "inside_verts": palm_clip_verts + finger_clip_verts,
            "max_pen_mm": round(max(palm_max_pen_mm, finger_max_pen_mm), 2),
            "contact_verts": contact_verts,
            "pad_alignment_ok": pad_align_ok,
            "pad_align_dots": pad_align_summary,
        }
        with open(os.path.join(args.tiles_dir, "audit_stats.json"), "w", encoding="utf-8") as f:
            json.dump(stats, f)

    # 1. Render full FP view with BOTH hands visible & color-coded
    fp_cam = bpy.data.objects.get("FP_Camera") or scene.camera
    if fp_cam:
        scene.camera = fp_cam
        scene.render.resolution_x = args.tile_w * 2
        scene.render.resolution_y = args.tile_h
        scene.render.filepath = os.path.join(args.tiles_dir, "00_fp.png")
        bpy.ops.render.render(write_still=True)

    # 2. Mask out the opposite hand so it NEVER slices through close-up side cameras
    mask_mods = []
    for obj, keep_vg in opp_mask_vgs:
        m = obj.modifiers.new(name="_AuditMask", type="MASK")
        m.mode = "VERTEX_GROUP"
        m.vertex_group = keep_vg.name
        m.invert_vertex_group = False
        mask_mods.append((obj, m))

    # Locate target grip center: if prop is small (<0.25m, e.g. matchbox), center on prop;
    # if prop is long (e.g. 1.4m mop/tool), center on the audited hand's palm (middle_01_{side})!
    prop_obj = bpy.data.objects.get(args.prop) if args.prop else None
    deps = bpy.context.evaluated_depsgraph_get()
    center = None
    if prop_obj:
        prop_eval = prop_obj.evaluated_get(deps)
        corners = [prop_eval.matrix_world @ Vector(c) for c in prop_eval.bound_box]
        ext = Vector((
            max(v.x for v in corners) - min(v.x for v in corners),
            max(v.y for v in corners) - min(v.y for v in corners),
            max(v.z for v in corners) - min(v.z for v in corners),
        ))
        if ext.length < 0.30:
            center = sum(corners, Vector()) / 8.0
    if center is None:
        _rig = next((o for o in bpy.data.objects if o.type == "ARMATURE"), None)
        if _rig:
            mb = _rig.pose.bones.get(f"middle_01_{args.side}") or _rig.pose.bones.get(f"hand_{args.side}")
            if mb:
                center = _rig.matrix_world @ mb.head
    if center is None:
        center = Vector((0.0, -0.18, 1.38))

    # Create dedicated close-up camera with tiny near clip so nothing ever gets sliced
    cam_data = bpy.data.cameras.new("AuditSheetCam")
    cam_data.lens = 70.0
    cam_data.clip_start = 0.002
    cam_data.clip_end = 10.0
    cam_obj = bpy.data.objects.new("AuditSheetCam", cam_data)
    scene.collection.objects.link(cam_obj)
    scene.camera = cam_obj
    scene.render.resolution_x = args.tile_w
    scene.render.resolution_y = args.tile_h

    d = args.dist
    views = {
        "01_front":              center + Vector((0, d, 0.01)),
        "02_back":               center + Vector((0, -d, 0.01)),
        "03_left_thumb_side":    center + Vector((d, 0, 0.01)),
        "04_right_fingers_side": center + Vector((-d, 0, 0.01)),
        "05_top":                center + Vector((0, 0.015, d)),
        "06_bottom":             center + Vector((0, 0.015, -d)),
    }

    for name, pos in views.items():
        cam_obj.location = pos
        direction = center - pos
        cam_obj.rotation_euler = direction.to_track_quat("-Z", "Y").to_euler()
        scene.render.filepath = os.path.join(args.tiles_dir, name + ".png")
        bpy.ops.render.render(write_still=True)

    print("AUDIT_TILES_DONE")


def _stitch_sheet(tiles_dir: str, out_path: str, title: str, tile_w: int, tile_h: int, badge=None):
    from PIL import Image, ImageDraw

    panels = [
        ("01_front.png",              "1. FRONT (Label)"),
        ("02_back.png",               "2. BACK (Knuckles)"),
        ("03_left_thumb_side.png",    "3. LEFT (Thumb Side)"),
        ("04_right_fingers_side.png", "4. RIGHT (Fingers / Striker)"),
        ("05_top.png",                "5. TOP"),
        ("06_bottom.png",             "6. BOTTOM (Palm Cradle)"),
    ]

    header_h = 56
    sheet_w = tile_w * 3
    sheet_h = header_h + tile_h * 2
    sheet = Image.new("RGB", (sheet_w, sheet_h), (18, 22, 30))
    draw = ImageDraw.Draw(sheet)

    # Header title + Color Legend
    draw.text((16, 8), title, fill=(240, 244, 250))
    if badge is not None:
        b_text, b_color = badge
        draw.rectangle([sheet_w - 140, 8, sheet_w - 14, 44], fill=b_color, outline=(255, 255, 255))
        draw.text((sheet_w - 122, 20), b_text, fill=(255, 255, 255))
    lx = 16
    ly = 30
    for name, rgb in LEGEND_ITEMS:
        draw.rectangle([lx, ly, lx + 16, ly + 16], fill=rgb, outline=(255, 255, 255))
        draw.text((lx + 22, ly + 2), name, fill=(225, 230, 240))
        lx += 96

    for idx, (fname, label) in enumerate(panels):
        p = os.path.join(tiles_dir, fname)
        im = Image.open(p).convert("RGB").resize((tile_w, tile_h))
        x = (idx % 3) * tile_w
        y = header_h + (idx // 3) * tile_h
        sheet.paste(im, (x, y))
        draw.rectangle([x + 6, y + 6, x + 230, y + 28], fill=(14, 17, 24))
        draw.text((x + 12, y + 11), label, fill=(255, 224, 120))

    os.makedirs(os.path.dirname(os.path.abspath(out_path)), exist_ok=True)
    sheet.save(out_path)
    print("SAVED_SHEET:", out_path)


def main():
    # Detect whether we're running inside Blender or system Python
    in_blender = "bpy" in sys.modules
    if not in_blender:
        try:
            import bpy  # noqa: F401
            in_blender = True
        except ImportError:
            in_blender = False

    argv = sys.argv
    if in_blender and "--" in argv:
        argv = argv[argv.index("--") + 1:]
    else:
        argv = argv[1:]

    parser = argparse.ArgumentParser()
    parser.add_argument("--blend", required=True)
    parser.add_argument("--frame", type=int, default=None)
    parser.add_argument("--side", choices=["l", "r"], default="l")
    parser.add_argument("--prop", default="SM_MatchboxSleeve")
    parser.add_argument("--out", required=True)
    parser.add_argument("--tiles-dir", default=None)
    parser.add_argument("--title", default=None)
    parser.add_argument("--tile-w", type=int, default=640)
    parser.add_argument("--tile-h", type=int, default=480)
    parser.add_argument("--dist", type=float, default=0.22)
    parser.add_argument("--wireframe", action="store_true", help="Enable wireframe overlay and BVH vertex-penetration audit.")
    parser.add_argument("--xray", action="store_true", help="Make props 12%% transparent ghost with bright edges and glowing Red (clip) / Green (contact) vertex dots.")
    args = parser.parse_args(argv)

    if in_blender:
        _run_inside_blender(args)
        return

    # System Python wrapper: invoke headless Blender then stitch with PIL
    tiles_dir = args.tiles_dir or tempfile.mkdtemp(prefix="fp_audit_tiles_")
    cmd = [
        BLENDER_EXE,
        "-b", args.blend,
        "--python", os.path.abspath(__file__),
        "--",
        "--blend", args.blend,
        "--side", args.side,
        "--prop", args.prop,
        "--out", args.out,
        "--tiles-dir", tiles_dir,
        "--tile-w", str(args.tile_w),
        "--tile-h", str(args.tile_h),
        "--dist", str(args.dist),
    ]
    if args.frame is not None:
        cmd += ["--frame", str(args.frame)]
    if args.wireframe:
        cmd += ["--wireframe"]
    if args.xray:
        cmd += ["--xray"]

    proc = subprocess.run(cmd, capture_output=True, text=True)
    if proc.returncode != 0 or "AUDIT_TILES_DONE" not in proc.stdout:
        print(proc.stdout)
        print(proc.stderr, file=sys.stderr)
        sys.exit(proc.returncode or 1)

    stats_suffix = ""
    badge = None
    stats_path = os.path.join(tiles_dir, "audit_stats.json")
    if (args.wireframe or args.xray) and os.path.exists(stats_path):
        with open(stats_path, "r", encoding="utf-8") as f:
            st = json.load(f)
        mode_tag = "X-RAY" if args.xray else "WIREFRAME"
        p_pen = st.get("palm_max_pen_mm", 0.0)
        f_pen = st.get("finger_max_pen_mm", 0.0)
        pad_ok = st.get("pad_alignment_ok")
        pad_str = "" if pad_ok is None else f" | Pad align: {'PASS' if pad_ok else 'FAIL'}"
        stats_suffix = (
            f" | {mode_tag} | Palm clip: {st.get('palm_clip_verts', 0)}v ({p_pen:.2f}mm)"
            f" | Finger clip: {st.get('finger_clip_verts', 0)}v ({f_pen:.2f}mm)"
            f" | Contact: {st.get('contact_verts', 0)}v{pad_str}"
        )
        if p_pen > 1.0 or f_pen > 1.5 or (pad_ok is False):
            badge = ("PAD FAIL" if (pad_ok is False and p_pen <= 1.0 and f_pen <= 1.5) else "CLIP FAIL", (215, 35, 50))
        else:
            badge = ("CLEAN", (35, 165, 75))

    title = args.title or f"Audit | {os.path.basename(args.blend)} | F{args.frame} | {args.side.upper()} | {args.prop}{stats_suffix}"
    _stitch_sheet(tiles_dir, args.out, title, args.tile_w, args.tile_h, badge=badge)


if __name__ == "__main__":
    main()
