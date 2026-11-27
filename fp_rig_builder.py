"""Reusable First-Person Hand Control Rig & Blender 5.3 Workspace Builder.
Works for ANY Parsewave UE5 first-person game via a small JSON config.

Usage:
  "C:/Program Files/Blender Foundation/Blender 5.3/blender.exe" -b -P fp_rig_builder.py -- <path/to/fp_rig_config.json>
"""
import bpy
import bmesh
import os
import sys
import json
import math
from mathutils import Vector, Matrix, Euler

argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
if not argv:
    raise SystemExit("Usage: blender -b -P fp_rig_builder.py -- <fp_rig_config.json>")

CFG_PATH = os.path.abspath(argv[0])
with open(CFG_PATH, "r", encoding="utf-8") as f:
    CFG = json.load(f)

GAME = CFG["game_dir"]
OUT_BLEND = os.path.abspath(os.path.join(GAME, CFG["out_blend"]))
OUT_DIR = os.path.dirname(OUT_BLEND)
os.makedirs(OUT_DIR, exist_ok=True)
EXPORT_DIR = os.path.abspath(os.path.join(GAME, CFG["export_dir"]))
LIBRARY_PATH = r"C:\Ouiki\UnrealProjects_Framework\_tools\fp_hand_studio\hand_poses_library.json"

# Ensure shared hand_kinematics & addon helper functions are importable
STUDIO_DIR = r"C:\Ouiki\UnrealProjects_Framework\_tools\fp_hand_studio"
ADDON_PARENT = os.path.join(STUDIO_DIR, "blender_addon")
for _p in (STUDIO_DIR, ADDON_PARENT):
    if _p not in sys.path:
        sys.path.insert(0, _p)
import hand_kinematics as hk
import fp_hand_studio as fphs

# Clear default scene objects while keeping the full Blender UI layout so we can pre-enable Unity gizmos & Material Preview
bpy.ops.wm.read_factory_settings(use_empty=False)
for obj in list(bpy.data.objects):
    bpy.data.objects.remove(obj, do_unlink=True)
scene = bpy.context.scene
scene.render.fps = CFG.get("fps", 30)
scene.render.resolution_x = 1280
scene.render.resolution_y = 720
scene["fp_export_dir"] = EXPORT_DIR
scene["fp_hand_library_path"] = LIBRARY_PATH


def pjoin(rel):
    return os.path.abspath(os.path.join(GAME, rel))


def import_fbx(path):
    before = set(bpy.data.objects)
    bpy.ops.import_scene.fbx(filepath=path, automatic_bone_orientation=False)
    return [o for o in bpy.data.objects if o not in before]


def make_tex_mat(name, img_path, roughness=0.55):
    mat = bpy.data.materials.new(name)
    mat.use_nodes = True
    nt = mat.node_tree
    bsdf = nt.nodes.get("Principled BSDF")
    if bsdf:
        bsdf.inputs["Roughness"].default_value = roughness
    if img_path and os.path.exists(img_path):
        img = bpy.data.images.load(img_path, check_existing=True)
        tex = nt.nodes.new("ShaderNodeTexImage")
        tex.image = img
        if bsdf:
            nt.links.new(tex.outputs["Color"], bsdf.inputs["Base Color"])
    return mat


def make_solid_mat(name, color, roughness=0.6):
    mat = bpy.data.materials.new(name)
    mat.use_nodes = True
    bsdf = mat.node_tree.nodes.get("Principled BSDF")
    if bsdf:
        bsdf.inputs["Base Color"].default_value = (*color, 1.0)
        bsdf.inputs["Roughness"].default_value = roughness
    return mat


def make_wire_widget(name, shape="BOX", radius=0.035):
    """Create a clean lightweight wire mesh for custom bone control shapes."""
    mesh = bpy.data.meshes.new(name)
    bm = bmesh.new()
    if shape == "CIRCLE":
        bmesh.ops.create_circle(bm, cap_ends=False, radius=radius, segments=20)
    elif shape == "DIAMOND":
        pts = [
            Vector((0, radius, 0)), Vector((0, -radius, 0)),
            Vector((radius, 0, 0)), Vector((-radius, 0, 0)),
            Vector((0, 0, radius)), Vector((0, 0, -radius)),
        ]
        vs = [bm.verts.new(p) for p in pts]
        for a, b in ((0,2),(2,1),(1,3),(3,0),(0,4),(4,1),(1,5),(5,0),(2,4),(4,3),(3,5),(5,2)):
            bm.edges.new((vs[a], vs[b]))
    else:  # BOX
        bmesh.ops.create_cube(bm, size=radius * 2.0)
        for f in list(bm.faces):
            bm.faces.remove(f)
    bm.to_mesh(mesh)
    bm.free()
    obj = bpy.data.objects.new(name, mesh)
    return obj


# ------------------------------------------------------------------ 1. Import Arms Rig & Mesh
arm_objs = import_fbx(pjoin(CFG["arms_fbx"]))
rig = next(o for o in arm_objs if o.type == "ARMATURE")
arms_mesh = next(o for o in arm_objs if o.type == "MESH")
rig.name = CFG.get("rig_name", "FP_Arms_Rig")
arms_mesh.name = CFG.get("mesh_name", "FP_Arms_Mesh")

# Materials on arms
for rule in CFG.get("arm_materials", []):
    mat = make_tex_mat(rule["name"], pjoin(rule["texture"]), roughness=rule.get("roughness", 0.55)) if "texture" in rule else make_solid_mat(rule["name"], rule["color"], rule.get("roughness", 0.6))
    match_sub = rule.get("match_slot", "")
    for slot in arms_mesh.material_slots:
        if not match_sub or (slot.material and match_sub.lower() in slot.material.name.lower()):
            slot.material = mat

# ------------------------------------------------------------------ 2. Transfer Existing Clips (Preserved with Fake User)
if not rig.animation_data:
    rig.animation_data_create()

rest_local = {}
for b in rig.data.bones:
    rest_local[b.name] = (b.parent.matrix_local.inverted() @ b.matrix_local) if b.parent else b.matrix_local.copy()

hold_wrist_matrices = {}
for clip_cfg in CFG.get("clips", []):
    fbx_path = pjoin(clip_cfg["fbx"])
    if not os.path.exists(fbx_path):
        continue
    before_acts = set(bpy.data.actions)
    tmp_objs = import_fbx(fbx_path)
    tmp_rig = next((o for o in tmp_objs if o.type == "ARMATURE"), None)
    tmp_act = tmp_rig.animation_data.action if (tmp_rig and tmp_rig.animation_data) else None
    if not tmp_act:
        for o in tmp_objs:
            bpy.data.objects.remove(o, do_unlink=True)
        continue

    f0, f1 = int(round(tmp_act.frame_range[0])), int(round(tmp_act.frame_range[1]))
    new_act = bpy.data.actions.new(name=clip_cfg["name"])
    new_act.use_fake_user = True
    rig.animation_data.action = new_act
    if hasattr(rig.animation_data, "action_slot"):
        slot = new_act.slots.new(id_type="OBJECT", name=rig.name) if not new_act.slots else new_act.slots[0]
        rig.animation_data.action_slot = slot

    common_bones = [b for b in rig.data.bones if b.name in tmp_rig.pose.bones]
    for f in range(f0, f1 + 1):
        scene.frame_set(f)
        bpy.context.view_layer.update()
        m_arm = {b.name: tmp_rig.pose.bones[b.name].matrix.copy() for b in common_bones}
        if clip_cfg.get("is_hold") and f == f0:
            for s in ("l", "r"):
                if f"hand_{s}" in m_arm:
                    hold_wrist_matrices[s] = m_arm[f"hand_{s}"].copy()
        for b in common_bones:
            pb = rig.pose.bones[b.name]
            pb.rotation_mode = "QUATERNION"
            if b.parent and b.parent.name in m_arm:
                mb = rest_local[b.name].inverted() @ m_arm[b.parent.name].inverted() @ m_arm[b.name]
            else:
                mb = rest_local[b.name].inverted() @ m_arm[b.name]
            loc, rot, _ = mb.decompose()
            pb.location = loc
            pb.rotation_quaternion = rot
            pb.scale = (1.0, 1.0, 1.0)
            pb.keyframe_insert(data_path="location", frame=f)
            pb.keyframe_insert(data_path="rotation_quaternion", frame=f)

    print(f"Preserved clip {new_act.name} ({f0}..{f1})")
    for o in tmp_objs:
        bpy.data.objects.remove(o, do_unlink=True)
    for a in list(bpy.data.actions):
        if a not in before_acts and a != new_act:
            bpy.data.actions.remove(a)

# Reset rig to pure rest pose before attaching props & building IK controls
rig.animation_data.action = None
for pb in rig.pose.bones:
    pb.location = (0, 0, 0)
    pb.rotation_quaternion = (1, 0, 0, 0)
    pb.rotation_euler = (0, 0, 0)
    pb.scale = (1, 1, 1)
bpy.context.view_layer.update()

# ------------------------------------------------------------------ 3. Import & Attach Held Props to Helper Bones
W = rig.matrix_world
def bone_head_w(name):
    return W @ rig.pose.bones[name].head

for prop_cfg in CFG.get("props", []):
    fbx_meshes = [o for o in import_fbx(pjoin(prop_cfg["fbx"])) if o.type == "MESH"]
    # Apply materials to sub-meshes before joining
    for mo in fbx_meshes:
        matched = False
        for mrule in prop_cfg.get("materials", []):
            sub = mrule.get("match_mesh", "")
            if not sub or sub.lower() in mo.name.lower():
                mat = make_tex_mat(mrule["name"], pjoin(mrule["texture"]), mrule.get("roughness", 0.7)) if "texture" in mrule else make_solid_mat(mrule["name"], mrule["color"], mrule.get("roughness", 0.6))
                mo.data.materials.clear()
                mo.data.materials.append(mat)
                matched = True
                break
        if not matched and prop_cfg.get("materials"):
            mrule = prop_cfg["materials"][0]
            mat = make_tex_mat(mrule["name"], pjoin(mrule["texture"]), mrule.get("roughness", 0.7)) if "texture" in mrule else make_solid_mat(mrule["name"], mrule["color"], mrule.get("roughness", 0.6))
            mo.data.materials.clear()
            mo.data.materials.append(mat)

    if len(fbx_meshes) > 1:
        bpy.ops.object.select_all(action="DESELECT")
        for mo in fbx_meshes:
            mo.select_set(True)
        prop_obj = fbx_meshes[0]
        bpy.context.view_layer.objects.active = prop_obj
        bpy.ops.object.join()
    else:
        prop_obj = fbx_meshes[0]
    prop_obj.name = prop_cfg["name"]
    bpy.ops.object.select_all(action="DESELECT")
    prop_obj.select_set(True)
    bpy.context.view_layer.objects.active = prop_obj
    bpy.ops.object.transform_apply(location=True, rotation=True, scale=True)

    # Child meshes (e.g., matchbox tray)
    for child_cfg in prop_cfg.get("children", []):
        cmeshes = [o for o in import_fbx(pjoin(child_cfg["fbx"])) if o.type == "MESH"]
        cobj = cmeshes[0]
        cobj.name = child_cfg["name"]
        if child_cfg.get("color"):
            cmat = make_solid_mat(f"M_{cobj.name}", child_cfg["color"], 0.8)
            cobj.data.materials.clear()
            cobj.data.materials.append(cmat)
        cobj.parent = prop_obj
        cobj.matrix_parent_inverse = Matrix.Identity(4)
        cobj.location = (0, 0, 0)

    # Compute exact world transform from helper bones (matching TMCharacter.cpp)
    b_origin = prop_cfg["bone"]
    O = bone_head_w(b_origin)
    if prop_cfg["frame_mode"] == "box":
        X = (bone_head_w(prop_cfg["bone_x"]) - O).normalized()
        Z = (bone_head_w(prop_cfg["bone_z"]) - O).normalized()
        Y = Z.cross(X).normalized()
        X = Y.cross(Z).normalized()
        mat_w = Matrix((X, Y, Z)).transposed().to_4x4()
        mat_w.translation = O + Z * prop_cfg.get("offset_z", -0.0075)
    else:  # match
        Z = (bone_head_w(prop_cfg["bone_dir"]) - O).normalized()
        X = (bone_head_w(prop_cfg["bone_n"]) - O).normalized()
        X = (X - Z * X.dot(Z)).normalized()
        Y = Z.cross(X).normalized()
        mat_w = Matrix((X, Y, Z)).transposed().to_4x4()
        mat_w.translation = O + Z * prop_cfg.get("offset_dir", -0.0115)

    prop_obj.matrix_world = mat_w
    bpy.context.view_layer.update()
    prop_obj.parent = rig
    prop_obj.parent_type = "BONE"
    prop_obj.parent_bone = b_origin
    pb_o = rig.pose.bones[b_origin]
    tail_mat = rig.matrix_world @ pb_o.matrix @ Matrix.Translation((0, pb_o.length, 0))
    prop_obj.matrix_parent_inverse = tail_mat.inverted()

    # Link sibling axis helper bones to the main prop bone via CHILD_OF
    for hb in prop_cfg.get("follow_bones", []):
        if hb in rig.pose.bones:
            pb_h = rig.pose.bones[hb]
            con = pb_h.constraints.new("CHILD_OF")
            con.name = f"Follow_{b_origin}"
            con.target = rig
            con.subtarget = b_origin
            con.inverse_matrix = rig.pose.bones[b_origin].matrix.inverted()

# ------------------------------------------------------------------ 4. Build 2-Bone Arm IK Control Rig
bpy.ops.object.select_all(action="DESELECT")
rig.select_set(True)
bpy.context.view_layer.objects.active = rig
bpy.ops.object.mode_set(mode="EDIT")

ebones = rig.data.edit_bones
root_eb = ebones.get("Root")
arm_lengths = {}
pole_rest = {}

for s in ("l", "r"):
    S_UP = s.upper()
    ub = ebones[f"upperarm_{s}"]
    lb = ebones[f"lowerarm_{s}"]
    hb = ebones[f"hand_{s}"]
    arm_lengths[s] = ub.length + lb.length

    # Compute palm-aligned anatomical frame for wrist controls:
    # +Y = along hand, +Z = palm normal P_w, +X = exact flexion hinge
    m_head = ebones[f"middle_01_{s}"].head.copy()
    i_head = ebones[f"index_01_{s}"].head.copy()
    p_head = ebones[f"pinky_01_{s}"].head.copy()
    F_w = (m_head - hb.head).normalized()
    S_w = (p_head - i_head)
    S_w = (S_w - F_w * S_w.dot(F_w)).normalized()
    P_w = (-F_w.cross(S_w) if s == "l" else F_w.cross(S_w)).normalized()

    # Hand IK controller (palm-aligned: R+X = flex/ext, R+Y = palm roll, R+Z = wave)
    ctrl_h = ebones.new(f"CTRL_Hand_{S_UP}")
    ctrl_h.head = hb.head.copy()
    ctrl_h.tail = hb.head + F_w * hb.length
    ctrl_h.align_roll(P_w)
    ctrl_h.parent = root_eb
    ctrl_h.use_deform = False

    # Hidden palm-aligned Wrist ROM Limiter (parented to lowerarm, auto-stripped on UE5 export)
    ctrl_wl = ebones.new(f"CTRL_Wrist_Limit_{S_UP}")
    ctrl_wl.head = hb.head.copy()
    ctrl_wl.tail = hb.head + F_w * hb.length
    ctrl_wl.align_roll(P_w)
    ctrl_wl.parent = lb
    ctrl_wl.use_deform = False

    # Hidden UE-roll adapter (parented to CTRL_Wrist_Limit, matches hand_l/r rest roll 1:1)
    ctrl_ho = ebones.new(f"CTRL_Hand_Offset_{S_UP}")
    ctrl_ho.head = hb.head.copy()
    ctrl_ho.tail = hb.tail.copy()
    ctrl_ho.roll = hb.roll
    ctrl_ho.parent = ctrl_wl
    ctrl_ho.use_deform = False

    # Anatomical digit controls (CTRL_<Digit>_0k_{S}) + hidden UE-roll offsets (CTRL_<Digit>_Offset_0k_{S})
    # Local +X on every CTRL_<Digit> is 100% aligned to anatomical palm/pad-ward flexion hinge!
    thumb_pad_ref = (S_w * 0.92 + P_w * 0.38).normalized()
    for d in hk.ALL_DIGITS:
        pad_ref = thumb_pad_ref if d == "thumb" else P_w
        prev_ctrl = hb
        for idx in (1, 2, 3):
            db = ebones[f"{d}_0{idx}_{s}"]
            yw = (db.tail - db.head).normalized()
            zw = pad_ref - yw * pad_ref.dot(yw)
            if zw.length < 1e-6:
                zw = P_w - yw * P_w.dot(yw)
            zw.normalize()
            cd = ebones.new(hk.ctrl_digit_name(d, idx, s))
            cd.head = db.head.copy()
            cd.tail = db.tail.copy()
            cd.align_roll(zw)  # +Z = volar pad normal, +X = yw x zw (exact curl hinge!)
            cd.parent = prev_ctrl
            cd.use_deform = False

            co = ebones.new(f"CTRL_{d.capitalize()}_Offset_0{idx}_{S_UP}")
            co.head = db.head.copy()
            co.tail = db.tail.copy()
            co.roll = db.roll
            co.parent = cd
            co.use_deform = False
            prev_ctrl = cd

    # Elbow pole controller placed naturally below & behind the elbow
    sign_x = 1.0 if s == "l" else -1.0
    pole_pos = lb.head + Vector((sign_x * 0.22, 0.22, -0.35))
    pole_rest[s] = pole_pos.copy()
    ctrl_e = ebones.new(f"CTRL_Elbow_{S_UP}")
    ctrl_e.head = pole_pos
    ctrl_e.tail = pole_pos + Vector((0, 0, 0.06))
    ctrl_e.parent = root_eb
    ctrl_e.use_deform = False

bpy.ops.object.mode_set(mode="OBJECT")
bpy.context.view_layer.update()

# Create hidden widget collection for custom bone shapes
wgt_col = bpy.data.collections.new("Rig_Widgets")
scene.collection.children.link(wgt_col)
wgt_col.hide_viewport = True
wgt_col.hide_render = True
wgt_hand = make_wire_widget("WGT_Hand", "CIRCLE", 0.55)
wgt_elbow = make_wire_widget("WGT_Elbow", "DIAMOND", 0.35)
wgt_prop = make_wire_widget("WGT_Prop", "CIRCLE", 0.45)
for w in (wgt_hand, wgt_elbow, wgt_prop):
    wgt_col.objects.link(w)

# Configure IK, reach clamp, wrist rotation copy, forearm twist, and anatomical limits
bpy.ops.object.mode_set(mode="POSE")
scheme = fphs.detect_scheme(rig)

for s in ("l", "r"):
    S_UP = s.upper()
    pb_u = rig.pose.bones[f"upperarm_{s}"]
    pb_l = rig.pose.bones[f"lowerarm_{s}"]
    pb_h = rig.pose.bones[f"hand_{s}"]
    pb_ch = rig.pose.bones[f"CTRL_Hand_{S_UP}"]
    pb_ce = rig.pose.bones[f"CTRL_Elbow_{S_UP}"]

    pb_ch.rotation_mode = "YXZ"
    pb_ch.lock_scale = (True, True, True)
    pb_ch.custom_shape = wgt_hand
    # Distinct wrist colors: Left = Blue (THEME04), Right = Red/Coral (THEME01)
    pb_ch.color.palette = "THEME04" if s == "l" else "THEME01"

    pb_ce.rotation_mode = "XYZ"
    pb_ce.lock_rotation = (True, True, True)
    pb_ce.lock_scale = (True, True, True)
    pb_ce.custom_shape = wgt_elbow
    pb_ce.color.palette = "THEME09"

    # Clamp hand IK reach to <= 90% of shoulder-to-wrist length (prevents straight locked arms)
    ld = pb_ch.constraints.new("LIMIT_DISTANCE")
    ld.name = "Clamp_Reach_90pct"
    ld.target = rig
    ld.subtarget = f"upperarm_{s}"
    ld.distance = arm_lengths[s] * 0.90
    ld.limit_mode = "LIMITDIST_INSIDE"

    # 2-bone IK on lowerarm
    ik = pb_l.constraints.new("IK")
    ik.name = f"Arm_IK_{S_UP}"
    ik.target = rig
    ik.subtarget = f"CTRL_Hand_{S_UP}"
    ik.pole_target = rig
    ik.pole_subtarget = f"CTRL_Elbow_{S_UP}"
    ik.chain_count = 2
    ik.use_stretch = False
    # Compute pole angle so elbow bends cleanly toward pole_rest without flipping
    u_head = rig.data.bones[f"upperarm_{s}"].head_local
    l_head = rig.data.bones[f"lowerarm_{s}"].head_local
    h_head = rig.data.bones[f"hand_{s}"].head_local
    chain_dir = (h_head - u_head).normalized()
    pole_v = pole_rest[s] - u_head
    pole_v = (pole_v - chain_dir * pole_v.dot(chain_dir)).normalized()
    x_axis = (rig.data.bones[f"upperarm_{s}"].matrix_local.to_3x3() @ Vector((1, 0, 0)))
    x_proj = (x_axis - chain_dir * x_axis.dot(chain_dir)).normalized()
    ang = x_proj.angle(pole_v)
    if x_proj.cross(pole_v).dot(chain_dir) < 0:
        ang = -ang
    ik.pole_angle = ang

    # Palm-aligned Wrist ROM Limiter: copies CTRL_Hand world rotation, then clamps in
    # palm-aligned LOCAL YXZ space (Y = outer pure-twist forearm roll, zero gimbal-lock snapping!).
    pb_wl = rig.pose.bones[f"CTRL_Wrist_Limit_{S_UP}"]
    pb_wl.rotation_mode = "YXZ"
    cr_wl = pb_wl.constraints.new("COPY_ROTATION")
    cr_wl.name = f"Follow_CTRL_Hand_{S_UP}"
    cr_wl.target = rig
    cr_wl.subtarget = f"CTRL_Hand_{S_UP}"
    cr_wl.euler_order = "YXZ"
    cr_wl.target_space = "WORLD"
    cr_wl.owner_space = "WORLD"

    lr_w = pb_wl.constraints.new("LIMIT_ROTATION")
    lr_w.name = "Wrist_ROM_Limit"
    lr_w.euler_order = "YXZ"
    lr_w.owner_space = "LOCAL"
    lr_w.use_transform_limit = True
    F_m, S_m, P_m = fphs.measure_hand_frame(rig, scheme, s)
    wl_m3 = rig.data.bones[f"CTRL_Wrist_Limit_{S_UP}"].matrix_local.to_3x3()
    wl_x = (wl_m3 @ Vector((1, 0, 0))).normalized()
    wl_y = (wl_m3 @ Vector((0, 1, 0))).normalized()
    wl_z = (wl_m3 @ Vector((0, 0, 1))).normalized()
    sx_w = 1.0 if wl_x.dot(wl_y.cross(P_m)) >= 0.0 else -1.0
    sz_w = 1.0 if wl_z.dot(wl_y.cross(-S_m)) >= 0.0 else -1.0
    lr_w.use_limit_x = True
    wx0, wx1 = math.radians(-55.0 * sx_w), math.radians(70.0 * sx_w)
    lr_w.min_x, lr_w.max_x = min(wx0, wx1), max(wx0, wx1)
    lr_w.use_limit_y = True
    lr_w.min_y, lr_w.max_y = math.radians(-85.0), math.radians(85.0)
    lr_w.use_limit_z = True
    wz0, wz1 = math.radians(-30.0 * sz_w), math.radians(20.0 * sz_w)
    lr_w.min_z, lr_w.max_z = min(wz0, wz1), max(wz0, wz1)

    # Hand copies clamped world rotation from CTRL_Hand_Offset (100% exact UE rest roll, zero double-rotation!)
    pb_h.rotation_mode = "XYZ"
    cr = pb_h.constraints.new("COPY_ROTATION")
    cr.name = f"Copy_Clamped_Wrist_{S_UP}"
    cr.target = rig
    cr.subtarget = f"CTRL_Hand_Offset_{S_UP}"
    cr.target_space = "WORLD"
    cr.owner_space = "WORLD"

    # Forearm twist sharing (33% on twist_01, 67% on twist_02) in YXZ pure-twist order (zero snapping!)
    for tname, inf in ((f"lowerarm_twist_01_{s}", 0.33), (f"lowerarm_twist_02_{s}", 0.67)):
        if tname in rig.pose.bones:
            pb_t = rig.pose.bones[tname]
            pb_t.rotation_mode = "YXZ"
            ct = pb_t.constraints.new("COPY_ROTATION")
            ct.name = "Forearm_Twist_Share"
            ct.target = rig
            ct.subtarget = f"CTRL_Wrist_Limit_{S_UP}"
            ct.euler_order = "YXZ"
            ct.use_x = False
            ct.use_y = True
            ct.use_z = False
            ct.target_space = "LOCAL"
            ct.owner_space = "LOCAL"
            ct.influence = inf

    # Anatomical Finger & Thumb Controls (CTRL_<Digit>_0k_{S} -> CTRL_<Digit>_Offset_0k_{S} -> deform bone)
    # Distinct per-finger colors: Thumb=Orange, Index=Red, Middle=Green, Ring=Blue, Pinky=Purple
    FINGER_PALETTES = {"thumb": "THEME02", "index": "THEME01", "middle": "THEME03", "ring": "THEME04", "pinky": "THEME06"}
    hm = hk.get_hand_model(rig, s, force_rebuild=True)

    # Wire deform digit bones to copy clamped world rotation from their hidden Offset adapters
    for d in hk.ALL_DIGITS:
        for idx in (1, 2, 3):
            dname = f"{d}_0{idx}_{s}"
            oname = f"CTRL_{d.capitalize()}_Offset_0{idx}_{S_UP}"
            pb_d = rig.pose.bones[dname]
            pb_d.rotation_mode = "QUATERNION"
            cr_d = pb_d.constraints.new("COPY_ROTATION")
            cr_d.name = "Copy_Anat_Ctrl"
            cr_d.target = rig
            cr_d.subtarget = oname
            cr_d.target_space = "WORLD"
            cr_d.owner_space = "WORLD"

    # Configure non-fighting anatomical LIMIT_ROTATION on CTRL_<Finger>_0k_{S}
    for fname in hk.FINGERS:
        r_mcp, r_pip, r_dip = hm.rest_bend[fname]
        for idx, lo_deg, hi_deg, r_off, allow_spread in (
            (1, -5.0, 90.0, r_mcp, True),
            (2, -5.0, 100.0, r_pip, False),
            (3, -5.0, 80.0, r_dip, False),
        ):
            cname = hk.ctrl_digit_name(fname, idx, s)
            pb = rig.pose.bones[cname]
            pb.rotation_mode = "QUATERNION" if allow_spread else "XYZ"
            pb.lock_location = (True, True, True)
            pb.lock_scale = (True, True, True)
            pb.lock_rotation = (False, True, not allow_spread)
            pb.color.palette = FINGER_PALETTES[fname]
            lr = pb.constraints.new("LIMIT_ROTATION")
            lr.name = "Anatomy_Limit"
            lr.owner_space = "LOCAL"
            lr.euler_order = "XYZ"
            lr.use_transform_limit = True
            lr.use_limit_x = True
            lr.min_x = math.radians(lo_deg - r_off - 0.5)
            lr.max_x = math.radians(hi_deg - r_off + 0.5)
            lr.use_limit_y = True
            # On 2-DOF MCP, allow +-15 deg Euler-Y holonomy so untwisted swing quats are never clipped
            lr.min_y = math.radians(-15.0 if allow_spread else 0.0)
            lr.max_y = math.radians(15.0 if allow_spread else 0.0)
            lr.use_limit_z = True
            lr.min_z = math.radians(-25.5 if allow_spread else 0.0)
            lr.max_z = math.radians(25.5 if allow_spread else 0.0)

    # Configure non-fighting anatomical LIMIT_ROTATION on CTRL_Thumb_0k_{S}
    # CMC uses YZX so intrinsic pronation roll (Y) never conflicts with palmar/opposition swings (X, Z)
    pb_t1 = rig.pose.bones[hk.ctrl_digit_name("thumb", 1, s)]
    pb_t1.rotation_mode = "YZX"
    pb_t1.lock_location = (True, True, True)
    pb_t1.lock_scale = (True, True, True)
    pb_t1.lock_rotation = (False, False, False)
    pb_t1.color.palette = FINGER_PALETTES["thumb"]
    lr_t1 = pb_t1.constraints.new("LIMIT_ROTATION")
    lr_t1.name = "Anatomy_Limit"
    lr_t1.owner_space = "LOCAL"
    lr_t1.euler_order = "YZX"
    lr_t1.use_transform_limit = True
    lr_t1.use_limit_x = True
    lr_t1.min_x, lr_t1.max_x = math.radians(-65.0), math.radians(65.0)
    lr_t1.use_limit_y = True
    ty0, ty1 = math.radians(-10.5 * hm.sign_pron), math.radians(55.5 * hm.sign_pron)
    lr_t1.min_y, lr_t1.max_y = min(ty0, ty1), max(ty0, ty1)
    lr_t1.use_limit_z = True
    lr_t1.min_z, lr_t1.max_z = math.radians(-65.0), math.radians(65.0)

    for idx, hi_x in ((2, 55.5), (3, 75.5)):
        pb_t = rig.pose.bones[hk.ctrl_digit_name("thumb", idx, s)]
        pb_t.rotation_mode = "XYZ"
        pb_t.lock_location = (True, True, True)
        pb_t.lock_scale = (True, True, True)
        pb_t.lock_rotation = (False, True, True)
        pb_t.color.palette = FINGER_PALETTES["thumb"]
        lr_t = pb_t.constraints.new("LIMIT_ROTATION")
        lr_t.name = "Anatomy_Limit"
        lr_t.owner_space = "LOCAL"
        lr_t.euler_order = "XYZ"
        lr_t.use_transform_limit = True
        lr_t.use_limit_x = True
        lr_t.min_x, lr_t.max_x = math.radians(-0.5), math.radians(hi_x)
        lr_t.use_limit_y = True
        lr_t.min_y, lr_t.max_y = 0.0, 0.0
        lr_t.use_limit_z = True
        lr_t.min_z, lr_t.max_z = 0.0, 0.0

# Style prop handles
for prop_cfg in CFG.get("props", []):
    bname = prop_cfg["bone"]
    if bname in rig.pose.bones:
        pb = rig.pose.bones[bname]
        pb.rotation_mode = "XYZ"
        pb.lock_scale = (True, True, True)
        pb.custom_shape = wgt_prop
        pb.color.palette = "THEME09"

# ------------------------------------------------------------------ 5. Blender 5.3 Bone Collections
col_main = rig.data.collections.new("01_Wrists_and_Props")
col_fing = rig.data.collections.new("02_Fingers")
col_def = rig.data.collections.new("99_Deform_Internal")
col_main.is_visible = True
col_fing.is_visible = True
col_def.is_visible = False

prop_main_names = {p["bone"] for p in CFG.get("props", [])}
ctrl_digit_set = {hk.ctrl_digit_name(d, i, s) for d in hk.ALL_DIGITS for i in (1, 2, 3) for s in ("l", "r")}
for b in rig.data.bones:
    n = b.name
    if n in ctrl_digit_set:
        col_fing.assign(b)
    elif n.startswith(("CTRL_Hand_", "CTRL_Elbow_")) and not n.startswith("CTRL_Hand_Offset_"):
        col_main.assign(b)
    elif n in prop_main_names:
        col_main.assign(b)
    else:
        col_def.assign(b)

# Remove default collection if present
for c in list(rig.data.collections):
    if c.name not in ("01_Wrists_and_Props", "02_Fingers", "99_Deform_Internal"):
        rig.data.collections.remove(c)

rig.show_in_front = True
rig.data.display_type = "STICK"

# ------------------------------------------------------------------ 6. Clean Base_Hold_Edit Action (Frame 1 = Open Palms!)
base_act = bpy.data.actions.new(name="Base_Hold_Edit")
base_act.use_fake_user = True
rig.animation_data.action = base_act
if hasattr(rig.animation_data, "action_slot"):
    slot = base_act.slots.new(id_type="OBJECT", name=rig.name) if not base_act.slots else base_act.slots[0]
    rig.animation_data.action_slot = slot

scene.frame_start = 1
scene.frame_end = 1
scene.frame_set(1)

# Position CTRL_Hand_L/R cleanly separated (no overlapping hands!) with straight wrists & open palms
for s in ("l", "r"):
    S_UP = s.upper()
    pb_ch = rig.pose.bones[f"CTRL_Hand_{S_UP}"]
    if s in hold_wrist_matrices:
        hand_rest = rig.data.bones[f"hand_{s}"].matrix_local
        ctrl_rest = rig.data.bones[f"CTRL_Hand_{S_UP}"].matrix_local
        m = hold_wrist_matrices[s] @ (hand_rest.inverted() @ ctrl_rest)
        # Separate left (+X) and right (-X) wrists by 10 cm each so open palms have generous clean space
        m.translation.x += 0.10 if s == "l" else -0.10
        pb_ch.matrix = m
        pb_ch.scale = (1.0, 1.0, 1.0)
    pb_ce = rig.pose.bones[f"CTRL_Elbow_{S_UP}"]
    pb_ce.location = (0.0, 0.0, 0.0)

# Auto-calibrate IK pole_angle so elbows ALWAYS drop naturally downward/outward (never upward!)
for s in ("l", "r"):
    S_UP = s.upper()
    pb_l = rig.pose.bones[f"lowerarm_{s}"]
    ik = pb_l.constraints[f"Arm_IK_{S_UP}"]
    best_ang = ik.pole_angle
    best_z = 1e9
    for deg in range(-180, 180, 15):
        ik.pole_angle = math.radians(deg)
        bpy.context.view_layer.update()
        ez = (rig.matrix_world @ pb_l.head).z
        if ez < best_z:
            best_z = ez
            best_ang = ik.pole_angle
    ik.pole_angle = best_ang
    print(f"Calibrated {S_UP} IK pole_angle={math.degrees(best_ang):.0f} deg (elbow_z={best_z:.3f})")

# Align both wrists 100% straight with the forearms (palms angled naturally slightly up/inward)
bpy.context.view_layer.update()
for s in ("l", "r"):
    S_UP = s.upper()
    la_rest = rig.data.bones[f"lowerarm_{s}"].matrix_local
    wl_rest = rig.data.bones[f"CTRL_Wrist_Limit_{S_UP}"].matrix_local
    m_straight = rig.pose.bones[f"lowerarm_{s}"].matrix @ (la_rest.inverted() @ wl_rest)
    # Roll palms gently upward (~25 deg) so open palms face the viewer cleanly
    roll_rad = math.radians(25.0 if s == "l" else -25.0)
    m_open = m_straight @ Euler((0.0, roll_rad, 0.0), "XYZ").to_matrix().to_4x4()
    pb_ch = rig.pose.bones[f"CTRL_Hand_{S_UP}"]
    cur_pos = pb_ch.matrix.translation.copy()
    m_new = m_open.to_3x3().to_4x4()
    m_new.translation = cur_pos
    pb_ch.matrix = m_new
    pb_ch.scale = (1.0, 1.0, 1.0)

# Ensure all 10 fingers are 100% straight neutral open palms on Frame 1
for s in ("l", "r"):
    fphs.apply_pose_to_hand(rig, fphs.load_library()["poses"]["Open Palm (Flat)"], s, blend=1.0, keyframe=False)

bpy.context.view_layer.update()
fphs.key_all_controls(rig, 1)

# Enable Auto-Keying & Lock Object Modes so Tab/clicks never lose edits
scene.tool_settings.use_keyframe_insert_auto = True
scene.tool_settings.lock_object_mode = True

# ------------------------------------------------------------------ 7. FP Camera & Studio Lighting
EYE = Vector(CFG["camera"]["eye"])
cam_data = bpy.data.cameras.new("FP_Camera")
cam_data.lens_unit = "FOV"
cam_data.sensor_fit = "HORIZONTAL"
cam_data.angle = math.radians(CFG["camera"].get("fov_deg", 55.0))
cam_data.clip_start = 0.02
cam_data.clip_end = 50.0
cam_obj = bpy.data.objects.new("FP_Camera", cam_data)
scene.collection.objects.link(cam_obj)
cam_obj.location = EYE

hl_w = rig.matrix_world @ rig.pose.bones["hand_l"].head
hr_w = rig.matrix_world @ rig.pose.bones["hand_r"].head
hands_mid = (hl_w + hr_w) * 0.5
aim_target = Vector((hands_mid.x, hands_mid.y, hands_mid.z + 0.04))
cam_obj.rotation_euler = (aim_target - EYE).normalized().to_track_quat("-Z", "Y").to_euler()
scene.camera = cam_obj

def add_light(name, loc, energy, color=(1.0, 0.96, 0.92), size=0.6):
    ld = bpy.data.lights.new(name, type="AREA")
    ld.energy = energy
    ld.color = color
    ld.size = size
    lo = bpy.data.objects.new(name, ld)
    scene.collection.objects.link(lo)
    lo.location = loc
    lo.rotation_euler = (hands_mid - loc).normalized().to_track_quat("-Z", "Y").to_euler()
    return lo

add_light("Key_Light", EYE + Vector((0.25, 0.05, 0.35)), 26.0, (1.0, 0.94, 0.86), 0.5)
add_light("Fill_Light", EYE + Vector((-0.25, 0.10, 0.15)), 12.0, (0.72, 0.82, 1.0), 0.7)
add_light("Rim_Light", hands_mid + Vector((0.0, -0.45, 0.35)), 14.0, (0.85, 0.90, 1.0), 0.6)

world = bpy.data.worlds.new("EditWorld")
world.use_nodes = True
bg = world.node_tree.nodes.get("Background")
if bg:
    bg.inputs[0].default_value = (0.04, 0.05, 0.08, 1.0)
    bg.inputs[1].default_value = 0.6
scene.world = world

# ------------------------------------------------------------------ 8. Visual Verification Renders (Open Palms + Preset Smoke Test)
scene.render.engine = "BLENDER_EEVEE"
scene.render.filepath = os.path.join(OUT_DIR, "verify_open_palms_fp.png")
bpy.ops.render.render(write_still=True)

# Smoke test presets on temporary unkeyed state (render re-evaluates action unless action=None)
lib = fphs.load_library()["poses"]
rig.animation_data.action = None
fphs.apply_pose_to_hand(rig, lib["Small Box / Phone Hold"], "l", blend=1.0, keyframe=False)
fphs.apply_pose_to_hand(rig, lib["Delicate Pinch (Tip-to-Tip)"], "r", blend=1.0, keyframe=False)
bpy.context.view_layer.update()
scene.render.filepath = os.path.join(OUT_DIR, "verify_presets_smoke.png")
bpy.ops.render.render(write_still=True)

# Restore Base_Hold_Edit (Frame 1 = pure Open Palms)
rig.animation_data.action = base_act
if hasattr(rig.animation_data, "action_slot") and base_act.slots:
    rig.animation_data.action_slot = base_act.slots[0]
scene.frame_set(1)
bpy.context.view_layer.update()

# Configure Unity-style 3D Viewport gizmos, Local orientation, Material Preview, and clean overlays in all screens
scene.transform_orientation_slots[0].type = "LOCAL"
for scr in bpy.data.screens:
    for area in scr.areas:
        if area.type == "VIEW_3D":
            sp = area.spaces.active
            sp.show_gizmo = True
            sp.show_gizmo_object_translate = True
            sp.show_gizmo_object_rotate = True
            sp.show_gizmo_object_scale = False
            sp.shading.type = "MATERIAL"
            sp.overlay.show_relationship_lines = False
            sp.show_region_ui = True

# Leave in Pose Mode with CTRL_Hand_R selected and active so Unity gizmo appears immediately
bpy.ops.pose.select_all(action="DESELECT")
rig.pose.bones["CTRL_Hand_R"].select = True
rig.data.bones.active = rig.data.bones["CTRL_Hand_R"]
bpy.ops.wm.save_as_mainfile(filepath=OUT_BLEND)
print("SAVED_FP_BLEND:", OUT_BLEND)
