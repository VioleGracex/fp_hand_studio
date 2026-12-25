"""Reusable First-Person Hand Control Rig & Blender 5.3 Workspace Builder.
Works for ANY UE5 first-person game via a small JSON config.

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
LIBRARY_PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)), "hand_poses_library.json")

# Ensure shared hand_kinematics & addon helper functions are importable
STUDIO_DIR = os.path.dirname(os.path.abspath(__file__))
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
scene["fphs_prop_bones"] = json.dumps([p["bone"] for p in CFG.get("props", [])])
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
# the armature node name the arms FBX came with: clips are exported under it (UE folds a node called "Armature", with its
# unit scale, into the root; any other name is dropped with its x100 and the clip plays 100x too small)
bpy.context.scene["fp_export_armature_name"] = rig.name.split(".")[0]
rig.name = CFG.get("rig_name", "FP_Arms_Rig")
arms_mesh.name = CFG.get("mesh_name", "FP_Arms_Mesh")

# Normalize imported rig & mesh object scale to 1.000 (handles UE5 0.01 cm FBX exports cleanly)
# 2.3.0 patch: a cm rig (scale 0.01) is exported back in cm (FBX_SCALE_ALL), or UE reads the metre bones as cm and every
# clip plays 100x too small with the arms left in their rest pose (AshenBrazier, 17 Dec).
bpy.context.scene["fp_export_scale_options"] = "FBX_SCALE_ALL" if abs(rig.scale[0] - 0.01) < 1e-4 else "FBX_SCALE_NONE"
bpy.context.scene["fp_export_cm_rig"] = abs(rig.scale[0] - 0.01) < 1e-4
if max(abs(x - 1.0) for x in rig.scale) > 1e-4:
    bpy.ops.object.select_all(action="DESELECT")
    rig.select_set(True)
    arms_mesh.select_set(True)
    bpy.context.view_layer.objects.active = rig
    bpy.ops.object.transform_apply(location=False, rotation=False, scale=True)
    bpy.context.view_layer.update()
    print(f"Normalized imported rig & mesh scale to {tuple(round(x, 4) for x in rig.scale)}")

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

    # Child meshes (a drawer, lid or tray that moves inside the prop)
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
    else:  # "shaft": a thin item along bone_dir; set offset_dir in the config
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
needs_ik_bridge = {}
elbow_rest_flex_deg = {}

# Detect character forward & lateral directions from rest shoulders -> hands (works for +Y or -Y forward!)
_sh_mid = (ebones["upperarm_l"].head + ebones["upperarm_r"].head) * 0.5
_ha_mid = (ebones["hand_l"].head + ebones["hand_r"].head) * 0.5
_fwd_xy = Vector((_ha_mid.x - _sh_mid.x, _ha_mid.y - _sh_mid.y, 0.0))
# 2.3.7: a T-pose rig has its hands level with (or just behind) the shoulders, so shoulder -> hand says nothing about facing
# and turned both arms backwards (BallastTrial). There the way she faces is left-to-right shoulder line x up.
_arm_span = (ebones["hand_l"].head - ebones["upperarm_l"].head).length
if _fwd_xy.length < 0.25 * _arm_span:
    _fwd_xy = (ebones["upperarm_l"].head - ebones["upperarm_r"].head).cross(Vector((0.0, 0.0, 1.0)))
    _fwd_xy.z = 0.0
if _fwd_xy.length < 1e-4:
    _fwd_xy = Vector((0.0, -1.0, 0.0))
else:
    _fwd_xy.normalize()

for s in ("l", "r"):
    S_UP = s.upper()
    ub = ebones[f"upperarm_{s}"]
    lb = ebones[f"lowerarm_{s}"]
    hb = ebones[f"hand_{s}"]
    arm_lengths[s] = (lb.head - ub.head).length + (hb.head - lb.head).length
    needs_ik_bridge[s] = True  # Uniform roll-aligned IK bridge + CTRL_Bicep for every rig

    # Lateral outward direction for this side
    side_out = Vector((ub.head.x - _sh_mid.x, ub.head.y - _sh_mid.y, 0.0))
    if side_out.length < 1e-4:
        side_out = Vector((1.0 if s == "l" else -1.0, 0.0, 0.0))
    else:
        side_out.normalize()

    u_dir = (lb.head - ub.head).normalized()
    l_dir = (hb.head - lb.head).normalized()
    # Natural elbow flexion plane: +Z points into the inside of the elbow bend (forward/inward),
    # so +X rotation on IK_Lower is ALWAYS anatomical elbow flexion!
    z_bend = l_dir - u_dir * l_dir.dot(u_dir)
    if z_bend.length < 1e-3:
        z_bend = (_fwd_xy - side_out * 0.35 + Vector((0, 0, 0.25))).normalized()
        z_bend = (z_bend - u_dir * z_bend.dot(u_dir)).normalized()
    else:
        z_bend.normalize()
    z_flex_u = z_bend
    # Forearm +Z points toward inside of elbow (-u_dir projected perp to l_dir) so +X closes the elbow
    z_flex_l = (-u_dir) - l_dir * (-u_dir).dot(l_dir)
    if z_flex_l.length < 1e-3:
        z_flex_l = z_flex_u - l_dir * z_flex_u.dot(l_dir)
    z_flex_l.normalize()

    # Rest elbow flexion angle (0 deg = straight arm, 90 deg = right angle)
    elbow_rest_flex_deg[s] = math.degrees(math.acos(hk.clamp(u_dir.dot(l_dir), -1.0, 1.0)))

    sa = ebones.new(f"Shoulder_Anchor_{S_UP}")
    sa.head = ub.head.copy()
    sa.tail = ub.head + u_dir * 0.04
    sa.parent = ub.parent
    sa.use_deform = False

    # Visible Bicep / Upper-Arm ROM control bone (parent of IK_Upper)
    cb = ebones.new(f"CTRL_Bicep_{S_UP}")
    cb.head = ub.head.copy()
    cb.tail = lb.head.copy()
    cb.align_roll(z_flex_u)
    cb.parent = sa
    cb.use_deform = False

    iku = ebones.new(f"IK_Upper_{S_UP}")
    iku.head = ub.head.copy()
    iku.tail = lb.head.copy()
    iku.align_roll(z_flex_u)
    iku.parent = cb
    iku.use_deform = False

    ikl = ebones.new(f"IK_Lower_{S_UP}")
    ikl.head = lb.head.copy()
    ikl.tail = hb.head.copy()
    ikl.align_roll(z_flex_l)
    ikl.parent = iku
    ikl.use_connect = True
    ikl.use_deform = False

    for db_ref, ik_par, m_name in ((ub, iku, f"IK_Upper_Match_{S_UP}"), (lb, ikl, f"IK_Lower_Match_{S_UP}")):
        mb = ebones.new(m_name)
        mb.head = db_ref.head.copy()
        mb.tail = db_ref.tail.copy()
        mb.roll = db_ref.roll
        mb.parent = ik_par
        mb.use_deform = False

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

    # Hidden forearm-aligned twist drivers for lowerarm_twist_01/02 (immune to UE5 sideways FBX twist-bone Y axes!)
    forearm_rest_dir = (hb.head - lb.head).normalized()
    for tname in (f"lowerarm_twist_01_{s}", f"lowerarm_twist_02_{s}"):
        if tname in ebones:
            tb = ebones[tname]
            tw_drv = ebones.new(f"CTRL_TwistDrv_{tname}")
            tw_drv.head = tb.head.copy()
            tw_drv.tail = tb.head + forearm_rest_dir * 0.06
            tw_drv.align_roll(P_w)
            tw_drv.parent = lb
            tw_drv.use_deform = False

            tw_off = ebones.new(f"CTRL_TwistOff_{tname}")
            tw_off.head = tb.head.copy()
            tw_off.tail = tb.tail.copy()
            tw_off.roll = tb.roll
            tw_off.parent = tw_drv
            tw_off.use_deform = False

    # Hidden UE-roll adapter (parented to CTRL_Wrist_Limit, matches hand_l/r rest roll 1:1)
    ctrl_ho = ebones.new(f"CTRL_Hand_Offset_{S_UP}")
    ctrl_ho.head = hb.head.copy()
    ctrl_ho.tail = hb.tail.copy()
    ctrl_ho.roll = hb.roll
    ctrl_ho.parent = ctrl_wl
    ctrl_ho.use_deform = False

    # Anatomical digit controls (CTRL_<Digit>_0k_{S}) + hidden UE-roll offsets (CTRL_<Digit>_Offset_0k_{S})
    # For fingers, derive curl hinge from knuckle line S_w (immune to pre-curled rest poses where yw || P_w).
    thumb_target = ebones[f"index_01_{s}"].head + P_w * hk.THUMB_TARGET_PALMAR_M   # same frame as HandModel
    X_curl_finger = S_w if s == "l" else -S_w
    for d in hk.ALL_DIGITS:
        prev_ctrl = hb
        b1, b2, b3 = ebones[f"{d}_01_{s}"], ebones[f"{d}_02_{s}"], ebones[f"{d}_03_{s}"]
        seg_tails = {
            1: b2.head.copy(),
            2: b3.head.copy(),
            3: b3.head + (b3.head - b2.head) * 0.75,
        }
        for idx in (1, 2, 3):
            db = ebones[f"{d}_0{idx}_{s}"]
            c_head = db.head.copy()
            c_tail = seg_tails[idx]
            yw = (c_tail - c_head).normalized()
            if d == "thumb":
                if idx == 1:   # CMC: same palm-based frame as HandModel
                    zw = (S_w * hk.THUMB_CMC_REF_S + P_w * hk.THUMB_CMC_REF_P).normalized()
                    zw = zw - yw * zw.dot(yw)
                else:
                    zw = hk.thumb_pad_dir(c_head + (c_tail - c_head) * 0.5, yw, thumb_target)
                if zw.length < 1e-6:
                    zw = P_w - yw * P_w.dot(yw)
                zw.normalize()
            else:
                xc = X_curl_finger - yw * X_curl_finger.dot(yw)
                if xc.length < 1e-6:
                    zw = (P_w - yw * P_w.dot(yw)).normalized()
                else:
                    zw = xc.normalized().cross(yw).normalized()
            cd = ebones.new(hk.ctrl_digit_name(d, idx, s))
            cd.head = c_head
            cd.tail = c_tail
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

    # Elbow pole controller placed naturally outward, behind & below the elbow (forward-direction agnostic!)
    pole_pos = lb.head + side_out * 0.28 - _fwd_xy * 0.18 + Vector((0.0, 0.0, -0.30))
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
wgt_bicep = make_wire_widget("WGT_Bicep", "CIRCLE", 0.30)
wgt_prop = make_wire_widget("WGT_Prop", "CIRCLE", 0.45)
for w in (wgt_hand, wgt_elbow, wgt_bicep, wgt_prop):
    wgt_col.objects.link(w)

# Configure IK, reach clamp, bicep/elbow anatomical ROM limits, wrist rotation copy, forearm twist, and finger limits
bpy.ops.object.mode_set(mode="POSE")
scheme = fphs.detect_scheme(rig)

for s in ("l", "r"):
    S_UP = s.upper()
    pb_u = rig.pose.bones[f"upperarm_{s}"]
    pb_l = rig.pose.bones[f"lowerarm_{s}"]
    pb_h = rig.pose.bones[f"hand_{s}"]
    pb_ch = rig.pose.bones[f"CTRL_Hand_{S_UP}"]
    pb_ce = rig.pose.bones[f"CTRL_Elbow_{S_UP}"]
    pb_cb = rig.pose.bones[f"CTRL_Bicep_{S_UP}"]
    pb_iku = rig.pose.bones[f"IK_Upper_{S_UP}"]
    pb_ikl = rig.pose.bones[f"IK_Lower_{S_UP}"]

    pb_ch.rotation_mode = "YXZ"
    pb_ch.lock_scale = (True, True, True)
    pb_ch.custom_shape = wgt_hand
    # Distinct wrist colors: Left = Blue (THEME04), Right = Red/Coral (THEME01)
    pb_ch.color.palette = "THEME04" if s == "l" else "THEME01"

    # Visible Bicep / Upper-Arm ROM Control Bone (strict anatomical limits; roll <= 85 deg)
    pb_cb.rotation_mode = "YXZ"
    pb_cb.lock_location = (True, True, True)
    pb_cb.lock_scale = (True, True, True)
    pb_cb.custom_shape = wgt_bicep
    pb_cb.custom_shape_scale_xyz = (0.35, 0.35, 0.35)
    pb_cb.color.palette = "THEME04" if s == "l" else "THEME01"
    lr_b = pb_cb.constraints.new("LIMIT_ROTATION")
    lr_b.name = "Bicep_ROM_Limit"
    lr_b.owner_space = "LOCAL"
    lr_b.euler_order = "YXZ"
    lr_b.use_transform_limit = True
    lr_b.use_limit_x = True
    lr_b.min_x, lr_b.max_x = math.radians(-45.0), math.radians(120.0)
    lr_b.use_limit_y = True
    lr_b.min_y, lr_b.max_y = math.radians(-85.0), math.radians(85.0)
    lr_b.use_limit_z = True
    lr_b.min_z, lr_b.max_z = math.radians(-45.0), math.radians(95.0)

    # Elbow Pole Control Bone with anatomical range clamp (cannot cross chest inward or flip above shoulder!)
    pb_ce.rotation_mode = "XYZ"
    pb_ce.lock_rotation = (True, True, True)
    pb_ce.lock_scale = (True, True, True)
    pb_ce.custom_shape = wgt_elbow
    pb_ce.color.palette = "THEME09"
    ll_e = pb_ce.constraints.new("LIMIT_LOCATION")
    ll_e.name = "Elbow_Pole_Range"
    ll_e.owner_space = "LOCAL"
    ll_e.use_transform_limit = True
    ll_e.use_min_x = ll_e.use_max_x = True
    ll_e.use_min_y = ll_e.use_max_y = True
    ll_e.use_min_z = ll_e.use_max_z = True
    # inward bound reaches the shoulder's own line (2.1.6): the pole rests ~0.5 m outboard, so a fixed -0.14 kept every
    # elbow far out to the side and refused any elbow under a held fore-stock; past the shoulder line is still refused
    _cb = rig.data.bones[f"CTRL_Elbow_{s.upper()}"]; _xa = _cb.matrix_local.to_3x3().col[0].normalized()
    # 2.1.8: inward bound at the body midline (see _pole_inward_reach in the add-on)
    _lat = ((rig.data.bones["upperarm_l"].head_local + rig.data.bones["upperarm_r"].head_local) * 0.5 - _cb.head_local).dot(_xa)
    if (rig.data.bones[f"upperarm_{s}"].head_local.x - _sh_mid.x) >= 0.0:
        ll_e.min_x, ll_e.max_x = min(-0.14, _lat), 0.45
    else:
        ll_e.min_x, ll_e.max_x = -0.45, max(0.14, _lat)
    ll_e.min_y, ll_e.max_y = -0.45, 0.35
    ll_e.min_z, ll_e.max_z = -0.45, 0.25

    # Anatomical IK Solver Limits on Shoulder (IK_Upper) & 1-DOF Elbow Hinge (IK_Lower)
    pb_iku.use_ik_limit_x = True
    pb_iku.ik_min_x, pb_iku.ik_max_x = math.radians(-65.0), math.radians(120.0)
    pb_iku.use_ik_limit_y = True
    pb_iku.ik_min_y, pb_iku.ik_max_y = math.radians(-85.0), math.radians(85.0)
    pb_iku.use_ik_limit_z = True
    pb_iku.ik_min_z, pb_iku.ik_max_z = math.radians(-65.0), math.radians(95.0)
    pb_iku.ik_stiffness_y = 0.25

    # Strict 1-DOF elbow hinge: zero sideways/twist bend, flexion strictly 12..145 deg total
    pb_ikl.lock_ik_x = False
    pb_ikl.lock_ik_y = True
    pb_ikl.lock_ik_z = True
    pb_ikl.use_ik_limit_x = True
    r_flex = elbow_rest_flex_deg[s]
    pb_ikl.ik_min_x = math.radians(12.0 - r_flex)
    pb_ikl.ik_max_x = math.radians(145.0 - r_flex)

    # Clamp hand IK reach to <= 90% of true shoulder-to-wrist length (prevents straight locked arms)
    ld = pb_ch.constraints.new("LIMIT_DISTANCE")
    ld.name = "Clamp_Reach_90pct"
    ld.target = rig
    ld.subtarget = f"Shoulder_Anchor_{S_UP}"
    ld.distance = arm_lengths[s] * 0.90
    ld.limit_mode = "LIMITDIST_INSIDE"

    # 2-bone IK on roll-aligned IK_Lower -> IK_Upper chain
    ik = pb_ikl.constraints.new("IK")
    ik.name = f"Arm_IK_{S_UP}"
    ik.target = rig
    ik.subtarget = f"CTRL_Hand_{S_UP}"
    ik.pole_target = rig
    ik.pole_subtarget = f"CTRL_Elbow_{S_UP}"
    ik.chain_count = 2
    ik.use_stretch = False
    rig.data.bones[f"lowerarm_{s}"].use_inherit_rotation = False
    for deform_n, match_n in ((f"upperarm_{s}", f"IK_Upper_Match_{S_UP}"), (f"lowerarm_{s}", f"IK_Lower_Match_{S_UP}")):
        con_m = rig.pose.bones[deform_n].constraints.new("COPY_ROTATION")
        con_m.name = f"Copy_{match_n}"
        con_m.target = rig
        con_m.subtarget = match_n
        con_m.target_space = "POSE"
        con_m.owner_space = "POSE"
    # Initial pole angle from roll-aligned IK_Upper
    u_head = rig.data.bones[f"IK_Upper_{S_UP}"].head_local
    h_head = rig.data.bones[f"hand_{s}"].head_local
    chain_dir = (h_head - u_head).normalized()
    pole_v = pole_rest[s] - u_head
    pole_v = (pole_v - chain_dir * pole_v.dot(chain_dir)).normalized()
    x_axis = (rig.data.bones[f"IK_Upper_{S_UP}"].matrix_local.to_3x3() @ Vector((1, 0, 0)))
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

    # Forearm twist sharing weighted by exact distance from elbow -> wrist (works for any twist_01/02 numbering!)
    # Uses forearm-aligned CTRL_TwistDrv -> CTRL_TwistOff (100% immune to UE5 sideways FBX twist-bone Y axes!)
    _el_h = rig.data.bones[f"lowerarm_{s}"].head_local
    _wr_h = rig.data.bones[f"hand_{s}"].head_local
    _fa_len = max((_wr_h - _el_h).length, 1e-4)
    for tname in (f"lowerarm_twist_01_{s}", f"lowerarm_twist_02_{s}"):
        if tname in rig.pose.bones and f"CTRL_TwistDrv_{tname}" in rig.pose.bones:
            _tb_h = rig.data.bones[tname].head_local
            inf = hk.clamp((_tb_h - _el_h).length / _fa_len, 0.25, 0.75)
            pb_drv = rig.pose.bones[f"CTRL_TwistDrv_{tname}"]
            pb_drv.rotation_mode = "YXZ"
            ct = pb_drv.constraints.new("COPY_ROTATION")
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

            pb_t = rig.pose.bones[tname]
            pb_t.rotation_mode = "QUATERNION"
            cr_t = pb_t.constraints.new("COPY_ROTATION")
            cr_t.name = "Copy_Forearm_Twist"
            cr_t.target = rig
            cr_t.subtarget = f"CTRL_TwistOff_{tname}"
            cr_t.target_space = "WORLD"
            cr_t.owner_space = "WORLD"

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
            lr.min_x = math.radians(min(-30.0, lo_deg - r_off - 0.5))
            lr.max_x = math.radians(max(hi_deg, hi_deg - r_off + 0.5))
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
    elif n.startswith(("CTRL_Hand_", "CTRL_Elbow_", "CTRL_Bicep_")) and not n.startswith("CTRL_Hand_Offset_"):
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

# ------------------------------------------------------------------ 6. Clean Base_Hold_Edit Action (Frame 1 = Straight Arms + Straight Open Palms!)
base_act = bpy.data.actions.new(name="Base_Hold_Edit")
base_act.use_fake_user = True
rig.animation_data.action = base_act
if hasattr(rig.animation_data, "action_slot"):
    slot = base_act.slots.new(id_type="OBJECT", name=rig.name) if not base_act.slots else base_act.slots[0]
    rig.animation_data.action_slot = slot

scene.frame_start = 1
scene.frame_end = 1
scene.frame_set(1)

# Reset bicep & elbow controls to neutral and place CTRL_Hand_L/R symmetrically straight forward at ~78% reach
_sh_mid_p = (rig.data.bones["upperarm_l"].head_local + rig.data.bones["upperarm_r"].head_local) * 0.5
for s in ("l", "r"):
    S_UP = s.upper()
    pb_ch = rig.pose.bones[f"CTRL_Hand_{S_UP}"]
    pb_ce = rig.pose.bones[f"CTRL_Elbow_{S_UP}"]
    pb_cb = rig.pose.bones[f"CTRL_Bicep_{S_UP}"]
    pb_cb.rotation_euler = (0.0, 0.0, 0.0)
    pb_ce.location = (0.0, 0.0, 0.0)

    sh_loc = rig.data.bones[f"upperarm_{s}"].head_local.copy()
    side_out = Vector((sh_loc.x - _sh_mid_p.x, sh_loc.y - _sh_mid_p.y, 0.0))
    side_out = side_out.normalized() if side_out.length > 1e-4 else Vector((1.0 if s == "l" else -1.0, 0.0, 0.0))
    # Straight forward from each shoulder at 76% of true arm length, slightly below shoulder height (natural relaxed bend ~120 deg)
    target_pos = sh_loc + _fwd_xy * (arm_lengths[s] * 0.76) + side_out * 0.02 + Vector((0.0, 0.0, -0.07))
    m_ch = pb_ch.matrix.copy()
    m_ch.translation = target_pos
    pb_ch.matrix = m_ch
    pb_ch.scale = (1.0, 1.0, 1.0)

# Auto-calibrate IK pole_angle so elbows ALWAYS drop naturally outward & downward (never inward Z-kink!)
bpy.context.view_layer.update()
for s in ("l", "r"):
    S_UP = s.upper()
    pb_l = rig.pose.bones[f"lowerarm_{s}"]
    pb_u = rig.pose.bones[f"upperarm_{s}"]
    pb_ikl = rig.pose.bones[f"IK_Lower_{S_UP}"]
    ik = pb_ikl.constraints[f"Arm_IK_{S_UP}"]
    sh_w = rig.matrix_world @ pb_u.head
    side_out = Vector((sh_w.x - (rig.matrix_world @ _sh_mid_p).x, sh_w.y - (rig.matrix_world @ _sh_mid_p).y, 0.0))
    side_out = side_out.normalized() if side_out.length > 1e-4 else Vector((1.0 if s == "l" else -1.0, 0.0, 0.0))
    best_ang = ik.pole_angle
    best_score = -1e9
    for deg in range(-180, 180, 10):
        ik.pole_angle = math.radians(deg)
        bpy.context.view_layer.update()
        e_w = rig.matrix_world @ pb_l.head
        outward = (e_w - sh_w).dot(side_out)
        downward = sh_w.z - e_w.z
        # Strongly prefer elbows pointing outward AND downward below the shoulder
        score = downward * 1.2 + outward * 1.6
        if score > best_score:
            best_score = score
            best_ang = ik.pole_angle
    ik.pole_angle = best_ang
    bpy.context.view_layer.update()
    e_w = rig.matrix_world @ pb_l.head
    print(f"Calibrated {S_UP} IK pole_angle={math.degrees(best_ang):.0f} deg (elbow_out={(e_w - sh_w).dot(side_out):.3f}, elbow_drop={sh_w.z - e_w.z:.3f})")

# Align both wrists 100% straight along forearms (wrist_bend_deg <= 2 deg), open palms facing cleanly inward/slightly up!
bpy.context.view_layer.update()
for s in ("l", "r"):
    S_UP = s.upper()
    pb_ch = rig.pose.bones[f"CTRL_Hand_{S_UP}"]
    pb_l = rig.pose.bones[f"lowerarm_{s}"]
    pb_h = rig.pose.bones[f"hand_{s}"]
    pb_u = rig.pose.bones[f"upperarm_{s}"]
    sh_a = pb_u.head.copy()
    side_out = Vector((sh_a.x - _sh_mid_p.x, sh_a.y - _sh_mid_p.y, 0.0))
    side_out = side_out.normalized() if side_out.length > 1e-4 else Vector((1.0 if s == "l" else -1.0, 0.0, 0.0))

    # Exact straight forearm direction (elbow -> hand) in armature space
    F_tgt = (pb_h.head - pb_l.head).normalized()
    # Palm normal faces inward toward center + slightly up (~40 deg upward) so open palms read clearly in FP & 3/4 view
    P_des = (-side_out * 0.72 + Vector((0.0, 0.0, 0.69))).normalized()
    P_tgt = (P_des - F_tgt * P_des.dot(F_tgt)).normalized()
    # CTRL_Hand local frame: +Y = F_tgt, +Z = P_tgt, +X = Y x Z (right-handed!)
    X_tgt = F_tgt.cross(P_tgt).normalized()
    P_tgt = X_tgt.cross(F_tgt).normalized()
    R_ctrl = Matrix((X_tgt, F_tgt, P_tgt)).transposed().to_4x4()
    R_ctrl.translation = pb_ch.matrix.translation.copy()
    pb_ch.matrix = R_ctrl
    pb_ch.scale = (1.0, 1.0, 1.0)

# 2.3.2 (SodiumSwell, 18 Dec): the palm-frame guess above assumes the hand bone's +Z is the palm. On a full-body rig whose
# hand axes differ (Mesh2Motion diver) it left both forearms pronated 85 deg, past the limit, before any pose, so every grip
# was refused. Measure the real anatomical roll and spin CTRL_Hand about the forearm until it sits at NEUTRAL_ROLL.
NEUTRAL_ROLL = 15.0
bpy.context.view_layer.update()
for s in ("l", "r"):
    S_UP = s.upper()
    pb_ch = rig.pose.bones[f"CTRL_Hand_{S_UP}"]
    F_ax = (rig.pose.bones[f"hand_{s}"].head - rig.pose.bones[f"lowerarm_{s}"].head).normalized()
    base = pb_ch.matrix.copy(); best = (1e9, 0)
    for deg in range(-180, 180, 5):
        m = Matrix.Rotation(math.radians(deg), 4, F_ax) @ base.to_3x3().to_4x4(); m.translation = base.translation
        pb_ch.matrix = m; bpy.context.view_layer.update()
        r = hk.forearm_roll_deg(rig, f"hand_{s}")
        if r is not None and abs(r - NEUTRAL_ROLL) < best[0]: best = (abs(r - NEUTRAL_ROLL), deg)
    m = Matrix.Rotation(math.radians(best[1]), 4, F_ax) @ base.to_3x3().to_4x4(); m.translation = base.translation
    pb_ch.matrix = m; pb_ch.scale = (1.0, 1.0, 1.0); bpy.context.view_layer.update()
    print(f"Neutral roll {S_UP}: spun {best[1]} deg -> forearm roll {hk.forearm_roll_deg(rig, f'hand_{s}')}")

# Ensure all 10 fingers are 100% straight neutral open palms on Frame 1
for s in ("l", "r"):
    fphs.apply_pose_to_hand(rig, fphs.load_library()["poses"]["Open Palm (Flat)"], s, blend=1.0, keyframe=False)

# Park held props clear below hands and hide in viewport on Base_Hold_Edit Frame 1 (unhide anytime for grip posing)
for prop_cfg in CFG.get("props", []):
    pbone = prop_cfg.get("bone")
    if pbone and pbone in rig.pose.bones:
        pb_p = rig.pose.bones[pbone]
        m_p = pb_p.matrix.copy()
        m_p.translation.z -= 0.40
        pb_p.matrix = m_p
    pname = prop_cfg.get("name")
    if pname and pname in bpy.data.objects:
        bpy.data.objects[pname].hide_viewport = True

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
