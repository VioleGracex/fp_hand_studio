"""Automated 80-evaluation QA suite, Collision Guard obstruction tests, UE5 FBX bake check,
and multi-angle labeled visual contact-sheet renderer for all 20 FP Hand Studio presets.

Usage:
  "C:/Program Files/Blender Foundation/Blender 5.3/blender.exe" -b -P verify_preset_library.py -- \
    --control-blend <RuthHands_Edit.blend> --rig-fbx <SK_RuthArmsMH.fbx> --out-dir <_work/hand_preset_qa>
"""
import sys
import os
import json
import math
import bpy
from mathutils import Vector, Quaternion

STUDIO_DIR = r"C:\Ouiki\UnrealProjects_Framework\_tools\fp_hand_studio"
ADDON_DIR = os.path.join(STUDIO_DIR, "blender_addon")
for _p in (STUDIO_DIR, ADDON_DIR):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import hand_kinematics as hk
import solve_preset_library as spl
import fp_hand_studio as fphs

argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
def get_arg(flag, default):
    return argv[argv.index(flag) + 1] if flag in argv and argv.index(flag) + 1 < len(argv) else default

CONTROL_BLEND = get_arg("--control-blend", r"C:\Ouiki\UnrealProjects_Framework\TideInHerMirror\_work\hand_edit\RuthHands_Edit.blend")
RIG_FBX = get_arg("--rig-fbx", r"C:\Ouiki\UnrealProjects_Framework\TideInHerMirror\asset-library\Models\Generated\Characters\SK_RuthArmsMH.fbx")
OUT_DIR = get_arg("--out-dir", r"C:\Ouiki\UnrealProjects_Framework\TideInHerMirror\_work\hand_preset_qa")
os.makedirs(OUT_DIR, exist_ok=True)


# ------------------------------------------------------------------ Tiny Dependency-Free 5x7 Bitmap Font for Contact Sheet HUD
FONT_5X7 = {
    "A": ["01110","10001","10001","11111","10001","10001","10001"],
    "B": ["11110","10001","10001","11110","10001","10001","11110"],
    "C": ["01110","10001","10000","10000","10000","10001","01110"],
    "D": ["11100","10010","10001","10001","10001","10010","11100"],
    "E": ["11111","10000","10000","11110","10000","10000","11111"],
    "F": ["11111","10000","10000","11110","10000","10000","10000"],
    "G": ["01110","10001","10000","10111","10001","10001","01110"],
    "H": ["10001","10001","10001","11111","10001","10001","10001"],
    "I": ["01110","00100","00100","00100","00100","00100","01110"],
    "J": ["00111","00010","00010","00010","10010","10010","01100"],
    "K": ["10001","10010","10100","11000","10100","10010","10001"],
    "L": ["10000","10000","10000","10000","10000","10000","11111"],
    "M": ["10001","11011","10101","10101","10001","10001","10001"],
    "N": ["10001","11001","10101","10011","10001","10001","10001"],
    "O": ["01110","10001","10001","10001","10001","10001","01110"],
    "P": ["11110","10001","10001","11110","10000","10000","10000"],
    "Q": ["01110","10001","10001","10001","10101","10010","01101"],
    "R": ["11110","10001","10001","11110","10100","10010","10001"],
    "S": ["01111","10000","10000","01110","00001","00001","11110"],
    "T": ["11111","00100","00100","00100","00100","00100","00100"],
    "U": ["10001","10001","10001","10001","10001","10001","01110"],
    "V": ["10001","10001","10001","10001","10001","01010","00100"],
    "W": ["10001","10001","10001","10101","10101","11011","10001"],
    "X": ["10001","10001","01010","00100","01010","10001","10001"],
    "Y": ["10001","10001","01010","00100","00100","00100","00100"],
    "Z": ["11111","00001","00010","00100","01000","10000","11111"],
    "0": ["01110","10001","10011","10101","11001","10001","01110"],
    "1": ["00100","01100","00100","00100","00100","00100","01110"],
    "2": ["01110","10001","00001","00110","01000","10000","11111"],
    "3": ["11110","00001","00001","01110","00001","00001","11110"],
    "4": ["00010","00110","01010","10010","11111","00010","00010"],
    "5": ["11111","10000","11110","00001","00001","10001","01110"],
    "6": ["01110","10000","11110","10001","10001","10001","01110"],
    "7": ["11111","00001","00010","00100","01000","01000","01000"],
    "8": ["01110","10001","10001","01110","10001","10001","01110"],
    "9": ["01110","10001","10001","01111","00001","00001","01110"],
    " ": ["00000","00000","00000","00000","00000","00000","00000"],
    "-": ["00000","00000","00000","11111","00000","00000","00000"],
    "/": ["00001","00010","00010","00100","01000","01000","10000"],
    "(": ["00010","00100","01000","01000","01000","00100","00010"],
    ")": ["01000","00100","00010","00010","00010","00100","01000"],
    ":": ["00000","00100","00100","00000","00100","00100","00000"],
    ".": ["00000","00000","00000","00000","00000","01100","01100"],
    "|": ["00100","00100","00100","00100","00100","00100","00100"],
}


def draw_rect(buf, W, H, x0, y0, x1, y1, rgba):
    """Draw filled rectangle in bottom-up float RGBA flat buffer (bpy.types.Image.pixels)."""
    x0, x1 = max(0, int(x0)), min(W, int(x1))
    y0, y1 = max(0, int(y0)), min(H, int(y1))
    r, g, b, a = rgba
    for y in range(y0, y1):
        row = y * W * 4
        for x in range(x0, x1):
            i = row + x * 4
            buf[i] = buf[i] * (1.0 - a) + r * a
            buf[i + 1] = buf[i + 1] * (1.0 - a) + g * a
            buf[i + 2] = buf[i + 2] * (1.0 - a) + b * a
            buf[i + 3] = 1.0


def draw_text(buf, W, H, x, y_top, text, scale=2, color=(1.0, 1.0, 1.0, 1.0)):
    """Draw bitmap text (y_top from top of image) into bottom-up RGBA buffer."""
    r, g, b, _ = color
    cx = int(x)
    for ch in text.upper():
        glyph = FONT_5X7.get(ch, FONT_5X7[" "])
        for ry, line in enumerate(glyph):
            for rx, bit in enumerate(line):
                if bit == "1":
                    for sy in range(scale):
                        py = H - 1 - (int(y_top) + ry * scale + sy)
                        if 0 <= py < H:
                            row = py * W * 4
                            for sx in range(scale):
                                px = cx + rx * scale + sx
                                if 0 <= px < W:
                                    i = row + px * 4
                                    buf[i], buf[i + 1], buf[i + 2], buf[i + 3] = r, g, b, 1.0
        cx += 6 * scale


def save_contact_sheet(tiles, out_path, tile_size=448):
    """tiles: list of (img_path_palm, img_path_side, title, subtitle, passed_bool).
    Arranges 2 presets (4 tiles) per row for crisp readable inspection!
    """
    if not tiles:
        return
    cols = 4  # 2 presets x 2 angles per row
    rows = math.ceil((len(tiles) * 2) / cols)
    W = cols * tile_size
    H = rows * tile_size
    buf = [0.09, 0.11, 0.14, 1.0] * (W * H)

    for idx, (p_palm, p_side, title, sub, passed) in enumerate(tiles):
        r_idx = idx // 2
        c_base = (idx % 2) * 2
        for sub_i, (ipath, view_tag) in enumerate(((p_palm, "PALM"), (p_side, "SIDE"))):
            img = bpy.data.images.load(ipath, check_existing=False)
            iw, ih = img.size
            px = list(img.pixels[:])
            bpy.data.images.remove(img)
            tx0 = (c_base + sub_i) * tile_size
            # Top-down row -> bottom-up buffer Y
            ty0 = (rows - 1 - r_idx) * tile_size
            for y in range(min(ih, tile_size)):
                src_row = y * iw * 4
                dst_row = (ty0 + y) * W * 4 + tx0 * 4
                buf[dst_row:dst_row + min(iw, tile_size) * 4] = px[src_row:src_row + min(iw, tile_size) * 4]

            # Burn-in top title bar + PASS/FAIL badge
            y_top_px = r_idx * tile_size
            draw_rect(buf, W, H, tx0, ty0 + tile_size - 34, tx0 + tile_size, ty0 + tile_size, (0.05, 0.06, 0.09, 0.85))
            label = f"{title[:26]} [{view_tag}]" if sub_i == 0 else f"[{view_tag}]"
            draw_text(buf, W, H, tx0 + 8, y_top_px + 10, label, scale=2, color=(0.95, 0.96, 0.98, 1.0))
            badge_col = (0.14, 0.68, 0.28, 0.95) if passed else (0.85, 0.16, 0.14, 0.95)
            draw_rect(buf, W, H, tx0 + tile_size - 68, ty0 + tile_size - 30, tx0 + tile_size - 6, ty0 + tile_size - 4, badge_col)
            draw_text(buf, W, H, tx0 + tile_size - 60, y_top_px + 10, "PASS" if passed else "FAIL", scale=2, color=(1.0, 1.0, 1.0, 1.0))

            # Bottom metrics bar
            if sub_i == 0:
                draw_rect(buf, W, H, tx0, ty0, tx0 + tile_size, ty0 + 26, (0.05, 0.06, 0.09, 0.82))
                draw_text(buf, W, H, tx0 + 8, y_top_px + tile_size - 19, sub[:42], scale=1, color=(0.78, 0.88, 0.98, 1.0))

    out_img = bpy.data.images.new("ContactSheet", width=W, height=H, alpha=False)
    out_img.pixels = buf
    out_img.filepath_raw = out_path
    out_img.file_format = "PNG"
    out_img.save()
    bpy.data.images.remove(out_img)
    print("SAVED CONTACT SHEET:", out_path)


def fingertip_positions_hand_space(rig, model):
    """Return {digit: Vector} of posed distal bone tails expressed in hand_l/r local space."""
    pb_h = rig.pose.bones[model.hand_bone]
    M_h_inv = pb_h.matrix.inverted()
    out = {}
    for d in hk.ALL_DIGITS:
        pb_tip = rig.pose.bones[model.chain[d][2]]
        out[d] = M_h_inv @ pb_tip.tail
    return out


def main():
    # Ensure addon operators are registered in headless sandbox
    if not hasattr(bpy.types.Scene, "fphs"):
        fphs.register()

    lib = fphs.load_library()
    poses = lib["poses"]
    report = {"presets": {}, "tests": {}, "failures": []}

    # ------------------------------------------------------------------ 1. Mode A: Raw Deform Rig (SK_RuthArmsMH.fbx)
    bpy.ops.wm.read_factory_settings(use_empty=True)
    bpy.ops.import_scene.fbx(filepath=RIG_FBX, automatic_bone_orientation=False)
    raw_rig = next(o for o in bpy.data.objects if o.type == "ARMATURE")
    raw_mesh = next(o for o in bpy.data.objects if o.type == "MESH")
    hk.clear_model_cache()
    raw_models = {s: hk.get_hand_model(raw_rig, s, force_rebuild=True) for s in ("l", "r")}

    deform_tips = {}
    for pname, pdata in poses.items():
        deform_tips[pname] = {}
        for s in ("l", "r"):
            fphs.apply_pose_to_hand(raw_rig, pdata, s, blend=1.0, keyframe=False)
            bpy.context.view_layer.update()
            deform_tips[pname][s] = fingertip_positions_hand_space(raw_rig, raw_models[s])

    # ------------------------------------------------------------------ 2. Mode B: Control Rig (RuthHands_Edit.blend) + Contact Sheets
    bpy.ops.wm.open_mainfile(filepath=CONTROL_BLEND)
    rig = bpy.data.objects["RuthArms_Rig"]
    mesh = bpy.data.objects["RuthArms_Mesh"]
    rig.animation_data.action = None
    hk.clear_model_cache()
    ctrl_models = {s: hk.get_hand_model(rig, s, force_rebuild=True) for s in ("l", "r")}
    auditors = {s: spl.SkinMeshAuditor(rig, mesh, s) for s in ("l", "r")}

    # Hide held props during bare-hand QA contact sheet renders so skin gaps are 100% unobstructed
    for name in ("SM_MatchboxSleeve", "SM_MatchboxTray", "SM_Match"):
        if name in bpy.data.objects:
            bpy.data.objects[name].hide_render = True

    scene = bpy.context.scene
    scene.render.engine = "BLENDER_EEVEE"
    scene.render.resolution_x = 448
    scene.render.resolution_y = 448
    cam = bpy.data.objects["FP_Camera"]
    tiles_dir = os.path.join(OUT_DIR, "tiles")
    os.makedirs(tiles_dir, exist_ok=True)

    # Set clean neutral straight wrists for consistent camera framing
    bpy.ops.object.mode_set(mode="POSE")
    scene.fphs.arm_side = "r"
    bpy.ops.fphs.reset_wrist_straight()
    scene.fphs.arm_side = "l"
    bpy.ops.fphs.reset_wrist_straight()
    bpy.context.view_layer.update()

    sheet_groups = {"BasePrecision": [], "Hold": [], "ActionGesture": []}
    for pname, pdata in poses.items():
        pres_res = {"sides": {}, "pass": True}
        for s in ("l", "r"):
            m = ctrl_models[s]
            aud = auditors[s]
            fphs.apply_pose_to_hand(rig, pdata, s, blend=1.0, keyframe=False)
            bpy.context.view_layer.update()

            # Check constraint clipping (compare deform bones with LIMIT_ROTATION ON vs muted!)
            q_on = {n: rig.pose.bones[n].matrix.to_quaternion() for d in hk.ALL_DIGITS for n in m.chain[d]}
            ctrl_bones = [hk.ctrl_digit_name(d, i, s) for d in hk.ALL_DIGITS for i in (1, 2, 3)]
            for cn in ctrl_bones:
                for c in rig.pose.bones[cn].constraints:
                    c.mute = True
            bpy.context.view_layer.update()
            max_clip_deg = 0.0
            for d in hk.ALL_DIGITS:
                for n in m.chain[d]:
                    ang = math.degrees(q_on[n].rotation_difference(rig.pose.bones[n].matrix.to_quaternion()).angle)
                    if ang > max_clip_deg:
                        max_clip_deg = ang
            for cn in ctrl_bones:
                for c in rig.pose.bones[cn].constraints:
                    c.mute = False
            bpy.context.view_layer.update()

            # Check Mode A vs Mode B parity
            ctrl_tips = fingertip_positions_hand_space(rig, m)
            max_parity_mm = max((ctrl_tips[d] - deform_tips[pname][s][d]).length * 1000.0 for d in hk.ALL_DIGITS)

            # Check bone scale
            max_scale_err = max(
                abs(v - 1.0)
                for pb in rig.pose.bones
                for v in pb.scale
            )

            # Check AAOS ROM & Real-Skin BVH Overlaps
            rom_v = m.measure_rom_violations()
            bvhs, _, pad_pts = aud.evaluate_bvhs()
            ov_hits = aud.audit_all_overlaps(bvhs)
            pinch_gap = None
            if pdata.get("contact", {}).get("mode") == "tip_to_tip":
                g_mm, is_ov = aud.measure_pair_gap_and_overlap(bvhs, pad_pts, "thumb", "index")
                pinch_gap = 0.0 if is_ov else g_mm

            side_pass = (
                len(rom_v) == 0
                and max_clip_deg <= 0.5
                and max_parity_mm <= 0.35
                and len(ov_hits) == 0
                and max_scale_err <= 1e-4
                and (pinch_gap is None or (0.05 <= pinch_gap <= 1.05))
            )
            if not side_pass:
                pres_res["pass"] = False
                report["failures"].append(f"{pname} ({s}): rom={rom_v} clip={max_clip_deg:.2f} parity={max_parity_mm:.2f} ov={ov_hits} gap={pinch_gap}")

            pres_res["sides"][s] = {
                "rom_violations": len(rom_v),
                "clip_deg": round(max_clip_deg, 2),
                "parity_mm": round(max_parity_mm, 2),
                "bvh_overlaps": len(ov_hits),
                "pinch_gap_mm": pinch_gap,
                "scale_err": round(max_scale_err, 5),
                "pass": side_pass,
            }

        # Render 2-angle contact sheet tiles on Right Hand (FP Palm 3/4 + Radial Side Macro)
        mr = ctrl_models["r"]
        fk_w, _ = mr.fk_from_live_rig(use_world=True)
        h_w, F_w, S_w, P_w = fk_w["hand_frame"]
        hand_c = h_w + F_w * 0.070 + P_w * 0.018
        pinch_c = (fk_w["pad_p"]["index"] + fk_w["pad_p"]["thumb"]) * 0.5

        slug = "".join(c if c.isalnum() else "_" for c in pname)
        p_palm = os.path.join(tiles_dir, f"{slug}_palm.png")
        p_side = os.path.join(tiles_dir, f"{slug}_side.png")

        # View 1: Palmar 3/4 view showing full thumb opposition & finger cascade
        cam.data.angle = math.radians(42.0)
        cam.location = hand_c + P_w * 0.16 - F_w * 0.10 - S_w * 0.11
        cam.rotation_euler = (hand_c - cam.location).normalized().to_track_quat("-Z", "Y").to_euler()
        scene.render.filepath = p_palm
        bpy.ops.render.render(write_still=True)

        # View 2: Macro side profile from radial (thumb) side exposing exact gap & zero overlap
        cam.data.angle = math.radians(32.0)
        cam.location = pinch_c - S_w * 0.15 + P_w * 0.02 - F_w * 0.02
        cam.rotation_euler = (pinch_c - cam.location).normalized().to_track_quat("-Z", "Y").to_euler()
        scene.render.filepath = p_side
        bpy.ops.render.render(write_still=True)

        sr = pres_res["sides"]["r"]
        gap_txt = f" GAP:{sr['pinch_gap_mm']:.2f}MM" if sr["pinch_gap_mm"] is not None else ""
        sub = f"OVLP:{sr['bvh_overlaps']} ROM:{sr['rom_violations']} CLIP:{sr['clip_deg']:.1f} PAR:{sr['parity_mm']:.2f}MM{gap_txt}"
        cat = pdata.get("category", "Base")
        grp = "BasePrecision" if cat in ("Base", "Precision") else ("Hold" if cat == "Hold" else "ActionGesture")
        sheet_groups[grp].append((p_palm, p_side, pname, sub, pres_res["pass"]))
        report["presets"][pname] = pres_res
        print(f"QA {pname:34s} | {'PASS' if pres_res['pass'] else 'FAIL'} | {sub}")

    # Compose all 3 labeled multi-angle contact sheets
    save_contact_sheet(sheet_groups["BasePrecision"], os.path.join(OUT_DIR, "contact_sheet_01_base_precision.png"))
    save_contact_sheet(sheet_groups["Hold"], os.path.join(OUT_DIR, "contact_sheet_02_hold.png"))
    save_contact_sheet(sheet_groups["ActionGesture"], os.path.join(OUT_DIR, "contact_sheet_03_action_gesture.png"))

    # ------------------------------------------------------------------ 3. Operator & Interaction Regression Tests
    # 3a. Blend 50% test
    fphs.apply_pose_to_hand(rig, poses["Open Palm (Flat)"], "r", blend=1.0)
    fphs.apply_pose_to_hand(rig, poses["Delicate Pinch (Tip-to-Tip)"], "r", blend=0.5)
    bpy.context.view_layer.update()
    blend_rom = ctrl_models["r"].measure_rom_violations()
    report["tests"]["blend_50pct"] = {"rom_violations": len(blend_rom), "pass": len(blend_rom) == 0}
    if blend_rom:
        report["failures"].append(f"blend_50pct: {blend_rom}")

    # 3b. Mirror L -> R round-trip
    fphs.apply_pose_to_hand(rig, poses["Delicate Pinch (Tip-to-Tip)"], "l", blend=1.0)
    bpy.context.view_layer.update()
    cap_l = fphs.capture_pose_from_hand(rig, "l")
    fphs.apply_pose_to_hand(rig, cap_l, "r", blend=1.0)
    bpy.context.view_layer.update()
    mir_rom = ctrl_models["r"].measure_rom_violations()
    report["tests"]["mirror_l2r"] = {"rom_violations": len(mir_rom), "pass": len(mir_rom) == 0}
    if mir_rom:
        report["failures"].append(f"mirror_l2r: {mir_rom}")

    # 3c. Right-Click Finger Presets (including Thumb Spread Out & Close Together!)
    fphs.apply_pose_to_hand(rig, poses["Open Palm (Flat)"], "r", blend=1.0)
    for fkey in ("PINCH", "CLENCH", "SPREAD_OUT", "SPREAD_IN", "STRAIGHT"):
        fphs.apply_preset_to_single_finger(rig, "r", "thumb", fkey)
        fphs.apply_preset_to_single_finger(rig, "r", "index", fkey)
    bpy.context.view_layer.update()
    fp_rom = ctrl_models["r"].measure_rom_violations()
    report["tests"]["finger_context_menu"] = {"rom_violations": len(fp_rom), "pass": len(fp_rom) == 0}

    # 3d. Live Snap Thumb to Pinch across 3 arbitrary index curls
    snap_ok = True
    snap_gaps = []
    for ang in ((38, 50, 38), (44, 56, 44), (50, 62, 48)):
        fphs.apply_pose_to_hand(rig, poses["Relaxed Idle"], "r", blend=1.0)
        iq = ctrl_models["r"].finger_quats_anat("index", -3, *ang)
        fphs._apply_anat_to_single_digit(rig, ctrl_models["r"], ctrl_models["r"].scheme, "r", "index", iq)
        bpy.context.view_layer.update()
        scene.fphs.side = "r"
        scene.fphs.snap_finger = "index"
        scene.fphs.snap_gap_mm = 0.3
        bpy.ops.fphs.snap_thumb_pinch()
        bpy.context.view_layer.update()
        bvhs, _, pad_pts = auditors["r"].evaluate_bvhs()
        g_mm, is_ov = auditors["r"].measure_pair_gap_and_overlap(bvhs, pad_pts, "thumb", "index")
        snap_gaps.append({"ang": ang, "gap_mm": g_mm, "ov": is_ov})
        if g_mm > 3.0:
            snap_ok = False
    report["tests"]["live_snap_thumb"] = {"results": snap_gaps, "pass": snap_ok}
    if not snap_ok:
        report["failures"].append(f"live_snap_thumb: {snap_gaps}")

    # 3e. Collision Guard Obstruction Tests (Index -> Thumb AND Middle -> Palm!)
    # Test 1: Index driven straight into Thumb
    fphs.apply_pose_to_hand(rig, poses["Delicate Pinch (Tip-to-Tip)"], "r", blend=1.0)
    bpy.context.view_layer.update()
    pb_idx = rig.pose.bones[hk.ctrl_digit_name("index", 1, "r")]
    # Record safe baseline
    fphs.run_collision_guard_step(rig, pb_idx, mode="BLOCK", include_props=False)
    safe_q = hk.get_bone_quat(pb_idx)
    # Drive index +30 deg deeper straight into thumb
    crash_q = (safe_q @ Quaternion(Vector((1, 0, 0)), math.radians(30.0))).normalized()
    hk.set_bone_quat(pb_idx, crash_q)
    bpy.context.view_layer.update()
    hit_thumb = fphs.run_collision_guard_step(rig, pb_idx, mode="BLOCK", include_props=False)
    # Test 2: Middle driven +50 deg straight into Palm from Clench
    fphs.apply_pose_to_hand(rig, poses["Relaxed Idle"], "r", blend=1.0)
    bpy.context.view_layer.update()
    pb_mid = rig.pose.bones[hk.ctrl_digit_name("middle", 2, "r")]
    fphs.run_collision_guard_step(rig, pb_mid, mode="BLOCK", include_props=False)
    safe_m = hk.get_bone_quat(pb_mid)
    # Set middle MCP 85 so driving PIP hits palm
    hk.set_bone_quat(rig.pose.bones[hk.ctrl_digit_name("middle", 1, "r")], Quaternion(Vector((1, 0, 0)), math.radians(70.0)))
    fphs.run_collision_guard_step(rig, pb_mid, mode="BLOCK", include_props=False)
    hk.set_bone_quat(pb_mid, (safe_m @ Quaternion(Vector((1, 0, 0)), math.radians(88.0))).normalized())
    bpy.context.view_layer.update()
    hit_palm = fphs.run_collision_guard_step(rig, pb_mid, mode="BLOCK", include_props=False)

    guard_pass = (
        hit_thumb is not None and "Thumb" in hit_thumb["hint"]
        and hit_palm is not None and "Palm" in hit_palm["hint"]
    )
    report["tests"]["collision_guard"] = {
        "index_into_thumb": hit_thumb["hint"] if hit_thumb else None,
        "middle_into_palm": hit_palm["hint"] if hit_palm else None,
        "pass": guard_pass,
    }
    if not guard_pass:
        report["failures"].append(f"collision_guard: thumb={hit_thumb} palm={hit_palm}")

    # 3f. UE5 FBX Bake & Export Check (must remain exact 63 bones, 0 CTRL_* leaks!)
    tmp_exp = os.path.join(OUT_DIR, "_smoke_fbx")
    os.makedirs(tmp_exp, exist_ok=True)
    rig.animation_data.action = bpy.data.actions["Base_Hold_Edit"]
    if hasattr(rig.animation_data, "action_slot") and rig.animation_data.action.slots:
        rig.animation_data.action_slot = rig.animation_data.action.slots[0]
    scene["fp_export_dir"] = tmp_exp
    bpy.ops.fphs.bake_export_ue5(export_all=False)
    fbx_path = os.path.join(tmp_exp, "Base_Hold_Edit.fbx")
    bpy.ops.wm.read_factory_settings(use_empty=True)
    bpy.ops.import_scene.fbx(filepath=fbx_path)
    baked_rig = next(o for o in bpy.data.objects if o.type == "ARMATURE")
    n_bones = len(baked_rig.data.bones)
    leaks = [b.name for b in baked_rig.data.bones if b.name.startswith("CTRL_")]
    bake_pass = (n_bones == 63 and len(leaks) == 0)
    report["tests"]["ue5_fbx_bake"] = {"bones": n_bones, "ctrl_leaks": leaks, "pass": bake_pass}
    if not bake_pass:
        report["failures"].append(f"ue5_fbx_bake: bones={n_bones} leaks={leaks}")

    rep_path = os.path.join(OUT_DIR, "verify_preset_report.json")
    with open(rep_path, "w", encoding="utf-8") as f:
        json.dump(report, f, indent=2)

    print("=" * 72)
    print(f"QA COMPLETE | FAILURES: {len(report['failures'])} | REPORT: {rep_path}")
    for fail in report["failures"]:
        print("  FAIL:", fail)
    print("TESTS:", json.dumps(report["tests"], indent=2))
    if report["failures"]:
        sys.exit(1)


if __name__ == "__main__":
    main()
