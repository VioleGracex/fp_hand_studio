"""Biomechanical Speed Lock, Euler-Unwrap & Quaternion-Continuity Guard for FP Hand Studio.

Prevents frantic wrist movement, 360-degree Euler wrap-around spins, impossible
joint velocities and wrist/forearm roll pops (> 45 degrees in one frame) across all frames.

Speed check from system Python (headless, never saves the .blend; exit code 2 on FAIL):
    python motion_guard.py --blend <edit.blend> --start 1 --end 90 [--fps 30] [--fast 20-34] [--json out.json]
"""
import argparse
import json
import math
import os
import subprocess
import sys

try:
    import bpy
except ImportError:  # system Python only launches Blender
    bpy = None

BLENDER_EXE = os.environ.get("BLENDER_EXE", r"D:\steam\steamapps\common\Blender\blender.exe")


def iter_action_fcurves(act):
    """Yield all FCurves in an Action (supports both legacy Blender 4.x and 5.x layered Actions)."""
    if not act:
        return
    if hasattr(act, "fcurves"):
        for fc in act.fcurves:
            yield fc
    if hasattr(act, "layers"):
        for layer in act.layers:
            for strip in layer.strips:
                for bag in getattr(strip, "channelbags", []):
                    for fc in bag.fcurves:
                        yield fc


def unwrap_action_eulers(act, smooth=True):
    """Unwrap rotation_euler F-Curves (|Δ| <= pi) and enforce quaternion hemisphere continuity.
    Eliminates 360-degree wrap-around spins between keyframes.
    """
    quat_groups = {}
    euler_fixed = 0
    quat_fixed = 0

    for fc in iter_action_fcurves(act):
        dp = fc.data_path or ""
        kps = sorted(fc.keyframe_points, key=lambda k: k.co[0])
        if not kps:
            continue

        if dp.endswith("rotation_euler"):
            prev = kps[0].co[1]
            for kp in kps[1:]:
                val = kp.co[1]
                while val - prev > math.pi:
                    val -= 2.0 * math.pi
                    euler_fixed += 1
                while val - prev < -math.pi:
                    val += 2.0 * math.pi
                    euler_fixed += 1
                if abs(val - kp.co[1]) > 1e-6:
                    kp.co[1] = val
                prev = val
        elif dp.endswith("rotation_quaternion"):
            quat_groups.setdefault(dp, {})[fc.array_index] = kps

        if smooth:
            for kp in kps:
                kp.interpolation = "BEZIER"
                kp.handle_left_type = "AUTO_CLAMPED"
                kp.handle_right_type = "AUTO_CLAMPED"

        fc.update()

    # Hemisphere continuity for quaternion-mode bones (e.g. finger bones)
    for dp, idx_map in quat_groups.items():
        if len(idx_map) != 4:
            continue
        n_keys = min(len(idx_map[i]) for i in range(4))
        if n_keys < 2:
            continue
        prev_q = [idx_map[i][0].co[1] for i in range(4)]
        for k in range(1, n_keys):
            cur_q = [idx_map[i][k].co[1] for i in range(4)]
            dot = sum(prev_q[i] * cur_q[i] for i in range(4))
            if dot < 0.0:
                for i in range(4):
                    cur_q[i] = -cur_q[i]
                    idx_map[i][k].co[1] = cur_q[i]
                quat_fixed += 1
            prev_q = cur_q

    for fc in iter_action_fcurves(act):
        fc.update()

    return {"euler_wraps_fixed": euler_fixed, "quat_flips_fixed": quat_fixed}


ROLL_JUMP_MAX_DEG = 45.0   # _reference/JOINT_LIMITS.md: no twist jump over 45 degrees between frames


def _twist_y_deg(q):
    """Twist of q around the bone's own Y axis, in degrees (-180..180)."""
    if q.w < 0.0:
        q = -q
    return math.degrees(2.0 * math.atan2(q.y, q.w)) if (q.w * q.w + q.y * q.y) > 1e-12 else 0.0


def _roll_bones(rig, wrist_bones):
    """Wrist bones plus their forearm bones (first non-twist parent), checked for roll pops."""
    out = []
    for bn in wrist_bones:
        out.append(bn)
        pb = rig.pose.bones[bn].parent
        while pb is not None and "twist" in pb.name.lower():
            pb = pb.parent
        if pb is not None and pb.parent is not None and pb.name not in out:
            out.append(pb.name)
    return out


def _in_windows(frame, windows):
    if not windows:
        return False
    return any(a <= frame <= b for a, b in windows)


def audit_motion_speed(
    rig,
    f0,
    f1,
    fps=30.0,
    fast_windows=None,
    calm_linear_max=0.45,
    calm_angular_max=180.0,
    calm_finger_max=240.0,
    fast_linear_max=1.20,
    fast_angular_max=320.0,
    fast_finger_max=300.0,
):
    """Evaluate every single frame f0..f1 and enforce human biomechanical speed caps."""
    scene = bpy.context.scene
    W = rig.matrix_world
    dt = 1.0 / float(fps)

    wrist_bones = [b for b in ("hand_l", "hand_r") if b in rig.pose.bones]
    if not wrist_bones:
        wrist_bones = [b for b in ("CTRL_Hand_L", "CTRL_Hand_R") if b in rig.pose.bones]

    finger_bones = []
    for side in ("l", "r"):
        for fname in ("thumb", "index", "middle", "ring", "pinky"):
            for idx in ("01", "02", "03"):
                bn = f"{fname}_{idx}_{side}"
                if bn in rig.pose.bones:
                    finger_bones.append(bn)

    prev_pos = {}
    prev_rot = {}
    prev_frot = {}
    prev_roll = {}
    roll_bones = _roll_bones(rig, wrist_bones)
    max_roll = 0.0
    violations = []
    max_lin = 0.0
    max_ang = 0.0
    max_fng = 0.0

    for fr in range(f0, f1 + 1):
        scene.frame_set(fr)
        bpy.context.view_layer.update()
        is_fast = _in_windows(fr, fast_windows)
        lin_cap = fast_linear_max if is_fast else calm_linear_max
        ang_cap = fast_angular_max if is_fast else calm_angular_max
        fng_cap = fast_finger_max if is_fast else calm_finger_max

        for bn in wrist_bones:
            mw = W @ rig.pose.bones[bn].matrix
            pos = mw.translation.copy()
            rot = mw.to_quaternion()
            if bn in prev_pos:
                lin_v = (pos - prev_pos[bn]).length / dt
                r_cmp = -rot if rot.dot(prev_rot[bn]) < 0.0 else rot
                ang_v = math.degrees(r_cmp.rotation_difference(prev_rot[bn]).angle) / dt
                max_lin = max(max_lin, lin_v)
                max_ang = max(max_ang, ang_v)
                if lin_v > lin_cap:
                    violations.append({
                        "frame": fr, "bone": bn, "metric": "linear_m_s",
                        "value": round(lin_v, 3), "cap": lin_cap, "fast": is_fast,
                    })
                if ang_v > ang_cap:
                    violations.append({
                        "frame": fr, "bone": bn, "metric": "angular_deg_s",
                        "value": round(ang_v, 1), "cap": ang_cap, "fast": is_fast,
                    })
            prev_pos[bn] = pos
            prev_rot[bn] = rot

        for bn in roll_bones:   # roll pop: twist about the bone's own axis, relative to its parent
            pb = rig.pose.bones[bn]
            rel = pb.parent.matrix.inverted() @ pb.matrix
            rest = pb.parent.bone.matrix_local.inverted() @ pb.bone.matrix_local
            tw = _twist_y_deg(rest.to_quaternion().inverted() @ rel.to_quaternion())
            if bn in prev_roll:
                jump = abs((tw - prev_roll[bn] + 180.0) % 360.0 - 180.0)
                max_roll = max(max_roll, jump)
                if jump > ROLL_JUMP_MAX_DEG:   # a pop is never allowed, fast window or not
                    violations.append({
                        "frame": fr, "bone": bn, "metric": "roll_jump_deg",
                        "value": round(jump, 1), "cap": ROLL_JUMP_MAX_DEG, "fast": is_fast,
                    })
            prev_roll[bn] = tw

        for bn in finger_bones:
            pb = rig.pose.bones[bn]
            rel_m = pb.parent.matrix.inverted() @ pb.matrix if pb.parent else pb.matrix
            q = rel_m.to_quaternion()
            if bn in prev_frot:
                q_cmp = -q if q.dot(prev_frot[bn]) < 0.0 else q
                fv = math.degrees(q_cmp.rotation_difference(prev_frot[bn]).angle) / dt
                max_fng = max(max_fng, fv)
                if fv > fng_cap:
                    violations.append({
                        "frame": fr, "bone": bn, "metric": "finger_deg_s",
                        "value": round(fv, 1), "cap": fng_cap, "fast": is_fast,
                    })
            prev_frot[bn] = q

    return {
        # Nothing checked is never a pass
        "passed": not violations and bool(wrist_bones) and bool(finger_bones) and f1 > f0,
        "wrist_bones_checked": len(wrist_bones),
        "finger_bones_checked": len(finger_bones),
        "frames_checked": (f1 - f0 + 1),
        "max_linear_m_s": round(max_lin, 3),
        "max_angular_deg_s": round(max_ang, 1),
        "max_finger_deg_s": round(max_fng, 1),
        "roll_bones_checked": len(roll_bones),
        "max_roll_jump_deg": round(max_roll, 1),
        "violations": violations,
    }


def _parse_windows(values):
    return [tuple(int(part) for part in value.split("-", 1)) for value in values or []]


def _cli(argv):
    parser = argparse.ArgumentParser(description="Wrist and finger speed check on every frame.")
    parser.add_argument("--blend", required=True)
    parser.add_argument("--start", type=int, required=True)
    parser.add_argument("--end", type=int, required=True)
    parser.add_argument("--fps", type=float, default=30.0)
    parser.add_argument("--fast", action="append", help="Frame window allowed to move fast, e.g. 20-34. Repeatable.")
    parser.add_argument("--json", default="", help="Optional path for the full result.")
    args = parser.parse_args(argv)
    if args.end <= args.start:
        parser.error("--end must be after --start: speed needs at least two frames.")

    if bpy is None:
        cmd = [BLENDER_EXE, "-b", os.path.abspath(args.blend), "--python-exit-code", "1",
               "--python", os.path.abspath(__file__), "--", *argv]
        proc = subprocess.run(cmd, capture_output=True, text=True)
        lines = [ln for ln in proc.stdout.splitlines() if ln.startswith("SPEED")]
        if not lines:
            print(proc.stdout)
            print(proc.stderr, file=sys.stderr)
            return proc.returncode or 1
        print("\n".join(lines))
        return 0 if any(ln.startswith("SPEED_RESULT: PASS") for ln in lines) else 2

    rig = next((o for o in bpy.data.objects if o.type == "ARMATURE"), None)
    if not rig:
        raise RuntimeError("No armature in this file.")
    res = audit_motion_speed(rig, args.start, args.end, fps=args.fps, fast_windows=_parse_windows(args.fast))
    if args.json:
        with open(os.path.abspath(args.json), "w", encoding="utf-8") as fh:
            json.dump(res, fh, indent=2)
    print(f"SPEED checked {res['frames_checked']} frames, {res['wrist_bones_checked']} wrists, "
          f"{res['finger_bones_checked']} finger joints")
    print(f"SPEED max wrist {res['max_linear_m_s']} m/s, {res['max_angular_deg_s']} deg/s, "
          f"finger {res['max_finger_deg_s']} deg/s, roll jump {res['max_roll_jump_deg']} deg/frame "
          f"({res['roll_bones_checked']} wrist/forearm bones, cap {ROLL_JUMP_MAX_DEG})")
    for v in res["violations"][:12]:
        print(f"SPEED over: frame {v['frame']} {v['bone']} {v['metric']} {v['value']} (cap {v['cap']})")
    print(f"SPEED_RESULT: {'PASS' if res['passed'] else 'FAIL'} ({len(res['violations'])} over the caps)")
    return 0 if res["passed"] else 2


if __name__ == "__main__":
    raw = sys.argv[sys.argv.index("--") + 1:] if bpy is not None and "--" in sys.argv else sys.argv[1:]
    code = _cli(raw)
    if bpy is None:
        sys.exit(code)
