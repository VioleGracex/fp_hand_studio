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

BLENDER_EXE = os.environ.get("BLENDER_EXE", r"C:\Program Files\Blender Foundation\Blender 5.3\blender.exe")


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


# ------------------------------------------------------------------ 2.2.4 beat check (FP_MOTION_RULES.md section 4)
# The analysis is pure Python on (time, vec3) samples so it can be tested without Blender.
# pos samples are metres; rot samples are a rotation vector in degrees relative to the first frame.
TEMPLATES_PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)), "motion_templates.json")
BEAT_MIN_MOVE = {"pos": 0.003, "rot": 0.5}      # below this a window "did not move"


def _sub(a, b):
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def _dot(a, b):
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def _len(a):
    return math.sqrt(_dot(a, a))


def _at(samples, t):
    """Linear sample of a (t, vec) list at time t (clamped)."""
    if t <= samples[0][0]:
        return samples[0][1]
    for (ta, va), (tb, vb) in zip(samples, samples[1:]):
        if ta <= t <= tb:
            k = 0.0 if tb == ta else (t - ta) / (tb - ta)
            return tuple(va[i] + (vb[i] - va[i]) * k for i in range(3))
    return samples[-1][1]


def _window(samples, t0, t1):
    """Samples inside [t0, t1] plus the interpolated end points, so short windows between frames still count."""
    inner = [(t, v) for t, v in samples if t0 + 1e-9 < t < t1 - 1e-9]
    return [(t0, _at(samples, t0))] + inner + [(t1, _at(samples, t1))]


def beat_anticipation(samples, w, main, signal="pos"):
    """A small counter-move inside w before the main move (main = [t_a, t_b])."""
    d = _sub(_at(samples, main[1]), _at(samples, main[0]))
    dl = _len(d)
    if dl < BEAT_MIN_MOVE[signal]:
        return {"passed": None, "why": "main move too small to judge"}
    dn = (d[0] / dl, d[1] / dl, d[2] / dl)
    p0 = _at(samples, w[0])
    back = min((_dot(_sub(v, p0), dn) for _, v in _window(samples, w[0], w[1])), default=0.0)
    need = max(BEAT_MIN_MOVE[signal] * 0.5, 0.02 * dl)
    return {"passed": back <= -need, "counter_move": round(-back, 4), "need": round(need, 4),
            "why": "" if back <= -need else "no counter-move before the main move"}


def beat_contact(samples, w, max_s=0.07, fps=30.0, signal="pos"):
    """The move inside w reaches contact fast: 10%..90% of its travel within max_s (+1 frame)."""
    p0, p1 = _at(samples, w[0]), _at(samples, w[1])
    d = _sub(p1, p0)
    dl = _len(d)
    if dl < BEAT_MIN_MOVE[signal]:
        return {"passed": False, "why": "nothing moved in the contact window"}
    dn = (d[0] / dl, d[1] / dl, d[2] / dl)
    t10 = t90 = None
    for t, v in _window(samples, w[0], w[1]):
        f = _dot(_sub(v, p0), dn) / dl
        if t10 is None and f >= 0.1:
            t10 = t
        if t90 is None and f >= 0.9:
            t90 = t
    dur = (t90 - t10) if (t10 is not None and t90 is not None) else None
    fast = dur is not None and dur <= max_s + 1.0 / fps + 1e-6
    # A snap stops at contact: speed over the 2 frames after the window <= 25% of the window's peak speed.
    win = _window(samples, w[0], w[1])
    peak = max((_len(_sub(vb, va)) / max(tb - ta, 1e-6) for (ta, va), (tb, vb) in zip(win, win[1:])), default=0.0)
    after = _len(_sub(_at(samples, w[1] + 2.0 / fps), p1)) / (2.0 / fps)
    stops = peak > 0 and after <= 0.25 * peak
    ok = fast and stops
    why = "" if ok else ("contact is reached too slowly (no snap)" if not fast else "no stop at contact: the move carries on")
    return {"passed": ok, "snap_s": None if dur is None else round(dur, 3), "max_s": max_s,
            "after_speed_ratio": round(after / peak, 2) if peak > 0 else None, "why": why}


def beat_settle(samples, w, lo=0.03, hi=0.15, approach_s=0.15, signal="pos"):
    """Arrive, overshoot by lo..hi of the approach, settle back by the window end."""
    p_end = _at(samples, w[1])
    d = _sub(p_end, _at(samples, w[0] - approach_s))
    dl = _len(d)
    if dl < BEAT_MIN_MOVE[signal]:
        return {"passed": None, "why": "no approach into the pose to judge"}
    dn = (d[0] / dl, d[1] / dl, d[2] / dl)
    ov = max((_dot(_sub(v, p_end), dn) for _, v in _window(samples, w[0], w[1])), default=0.0) / dl
    ok = lo <= ov <= hi
    why = "" if ok else ("no overshoot: the pose stops dead" if ov < lo else "overshoot too big: it wobbles")
    return {"passed": ok, "overshoot": round(ov, 3), "range": [lo, hi], "why": why}


def beat_recoil(samples, w, ratio_lo=2.5, ratio_hi=6.0, kick_max_s=0.08):
    """Sharp kick (peak within kick_max_s) and a recovery 3-5x longer (2.5..6 accepted)."""
    p0 = _at(samples, w[0])
    win = _window(samples, w[0], w[1])
    if len(win) < 3:
        return {"passed": None, "why": "window shorter than 3 samples"}
    mags = [(t, _len(_sub(v, p0))) for t, v in win]
    tp, mp = max(mags, key=lambda x: x[1])
    if mp <= 1e-6:
        return {"passed": False, "why": "no recoil movement"}
    kick = tp - w[0]
    rec = next((t - tp for t, m in mags if t > tp and m <= 0.1 * mp), None)
    if rec is None or kick <= 0:
        return {"passed": False, "kick_s": round(kick, 3), "why": "does not recover inside the window"}
    ratio = rec / kick
    ok = kick <= kick_max_s + 1e-6 and ratio_lo <= ratio <= ratio_hi
    why = "" if ok else ("kick too slow" if kick > kick_max_s else f"recovery/kick ratio {ratio:.1f} outside {ratio_lo}-{ratio_hi}")
    return {"passed": ok, "kick_s": round(kick, 3), "recovery_s": round(rec, 3), "ratio": round(ratio, 2), "why": why}


def analyse_beats(tracks, template, clip_s, fps=30.0):
    """tracks: {track_name: {"pos": [(t, vec)], "rot": [(t, vec)]}}. Template times are scaled to clip_s."""
    k = clip_s / float(template["duration"]) if template.get("duration") else 1.0
    results = []
    for b in template.get("beats", []):
        sig = b.get("signal", "pos")
        tr = tracks.get(b.get("track", "weapon"))
        name = f"{b['type']} {b.get('label', '')}".strip()
        if not tr or not tr.get(sig):
            results.append({"beat": name, "passed": None, "why": f"track {b.get('track')} not found"})
            continue
        s = tr[sig]
        w = (b["window"][0] * k, b["window"][1] * k)
        if b["type"] == "anticipation":
            r = beat_anticipation(s, w, (b["main"][0] * k, b["main"][1] * k), sig)
        elif b["type"] == "contact":
            r = beat_contact(s, w, b.get("max_s", 0.07), fps, sig)
        elif b["type"] == "settle":
            r = beat_settle(s, w, b.get("lo", 0.03), b.get("hi", 0.15), signal=sig)
        elif b["type"] == "recoil":
            r = beat_recoil(s, w, b.get("ratio_lo", 2.5), b.get("ratio_hi", 6.0), b.get("kick_max_s", 0.08))
        else:
            r = {"passed": None, "why": f"unknown beat type {b['type']}"}
        r["beat"] = name
        r["window_s"] = [round(w[0], 3), round(w[1], 3)]
        results.append(r)
    judged = [r for r in results if r["passed"] is not None]
    return {"passed": bool(judged) and all(r["passed"] for r in judged), "judged": len(judged),
            "skipped": len(results) - len(judged), "beats": results}


TRACK_BONES = {
    "weapon": ("IK_Gun", "ik_hand_gun", "weapon_root", "Weapon", "gun_root", "root_gun"),
    "hand_r": ("hand_r", "CTRL_Hand_R", "Wrist.R", "hand.R"),
    "hand_l": ("hand_l", "CTRL_Hand_L", "Wrist.L", "hand.L"),
}


def sample_tracks_blender(rig, f0, f1, fps, weapon_object=""):
    """Bake world pos (m) and rotation vector (deg, relative to frame f0) for each track found."""
    scene = bpy.context.scene
    W = rig.matrix_world
    found = {}
    for tname, names in TRACK_BONES.items():
        bn = next((n for n in names if n in rig.pose.bones), None)
        if bn:
            found[tname] = ("bone", bn)
    if weapon_object and weapon_object in bpy.data.objects:
        found["weapon"] = ("object", weapon_object)
    tracks = {t: {"pos": [], "rot": []} for t in found}
    q0 = {}
    for fr in range(f0, f1 + 1):
        scene.frame_set(fr)
        bpy.context.view_layer.update()
        t = (fr - f0) / float(fps)
        for tname, (kind, nm) in found.items():
            mw = (W @ rig.pose.bones[nm].matrix) if kind == "bone" else bpy.data.objects[nm].matrix_world
            q = mw.to_quaternion()
            q0.setdefault(tname, q.copy())
            dq = q0[tname].inverted() @ q
            if dq.w < 0.0:
                dq = -dq
            ax, ang = dq.to_axis_angle()
            deg = math.degrees(ang)
            tracks[tname]["pos"].append((t, tuple(mw.translation)))
            tracks[tname]["rot"].append((t, (ax.x * deg, ax.y * deg, ax.z * deg)))
    return tracks


def load_template(name, path=TEMPLATES_PATH):
    with open(path, encoding="utf-8") as fh:
        data = json.load(fh)
    if name not in data["templates"]:
        raise SystemExit(f"unknown template {name!r}; known: {', '.join(sorted(data['templates']))}")
    return data["templates"][name]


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
    parser.add_argument("--beats", default="", help="Also check timing beats against this motion_templates.json entry.")
    parser.add_argument("--weapon-object", default="", help="Object to track as the weapon when the rig has no weapon bone.")
    args = parser.parse_args(argv)
    if args.end <= args.start:
        parser.error("--end must be after --start: speed needs at least two frames.")

    if bpy is None:
        cmd = [BLENDER_EXE, "-b", os.path.abspath(args.blend), "--python-exit-code", "1",
               "--python", os.path.abspath(__file__), "--", *argv]
        proc = subprocess.run(cmd, capture_output=True, text=True)
        lines = [ln for ln in proc.stdout.splitlines() if ln.startswith(("SPEED", "BEATS"))]
        if not lines:
            print(proc.stdout)
            print(proc.stderr, file=sys.stderr)
            return proc.returncode or 1
        print("\n".join(lines))
        ok = any(ln.startswith("SPEED_RESULT: PASS") for ln in lines)
        if args.beats:
            ok = ok and any(ln.startswith("BEATS_RESULT: PASS") for ln in lines)
        return 0 if ok else 2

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
    ok = res["passed"]
    if args.beats:
        tpl = load_template(args.beats)
        tracks = sample_tracks_blender(rig, args.start, args.end, args.fps, args.weapon_object)
        br = analyse_beats(tracks, tpl, (args.end - args.start) / args.fps, args.fps)
        print(f"BEATS template {args.beats}: tracks {', '.join(sorted(tracks)) or 'none'}")
        for b in br["beats"]:
            state = "skip" if b["passed"] is None else ("ok" if b["passed"] else "FAIL")
            extra = {k: v for k, v in b.items() if k not in ("beat", "passed", "why", "window_s")}
            print(f"BEATS {state:4s} {b['beat']:28s} {b['window_s']} {extra} {b.get('why', '')}")
        print(f"BEATS_RESULT: {'PASS' if br['passed'] else 'FAIL'} ({br['judged']} judged, {br['skipped']} skipped)")
        ok = ok and br["passed"]
        if args.json:
            res["beats"] = br
            with open(os.path.abspath(args.json), "w", encoding="utf-8") as fh:
                json.dump(res, fh, indent=2)
    return 0 if ok else 2


if __name__ == "__main__":
    raw = sys.argv[sys.argv.index("--") + 1:] if bpy is not None and "--" in sys.argv else sys.argv[1:]
    code = _cli(raw)
    if bpy is None:
        sys.exit(code)
