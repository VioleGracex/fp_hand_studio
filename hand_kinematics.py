"""Shared pure-math anatomical hand kinematics, capsule collision guard,
depsgraph-free 5-DOF ThumbSolver, and AAOS ROM checker for FP Hand Studio.

Imported identically by:
  - solve_preset_library.py  (offline contact + BVH preset generator)
  - fp_rig_builder.py        (anatomical CTRL_<Digit> rig builder)
  - fp_hand_studio/__init__.py (Blender 5.3 addon: presets, live Snap Thumb, Collision Guard)
  - verify_preset_library.py (automated 80-eval + visual contact-sheet QA)

Zero external dependencies beyond bpy / mathutils.
"""
import math
import os
import bpy
from mathutils import Vector, Quaternion, Matrix, Euler

FINGERS = ("index", "middle", "ring", "pinky")
ALL_DIGITS = ("thumb", "index", "middle", "ring", "pinky")

# Joint limits come from the shared full-body table (_shared/JointROM/joint_rom.json, 'pose' values), found through
# FPHS_JOINT_ROM or at its usual place beside _tools. A game's own table (FPHS_HAND_LIMITS / game config) overrides it.
# The numbers typed below are only a last resort for a copy of the tool used where the table is missing.
LIMITS = {
    "MCP": (-10.0, 90.0),
    "PIP": (0.0, 100.0),
    "DIP": (-5.0, 80.0),
    "SPREAD": 20.0,
    "TWIST": 5.0,
    "THUMB_CONE": 65.0,
    "THUMB_ROLL": (-10.0, 55.0),
    "THUMB_MCP": (0.0, 55.0),
    "THUMB_IP": (-10.0, 75.0),
    "_source": "built-in fallback",
    # 2.1.7: MCP abduction narrows with flexion (collateral ligaments taut in flexion) and flexed fingers turn slightly
    # about their own axis so they converge on the scaphoid tubercle (cascade sign); see _shared/JointROM/joint_rom.json
    "SPREAD_AT_90": 3.0,
    "MCP_PINKY": (-10.0, 95.0),
    "AXIAL_AT_90": {"index": 8.0, "middle": 0.0, "ring": -6.0, "pinky": -12.0},
}


def spread_limit(mcp_deg):
    """Allowed MCP abduction from the finger's neutral (closed, parallel) ray at this flexion: full SPREAD straight,
    SPREAD_AT_90 at 90 deg flexion (linear), never below it."""
    t = max(0.0, min(1.0, mcp_deg / 90.0))
    return LIMITS["SPREAD"] + (LIMITS["SPREAD_AT_90"] - LIMITS["SPREAD"]) * t


def axial_coupled(fname, mcp_deg):
    """Coupled MCP axial rotation (deg) at this flexion; the sign convention is the finger's anatomical +Y."""
    return LIMITS["AXIAL_AT_90"].get(fname, 0.0) * max(0.0, min(1.0, mcp_deg / 90.0))


def _load_joint_rom():
    import importlib.util
    import os
    cands = [os.environ.get("FPHS_JOINT_ROM", ""),
             os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "_shared", "JointROM", "joint_rom.py")]
    for c in cands:
        if c and os.path.isdir(c):
            c = os.path.join(c, "joint_rom.py")
        if c and os.path.isfile(c):
            spec = importlib.util.spec_from_file_location("fphs_joint_rom", c)
            R = importlib.util.module_from_spec(spec)
            spec.loader.exec_module(R)
            try:
                if os.environ.get("FPHS_ROM") != "v2":
                    raise KeyError("legacy arm limits")
                W, E, F = R.table()["body"]["wrist"], R.table()["body"]["elbow"], R.table()["body"]["forearm"]
                ARM_LIMITS.update({"WRIST_FLEX": W["limit"]["flex"], "WRIST_EXT": W["limit"]["ext"], "WRIST_RAD": W["limit"]["rad"],
                                   "WRIST_ULN": W["limit"]["uln"], "WRIST_TWIST": W["limit"]["roll"], "FOREARM_ROLL": W["limit"]["roll_with_twist_bones"],
                                   "ELBOW_BEND": E["limit"]["flex"], "ELBOW_HYPEREXT": E["limit"]["ext"], "ELBOW_TWIST": E["limit"]["twist"],
                                   "FOREARM_PRONATION": max(F["limit"]["pron"], F["limit"]["sup"])})  # roll is unsigned here
            except KeyError:
                pass
            LIMITS.update({
                "MCP": R.pose("fingers", "MCP"), "PIP": R.pose("fingers", "PIP"), "DIP": R.pose("fingers", "DIP"),
                "SPREAD": R.pose("fingers", "spread"), "TWIST": R.limit("fingers", "twist_tolerance"),
                "SPREAD_AT_90": R.pose("fingers", "spread_at_90"), "MCP_PINKY": R.pose("fingers", "MCP_pinky"),
                "AXIAL_AT_90": dict(R.pose("fingers", "axial_coupled_at_90")),
                "THUMB_CONE": R.pose("thumb", "CMC_swing"), "THUMB_ROLL": R.pose("thumb", "CMC_roll"),
                "THUMB_MCP": R.pose("thumb", "MCP"), "THUMB_IP": R.pose("thumb", "IP"),
                "_source": os.path.normpath(c),
            })
            return True
    return False



SCHEMES = [
    {
        "name": "UE5 / MakeHuman",
        "hand": lambda s: f"hand_{s}",
        "finger": lambda f, i, s: f"{f}_0{i}_{s}",
    },
    {
        "name": "Rigify",
        "hand": lambda s: f"hand_ik.{s.upper()}",
        "finger": lambda f, i, s: f"f_{f}.0{i}.{s.upper()}",
    },
    {
        "name": "Mixamo",
        "hand": lambda s: f"{'Left' if s == 'l' else 'Right'}Hand",
        "finger": lambda f, i, s: f"{'Left' if s == 'l' else 'Right'}Hand{f.capitalize()}{i}",
    },
]


# ------------------------------------------------------------------ Bone maps (game config) and the one limits table
# A bone map describes a rig's hand bone names as templates, so no game is hard-coded here:
#   {"name": "...", "hand": "Bip01 {S} Hand", "finger": "Bip01 {S} Finger{d}{seg}",
#    "digits": {"thumb": "0", "index": "1", ...}, "segments": ["", "1", "2"],
#    "side": {"l": "L", "r": "R"}, "limbs": ["Bip01 {S} Forearm", "Bip01 {S} UpperArm"],
#    "tails_unreliable": true}
# {S} is the side token, {d} the digit token, {seg} the segment token (proximal, middle, distal).
BIP01_BONE_MAP = {
    "name": "Bip01 (3ds Max Biped / Rocketbox)",
    "hand": "Bip01 {S} Hand",
    "finger": "Bip01 {S} Finger{d}{seg}",
    "digits": {"thumb": "0", "index": "1", "middle": "2", "ring": "3", "pinky": "4"},
    "segments": ["", "1", "2"],
    "side": {"l": "L", "r": "R"},
    "limbs": ["Bip01 {S} Forearm", "Bip01 {S} UpperArm", "Bip01 {S} ForeTwist", "Bip01 {S} ForeTwist1",
              "Bip01 {S} ForeTwist2"],   # Biped forearm twist bones, when a rig has them
    # Biped bones run along their local X; Blender's imported tails are not the next joint.
    "tails_unreliable": True,
    # Biped digits flex about local Z with the pad on local +Y (measured on Rocketbox Female_Adult_13: finger +Y is
    # within 14 deg of the palm normal from joint positions; the generic thumb pad guess was 40 deg off the thumb's
    # own flexion plane, so pinches pressed with the side of the thumb).
    "thumb_pad_axis": "bone_y",
}


def scheme_from_bone_map(bm):
    """Build a SCHEMES entry from a bone map dict (see BIP01_BONE_MAP)."""
    side_tok = dict(bm.get("side") or {"l": "l", "r": "r"})
    digits = dict(bm["digits"])
    segs = list(bm.get("segments") or ["1", "2", "3"])
    hand_t, finger_t = bm["hand"], bm["finger"]
    return {
        "name": bm.get("name", "bone map"),
        "hand": lambda s: hand_t.format(S=side_tok[s]),
        "finger": lambda f, i, s: finger_t.format(S=side_tok[s], d=digits[f], seg=segs[i - 1]),
        "limbs": lambda s: [t.format(S=side_tok[s]) for t in bm.get("limbs", [])],
        "side_prefix": lambda s: hand_t.split("{S}")[0] + side_tok[s] + " " if "{S} " in hand_t else None,
        "tails_unreliable": bool(bm.get("tails_unreliable", False)),
        "thumb_pad_axis": bm.get("thumb_pad_axis"),
    }


SCHEMES.append(scheme_from_bone_map(BIP01_BONE_MAP))


def add_bone_map(bm, first=True):
    """Register a game's bone map (from its config) ahead of the built-in schemes."""
    sc = scheme_from_bone_map(bm)
    SCHEMES.insert(0 if first else len(SCHEMES), sc)
    return sc


def apply_limits_table(mod):
    """Read the game's ONE hand limits table (a module with FINGER, SPREAD, TWIST, THUMB, like
    TideInHerMirror/Tools/hand_limits.py) into LIMITS, so the studio never keeps its own copy."""
    LIMITS["MCP"] = tuple(mod.FINGER["MCP"])
    LIMITS["PIP"] = tuple(mod.FINGER["PIP"])
    LIMITS["DIP"] = tuple(mod.FINGER["DIP"])
    LIMITS["SPREAD"] = float(mod.SPREAD)
    LIMITS["TWIST"] = float(mod.TWIST)
    LIMITS["THUMB_CONE"] = float(mod.THUMB["base"])
    LIMITS["THUMB_ROLL"] = tuple(mod.THUMB["roll"])
    LIMITS["THUMB_MCP"] = tuple(mod.THUMB["MCP"])
    LIMITS["THUMB_IP"] = tuple(mod.THUMB["IP"])
    LIMITS["_source"] = getattr(mod, "__file__", "module")
    return LIMITS


def load_limits_file(path):
    import importlib.util
    spec = importlib.util.spec_from_file_location("fphs_game_hand_limits", path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return apply_limits_table(mod)


def load_game_config(path):
    """Optional game config (JSON): 'bone_map' adds a scheme, 'hand_limits' points at the limits table."""
    import json
    with open(path, "r", encoding="utf-8") as fh:
        cfg = json.load(fh)
    if cfg.get("bone_map"):
        add_bone_map(cfg["bone_map"])
    lim = cfg.get("hand_limits")
    if lim:
        if not os.path.isabs(lim):
            lim = os.path.join(os.path.dirname(os.path.abspath(path)), lim)
        load_limits_file(lim)
    return cfg


def _load_from_env():
    lim = os.environ.get("FPHS_HAND_LIMITS")
    if lim and os.path.isfile(lim):
        load_limits_file(lim)
    cfg = os.environ.get("FPHS_GAME_CONFIG")
    if cfg and os.path.isfile(cfg):
        load_game_config(cfg)


_load_from_env()

# Default human skin capsule radii (metres) used as fallback if no mesh attached
DEFAULT_RADII = {
    "thumb":  (0.0115, 0.0092, 0.0080),
    "index":  (0.0088, 0.0074, 0.0064),
    "middle": (0.0090, 0.0076, 0.0066),
    "ring":   (0.0085, 0.0072, 0.0062),
    "pinky":  (0.0075, 0.0064, 0.0055),
}


def clamp(v, lo, hi):
    return lo if v < lo else (hi if v > hi else v)


def side_from_name(name):
    low = name.lower()
    if low.endswith(("_l", ".l")) or low.startswith("left"):
        return "l"
    if " l " in f" {low} ":  # Bip01-style "Bip01 L Finger1"
        return "l"
    return "r"


def detect_scheme(rig):
    bones = rig.data.bones
    for sc in SCHEMES:
        if sc["finger"]("index", 1, "l") in bones or sc["finger"]("index", 1, "r") in bones:
            return sc
    return None


def ctrl_digit_name(digit, idx, side):
    return f"CTRL_{digit.capitalize()}_0{idx}_{side.upper()}"


def resolve_digit_bone(rig, scheme, digit, idx, side):
    """Return (bone_name, is_ctrl). Prefers CTRL_<Digit>_0k_{S} when present."""
    cname = ctrl_digit_name(digit, idx, side)
    if cname in rig.pose.bones:
        return cname, True
    dname = scheme["finger"](digit, idx, side)
    if dname in rig.pose.bones:
        return dname, False
    return None, False


def get_bone_quat(pb):
    """Read current local rotation of a PoseBone as a normalized Quaternion regardless of rotation_mode."""
    if pb.rotation_mode == "QUATERNION":
        return pb.rotation_quaternion.normalized()
    if pb.rotation_mode == "AXIS_ANGLE":
        ang, x, y, z = pb.rotation_axis_angle
        return Quaternion(Vector((x, y, z)), ang).normalized()
    return pb.rotation_euler.to_quaternion().normalized()


def set_bone_quat(pb, q, keyframe=False, frame=None):
    """Write a local Quaternion cleanly into pb's active rotation_mode with scale=(1,1,1), loc=(0,0,0)."""
    q = q.normalized()
    if pb.rotation_mode == "QUATERNION":
        pb.rotation_quaternion = q
        dp = "rotation_quaternion"
    elif pb.rotation_mode == "AXIS_ANGLE":
        ax, ang = q.to_axis_angle()
        pb.rotation_axis_angle = (ang, ax.x, ax.y, ax.z)
        dp = "rotation_axis_angle"
    else:
        pb.rotation_euler = q.to_euler(pb.rotation_mode)
        dp = "rotation_euler"
    pb.scale = (1.0, 1.0, 1.0)
    if all(pb.lock_location):
        pb.location = (0.0, 0.0, 0.0)
    if keyframe:
        if frame is not None:
            pb.keyframe_insert(data_path=dp, frame=frame)
        else:
            pb.keyframe_insert(data_path=dp)


def untwist_y(q):
    """Remove axial Y-twist from a local quaternion (pure swing around X/Z)."""
    # Decompose q = q_swing * q_twist where q_twist = (w, 0, y, 0)
    tw = Quaternion((q.w, 0.0, q.y, 0.0))
    if tw.magnitude < 1e-8:
        return q.normalized()
    tw.normalize()
    return (q @ tw.inverted()).normalized()


def swing_twist_y(q):
    """Decompose q = q_swing * q_twist_y. Returns (q_swing, twist_angle_rad)."""
    tw = Quaternion((q.w, 0.0, q.y, 0.0))
    if tw.magnitude < 1e-8:
        return q.normalized(), 0.0
    tw.normalize()
    q_sw = (q @ tw.inverted()).normalized()
    ang = 2.0 * math.atan2(tw.y, tw.w)
    # Wrap to [-pi, pi]
    if ang > math.pi:
        ang -= 2.0 * math.pi
    elif ang < -math.pi:
        ang += 2.0 * math.pi
    return q_sw, ang


def seg_seg_closest(a0, a1, b0, b1):
    """Exact closest points and distance between 3D line segments A=[a0,a1] and B=[b0,b1]."""
    u = a1 - a0
    v = b1 - b0
    w = a0 - b0
    a = u.dot(u)
    b = u.dot(v)
    c = v.dot(v)
    d = u.dot(w)
    e = v.dot(w)
    D = a * c - b * b
    EPS = 1e-10
    sc, sN, sD = 0.0, 0.0, D
    tc, tN, tD = 0.0, 0.0, D
    if D < EPS:
        sN, sD = 0.0, 1.0
        tN, tD = e, c
    else:
        sN = b * e - c * d
        tN = a * e - b * d
        if sN < 0.0:
            sN = 0.0
            tN = e
            tD = c
        elif sN > sD:
            sN = sD
            tN = e + b
            tD = c
    if tN < 0.0:
        tN = 0.0
        if -d < 0.0:
            sN = 0.0
        elif -d > a:
            sN = sD
        else:
            sN = -d
            sD = a
    elif tN > tD:
        tN = tD
        if (-d + b) < 0.0:
            sN = 0.0
        elif (-d + b) > a:
            sN = sD
        else:
            sN = -d + b
            sD = a
    sc = 0.0 if abs(sN) < EPS else sN / sD
    tc = 0.0 if abs(tN) < EPS else tN / tD
    pa = a0 + u * sc
    pb = b0 + v * tc
    return pa, pb, (pa - pb).length


def point_obb_signed_dist(p, center, axes, half):
    """Signed distance from 3D point p to OBB (center, [ax,ay,az], (hx,hy,hz)).
    Returns (signed_dist, closest_point_on_surface). Negative = inside OBB.
    """
    d = p - center
    lx = d.dot(axes[0])
    ly = d.dot(axes[1])
    lz = d.dot(axes[2])
    qx = abs(lx) - half[0]
    qy = abs(ly) - half[1]
    qz = abs(lz) - half[2]
    cx = clamp(lx, -half[0], half[0])
    cy = clamp(ly, -half[1], half[1])
    cz = clamp(lz, -half[2], half[2])
    closest = center + axes[0] * cx + axes[1] * cy + axes[2] * cz
    outside = Vector((max(qx, 0.0), max(qy, 0.0), max(qz, 0.0))).length
    inside = min(max(qx, qy, qz), 0.0)
    return outside + inside, closest


def seg_obb_dist(a0, a1, center, axes, half):
    """Fast minimum signed distance from segment [a0,a1] to OBB via 5-sample check."""
    best_d = 1e9
    best_p = a0
    best_q = center
    for t in (0.0, 0.25, 0.5, 0.75, 1.0):
        pt = a0.lerp(a1, t)
        sd, q = point_obb_signed_dist(pt, center, axes, half)
        if sd < best_d:
            best_d = sd
            best_p = pt
            best_q = q
    return best_d, best_p, best_q


class HandModel:
    """Measured anatomical rest geometry, pure-math FK, capsule collision & ROM model for one hand."""

    def __init__(self, rig, side, mesh=None):
        self.rig = rig
        self.side = side
        self.scheme = detect_scheme(rig)
        if not self.scheme:
            raise ValueError(f"Unrecognized hand rig naming scheme on {rig.name}")
        self.mesh = mesh or self._find_skinned_mesh(rig)

        bones = rig.data.bones
        self.hand_bone = self.scheme["hand"](side)
        self.hand_rest = bones[self.hand_bone].matrix_local.copy()
        self.hand_rest_inv = self.hand_rest.inverted()

        # Rest hand frame (h, F, S, P) in ARMATURE space
        h = bones[self.hand_bone].head_local.copy()
        m1 = bones[self.scheme["finger"]("middle", 1, side)].head_local.copy()
        i1 = bones[self.scheme["finger"]("index", 1, side)].head_local.copy()
        p1 = bones[self.scheme["finger"]("pinky", 1, side)].head_local.copy()
        F = (m1 - h).normalized()
        S = p1 - i1
        S = (S - F * S.dot(F)).normalized()
        P = (-F.cross(S) if side == "l" else F.cross(S)).normalized()

        # Store hand frame expressed in hand-bone-local space so it rides with any posed hand_l/r!
        h_r3_inv = self.hand_rest.to_3x3().inverted()
        self.h_arm = h
        self.F_arm = F
        self.S_arm = S
        self.P_arm = P
        self.F_h = (h_r3_inv @ F).normalized()
        self.S_h = (h_r3_inv @ S).normalized()
        self.P_h = (h_r3_inv @ P).normalized()

        # Per-bone anatomical rest bases, rest parent-relative transforms, lengths, and rest bends
        self.chain = {d: [self.scheme["finger"](d, i, side) for i in (1, 2, 3)] for d in ALL_DIGITS}
        self.B_anat = {}       # 3x3 matrix in deform-bone local space: [x_curl, y_len, z_pad]
        self.q_B = {}          # Quaternion of B_anat
        self.q_B_inv = {}
        self.rest_world_pad = {}
        self.rest_local_from_parent = {}
        self.rest_dir_arm = {}
        self.seg_len = {}
        self.rest_alpha = {}   # degrees in (F, S) plane
        self.closed_alpha = {} # parallel/adducted alpha (degrees)
        self.rest_bend = {}    # (mcp, pip, dip) rest flexion degrees (for 4 fingers)

        # Anatomical volar pad reference:
        # - 4 fingers: palm normal +P; curl hinge derived from knuckle line S (immune to pre-curled rest poses)
        # - Thumb: anatomical resting thumb pad faces ~70 deg off the palm toward the index finger (+S) + slightly palmar (+P)!
        # Thumb pad: measured per rig, never a fixed S/P mix. A resting thumb pad faces the front of the index knuckle;
        # the old constant (S*0.92+P*0.38, and S*0.85+P*0.52 in the builder) was off on the GloveExample glove rig, so
        # MCP/IP flexion swung the tip away from the index and opposition went behind the hand (BatonExample, 8 Dec).
        thumb_target = bones[self.chain["index"][0]].head_local + P * THUMB_TARGET_PALMAR_M
        X_curl_finger = S if side == "l" else -S

        for d in ALL_DIGITS:
            b1, b2, b3 = (bones[self.chain[d][k]] for k in (0, 1, 2))
            seg_vecs = [
                b2.head_local - b1.head_local,
                b3.head_local - b2.head_local,
                (b3.head_local - b2.head_local) * 0.75,
            ]
            for idx, bname in enumerate(self.chain[d]):
                b = bones[bname]
                rm3 = b.matrix_local.to_3x3()
                v_seg = seg_vecs[idx]
                if v_seg.length < 1e-5:
                    v_seg = b.tail_local - b.head_local
                yw = v_seg.normalized()
                if d == "thumb":
                    if idx == 0:   # CMC: palm-based frame (the knuckle target runs almost along this bone: 2.1.0 bug)
                        zw = THUMB_CMC_REF_S * S + THUMB_CMC_REF_P * P
                        zw = zw - yw * zw.dot(yw)
                    else:
                        zw = thumb_pad_dir(b.head_local + v_seg * 0.5, yw, thumb_target)
                        if self.scheme.get("thumb_pad_axis") == "bone_y":  # the rig's own thumb flexion plane
                            by_ = rm3.col[1].normalized()
                            by_ = by_ if by_.dot(zw) >= 0.0 else -by_
                            zw = by_ - yw * by_.dot(yw)
                    if zw.length < 1e-6:
                        zw = P - yw * P.dot(yw)
                    zw.normalize()
                    xw = yw.cross(zw).normalized()
                    zw = xw.cross(yw).normalized()
                else:
                    xc = X_curl_finger - yw * X_curl_finger.dot(yw)
                    if xc.length < 1e-6:
                        zw = (P - yw * P.dot(yw)).normalized()
                        xw = yw.cross(zw).normalized()
                        zw = xw.cross(yw).normalized()
                    else:
                        xw = xc.normalized()
                        zw = xw.cross(yw).normalized()
                B = rm3.inverted() @ Matrix((xw, yw, zw)).transposed()
                qB = B.to_quaternion().normalized()
                self.B_anat[bname] = B
                self.q_B[bname] = qB
                self.q_B_inv[bname] = qB.inverted()
                self.rest_world_pad[bname] = zw.copy()
                self.rest_dir_arm[bname] = yw.copy()
                self.seg_len[bname] = v_seg.length
                parent_m = bones[self.chain[d][idx - 1]].matrix_local if idx > 0 else self.hand_rest
                self.rest_local_from_parent[bname] = parent_m.inverted() @ b.matrix_local

        # Measure thumb_01 handedness-invariant opposition & pronation signs:
        # - +pronation_roll turns thumb volar pad z0 toward (-P / +S) to face curled fingertips!
        # - +opp_adduct swings thumb_01 forward/palmarly toward (+F + 0.5*P) to reach the index tip!
        t0 = self.chain["thumb"][0]
        y0 = self.rest_dir_arm[t0]
        z0 = self.rest_world_pad[t0]
        # Right-hand rotation +roll around y0 moves z0 toward (y0 x z0): want +pronation turning thumb pad from +S toward +P (facing downward-curled index pad!)
        self.sign_pron = 1.0 if (y0.cross(z0)).dot(P) >= 0.0 else -1.0
        # Right-hand rotation +Z around z0 moves y0 toward (z0 x y0): want +opp_adduct moving toward +F (forward toward index!)
        self.sign_across = 1.0 if (z0.cross(y0)).dot(F) >= 0.0 else -1.0

        # Measure 4-finger rest fan & rest curl angles in (F, S, P)
        for f in FINGERS:
            d0, d1, d2 = (self.rest_dir_arm[n] for n in self.chain[f])
            a0 = math.degrees(math.atan2(d0.dot(S), d0.dot(F)))
            self.rest_alpha[f] = a0
            # Rest flexion relative to palm plane F (for MCP) and previous segment (for PIP/DIP)
            # Project onto each finger's vertical plane (ray_dir, P)
            ray = (F * math.cos(math.radians(a0)) + S * math.sin(math.radians(a0))).normalized()
            c0 = math.degrees(math.atan2(d0.dot(P), d0.dot(ray)))
            c1 = math.degrees(math.atan2(d1.dot(P), d1.dot(ray)))
            c2 = math.degrees(math.atan2(d2.dot(P), d2.dot(ray)))
            self.rest_bend[f] = (c0, c1 - c0, c2 - c1)

        # Measure skin capsule radii, true distal mesh tip lengths, + palm OBB from mesh vertices
        self.radii = self._measure_radii()
        self._measure_distal_tips()
        self.palm_obb_h = self._measure_palm_obb()  # (center_h, axes_h, half) in hand-bone-local space!

        # Compute CLOSED_ALPHA (parallel adducted ray angle: all 4 fingers aligned parallel to middle's ray,
        # with tiny natural radial convergence toward middle so fingers kiss edge-to-edge without crossing)
        mid_a = self.rest_alpha["middle"]
        # Target slightly parallel (middle ~ 2 deg, slight radial/ulnar pull toward middle)
        # 2.1.7: the neutral follows the middle finger's own ray (the middle finger does not abduct; it IS the hand's
        # axis). The old clamp(mid*0.4, +-4) assumed the wrist->middle-knuckle line runs along the middle finger; on
        # the MPFB hand it is 10.5 deg off, so the index was pulled 22 deg into the middle finger.
        base_a = mid_a
        self.closed_alpha = {
            "index":  clamp(base_a + 1.5, self.rest_alpha["index"] - 24.0, self.rest_alpha["index"] + 24.0),
            "middle": clamp(base_a + 0.0, self.rest_alpha["middle"] - 24.0, self.rest_alpha["middle"] + 24.0),
            "ring":   clamp(base_a - 1.5, self.rest_alpha["ring"] - 24.0, self.rest_alpha["ring"] + 24.0),
            "pinky":  clamp(base_a - 3.5, self.rest_alpha["pinky"] - 24.0, self.rest_alpha["pinky"] + 24.0),
        }
        # Coupled-axial sign: a handedness-invariant +Y (studio convention); the table's signs were set so flexed
        # fingertips converge (tests/finger_hinge_check.py converge_ratio < 1 in a fist).
        self.axial_sign = 1.0 if (F.cross(P)).dot(S) >= 0.0 else -1.0
        # Note: ensure each closed_alpha is strictly within +-24.5 deg of rest_alpha (hand_limits SPREAD = 25 deg!)
        for f in FINGERS:
            if abs(self.closed_alpha[f] - self.rest_alpha[f]) > 24.0:
                self.closed_alpha[f] = self.rest_alpha[f] + clamp(self.closed_alpha[f] - self.rest_alpha[f], -24.0, 24.0)
        # 2.1.7: the neutral rays respect finger thickness. Fixed converging angles let thick fingers (MPFB) overlap
        # their neighbour by 6 mm in a relaxed curl (musket example B-36): walking out from the middle finger, each ray
        # opens until neighbouring straight fingers keep NEUTRAL_GAP_M of skin clearance along their whole length.
        self._open_neutral_rays()

    def _find_skinned_mesh(self, rig):
        # The skin is the mesh deformed by this rig; bone-parented props are children of the rig too.
        skinned = [o for o in bpy.data.objects if o.type == "MESH"
                   and any(m.type == "ARMATURE" and m.object == rig for m in o.modifiers)]
        if skinned:
            return max(skinned, key=lambda o: len(o.data.vertices))
        for o in bpy.data.objects:
            if o.type == "MESH":
                if o.parent == rig or any(m.type == "ARMATURE" and m.object == rig for m in o.modifiers):
                    return o
        return None

    def _measure_radii(self):
        radii = {}
        for d in ALL_DIGITS:
            for idx, bname in enumerate(self.chain[d]):
                radii[bname] = DEFAULT_RADII[d][idx]
        if not self.mesh or not self.mesh.vertex_groups:
            return radii
        bones = self.rig.data.bones
        vgs = {g.name: g.index for g in self.mesh.vertex_groups}
        m_to_arm = self.rig.matrix_world.inverted() @ self.mesh.matrix_world
        for d in ALL_DIGITS:
            for idx, bname in enumerate(self.chain[d]):
                gi = vgs.get(bname)
                if gi is None:
                    continue
                b = bones[bname]
                a = b.head_local
                u = (b.tail_local - a)
                if self.scheme.get("tails_unreliable"):  # length axis from the joint positions instead
                    u = self.rest_dir_arm[bname] * self.seg_len[bname]
                L = u.length
                if L < 1e-5:
                    continue
                un = u / L
                ds = []
                for v in self.mesh.data.vertices:
                    w = 0.0
                    for g in v.groups:
                        if g.group == gi:
                            w = g.weight
                            break
                    if w > 0.55:
                        p = m_to_arm @ v.co
                        t = (p - a).dot(un)
                        if 0.15 * L <= t <= 0.85 * L:
                            ds.append((p - (a + un * t)).length)
                if len(ds) >= 6:
                    ds.sort()
                    # 35th percentile captures true lateral skin thickness without knuckle/web flare
                    r_est = clamp(ds[int(len(ds) * 0.35)], 0.0045, 0.0115)
                    radii[bname] = min(r_est, DEFAULT_RADII[d][idx] * 1.05)
        return radii

    def _measure_distal_tips(self):
        """FBX leaf bones (*_03_*) copy *_02_* length instead of ending at the skin fingertip.
        Measure real skin tip length and volar pad thickness directly from mesh vertices."""
        self.tip_len = {d: self.seg_len[self.chain[d][2]] for d in ALL_DIGITS}
        self.pad_r = {d: self.radii[self.chain[d][2]] for d in ALL_DIGITS}
        if not self.mesh or not self.mesh.vertex_groups:
            return
        bones = self.rig.data.bones
        vgs = {g.name: g.index for g in self.mesh.vertex_groups}
        m2a = self.rig.matrix_world.inverted() @ self.mesh.matrix_world
        for d in ALL_DIGITS:
            bname = self.chain[d][2]
            gi = vgs.get(bname)
            if gi is None:
                continue
            b = bones[bname]
            a = b.head_local
            yn = self.rest_dir_arm[bname]
            zn = self.rest_world_pad[bname]
            max_y = 0.0
            pad_ds = []
            for v in self.mesh.data.vertices:
                w = 0.0
                for g in v.groups:
                    if g.group == gi:
                        w = g.weight
                        break
                if w > 0.50:
                    rel = (m2a @ v.co) - a
                    yv = rel.dot(yn)
                    if yv > max_y:
                        max_y = yv
                    if yv > 0.005:
                        zv = rel.dot(zn)
                        if zv > 0.0:
                            pad_ds.append((yv, zv))
            if max_y > 0.008:
                self.tip_len[d] = max_y
                # Capsule segment stops 1 radius before the actual fingertip skin dome
                self.seg_len[bname] = max(0.008, max_y - self.radii[bname])
                # Volar pad skin thickness in the distal 50%..85% pad zone
                zone = [zv for yv, zv in pad_ds if 0.50 * max_y <= yv <= 0.85 * max_y]
                if len(zone) >= 4:
                    zone.sort()
                    self.pad_r[d] = clamp(zone[int(len(zone) * 0.85)], 0.0045, 0.011)

    def _measure_palm_obb(self):
        """Measure Palm OBB in hand-bone-local space from hand_l/r dominant vertices."""
        bones = self.rig.data.bones
        h_inv = self.hand_rest_inv
        i1 = h_inv @ bones[self.scheme["finger"]("index", 1, self.side)].head_local
        m1 = h_inv @ bones[self.scheme["finger"]("middle", 1, self.side)].head_local
        p1 = h_inv @ bones[self.scheme["finger"]("pinky", 1, self.side)].head_local

        f_max = m1.dot(self.F_h) - 0.008
        f_min = 0.012
        s_min = i1.dot(self.S_h) - 0.006
        s_max = p1.dot(self.S_h) + 0.006
        p_min = -0.014
        p_max = 0.013

        if self.mesh and self.mesh.vertex_groups and self.hand_bone in self.mesh.vertex_groups:
            gi = self.mesh.vertex_groups[self.hand_bone].index
            m_to_h = h_inv @ self.rig.matrix_world.inverted() @ self.mesh.matrix_world
            ps, pv = [], []
            f_mid = f_min + 0.45 * (f_max - f_min)
            for v in self.mesh.data.vertices:
                for g in v.groups:
                    if g.group == gi and g.weight > 0.55:
                        pt = m_to_h @ v.co
                        fv = pt.dot(self.F_h)
                        sv = pt.dot(self.S_h)
                        if f_min <= fv <= f_max and s_min <= sv <= s_max:
                            ps.append(pt.dot(self.P_h))
                            # 2.1.7: the palm-side face comes from the central/distal palm (where curled fingertips
                            # land), not the thenar/hypothenar eminences: those put the face ~1 cm proud of the
                            # hollow and a fist was refused 10-19 mm short (MusketExample MPFB hand)
                            if fv >= f_mid and s_min + 0.006 <= sv <= s_max - 0.006:
                                pv.append(pt.dot(self.P_h))
                        break
            if len(ps) >= 12:
                ps.sort()
                p_min = ps[int(len(ps) * 0.10)]
                p_max = ps[int(len(ps) * 0.88)]
                if len(pv) >= 12:
                    pv.sort()
                    vol = [x for x in pv if x > 0.5 * (pv[0] + pv[-1])]   # +P is the palm side (finger pads curl to +P)
                    if len(vol) >= 6:
                        p_max = min(p_max, vol[int(len(vol) * 0.35)])

        cf = 0.5 * (f_min + f_max)
        cs = 0.5 * (s_min + s_max)
        cp = 0.5 * (p_min + p_max)
        center_h = self.F_h * cf + self.S_h * cs + self.P_h * cp
        half = (max(0.01, 0.5 * (f_max - f_min)), max(0.01, 0.5 * (s_max - s_min)), max(0.005, 0.5 * (p_max - p_min)))
        return center_h, (self.F_h, self.S_h, self.P_h), half

    # ------------------------------------------------------------------ Anatomical Parameter -> Quaternions
    def finger_quats_anat(self, fname, spread_deg, mcp_deg, pip_deg, dip_deg, spread_ref="closed"):
        """Compute [q1, q2, q3] in each bone's anatomical frame B_anat (zero axial twist!).
        spread_deg: anatomical fan relative to spread_ref ('closed' or 'rest'):
          For spread_ref=='closed': 0 = closed parallel, - = toward thumb (-S), + = toward pinky (+S).
        mcp/pip/dip_deg: true anatomical joint flexion angles from straight 0 deg (clamped to hand_limits).
        """
        r_mcp, r_pip, r_dip = self.rest_bend[fname]
        mlim = LIMITS["MCP_PINKY"] if fname == "pinky" else LIMITS["MCP"]
        mcp = clamp(mcp_deg, mlim[0], mlim[1])
        pip = clamp(pip_deg, LIMITS["PIP"][0], LIMITS["PIP"][1])
        dip = clamp(dip_deg, LIMITS["DIP"][0], LIMITS["DIP"][1])

        base_a = self.closed_alpha[fname] if spread_ref == "closed" else self.rest_alpha[fname]
        target_a = base_a + spread_deg
        # 2.1.7: abduction is measured from the finger's neutral parallel ray and narrows with flexion
        sl = spread_limit(mcp)
        neutral = self.closed_alpha[fname]
        target_a = clamp(target_a, neutral - sl, neutral + sl)
        delta_a = clamp(target_a - self.rest_alpha[fname], -LIMITS["SPREAD"] - 25.0, LIMITS["SPREAD"] + 25.0)

        # Pure untwisted MCP swing from rest direction to target direction in (F, S, P)
        # In anatomical frame B_anat of bone 0: +X curls toward +Z (P); +Z swings around P!
        b0 = self.chain[fname][0]
        # Compute local spread axis sign: rotating +Z moves y_w toward +S or -S
        rm3 = self.rig.data.bones[b0].matrix_local.to_3x3()
        z0_w = self.rest_world_pad[b0]
        y0_w = self.rest_dir_arm[b0]
        # Right-hand rotation around +z0_w moves y0_w toward z0_w x y0_w
        sz = 1.0 if (z0_w.cross(y0_w)).dot(self.S_arm) >= 0.0 else -1.0

        q_mcp_raw = Quaternion(Vector((0, 0, 1)), math.radians(delta_a * sz)) @ Quaternion(Vector((1, 0, 0)), math.radians(mcp - r_mcp))
        q1 = (untwist_y(q_mcp_raw) @ Quaternion(Vector((0, 1, 0)), math.radians(self.axial_sign * axial_coupled(fname, mcp)))).normalized()
        q2 = Quaternion(Vector((1, 0, 0)), math.radians(pip - r_pip))
        q3 = Quaternion(Vector((1, 0, 0)), math.radians(dip - r_dip))
        return [q1, q2, q3]

    def _open_neutral_rays(self):
        bones = self.rig.data.bones
        F, S = self.F_arm, self.S_arm
        def knuckle_s(f): return bones[self.chain[f][0]].head_local.dot(S)
        def length(f): return sum(self.seg_len[n] for n in self.chain[f])
        def rad(f): return max(self.radii.get(n, 0.008) for n in self.chain[f])
        def gap(a, b, aa, ab):   # b lies ulnar (+S) of a; clearance at the fingertips of straight fingers
            d0 = knuckle_s(b) - knuckle_s(a)
            dt = d0 + min(length(a), length(b)) * (math.sin(math.radians(ab)) - math.sin(math.radians(aa)))
            return min(d0, dt) - (rad(a) + rad(b))
        for a, b, move in (("middle", "index", "b"), ("middle", "ring", "b"), ("ring", "pinky", "b")):
            lo, hi = (b, a) if knuckle_s(b) < knuckle_s(a) else (a, b)   # lo = radial finger of the pair
            for _ in range(60):
                if gap(lo, hi, self.closed_alpha[lo], self.closed_alpha[hi]) >= NEUTRAL_GAP_M:
                    break
                step = -0.5 if b == lo else 0.5   # open the outer finger away from its inner neighbour
                nv = self.closed_alpha[b] + step
                if abs(nv - self.rest_alpha[b]) > 24.0:
                    break
                # 2.3.7: never open past the hand's own rest fan, where the skin is already clear. Where the knuckles sit
                # closer than the measured finger thickness no angle passes the gap test, and "fingers together" ran out
                # to the 24 deg limit: index 28 deg off the middle finger instead of 8 (BallastTrial).
                if (nv - self.rest_alpha[b]) * step > 0.0:
                    break
                self.closed_alpha[b] = nv

    def _spread_sign(self, fname):
        b0 = self.chain[fname][0]
        return 1.0 if (self.rest_world_pad[b0].cross(self.rest_dir_arm[b0])).dot(self.S_arm) >= 0.0 else -1.0

    def thumb_quats_anat(self, palmar_abd, opp_adduct, pronation_roll, mcp_deg, ip_deg):
        """Compute [q1, q2, q3] for thumb in anatomical frame B_anat.
        - palmar_abd (+deg): lifts thumb out in front of palm (+P).
        - opp_adduct (+deg): swings thumb across toward fingers (+S); negative abducts radially (-S).
        - pronation_roll (+deg): rotates thumb pad to face fingers ([-10..+55]).
        - mcp_deg ([0..55]), ip_deg ([0..75]): 1-DOF flexion toward volar pad.
        """
        # Enforce spherical 64.5 deg CMC cone
        cone = math.hypot(palmar_abd, opp_adduct)
        max_cone = LIMITS["THUMB_CONE"] - 0.5
        if cone > max_cone and cone > 1e-6:
            sc = max_cone / cone
            palmar_abd *= sc
            opp_adduct *= sc
        roll = clamp(pronation_roll, LIMITS["THUMB_ROLL"][0], LIMITS["THUMB_ROLL"][1])
        mcp = clamp(mcp_deg, LIMITS["THUMB_MCP"][0], LIMITS["THUMB_MCP"][1])
        ip = clamp(ip_deg, LIMITS["THUMB_IP"][0], LIMITS["THUMB_IP"][1])

        q_sw = untwist_y(
            Quaternion(Vector((1, 0, 0)), math.radians(palmar_abd))
            @ Quaternion(Vector((0, 0, 1)), math.radians(self.sign_across * opp_adduct))
        )
        q_roll = Quaternion(Vector((0, 1, 0)), math.radians(self.sign_pron * roll))
        q1 = (q_sw @ q_roll).normalized()
        q2 = Quaternion(Vector((1, 0, 0)), math.radians(mcp))
        q3 = Quaternion(Vector((1, 0, 0)), math.radians(ip))
        return [q1, q2, q3]

    def anat_to_deform_quat(self, bname, q_anat):
        return (self.q_B[bname] @ q_anat @ self.q_B_inv[bname]).normalized()

    def deform_to_anat_quat(self, bname, q_deform):
        return (self.q_B_inv[bname] @ q_deform @ self.q_B[bname]).normalized()

    # ------------------------------------------------------------------ Pure-Math Depsgraph-Free FK
    def fk_from_anat_quats(self, anat_quats, hand_matrix=None):
        """Fast pure-math FK in armature space (or world space if hand_matrix is world matrix of hand_l/r).
        anat_quats: dict[digit] -> [q1, q2, q3] in anatomical frame.
        Returns dict with per-digit segments [(head, tail, radius, bname)], pad_p, pad_n, palm_obb.
        """
        M_hand = hand_matrix.copy() if hand_matrix is not None else self.hand_rest.copy()
        res = {"segments": {}, "pad_p": {}, "pad_n": {}, "bones_m": {}}
        for d in ALL_DIGITS:
            qs = anat_quats.get(d) or [Quaternion(), Quaternion(), Quaternion()]
            parent_m = M_hand
            segs = []
            for idx, bname in enumerate(self.chain[d]):
                q_def = self.anat_to_deform_quat(bname, qs[idx])
                M_b = parent_m @ self.rest_local_from_parent[bname] @ q_def.to_matrix().to_4x4()
                head = M_b.translation.copy()
                m3 = M_b.to_3x3()
                y_dir = (m3 @ (self.B_anat[bname] @ Vector((0, 1, 0)))).normalized()
                tail = head + y_dir * self.seg_len[bname]
                r = self.radii[bname]
                segs.append((head, tail, r, bname))
                res["bones_m"][bname] = M_b
                if idx == 2:
                    # Volar pad normal & distal skin pad center (on fingerprint pad ~72% of real tip_len, out by real pad_r)
                    pad_local = self.B_anat[bname] @ Vector((0, 0, 1))
                    pad_n = (m3 @ pad_local).normalized()
                    pad_p = head + y_dir * (self.tip_len[d] * 0.72) + pad_n * self.pad_r[d]
                    res["pad_p"][d] = pad_p
                    res["pad_n"][d] = pad_n
                parent_m = M_b
            res["segments"][d] = segs

        # Transform palm OBB into same space as M_hand
        ch, axes_h, half = self.palm_obb_h
        hm3 = M_hand.to_3x3()
        res["palm_obb"] = (M_hand @ ch, tuple((hm3 @ ax).normalized() for ax in axes_h), half)
        res["hand_frame"] = (
            M_hand.translation.copy(),
            (hm3 @ self.F_h).normalized(),
            (hm3 @ self.S_h).normalized(),
            (hm3 @ self.P_h).normalized(),
        )
        return res

    def fk_from_live_rig(self, use_world=False):
        """Read current live pose from self.rig (supports both CTRL_<Digit> and raw deform bones)."""
        anat_quats = {}
        for d in ALL_DIGITS:
            qs = []
            for idx, dname in enumerate(self.chain[d], start=1):
                bname, is_ctrl = resolve_digit_bone(self.rig, self.scheme, d, idx, self.side)
                if bname is None:
                    qs.append(Quaternion())
                    continue
                q_loc = get_bone_quat(self.rig.pose.bones[bname])
                qs.append(q_loc if is_ctrl else self.deform_to_anat_quat(dname, q_loc))
            anat_quats[d] = qs
        pb_h = self.rig.pose.bones[self.hand_bone]
        M_h = (self.rig.matrix_world @ pb_h.matrix) if use_world else pb_h.matrix.copy()
        return self.fk_from_anat_quats(anat_quats, hand_matrix=M_h), anat_quats

    # ------------------------------------------------------------------ Sub-Millisecond Capsule Collision Engine
    def check_collisions(self, fk, moving_digit=None, ignore_pairs=None, prop_obbs=None, margin=0.0003):
        """Check all 10 digit-digit capsule pairs + 5 digits vs Palm OBB + optional prop OBBs.
        Returns (worst_overlap_m, hit_dict_or_None).
        hit_dict: {'moving': str, 'blocker': str, 'overlap_mm': float, 'point': Vector, 'hint': str}
        """
        ignore = set(ignore_pairs or ())
        worst = 0.0
        best_hit = None

        def record(ov, d_a, b_name, pt, hint):
            nonlocal worst, best_hit
            if ov > worst:
                worst = ov
                best_hit = {
                    "moving": d_a,
                    "blocker": b_name,
                    "overlap_mm": round(ov * 1000.0, 2),
                    "point": pt.copy(),
                    "hint": hint,
                }

        # 1. All 10 digit-digit pairs
        for i in range(len(ALL_DIGITS)):
            da = ALL_DIGITS[i]
            for j in range(i + 1, len(ALL_DIGITS)):
                db = ALL_DIGITS[j]
                if (da, db) in ignore or (db, da) in ignore:
                    continue
                if moving_digit and moving_digit not in (da, db):
                    continue
                is_adj = abs(i - j) == 1 and da != "thumb"
                segs_a = fk["segments"][da]
                segs_b = fk["segments"][db]
                for ia, (a0, a1, ra, _) in enumerate(segs_a):
                    for ib, (b0, b1, rb, _) in enumerate(segs_b):
                        # Skip shared knuckle web (proximal-proximal of adjacent fingers)
                        if is_adj and ia == 0 and ib == 0:
                            continue
                        # Skip thumb_01 vs index_01 web
                        if da == "thumb" and db == "index" and ia == 0 and ib == 0:
                            continue
                        # Trim ends slightly on proximal bones to avoid knuckle-base false positives
                        sa0 = a0.lerp(a1, 0.22) if ia == 0 else a0
                        sb0 = b0.lerp(b1, 0.22) if ib == 0 else b0
                        pa, pb, dist = seg_seg_closest(sa0, a1, sb0, b1)
                        # Slight radius allowance on tight side-by-side contact
                        ov = (ra + rb - margin) - dist
                        if ov > 0.0:
                            mov = moving_digit or da
                            blk = db if mov == da else da
                            record(
                                ov, mov, blk.capitalize(), (pa + pb) * 0.5,
                                f"BLOCKED: {mov.capitalize()} hit {blk.capitalize()} — move {blk.capitalize()} out of the way to rotate further"
                            )

        # 2. Digits (segments 02 & 03) vs Palm OBB
        pc, paxes, phalf = fk["palm_obb"]
        for d in ALL_DIGITS:
            if moving_digit and moving_digit != d:
                continue
            if (d, "palm") in ignore:
                continue
            segs = fk["segments"][d]
            start_i = 2 if d == "thumb" else 1
            # the box ends at the middle knuckle; ring and pinky knuckles sit further back, so end it at the
            # finger's own knuckle or a flat open hand reads as "Pinky hit Palm skin" (HeckleTheOracle, 13 Dec)
            dc, dhalf = pc, phalf
            if d != "thumb":
                far = min(phalf[0], max(0.01 - phalf[0], (segs[0][0] - pc).dot(paxes[0]) - 0.008))
                dhalf = (0.5 * (far + phalf[0]), phalf[1], phalf[2])
                dc = pc + paxes[0] * (0.5 * (far - phalf[0]))
            for ia in range(start_i, 3):
                a0, a1, ra, _ = segs[ia]
                sd, pt_seg, pt_obb = seg_obb_dist(a0, a1, dc, paxes, dhalf)
                ov = (ra - margin) - sd
                if ov > 0.0:
                    record(
                        ov, d, "Palm", pt_obb,
                        f"BLOCKED: {d.capitalize()} hit Palm skin — max curl depth reached"
                    )

        # 3. Optional Held Prop OBBs (e.g. Matchbox)
        for pname, (oc, oaxes, ohalf) in (prop_obbs or []):
            for d in ALL_DIGITS:
                if moving_digit and moving_digit != d:
                    continue
                if (d, pname) in ignore:
                    continue
                for ia, (a0, a1, ra, _) in enumerate(fk["segments"][d]):
                    sd, pt_seg, pt_obb = seg_obb_dist(a0, a1, oc, oaxes, ohalf)
                    ov = (ra - 0.0012) - sd  # allow up to 1.2 mm soft press on held prop
                    if ov > 0.0:
                        record(
                            ov, d, pname, pt_obb,
                            f"BLOCKED: {d.capitalize()} hit {pname} — move {pname} or uncurl {d.capitalize()}"
                        )

        return worst, best_hit

    # ------------------------------------------------------------------ Fast Depsgraph-Free 5-DOF ThumbSolver
    def solve_thumb_to_target(
        self,
        target_p,
        target_face,
        finger_anat_quats,
        hand_matrix=None,
        ignore_digits=(),
        avoid_palm=True,
        seeds=None,
        iters=55,
    ):
        """Pure-math 5-DOF ThumbSolver (~5 ms): places thumb distal pad skin onto target_p
        with pad normal facing target_face, avoiding capsule overlap with other fingers & palm.
        Returns (best_thumb_params_dict, metrics_dict).
        """
        target_p = Vector(target_p)
        target_face = Vector(target_face).normalized() if target_face is not None else None
        qmap = dict(finger_anat_quats)
        ignore_pairs = {("thumb", d) for d in ignore_digits}
        if not avoid_palm:
            ignore_pairs.add(("thumb", "palm"))

        def eval_x(x):
            qmap["thumb"] = self.thumb_quats_anat(*x)
            fk = self.fk_from_anat_quats(qmap, hand_matrix=hand_matrix)
            p = fk["pad_p"]["thumb"]
            n = fk["pad_n"]["thumb"]
            dist = (p - target_p).length
            # Position error (strong weight; 1 mm = 1.0^2)
            cost = (dist / 0.0025) ** 2
            # Pad normal alignment
            if target_face is not None:
                cost += 8.0 * (1.0 - n.dot(target_face)) ** 2
                if n.dot(target_face) < 0.70:
                    cost += 20.0 * (0.70 - n.dot(target_face)) ** 2
            # Capsule collision penalty against non-ignored digits & palm
            ov, _ = self.check_collisions(fk, moving_digit="thumb", ignore_pairs=ignore_pairs, margin=0.0002)
            if ov > 0.0:
                cost += 120.0 * (ov / 0.002) ** 2
            # Soft aesthetic range preference (stay well inside limits)
            cone = math.hypot(x[0], x[1])
            if cone > 62.0:
                cost += 2.0 * (cone - 62.0) ** 2
            return cost, dist, (n.dot(target_face) if target_face is not None else 1.0), ov

        default_seeds = [
            [0.0, 35.0, 48.0, 10.0, 12.0],
            [12.0, 32.0, 50.0, 16.0, 20.0],
            [-12.0, 38.0, 45.0, 18.0, 22.0],
            [28.0, 28.0, 38.0, 22.0, 24.0],
            [20.0, 24.0, 16.0, 16.0, 12.0],
            [36.0, 28.0, 44.0, 34.0, 44.0],
            [20.0, -15.0, 26.0, 14.0, 14.0],
            [10.0, 8.0, 12.0, 10.0, 8.0],
        ]
        bounds = [(-60.0, 64.0), (-60.0, 64.0), (-9.5, 54.5), (0.5, 54.5), (0.5, 74.5)]
        best = None
        for s0 in (seeds or default_seeds):
            x = [clamp(s0[i], bounds[i][0], bounds[i][1]) for i in range(5)]
            c, dist, dot_v, ov = eval_x(x)
            step = 10.0
            for _ in range(iters):
                improved = False
                for i in range(5):
                    for sgn in (1.0, -1.0):
                        y = list(x)
                        y[i] = clamp(y[i] + sgn * step, bounds[i][0], bounds[i][1])
                        # Keep CMC inside 64.5 deg cone
                        cone = math.hypot(y[0], y[1])
                        if cone > 64.5:
                            sc = 64.5 / cone
                            y[0] *= sc
                            y[1] *= sc
                        cy, dy, doty, ovy = eval_x(y)
                        if cy < c - 1e-6:
                            x, c, dist, dot_v, ov = y, cy, dy, doty, ovy
                            improved = True
                if not improved:
                    step *= 0.5
                    if step < 0.25:
                        break
            if best is None or c < best[0]:
                best = (c, x, dist, dot_v, ov)

        _, bx, bdist, bdot, bov = best
        params = {
            "palmar_abd": round(bx[0], 2),
            "opp_adduct": round(bx[1], 2),
            "pronation_roll": round(bx[2], 2),
            "mcp": round(bx[3], 2),
            "ip": round(bx[4], 2),
        }
        metrics = {
            "gap_mm": round(bdist * 1000.0, 2),
            "facing_dot": round(bdot, 3),
            "capsule_ovlp_mm": round(bov * 1000.0, 2),
        }
        return params, metrics

    # ------------------------------------------------------------------ Lossless Pose Capture & ROM Verifier
    def capture_pose_from_rig(self):
        """Extract handedness-invariant v3 pose dict from current live rig pose."""
        _, anat_quats = self.fk_from_live_rig(use_world=False)
        fingers_out = {}
        for f in FINGERS:
            q1, q2, q3 = anat_quats[f]
            r_mcp, r_pip, r_dip = self.rest_bend[f]
            # Extract spread & mcp from q1 in anatomical frame
            b0 = self.chain[f][0]
            z0_w = self.rest_world_pad[b0]
            y0_w = self.rest_dir_arm[b0]
            sz = 1.0 if (z0_w.cross(y0_w)).dot(self.S_arm) >= 0.0 else -1.0
            e1 = q1.to_euler("YXZ")   # the writer builds Rz @ Rx @ Ry (2.3.6)
            delta_a = math.degrees(e1.z) * sz
            mcp = r_mcp + math.degrees(e1.x)
            pip = r_pip + math.degrees(q2.to_euler("XYZ").x)
            dip = r_dip + math.degrees(q3.to_euler("XYZ").x)
            spread_closed = (self.rest_alpha[f] + delta_a) - self.closed_alpha[f]
            fingers_out[f] = {
                "spread": round(spread_closed, 2),
                "mcp": round(mcp, 2),
                "pip": round(pip, 2),
                "dip": round(dip, 2),
            }

        qt0, qt1, qt2 = anat_quats["thumb"]
        q_sw, roll_rad = swing_twist_y(qt0)
        e_sw = q_sw.to_euler("XZY")
        thumb_out = {
            "palmar_abd": round(math.degrees(e_sw.x), 2),
            "opp_adduct": round(math.degrees(e_sw.z) * self.sign_across, 2),
            "pronation_roll": round(math.degrees(roll_rad) * self.sign_pron, 2),
            "mcp": round(math.degrees(qt1.to_euler("XYZ").x), 2),
            "ip": round(math.degrees(qt2.to_euler("XYZ").x), 2),
        }
        return {"spread_ref": "closed", "fingers": fingers_out, "thumb": thumb_out}

    def pose_dict_to_anat_quats(self, pose_dict, rig_tag=None):
        """Convert v3 (or legacy v2) preset dict into {digit: [q1, q2, q3]} in anatomical space."""
        # Prefer exact rig_solved override if present for this rig & side
        src = pose_dict
        if rig_tag and "rig_solved" in pose_dict:
            rs = pose_dict["rig_solved"].get(rig_tag, {}).get(self.side)
            if rs:
                src = rs

        spread_ref = src.get("spread_ref", pose_dict.get("spread_ref", "closed"))
        fdict = src.get("fingers", pose_dict.get("fingers"))
        tdict = src.get("thumb", pose_dict.get("thumb", {}))

        quats = {}
        for f in FINGERS:
            fd = (fdict or pose_dict).get(f, {})
            quats[f] = self.finger_quats_anat(
                f,
                fd.get("spread", 0.0),
                fd.get("mcp", 0.0),
                fd.get("pip", 0.0),
                fd.get("dip", 0.0),
                spread_ref=spread_ref,
            )

        if "palmar_abd" in tdict:
            quats["thumb"] = self.thumb_quats_anat(
                tdict.get("palmar_abd", 0.0),
                tdict.get("opp_adduct", 0.0),
                tdict.get("pronation_roll", 0.0),
                tdict.get("mcp", 0.0),
                tdict.get("ip", 0.0),
            )
        else:
            # Legacy v2 fallback
            cmc = tdict.get("cmc", [0.0, 0.0, 0.0])
            quats["thumb"] = self.thumb_quats_anat(cmc[0], cmc[2], cmc[1], tdict.get("mcp", 0.0), tdict.get("ip", 0.0))
        return quats

    def measure_rom_violations(self, eps=0.8):
        """Audit live rig pose against AAOS limits (hand_limits.py). Returns list of violation strings."""
        violations = []
        _, anat_quats = self.fk_from_live_rig(use_world=False)
        for f in FINGERS:
            q1, q2, q3 = anat_quats[f]
            r_mcp, r_pip, r_dip = self.rest_bend[f]
            q_sw1, tw1 = swing_twist_y(q1)
            e1 = q_sw1.to_euler("ZXY")
            mcp = r_mcp + math.degrees(e1.x)
            mlim = LIMITS["MCP_PINKY"] if f == "pinky" else LIMITS["MCP"]
            if not (mlim[0] - eps <= mcp <= mlim[1] + eps):
                violations.append(f"{f}_{self.side} MCP {mcp:.1f}")
            # axial: only the coupled rotation for this flexion, within the free tolerance
            tw = math.degrees(tw1) * self.axial_sign
            if abs(tw - axial_coupled(f, mcp)) > LIMITS["TWIST"] + eps:
                violations.append(f"{f}_{self.side} MCP twist {tw:.1f} (coupled {axial_coupled(f, mcp):.1f})")
            # abduction from the neutral parallel ray, narrowing with flexion (no more >70 deg skip)
            ray_a = self.rest_alpha[f] + math.degrees(e1.z) * (1.0 if self._spread_sign(f) > 0 else -1.0)
            ab = ray_a - self.closed_alpha[f]
            if abs(ab) > spread_limit(max(0.0, mcp)) + 1.5 + eps:
                violations.append(f"{f}_{self.side} spread {ab:.1f} at MCP {mcp:.0f} (max {spread_limit(max(0.0, mcp)):.1f})")
            for jname, qj, rj, lim in (("PIP", q2, r_pip, LIMITS["PIP"]), ("DIP", q3, r_dip, LIMITS["DIP"])):
                ej = qj.to_euler("XYZ")
                ang = rj + math.degrees(ej.x)
                if not (lim[0] - eps <= ang <= lim[1] + eps):
                    violations.append(f"{f}_{self.side} {jname} {ang:.1f}")
                if abs(math.degrees(ej.y)) > 1.5 or abs(math.degrees(ej.z)) > 1.5:
                    violations.append(f"{f}_{self.side} {jname} off-hinge ({math.degrees(ej.y):.1f},{math.degrees(ej.z):.1f})")

        qt0, qt1, qt2 = anat_quats["thumb"]
        q_sw, roll_rad = swing_twist_y(qt0)
        y_rot = q_sw @ Vector((0, 1, 0))
        cone = math.degrees(Vector((0, 1, 0)).angle(y_rot))
        roll = math.degrees(roll_rad) * self.sign_pron
        if cone > LIMITS["THUMB_CONE"] + eps:
            violations.append(f"thumb_{self.side} CMC cone {cone:.1f}")
        if not (LIMITS["THUMB_ROLL"][0] - eps <= roll <= LIMITS["THUMB_ROLL"][1] + eps):
            violations.append(f"thumb_{self.side} CMC roll {roll:.1f}")
        for jname, qj, lim in (("MCP", qt1, LIMITS["THUMB_MCP"]), ("IP", qt2, LIMITS["THUMB_IP"])):
            ej = qj.to_euler("XYZ")
            ang = math.degrees(ej.x)
            if not (lim[0] - eps <= ang <= lim[1] + eps):
                violations.append(f"thumb_{self.side} {jname} {ang:.1f}")
            if abs(math.degrees(ej.y)) > 1.5 or abs(math.degrees(ej.z)) > 1.5:
                violations.append(f"thumb_{self.side} {jname} off-hinge ({math.degrees(ej.y):.1f},{math.degrees(ej.z):.1f})")
        return violations


THUMB_CMC_REF_S, THUMB_CMC_REF_P = 0.92, 0.38   # CMC (thumb_01) pad reference in the palm frame (pre-2.1.0 value)
THUMB_TARGET_PALMAR_M = 0.025  # the thumb pad faces a point this far in front of the index knuckle (palm side)
NEUTRAL_GAP_M = 0.003   # skin clearance between neighbouring straight fingers on their neutral rays


def thumb_pad_dir(seg_mid, yw, target):
    """Volar pad normal for one thumb segment: toward the front of the index knuckle, square to the bone.

    Shared by HandModel and fp_rig_builder so the control's hinge and the solver's hinge are the same axis."""
    t = target - seg_mid
    z = t - yw * t.dot(yw)
    return z.normalized() if z.length > 1e-6 else Vector((0.0, 0.0, 1.0))


# Arm joint limits (degrees). 2.3.3: per axis, read from _shared/JointROM/joint_rom.json "body" (wrist, elbow, forearm;
# AAOS sources there) by _load_joint_rom; these typed values are the same numbers, used only when the table is missing.
# The wrist is no longer one 70 cone: flexion 85, extension 75, radial 25, ulnar 35 (a 65 deg kink toward the thumb
# passed the cone). The elbow is signed: flexion 150, hyperextension 5 (a backward bend passed the unsigned check).
ROM_V2 = os.environ.get("FPHS_ROM") == "v2"   # games made after the person verified ROM v2 set FPHS_ROM=v2
ARM_LIMITS_V1 = {"WRIST_SWING": 70.0, "WRIST_TWIST": 35.0, "ELBOW_BEND": 145.0, "ELBOW_TWIST": 20.0, "FOREARM_ROLL": 60.0, "FOREARM_PRONATION": 80.0}
ARM_LIMITS = {"WRIST_FLEX": 85.0, "WRIST_EXT": 75.0, "WRIST_RAD": 25.0, "WRIST_ULN": 35.0,
              "WRIST_TWIST": 35.0, "ELBOW_BEND": 155.0, "ELBOW_HYPEREXT": 10.0, "ELBOW_TWIST": 20.0, "FOREARM_ROLL": 60.0,
              # 2.3.0 patch (17 Dec): pronation/supination measured from the ANATOMICAL neutral (thumb up, palm to the thigh), not from
              # the bind pose; human range 80 each way (AAOS), hard stop 85. FOREARM_ROLL stays the twist-bone wrist skin cap.
              "FOREARM_PRONATION": 95.0}
if not ROM_V2:
    ARM_LIMITS.update(ARM_LIMITS_V1)
_load_joint_rom()
ANAT_ROLL_MIN_BEND = 15.0   # below this elbow bend the neutral thumb direction is not defined: anatomical roll unmeasured
_ARM_WORDS = ("lowerarm", "forearm", "fore_arm", "elbow")
_UPPER_WORDS = ("upperarm", "upper_arm", "shoulder", "arm")


def _arm_chain(rig, hand_bone):
    """(lowerarm, upperarm) bone names found by walking up from the hand; None if not an arm chain."""
    b = rig.data.bones.get(hand_bone)
    lower = upper = None
    while b is not None and b.parent is not None:
        b = b.parent
        n = b.name.lower()
        if "twist" in n:
            continue
        if lower is None and any(w in n for w in _ARM_WORDS):
            lower = b.name
            continue
        if lower is not None and any(w in n for w in _UPPER_WORDS):
            upper = b.name
            break
    return lower, upper


def _rel_delta(rig, child, parent):
    """Rotation of child relative to parent, measured against the rest pose (bone Y = along the bone)."""
    pc, pp = rig.pose.bones[child], rig.pose.bones[parent]
    rc, rp = rig.data.bones[child], rig.data.bones[parent]
    rel_pose = (pp.matrix.to_quaternion().inverted() @ pc.matrix.to_quaternion())
    rel_rest = (rp.matrix_local.to_quaternion().inverted() @ rc.matrix_local.to_quaternion())
    q = rel_rest.inverted() @ rel_pose
    if q.w < 0.0:                      # sign-safe: never read a 360 degree wrap
        q.negate()
    return q


def _mesh_uses_twist_bones(mesh_obj, lower, side):
    """True only if mesh_obj has vertices meaningfully weighted (>0.1) to a forearm twist bone on `side`."""
    if mesh_obj is None or not hasattr(mesh_obj, "vertex_groups"):
        return True  # fallback when caller has no mesh
    pref = lower.lower().split("_")[0]
    tw_idxs = {
        vg.index for vg in mesh_obj.vertex_groups
        if ("twist" in vg.name.lower()) and (pref in vg.name.lower()) and vg.name.lower().endswith("_" + side)
    }
    if not tw_idxs:
        return False
    for v in mesh_obj.data.vertices:
        for g in v.groups:
            if g.group in tw_idxs and g.weight > 0.1:
                return True
    return False


def _rom_couplings():
    """joint_rom.json couplings (ROM v2), {} if the file is missing."""
    import json, os
    p = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "_shared", "JointROM", "joint_rom.json")
    try:
        return json.load(open(p, encoding="utf-8")).get("couplings", {})
    except Exception:
        return {}


def measure_arm_violations(rig, side, hand_bone, eps=1.0, mesh_obj=None):
    """Wrist and elbow range-of-motion audit on the live pose. Strings end with the angle in degrees."""
    out = []
    lower, upper = _arm_chain(rig, hand_bone)
    if lower is None:
        return out
    q_w = _rel_delta(rig, hand_bone, lower)
    sw_w, tw_w = swing_twist_y(q_w)
    wrist_twist = math.degrees(tw_w)
    wa = wrist_axes_deg(rig, hand_bone, lower) if ROM_V2 else None
    if not ROM_V2:
        ws = math.degrees(Vector((0, 1, 0)).angle(sw_w @ Vector((0, 1, 0))))
        if ws > ARM_LIMITS["WRIST_SWING"] + eps:
            out.append(f"wrist_{side} bend {ws:.1f}")
    if wa is not None:
        flex, dev = wa
        lim_s = ARM_LIMITS["WRIST_FLEX"] if flex >= 0 else ARM_LIMITS["WRIST_EXT"]
        lim_l = ARM_LIMITS["WRIST_RAD"] if dev >= 0 else ARM_LIMITS["WRIST_ULN"]
        if math.hypot(flex / lim_s, dev / lim_l) > 1.0 + eps / max(lim_s, lim_l):
            if abs(flex) / lim_s >= abs(dev) / lim_l:
                out.append(f"wrist_{side} {'flex' if flex >= 0 else 'ext'} {abs(flex):.1f}")
            else:
                out.append(f"wrist_{side} {'radial' if dev >= 0 else 'ulnar'} {abs(dev):.1f}")
        # 2.4.0 ROM v2 coupling (joint_rom.json "wrist_flexion_vs_grip", tenodesis): a wrist flexed past ~40 deg
        # cannot hold a closed fist; the fingers open. Judged per finger as MCP + PIP bend.
        cp = _rom_couplings().get("wrist_flexion_vs_grip", {}).get("params")
        if cp and flex > cp["wrist_flex_above"] + eps:
            for root in [c for c in rig.data.bones[hand_bone].children if "thumb" not in c.name.lower()]:
                ch = [root] + ([root.children[0]] if root.children else [])
                if len(ch) < 2 or not ch[1].children:
                    continue
                b1, b2, b3 = ch[0].name, ch[1].name, ch[1].children[0].name
                tot = sum(math.degrees(Vector((0, 1, 0)).angle(swing_twist_y(_rel_delta(rig, c, par))[0] @ Vector((0, 1, 0))))
                          for c, par in ((b1, hand_bone), (b2, b1)))
                if tot > cp["finger_sum_max"] + eps:
                    out.append(f"grip_{side} {root.name} curl {tot:.1f} with wrist flexed {flex:.0f} (tenodesis)")
    # With forearm twist bones (lowerarm_twist_*), the hand's roll against the lowerarm is pronation/supination spread
    # along the forearm, not a wrist twist: cap it at the forearm-roll total ONLY when the skinned mesh actually uses
    # those twist bones (2.2.9: un-weighted twist bones candy-wrappered RopeExample's right wrist at 76.7 deg).
    has_twist = any(("twist" in b.name.lower()) and (lower.lower().split("_")[0] in b.name.lower())
                    and b.name.lower().endswith("_" + side) for b in rig.data.bones)
    twist_active = has_twist and _mesh_uses_twist_bones(mesh_obj, lower, side)
    twist_cap = ARM_LIMITS["FOREARM_ROLL"] if twist_active else ARM_LIMITS["WRIST_TWIST"]
    if abs(wrist_twist) > twist_cap + eps:
        out.append(f"wrist_{side} roll {wrist_twist:.1f}")
    if upper is not None:
        q_e = _rel_delta(rig, lower, upper)
        sw_e, tw_e = swing_twist_y(q_e)
        elbow_bend = math.degrees(Vector((0, 1, 0)).angle(sw_e @ Vector((0, 1, 0))))
        elbow_twist = math.degrees(tw_e)
        sb = elbow_signed_bend_deg(rig, lower, upper) if ROM_V2 else None
        if sb is not None:
            elbow_bend = sb
        if elbow_bend > ARM_LIMITS["ELBOW_BEND"] + eps:
            out.append(f"elbow_{side} bend {elbow_bend:.1f}")
        if ROM_V2 and elbow_bend < -ARM_LIMITS["ELBOW_HYPEREXT"] - eps:
            out.append(f"elbow_{side} hyperext {-elbow_bend:.1f}")
        if abs(elbow_twist) > ARM_LIMITS["ELBOW_TWIST"] + eps:
            out.append(f"elbow_{side} twist {elbow_twist:.1f}")
        # 2.3.0 patch (17 Dec): the total roll is judged from the anatomical neutral, never the bind pose. On a T-pose palms-down rig
        # (Quaternius UBC) the bind-relative sum read +-85 at the builder's default pose, so the gate only refused roll
        # that grew past that, and a 170 deg palm flip passed (CopperShutter, 17 Dec).
        roll = forearm_roll_deg(rig, hand_bone)
        if roll is not None and abs(roll) > ARM_LIMITS["FOREARM_PRONATION"] + eps:
            out.append(f"forearm_{side} roll {roll:.1f}")
        # 2.3.5 ROM v2 coupling "wrist_ext_vs_elbow_fingers": straight elbow + closed fingers -> wrist extension <= 60
        cp = _rom_couplings().get("wrist_ext_vs_elbow_fingers", {}).get("params")
        if cp and wa is not None and -wa[0] > cp["wrist_ext_max"] + eps and abs(elbow_bend) < cp["elbow_straight_below"]:
            curls = _finger_curls(rig, hand_bone)
            if curls and max(curls) > cp["finger_sum_above"]:
                out.append(f"wrist_{side} ext {-wa[0]:.1f} with elbow straight and fingers closed (limit {cp['wrist_ext_max']})")
    return out


def _finger_curls(rig, hand_bone):
    """MCP + PIP bend (deg) of each non-thumb finger."""
    out = []
    for root in [c for c in rig.data.bones[hand_bone].children if "thumb" not in c.name.lower()]:
        if not root.children:
            continue
        b1, b2 = root.name, root.children[0].name
        out.append(sum(math.degrees(Vector((0, 1, 0)).angle(swing_twist_y(_rel_delta(rig, c, par))[0] @ Vector((0, 1, 0))))
                       for c, par in ((b1, hand_bone), (b2, b1))))
    return out


def _rest_dir(rig, a, b):
    return (rig.data.bones[b].head_local - rig.data.bones[a].head_local).normalized()


def _hand_rest_frame(rig, hand_bone):
    """(along, radial, palmar) of the hand at rest in armature space, or None. along: wrist to the MCP centre;
    radial: pinky MCP to index MCP; palmar: the side the fingers curl to (thumb side as fallback)."""
    hb = rig.data.bones[hand_bone]
    kids = {}
    for c in hb.children_recursive:
        n = c.name.lower()
        for f, words in (("index", ("index",)), ("middle", ("middle",)), ("ring", ("ring",)), ("pinky", ("pinky", "little")), ("thumb", ("thumb",))):
            if any(w in n for w in words) and "meta" not in n:
                kids.setdefault(f, []).append(c)
    for f in kids:
        kids[f].sort(key=lambda b: len(b.parent_recursive))
    if "index" not in kids or ("pinky" not in kids and "ring" not in kids):
        return None
    mcps = [kids[f][0].head_local for f in ("index", "middle", "ring", "pinky") if f in kids]
    along = (sum(mcps, Vector()) / len(mcps) - hb.head_local).normalized()
    rad = kids["index"][0].head_local - kids.get("pinky", kids.get("ring"))[0].head_local
    rad = (rad - along * rad.dot(along)).normalized()
    palm = along.cross(rad)
    curl = Vector()
    for f in ("index", "middle", "ring", "pinky"):
        c = kids.get(f, [])
        if len(c) >= 3:
            curl += (c[2].head_local - c[1].head_local).normalized() - (c[1].head_local - c[0].head_local).normalized()
    if curl.length < 0.05 and "thumb" in kids:
        curl = kids["thumb"][-1].head_local - kids["index"][0].head_local
        curl -= rad * curl.dot(rad) + along * curl.dot(along)
    if curl.dot(palm) < 0:
        palm = -palm
    return along, rad, palm.normalized()


def wrist_axes_deg(rig, hand_bone, lower):
    """(flexion +/extension -, radial +/ulnar -) of the wrist in degrees, measured in the forearm's frame against the
    rest pose: the hand's long axis split along the palm normal and the radial direction. None if no finger bones."""
    fr = _hand_rest_frame(rig, hand_bone)
    if fr is None:
        return None
    along, rad, palm = fr
    P, D = rig.pose.bones, rig.data.bones
    # rest-to-pose of the forearm, applied to the rest frame, gives the neutral as the forearm stands now
    Ml = P[lower].matrix.to_3x3() @ D[lower].matrix_local.to_3x3().inverted()
    Mh = P[hand_bone].matrix.to_3x3() @ D[hand_bone].matrix_local.to_3x3().inverted()
    n0, r0, p0 = (Ml @ along).normalized(), (Ml @ rad).normalized(), (Ml @ palm).normalized()
    now = (Mh @ along).normalized()
    c = max(-1.0, min(1.0, n0.dot(now)))
    s = math.degrees(math.acos(c))
    pdir = now - n0 * c
    if pdir.length < 1e-9:
        return 0.0, 0.0
    pdir.normalize()
    return s * pdir.dot(p0), s * pdir.dot(r0)


def elbow_signed_bend_deg(rig, lower, upper):
    """Elbow bend in degrees, + = flexion, - = hyperextension, about the rest hinge (the plane of the arm's rest bend,
    else the axis the forearm's own curl favours). None when the rest arm is straight and the hinge is unknown."""
    P, D = rig.pose.bones, rig.data.bones
    u0 = (D[upper].tail_local - D[upper].head_local).normalized()
    l0 = (D[lower].tail_local - D[lower].head_local).normalized()
    hinge = u0.cross(l0)
    if hinge.length < 0.02:   # straight rest arm: take the hinge from the forearm bone's own X (UE / Blender rigs bend about it)
        hinge = D[lower].matrix_local.to_3x3() @ Vector((1, 0, 0))
        hinge -= u0 * hinge.dot(u0)
        if hinge.length < 1e-6:
            return None
    hinge.normalize()
    rest_b = math.degrees(math.atan2(u0.cross(l0).dot(hinge), u0.dot(l0)))
    Mu = P[upper].matrix.to_3x3() @ D[upper].matrix_local.to_3x3().inverted()
    u = (P[upper].tail - P[upper].head).normalized(); l = (P[lower].tail - P[lower].head).normalized()
    h = (Mu @ hinge).normalized()
    b = math.degrees(math.atan2(u.cross(l).dot(h), u.dot(l)))
    # a rest arm that bends the negative way round flips the sign convention
    if rest_b < -1.0:
        b = -b
    return b


def _side_of_hand(rig, hand_bone):
    try:
        sc = detect_scheme(rig)
        for s_ in ("l", "r"):
            if sc and sc["hand"](s_) == hand_bone:
                return s_
    except Exception:
        pass
    n = hand_bone.lower()
    if n.endswith(("_l", ".l", "-l")) or "left" in n:
        return "l"
    if n.endswith(("_r", ".r", "-r")) or "right" in n:
        return "r"
    return None


def forearm_roll_deg(rig, hand_bone):
    """2.3.0 patch (17 Dec): forearm roll measured from the ANATOMICAL neutral, in signed degrees: 0 = thumb toward the shoulder side
    of the forearm (thumb up, palm facing the thigh with the elbow bent), + = pronation (thumb turns toward the body,
    palm down), - = supination (palm up). Built only from joint positions (shoulder, elbow, wrist, index and pinky
    knuckles), so it does not depend on the rig's bind pose or bone axes. None when the arm or hand is not found or the
    elbow is bent less than ANAT_ROLL_MIN_BEND (the neutral is not defined on a straight arm)."""
    lower, upper = _arm_chain(rig, hand_bone)
    side = _side_of_hand(rig, hand_bone)
    if lower is None or upper is None or side is None:
        return None
    try:
        m = get_hand_model(rig, side)
        i1, p1 = m.chain["index"][0], m.chain["pinky"][0]
    except Exception:
        return None
    pb = rig.pose.bones
    if any(b not in pb for b in (upper, lower, hand_bone, i1, p1)):
        return None
    W = rig.matrix_world
    other = "r" if side == "l" else "l"
    centre = None
    try:
        o_upper = _arm_chain(rig, get_hand_model(rig, other).hand_bone)[1]
        if o_upper and o_upper in pb:
            centre = W @ pb[o_upper].head
    except Exception:
        centre = None
    if centre is None:
        centre = W.translation.copy()
    return anatomical_roll_from_points(W @ pb[upper].head, W @ pb[lower].head, W @ pb[hand_bone].head,
                                       W @ pb[i1].head, W @ pb[p1].head, centre)


def anatomical_roll_from_points(sh, el, wr, index_knuckle, pinky_knuckle, centre):
    """Pure geometry behind forearm_roll_deg (world points): shoulder, elbow, wrist, index and pinky knuckles and a point
    on the body's midline (the other shoulder). Signed degrees from thumb-up neutral, + = pronation; None if undefined."""
    sh, el, wr = Vector(sh), Vector(el), Vector(wr)
    f = wr - el
    up = el - sh
    if f.length < 1e-6 or up.length < 1e-6:
        return None
    f = f.normalized()
    if math.degrees(up.normalized().angle(f)) < ANAT_ROLL_MIN_BEND:
        return None
    t0 = -up
    t0 = t0 - f * t0.dot(f)                       # neutral thumb direction: toward the shoulder, across the forearm
    if t0.length < 1e-6:
        return None
    t0.normalize()
    r = Vector(index_knuckle) - Vector(pinky_knuckle)   # radial (thumb-side) direction of the hand
    r = r - f * r.dot(f)
    if r.length < 1e-6:
        return None
    r.normalize()
    med = Vector(centre) - sh                     # medial: toward the body's midline
    med = med - f * med.dot(f) - t0 * med.dot(t0)
    if med.length < 1e-6:
        med = f.cross(t0)
    med.normalize()
    return math.degrees(math.atan2(r.dot(med), r.dot(t0)))


def forearm_twist_bind_deg(rig, hand_bone):
    """2.3.0 measure, kept for reports: total twist along the forearm against the BIND pose (hand vs lowerarm twist +
    lowerarm vs upperarm twist), signed degrees. Skin wrapping depends on this; anatomy does not."""
    lower, upper = _arm_chain(rig, hand_bone)
    if lower is None or upper is None:
        return None
    _, tw_w = swing_twist_y(_rel_delta(rig, hand_bone, lower))
    _, tw_e = swing_twist_y(_rel_delta(rig, lower, upper))
    return math.degrees(tw_w) + math.degrees(tw_e)


def wrist_bend_world_deg(rig, hand_bone, hand_forward_w):
    """2.3.0: angle between the forearm (lowerarm head -> hand head) and the hand's forward axis, degrees; the same
    measure tactile_physics fails as WRIST BEND. None when the arm chain is not found."""
    lower, _ = _arm_chain(rig, hand_bone)
    if lower is None or lower not in rig.pose.bones or hand_bone not in rig.pose.bones:
        return None
    W = rig.matrix_world
    fa = ((W @ rig.pose.bones[hand_bone].head) - (W @ rig.pose.bones[lower].head)).normalized()
    return math.degrees(math.acos(clamp(fa.dot(hand_forward_w.normalized()), -1.0, 1.0))), fa


def measure_joint_distance_violations(rig, side):
    """2.2.9: Audit parent->child joint distances, bone length stretch/squash, non-unit scale, and adjacent MCP spacing
    against rest pose. Returns list of violation strings ending with the numeric excess (mm or %)."""
    import grip_limits as gl
    out = []
    try:
        m = get_hand_model(rig, side)
    except Exception:
        return out
    hand_b = m.hand_bone
    lower, upper = _arm_chain(rig, hand_b)
    W = rig.matrix_world
    w_scale = max(1e-6, W.to_scale().length / math.sqrt(3.0))

    # Collect arm + hand + digit deform bones on this side
    bones_to_check = []
    for bn in (upper, lower, hand_b):
        if bn and bn in rig.pose.bones:
            bones_to_check.append(bn)
    for d in ALL_DIGITS:
        for bn in m.chain.get(d, []):
            if bn in rig.pose.bones:
                bones_to_check.append(bn)

    seen = set()
    for bn in bones_to_check:
        if bn in seen:
            continue
        seen.add(bn)
        pb = rig.pose.bones[bn]
        eb = rig.data.bones[bn]
        # 1. Non-unit bone scale
        sc = pb.matrix.to_scale()
        max_sc_err = max(abs(sc.x - 1.0), abs(sc.y - 1.0), abs(sc.z - 1.0))
        if max_sc_err > gl.BONE_SCALE_TOL:
            out.append(f"{bn} scale_err {max_sc_err * 100.0:.1f}")
        # 2. Bone length stretch / squash
        rest_len = eb.length * w_scale
        posed_len = ((W @ pb.tail) - (W @ pb.head)).length
        if rest_len > 1e-4:
            len_pct = abs(posed_len - rest_len) / rest_len * 100.0
            if len_pct > gl.BONE_STRETCH_MAX_PCT:
                out.append(f"{bn} stretch_pct {len_pct:.1f}")
        # 3. Parent->child head distance & parent-tail->child-head separation
        if pb.parent is not None:
            ep = rig.data.bones[pb.parent.name]
            pp = pb.parent
            r_hd = (eb.head_local - ep.head_local).length * w_scale
            p_hd = ((W @ pb.head) - (W @ pp.head)).length
            drift_mm = abs(p_hd - r_hd) * 1000.0
            tol_mm = max(gl.JOINT_DRIFT_MAX_MM, r_hd * 1000.0 * (gl.JOINT_DRIFT_MAX_PCT / 100.0))
            if drift_mm > tol_mm:
                out.append(f"{bn} joint_dist_mm {drift_mm:.1f}")
            r_gap = (eb.head_local - ep.tail_local).length * w_scale
            p_gap = ((W @ pb.head) - (W @ pp.tail)).length
            gap_drift_mm = abs(p_gap - r_gap) * 1000.0
            gap_tol_mm = max(gl.JOINT_DRIFT_MAX_MM, r_gap * 1000.0 * (gl.JOINT_DRIFT_MAX_PCT / 100.0))
            if gap_drift_mm > gap_tol_mm:
                out.append(f"{bn} joint_gap_mm {gap_drift_mm:.1f}")

    # 4. Adjacent MCP knuckle spacing (index<->middle, middle<->ring, ring<->pinky)
    mcps = [m.chain[f][0] for f in FINGERS if m.chain.get(f) and m.chain[f][0] in rig.pose.bones]
    for a, b in zip(mcps, mcps[1:]):
        r_d = (rig.data.bones[a].head_local - rig.data.bones[b].head_local).length * w_scale
        p_d = ((W @ rig.pose.bones[a].head) - (W @ rig.pose.bones[b].head)).length
        drift_mm = abs(p_d - r_d) * 1000.0
        tol_mm = max(gl.JOINT_DRIFT_MAX_MM, r_d * 1000.0 * (gl.JOINT_DRIFT_MAX_PCT / 100.0))
        if drift_mm > tol_mm:
            out.append(f"{a}_{b} mcp_dist_mm {drift_mm:.1f}")
    return out


# Simple cache per (rig.name, side)
_MODEL_CACHE = {}


def get_hand_model(rig, side, force_rebuild=False):
    key = (rig.name, side, len(rig.data.bones))
    m = _MODEL_CACHE.get(key)
    if force_rebuild or m is None:
        m = HandModel(rig, side)
        _MODEL_CACHE[key] = m
    else:
        # Refresh live Blender Object pointer so Ctrl+Z Undo/Redo never leaves a stale StructRNA!
        m.rig = rig
    return m


def clear_model_cache():
    _MODEL_CACHE.clear()
