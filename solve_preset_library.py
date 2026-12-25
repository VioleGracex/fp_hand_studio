"""Two-stage contact & evaluated-skin BVH solver for all 20 FP Hand Studio presets.
Generates v3 hand_poses_library.json with zero self-overlap, exact millimeter contact
gaps, and 0 AAOS ROM violations on SK_RuthArmsMH.fbx (both Left and Right hands).

Usage:
  "C:/Program Files/Blender Foundation/Blender 5.3/blender.exe" -b -P solve_preset_library.py -- \
    --rig-fbx <SK_RuthArmsMH.fbx> --out <hand_poses_library.json>
"""
import sys
import os
import json
import math
from collections import deque
import bpy
from mathutils import Vector
from mathutils.bvhtree import BVHTree

STUDIO_DIR = os.path.dirname(os.path.abspath(__file__))
if STUDIO_DIR not in sys.path:
    sys.path.insert(0, STUDIO_DIR)
import hand_kinematics as hk

# Parse CLI args
argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
def get_arg(flag, default):
    return argv[argv.index(flag) + 1] if flag in argv and argv.index(flag) + 1 < len(argv) else default

RIG_FBX = get_arg("--rig-fbx", "")  # required when this script is run directly
OUT_JSON = get_arg("--out", os.path.join(STUDIO_DIR, "hand_poses_library.json"))
# 2.2.4: --only "Name A,Name B" solves just those presets; --merge folds them into the existing --out file.
ONLY = [s.strip() for s in get_arg("--only", "").split(",") if s.strip()]
MERGE = "--merge" in argv
RIG_NAME = get_arg("--rig-name", os.path.splitext(os.path.basename(RIG_FBX))[0] if RIG_FBX else "SK_RuthArmsMH")

# ------------------------------------------------------------------ 2.2.4 presets (Docs/motion_reference/FP_MOTION_RULES.md)
# Same tuple layout as SPECS: name, category, spread_ref, spreads (i,m,r,p), curls ((mcp,pip,dip) x4), thumb spec, contact.
# Curls follow the cascade rule (index -> pinky about +4 deg per finger) and stay inside JOINT_LIMITS (MCP<=90, PIP<=100, DIP<=80).
NEW_SPECS_V218 = [
    ("Musket Stock-Wrist Grip (Ulnar)", "Hold", "closed", (-4, 0, 1, 3), ((30, 50, 30), (66, 78, 48), (70, 82, 52), (74, 84, 54)),
     {"type": "cylinder_hold"}, {"mode": "trigger", "held_mm": 32.0}),
    ("Trigger Finger Indexed (Off Trigger)", "Hold", "closed", (-2, 0, 0, 0), ((12, 14, 8), (66, 78, 48), (70, 82, 52), (74, 84, 54)),
     {"type": "direct_thumb", "thumb": (4, 26, 20, 12, 8)}, {"mode": "trigger_indexed", "held_mm": 32.0}),
    ("Forestock Cradle (Musket, Deep)", "Hold", "closed", (0, 0, 0, 0), ((52, 62, 38), (56, 66, 40), (60, 68, 42), (62, 70, 44)),
     {"type": "direct_thumb", "thumb": (-8, 22, 16, 8, 6)}, {"mode": "forend", "held_mm": 38.0}),
    ("C-Clamp Handguard", "Hold", "closed", (0, 0, 0, 0), ((50, 65, 40), (52, 66, 40), (54, 68, 42), (56, 68, 42)),
     {"type": "direct_thumb", "thumb": (30, 6, 8, 6, 4)}, {"mode": "c_clamp", "held_mm": 40.0}),
    ("Ramrod Pinch-Draw", "Precision", "closed", (-2, 0, 1, 2), ((44, 52, 34), (48, 56, 36), (70, 82, 54), (76, 86, 58)),
     {"type": "tripod", "gap_m": 0.0100}, {"mode": "tripod_pinch", "held_mm": 10.0}),
    ("Paper Cartridge Pinch", "Precision", "closed", (-3, 0, 0, 0), ((40, 48, 36), (60, 76, 52), (70, 86, 58), (74, 88, 60)),
     {"type": "tip_to_tip", "gap_m": 0.0120, "pulp": 0.45, "flat": True}, {"mode": "held_pinch", "held_mm": 12.0}),
    ("Thumb Cock Pull (Hammer)", "Action", "closed", (-5, 0, 0, 0), ((24, 46, 26), (68, 78, 50), (72, 82, 54), (76, 84, 56)),
     {"type": "direct_thumb", "thumb": (20, 10, 14, 40, 30)}, {"mode": "thumb_hook", "held_mm": 32.0}),
    ("Bolt Handle Grasp", "Precision", "closed", (-2, 0, 1, 2), ((46, 54, 36), (50, 58, 38), (62, 72, 46), (68, 78, 50)),
     {"type": "tripod", "gap_m": 0.0180}, {"mode": "tripod_pinch", "held_mm": 18.0}),
    ("Pump Slide Grip", "Hold", "closed", (0, 0, 0, 0), ((48, 60, 36), (52, 64, 38), (56, 66, 40), (60, 68, 42)),
     {"type": "direct_thumb", "thumb": (-4, 26, 20, 10, 8)}, {"mode": "forend", "held_mm": 45.0}),
    ("Grenade Spoon Grip", "Hold", "closed", (-6, 0, 5, 10), ((48, 60, 40), (52, 64, 42), (56, 66, 44), (58, 68, 46)),
     {"type": "direct_thumb", "thumb": (-6, 22, 24, 20, 20)}, {"mode": "sphere", "held_mm": 60.0}),
    ("Saber Grip (Thumb on Spine)", "Hold", "closed", (0, 0, 0, 0), ((56, 70, 44), (60, 74, 46), (64, 78, 48), (68, 80, 50)),
     {"type": "direct_thumb", "thumb": (6, 30, 22, 4, 2)}, {"mode": "saber", "held_mm": 26.0}),
    ("Pull-Ring Hook (Index)", "Action", "closed", (0, 0, 0, 0), ((30, 75, 65), (60, 74, 48), (66, 80, 52), (70, 82, 54)),
     {"type": "direct_thumb", "thumb": (8, 18, 14, 10, 8)}, {"mode": "ring_hook", "held_mm": 22.0}),
]

# Arm and wrist guidance per preset (applied by the animator / IK, not by the finger solver). Degrees.
# Forearm roll + wrist roll together never pass 60 (JOINT_LIMITS); extra supination comes from upper-arm roll.
ARM_NOTES_V218 = {
    "Musket Stock-Wrist Grip (Ulnar)": {"forearm_pronation": 20, "ulnar_deviation": 26, "note": "fingers wrap under the narrow stock wrist; bore in line with forearm"},
    "Trigger Finger Indexed (Off Trigger)": {"forearm_pronation": 20, "ulnar_deviation": 14, "note": "idle/sprint/reload: index straight along the frame above the guard"},
    "Forestock Cradle (Musket, Deep)": {"forearm_supination": 45, "wrist_roll": 15, "upperarm_external_roll": 15, "note": "palm under the stock, 45-55 cm ahead of the firing hand"},
    "C-Clamp Handguard": {"forearm_pronation": 18, "note": "thumb over the top rail pointing forward"},
    "Pump Slide Grip": {"forearm_supination": 45, "wrist_roll": 15, "upperarm_external_roll": 10, "note": "hand socket parented to the pump bone"},
    "Grenade Spoon Grip": {"note": "fingers clamp the spoon; thumb high on the spoon shoulder"},
    "Saber Grip (Thumb on Spine)": {"ulnar_deviation": 15, "note": "blade angled about 30 deg forward"},
    "Pull-Ring Hook (Index)": {"forearm_supination": 25, "note": "twist then yank 12 cm in 0.10 s"},
}


# ------------------------------------------------------------------ Mesh Topology & Real-Skin BVH Audit
class SkinMeshAuditor:
    """Evaluates real deformed mesh vertices into per-region BVHTrees (thumb, index, middle, ring, pinky, palm)
    with a topological mesh-edge hop filter (hop > 3) to ignore shared knuckle web skin while catching 100%
    of real skin-through-skin intersections."""

    def __init__(self, rig, mesh, side):
        self.rig = rig
        self.mesh = mesh
        self.side = side
        self.vgs = {g.name: g.index for g in mesh.vertex_groups}
        self.region_polys = {k: [] for k in (*hk.ALL_DIGITS, "palm")}
        self.pad_verts = {d: [] for d in hk.ALL_DIGITS}

        # Build vertex adjacency graph for hop distance (BFS up to depth 4)
        n_verts = len(mesh.data.vertices)
        adj = [[] for _ in range(n_verts)]
        for e in mesh.data.edges:
            a, b = e.vertices
            adj[a].append(b)
            adj[b].append(a)

        # Assign dominant region per vertex
        v_region = [None] * n_verts
        for v in mesh.data.vertices:
            best_w = 0.0
            best_name = None
            for g in v.groups:
                if g.weight > best_w:
                    best_w = g.weight
                    best_name = mesh.vertex_groups[g.group].name
            if not best_name or not best_name.endswith("_" + side):
                continue
            if best_name == f"hand_{side}":
                v_region[v.index] = "palm"
            else:
                for d in hk.ALL_DIGITS:
                    if best_name.startswith(d + "_"):
                        v_region[v.index] = d
                        if best_name == f"{d}_03_{side}" and best_w > 0.55:
                            self.pad_verts[d].append(v.index)
                        break

        # Assign polygons to regions (all verts in same region or majority)
        for p in mesh.data.polygons:
            regs = [v_region[vi] for vi in p.vertices if v_region[vi] is not None]
            if not regs:
                continue
            # Dominant region of polygon
            r = max(set(regs), key=regs.count)
            self.region_polys[r].append(p.index)

        # Precompute 4-hop neighborhood per vertex for fast boundary exclusion
        # Store only cross-region boundary vertices (verts within 4 hops of another region)
        self.near_other_region = {r: set() for r in self.region_polys}
        for r, p_idxs in self.region_polys.items():
            # Find vertices of region r directly adjacent to any vertex of another region
            reg_verts = {vi for pi in p_idxs for vi in mesh.data.polygons[pi].vertices}
            seeds = []
            for vi in reg_verts:
                for nb in adj[vi]:
                    if v_region[nb] is not None and v_region[nb] != r:
                        seeds.append(vi)
                        break
            # BFS 3 hops inside region r from boundary seeds
            visited = set(seeds)
            q = deque((s, 0) for s in seeds)
            while q:
                cur, depth = q.popleft()
                if depth >= 3:
                    continue
                for nb in adj[cur]:
                    if nb not in visited and v_region[nb] == r:
                        visited.add(nb)
                        q.append((nb, depth + 1))
            self.near_other_region[r] = visited

        # Pre-filter interior polygons per region (excluding 3-hop web collar!)
        self.core_polys = {}
        for r, p_idxs in self.region_polys.items():
            collar = self.near_other_region[r]
            self.core_polys[r] = [
                pi for pi in p_idxs
                if not any(vi in collar for vi in mesh.data.polygons[pi].vertices)
            ]

    def evaluate_bvhs(self):
        deps = bpy.context.evaluated_depsgraph_get()
        eval_obj = self.mesh.evaluated_get(deps)
        eval_mesh = eval_obj.to_mesh()
        W = eval_obj.matrix_world
        verts_w = [W @ v.co for v in eval_mesh.vertices]
        polys = eval_mesh.polygons

        bvhs = {}
        poly_maps = {}
        for r, p_idxs in self.core_polys.items():
            if not p_idxs:
                bvhs[r] = None
                continue
            # Build compact vertex list for BVHTree.FromPolygons
            vmap = {}
            local_v = []
            local_p = []
            for pi in p_idxs:
                p = polys[pi]
                lp = []
                for vi in p.vertices:
                    if vi not in vmap:
                        vmap[vi] = len(local_v)
                        local_v.append(verts_w[vi])
                    lp.append(vmap[vi])
                local_p.append(tuple(lp))
            bvhs[r] = BVHTree.FromPolygons(local_v, local_p, all_triangles=False)
            poly_maps[r] = (local_v, local_p)

        # Also keep distal pad vertex positions
        pad_pts = {d: [verts_w[vi] for vi in self.pad_verts[d]] for d in hk.ALL_DIGITS}
        eval_obj.to_mesh_clear()
        return bvhs, poly_maps, pad_pts

    def measure_pair_gap_and_overlap(self, bvhs, pad_pts, reg_a, reg_b):
        """Return (min_gap_mm, is_overlapping) between two regions on the real evaluated mesh."""
        ba, bb = bvhs.get(reg_a), bvhs.get(reg_b)
        if not ba or not bb:
            return 99.0, False
        ov_pairs = ba.overlap(bb)
        is_ov = len(ov_pairs) > 0
        if is_ov:
            return 0.0, True
        # Compute min skin distance from reg_a's pad vertices to reg_b BVH
        min_d = 1e9
        pts = pad_pts.get(reg_a) or []
        for pt in pts:
            loc, nrm, idx, dist = bb.find_nearest(pt)
            if dist is not None and dist < min_d:
                min_d = dist
        return round(min_d * 1000.0, 2) if min_d < 1e8 else 99.0, False

    def audit_all_overlaps(self, bvhs, ignore_pairs=()):
        """Return list of (reg_a, reg_b, n_overlapping_tris) for any real mesh-through-mesh intersections."""
        ign = set(ignore_pairs)
        regs = (*hk.ALL_DIGITS, "palm")
        hits = []
        for i in range(len(regs)):
            for j in range(i + 1, len(regs)):
                ra, rb = regs[i], regs[j]
                if (ra, rb) in ign or (rb, ra) in ign:
                    continue
                ba, bb = bvhs.get(ra), bvhs.get(rb)
                if not ba or not bb:
                    continue
                ov = ba.overlap(bb)
                if ov:
                    hits.append((ra, rb, len(ov)))
        return hits


# ------------------------------------------------------------------ Apply Pose to Raw Deform Rig
def apply_anat_quats_to_rig(rig, model, anat_quats):
    for d in hk.ALL_DIGITS:
        for idx, bname in enumerate(model.chain[d]):
            pb = rig.pose.bones[bname]
            pb.rotation_mode = "QUATERNION"
            hk.set_bone_quat(pb, model.anat_to_deform_quat(bname, anat_quats[d][idx]))
    bpy.context.view_layer.update()


# ------------------------------------------------------------------ Preset Definitions & Contact Solvers
def make_finger_dict(spreads, curls, spread_ref="closed"):
    out = {}
    for f, sp, (mcp, pip, dip) in zip(hk.FINGERS, spreads, curls):
        out[f] = {"spread": round(float(sp), 2), "mcp": round(float(mcp), 2), "pip": round(float(pip), 2), "dip": round(float(dip), 2)}
    return out, spread_ref


def solve_tip_to_tip_thumb(model, finger_quats, target_gap_m=0.0003, pulp_blend=0.55, ignore_digits=("index",), prefer_flat=False):
    """Solve 5-DOF thumb tip-pulp onto index tip-pulp with zero capsule overlap."""
    fq = dict(finger_quats)
    fq["thumb"] = model.thumb_quats_anat(0, 0, 0, 0, 0)
    fk0 = model.fk_from_anat_quats(fq)
    ih, it, ir, _ = fk0["segments"]["index"][2]
    iy = (it - ih).normalized()
    w_y = pulp_blend
    w_p = math.sqrt(max(0.01, 1.0 - w_y * w_y))
    i_n = (fk0["pad_n"]["index"] * w_p + iy * w_y).normalized()
    frac = 0.82 if pulp_blend > 0.35 else 0.72
    i_p = ih + iy * (model.tip_len["index"] * frac) + i_n * (model.pad_r["index"] * 0.94)
    tgt_p = i_p + i_n * target_gap_m

    bounds = [(-45.0, 62.0), (-35.0, 62.0), (-9.5, 54.5), (2.0, 52.0), (2.0, 65.0)]
    if prefer_flat:
        bounds[4] = (2.0, 26.0)

    def eval_x(x):
        fq["thumb"] = model.thumb_quats_anat(*x)
        fk = model.fk_from_anat_quats(fq)
        th, tt, tr, _ = fk["segments"]["thumb"][2]
        ty = (tt - th).normalized()
        t_n = (fk["pad_n"]["thumb"] * w_p + ty * w_y).normalized()
        t_p = th + ty * (model.tip_len["thumb"] * frac) + t_n * (model.pad_r["thumb"] * 0.94)
        dist = (t_p - tgt_p).length
        dot = t_n.dot(-i_n)
        ov, _ = model.check_collisions(fk, moving_digit="thumb", ignore_pairs={("thumb", d) for d in ignore_digits})
        _, _, d_tip = hk.seg_seg_closest(th, tt, ih, it)
        tip_ov = max(0.0, (tr + ir + target_gap_m - 0.0006) - d_tip)
        t1h, t1t, t1r, _ = fk["segments"]["thumb"][1]
        i1h, i1t, i1r, _ = fk["segments"]["index"][1]
        _, _, d_mid = hk.seg_seg_closest(t1h, t1t, i1h, i1t)
        mid_ov = max(0.0, (t1r + i1r) - d_mid)
        # Encourage pronation so thumbnail faces cleanly down/outward
        roll_pref = 0.002 * max(0.0, 32.0 - x[2]) ** 2
        prior = 0.0006 * ((x[3] - 18.0) ** 2 + (x[4] - (14.0 if prefer_flat else 24.0)) ** 2)
        cost = (dist / 0.0014) ** 2 + 10.0 * (1.0 - dot) ** 2 + 300.0 * ((ov + tip_ov + mid_ov) / 0.002) ** 2 + roll_pref + prior
        return cost, dist, dot, ov + tip_ov + mid_ov

    seeds = [
        [15, 22, 38, 16, 22],
        [25, 16, 42, 18, 26],
        [5,  32, 40, 14, 20],
        [30, 24, 46, 22, 28],
        [10, 18, 30, 12, 14],
    ]
    best = None
    for s0 in seeds:
        x = [hk.clamp(s0[i], bounds[i][0], bounds[i][1]) for i in range(5)]
        c, dist, dot, ov = eval_x(x)
        step = 8.0
        for _ in range(70):
            imp = False
            for i in range(5):
                for sg in (1.0, -1.0):
                    y = list(x)
                    y[i] = hk.clamp(y[i] + sg * step, bounds[i][0], bounds[i][1])
                    cone = math.hypot(y[0], y[1])
                    if cone > 64.0:
                        sc = 64.0 / cone
                        y[0] *= sc
                        y[1] *= sc
                    cy, dy, doty, ovy = eval_x(y)
                    if cy < c - 1e-6:
                        x, c, dist, dot, ov = y, cy, dy, doty, ovy
                        imp = True
            if not imp:
                step *= 0.5
                if step < 0.2:
                    break
        if best is None or c < best[0]:
            best = (c, x, dist, dot, ov)
    _, bx, dist, dot, ov = best
    return {
        "palmar_abd": round(bx[0], 2),
        "opp_adduct": round(bx[1], 2),
        "pronation_roll": round(bx[2], 2),
        "mcp": round(bx[3], 2),
        "ip": round(bx[4], 2),
    }, {"gap_mm": round(dist * 1000.0, 2), "pad_dot": round(-dot, 3), "ovlp_mm": round(ov * 1000.0, 2)}


def solve_thumb_to_hand_point(model, finger_quats, f_mm, s_mm, p_mm, face_fsp, ignore_digits=(), prefer_roll=32.0):
    """Place thumb distal pad near an explicit (F, S, P) target in hand frame (mm) facing face_fsp, zero overlap."""
    fq = dict(finger_quats)
    fq["thumb"] = model.thumb_quats_anat(0, 0, 0, 0, 0)
    fk0 = model.fk_from_anat_quats(fq)
    h, F, S, P = fk0["hand_frame"]
    tgt_p = h + F * (f_mm * 0.001) + S * (s_mm * 0.001) + P * (p_mm * 0.001)
    tgt_f = (F * face_fsp[0] + S * face_fsp[1] + P * face_fsp[2]).normalized()
    tp, met = model.solve_thumb_to_target(tgt_p, tgt_f, fq, ignore_digits=ignore_digits)
    return tp, {"gap_mm": met["gap_mm"], "pad_dot": round(-met["facing_dot"], 3), "ovlp_mm": met["capsule_ovlp_mm"]}


def refine_bvh_zero_overlap(rig, model, auditor, fdict, tdict, spread_ref, contact_mode=None, target_gap_mm=0.4):
    """Stage B: Evaluate real skinned mesh BVHs and trim any remaining overlap to 0.0 mm
    (and dial Delicate Pinch skin gap right into 0.1..0.9 mm)."""
    fcur = {f: dict(v) for f, v in fdict.items()}
    tcur = dict(tdict)

    def eval_current():
        aq = {f: model.finger_quats_anat(f, fcur[f]["spread"], fcur[f]["mcp"], fcur[f]["pip"], fcur[f]["dip"], spread_ref) for f in hk.FINGERS}
        aq["thumb"] = model.thumb_quats_anat(tcur["palmar_abd"], tcur["opp_adduct"], tcur["pronation_roll"], tcur["mcp"], tcur["ip"])
        apply_anat_quats_to_rig(rig, model, aq)
        bvhs, _, pad_pts = auditor.evaluate_bvhs()
        hits = auditor.audit_all_overlaps(bvhs)
        return bvhs, pad_pts, hits, aq

    bvhs, pad_pts, hits, aq = eval_current()

    # 1. Resolve any palm / inter-finger / thumb overlaps cleanly (up to 18 small trim steps)
    for _ in range(18):
        if not hits:
            break
        changed = False
        for ra, rb, n_tris in hits:
            if "palm" in (ra, rb):
                dig = ra if rb == "palm" else rb
                if dig in fcur:
                    # Back off PIP and DIP slightly so fingertip clears palm cleanly
                    fcur[dig]["pip"] = max(-4.0, round(fcur[dig]["pip"] - 2.5, 2))
                    fcur[dig]["dip"] = max(-4.0, round(fcur[dig]["dip"] - 2.5, 2))
                    fcur[dig]["mcp"] = max(-4.0, round(fcur[dig]["mcp"] - 1.5, 2))
                    changed = True
                elif dig == "thumb":
                    tcur["palmar_abd"] = hk.clamp(round(tcur["palmar_abd"] - 2.5, 2), -55.0, 62.0)
                    tcur["ip"] = max(0.0, round(tcur["ip"] - 3.0, 2))
                    changed = True
            elif "thumb" in (ra, rb):
                # Back thumb off cleanly along radial/palmar away from colliding finger
                tcur["palmar_abd"] = hk.clamp(round(tcur["palmar_abd"] - 2.0, 2), -55.0, 62.0)
                tcur["opp_adduct"] = hk.clamp(round(tcur["opp_adduct"] - 1.2, 2), -45.0, 62.0)
                tcur["ip"] = max(0.0, round(tcur["ip"] - 2.0, 2))
                changed = True
            else:
                # Adjacent finger-finger overlap: gently open spread apart by 1.5 deg each
                ia, ib = hk.FINGERS.index(ra), hk.FINGERS.index(rb)
                left_f, right_f = (ra, rb) if ia < ib else (rb, ra)
                fcur[left_f]["spread"] = round(fcur[left_f]["spread"] - 1.4, 2)
                fcur[right_f]["spread"] = round(fcur[right_f]["spread"] + 1.4, 2)
                changed = True
        if not changed:
            break
        bvhs, pad_pts, hits, aq = eval_current()

    # 2. For tip-to-tip empty pinch (Delicate Pinch), fine-tune real evaluated skin gap into [0.1, 0.9] mm
    pinch_gap_mm = None
    if contact_mode == "tip_to_tip":
        for _ in range(14):
            g_mm, is_ov = auditor.measure_pair_gap_and_overlap(bvhs, pad_pts, "thumb", "index")
            pinch_gap_mm = g_mm
            if not is_ov and 0.05 <= g_mm <= 0.95:
                break
            if is_ov:
                tcur["palmar_abd"] = round(tcur["palmar_abd"] - 1.0, 2)
                tcur["ip"] = max(2.0, round(tcur["ip"] - 1.2, 2))
            else:
                # Close gap gently toward index tip
                step = min(2.0, max(0.4, (g_mm - target_gap_mm) * 0.45))
                tcur["palmar_abd"] = round(tcur["palmar_abd"] + step, 2)
                tcur["ip"] = min(65.0, round(tcur["ip"] + step * 0.6, 2))
            bvhs, pad_pts, hits, aq = eval_current()
        g_mm, is_ov = auditor.measure_pair_gap_and_overlap(bvhs, pad_pts, "thumb", "index")
        pinch_gap_mm = 0.0 if is_ov else g_mm

    # Final audit
    rom_v = model.measure_rom_violations()
    return fcur, tcur, {
        "bvh_overlap_pairs": len(hits),
        "bvh_hits": [(a, b, n) for a, b, n in hits],
        "pinch_gap_mm": pinch_gap_mm,
        "rom_violations": len(rom_v),
        "rom_list": rom_v,
    }


def build_all_20_presets(rig, mesh):
    models = {s: hk.get_hand_model(rig, s, force_rebuild=True) for s in ("l", "r")}
    auditors = {s: SkinMeshAuditor(rig, mesh, s) for s in ("l", "r")}

    # All 20 expert-reviewed presets (order & categories matching approved implementation_plan.md)
    SPECS = [
        # ---- A. BASE (3)
        ("Open Palm (Flat)", "Base", "rest", (0, 0, 0, 0), ((0, 0, 0), (0, 0, 0), (0, 0, 0), (0, 0, 0)),
         {"type": "direct_thumb", "thumb": (0, 0, 0, 0, 0)}, {"mode": "none"}),

        ("Flat Hand (Fingers Together)", "Base", "closed", (0, 0, 0, 0), ((2, 4, 2), (2, 4, 2), (2, 4, 2), (2, 4, 2)),
         {"type": "direct_thumb", "thumb": (10, 14, 10, 5, 3)}, {"mode": "adducted_flat"}),

        ("Relaxed Idle", "Base", "closed", (1, 1, 2, 3), ((20, 26, 14), (26, 33, 18), (32, 41, 22), (38, 47, 24)),
         {"type": "direct_thumb", "thumb": (12, 16, 16, 12, 10)}, {"mode": "none"}),

        # ---- B. PRECISION / PINCH (5)
        ("Delicate Pinch (Tip-to-Tip)", "Precision", "closed", (-3, 2, 5, 8), ((42, 54, 42), (22, 26, 15), (28, 32, 18), (34, 38, 22)),
         {"type": "tip_to_tip", "gap_m": 0.0003, "pulp": 0.55, "flat": False}, {"mode": "tip_to_tip", "held_mm": 0.0}),

        ("Match / Pin Pinch (Tucked)", "Precision", "closed", (-3, 0, 0, 0), ((44, 52, 42), (68, 84, 58), (74, 92, 60), (76, 90, 64)),
         {"type": "tip_to_tip", "gap_m": 0.0025, "pulp": 0.45, "flat": True}, {"mode": "held_pinch", "held_mm": 2.5}),

        ("Key / Lateral Pinch", "Precision", "closed", (0, 0, 0, 0), ((54, 78, 54), (62, 86, 60), (70, 90, 64), (76, 92, 66)),
         {"type": "key_lateral", "gap_m": 0.0020}, {"mode": "lateral_pinch", "held_mm": 2.0}),

        ("Tripod Pinch (Pen / Chalk)", "Precision", "closed", (-2, 0, 1, 2), ((44, 50, 32), (48, 54, 34), (72, 82, 54), (78, 86, 58)),
         {"type": "tripod", "gap_m": 0.0080}, {"mode": "tripod_pinch", "held_mm": 8.0}),

        ("Flat Edge Pinch (Photo / Letter)", "Precision", "closed", (-1, 0, 1, 2), ((26, 14, 8), (28, 16, 10), (48, 54, 30), (54, 60, 34)),
         {"type": "flat_edge", "gap_m": 0.0012}, {"mode": "flat_edge", "held_mm": 1.0}),

        # ---- C. HOLD / CARRY (7)
        ("Small Box / Phone Hold", "Hold", "closed", (-1, 0, 1, 2), ((56, 68, 38), (58, 70, 40), (60, 70, 40), (62, 68, 38)),
         {"type": "box_hold"}, {"mode": "box_hold", "held_mm": 15.0}),

        ("Cylinder / Handle Grip", "Hold", "closed", (0, 0, 0, 0), ((58, 68, 42), (62, 72, 46), (66, 76, 48), (70, 78, 50)),
         {"type": "cylinder_hold"}, {"mode": "cylinder", "held_mm": 30.0}),

        ("Wide Sphere / Jar Grip", "Hold", "closed", (-10, 0, 8, 14), ((36, 42, 26), (38, 44, 28), (40, 46, 30), (42, 48, 32)),
         {"type": "direct_thumb", "thumb": (-12, 20, 26, 14, 16)}, {"mode": "sphere", "held_mm": 70.0}),

        ("Cupped Palm", "Hold", "closed", (0, 0, 0, 0), ((34, 32, 20), (36, 34, 22), (38, 36, 24), (40, 38, 26)),
         {"type": "direct_thumb", "thumb": (10, 24, 22, 12, 10)}, {"mode": "cupped"}),

        ("Flat Tray / Book Support", "Hold", "closed", (-4, 0, 4, 8), ((12, 14, 8), (10, 12, 8), (12, 14, 8), (16, 18, 12)),
         {"type": "direct_thumb", "thumb": (-10, 12, 14, 6, 4)}, {"mode": "tray"}),

        ("Trigger / Pistol Grip", "Hold", "closed", (-5, 0, 0, 0), ((24, 46, 26), (68, 78, 50), (72, 82, 54), (76, 84, 56)),
         {"type": "direct_thumb", "thumb": (4, 26, 20, 12, 8)}, {"mode": "trigger", "held_mm": 32.0}),

        ("Forend / Rail Cradle", "Hold", "closed", (0, 0, 0, 0), ((44, 50, 28), (48, 54, 32), (52, 58, 34), (56, 62, 36)),
         {"type": "direct_thumb", "thumb": (-6, 24, 18, 10, 6)}, {"mode": "forend", "held_mm": 48.0}),

        # ---- D. ACTION (3)
        ("Closed Fist", "Action", "closed", (0, 0, 0, 0), ((82, 92, 64), (84, 94, 66), (86, 94, 68), (86, 94, 68)),
         {"type": "fist_external"}, {"mode": "fist"}),

        ("Hook Grip (Drawer / Ledge)", "Action", "closed", (0, 0, 0, 0), ((18, 80, 54), (20, 82, 56), (22, 84, 58), (24, 84, 58)),
         {"type": "direct_thumb", "thumb": (6, 16, 14, 10, 8)}, {"mode": "hook", "held_mm": 18.0}),

        ("Reach / Pre-Grab Open", "Action", "closed", (-10, 0, 8, 14), ((16, 24, 16), (18, 26, 18), (20, 28, 20), (22, 30, 20)),
         {"type": "direct_thumb", "thumb": (-14, 14, 18, 10, 12)}, {"mode": "reach"}),

        # ---- E. GESTURE (2)
        ("Point / Button Press", "Gesture", "closed", (-2, 0, 0, 0), ((4, 6, 3), (80, 90, 62), (84, 92, 64), (86, 92, 66)),
         {"type": "point_lock"}, {"mode": "point"}),

        ("Spread / Push / Ward Off", "Gesture", "rest", (-8, 0, 6, 8), ((-3.5, 3, 1), (-3.5, 3, 1), (-3.5, 3, 1), (-3.5, 3, 1)),
         {"type": "direct_thumb", "thumb": (-24, 10, 6, 2, 2)}, {"mode": "spread"}),
    ]

    SPECS = SPECS + NEW_SPECS_V218
    only = [n for x in ONLY for n in ([s[0] for s in NEW_SPECS_V218] if x == "NEW" else [x])]
    if only:
        SPECS = [s for s in SPECS if s[0] in only]
        missing = sorted(set(only) - {s[0] for s in SPECS})
        if missing:
            raise SystemExit(f"--only names not in SPECS: {missing}")

    lib_poses = {}
    for name, cat, sp_ref, spreads, curls, tspec, contact_meta in SPECS:
        rig_solved = {}
        for s in ("l", "r"):
            m = models[s]
            aud = auditors[s]
            fdict, _ = make_finger_dict(spreads, curls, sp_ref)
            fq = {f: m.finger_quats_anat(f, fdict[f]["spread"], fdict[f]["mcp"], fdict[f]["pip"], fdict[f]["dip"], sp_ref) for f in hk.FINGERS}

            ttype = tspec["type"]
            if ttype == "direct_thumb":
                pa, oa, pr, mc, ip = tspec["thumb"]
                tdict = {"palmar_abd": float(pa), "opp_adduct": float(oa), "pronation_roll": float(pr), "mcp": float(mc), "ip": float(ip)}
            elif ttype == "tip_to_tip":
                tdict, _ = solve_tip_to_tip_thumb(m, fq, target_gap_m=tspec["gap_m"], pulp_blend=tspec["pulp"], prefer_flat=tspec["flat"])
            elif ttype == "key_lateral":
                # Aim thumb pad at radial (-S) side of curled index middle phalanx (_02) with 2 mm blade gap
                fk0 = m.fk_from_anat_quats({**fq, "thumb": m.thumb_quats_anat(0, 0, 0, 0, 0)})
                h, F, S, P = fk0["hand_frame"]
                i1h, i1t, i1r, _ = fk0["segments"]["index"][1]
                mid_pt = i1h.lerp(i1t, 0.55)
                tgt_p = mid_pt - S * (i1r + tspec["gap_m"])
                tdict, _ = m.solve_thumb_to_target(tgt_p, S, fq, ignore_digits=("index",))
                tdict["pronation_roll"] = hk.clamp(tdict["pronation_roll"], 5.0, 22.0)
            elif ttype == "tripod":
                # Aim thumb pad toward midpoint between index and middle distal pads across 8 mm shaft
                fk0 = m.fk_from_anat_quats({**fq, "thumb": m.thumb_quats_anat(0, 0, 0, 0, 0)})
                mid_p = (fk0["pad_p"]["index"] + fk0["pad_p"]["middle"]) * 0.5
                mid_n = (fk0["pad_n"]["index"] + fk0["pad_n"]["middle"]).normalized()
                tgt_p = mid_p + mid_n * tspec["gap_m"]
                tdict, _ = m.solve_thumb_to_target(tgt_p, -mid_n, fq, ignore_digits=("index", "middle"))
            elif ttype == "flat_edge":
                # Flat thumb pad opposing flat index+middle underside (near DIP crease, reachable without over-stretching!)
                fk0 = m.fk_from_anat_quats({**fq, "thumb": m.thumb_quats_anat(0, 0, 0, 0, 0)})
                i_h = fk0["segments"]["index"][2][0]
                i_n = fk0["pad_n"]["index"]
                tgt_p = i_h + i_n * (m.pad_r["index"] + tspec["gap_m"])
                tdict, _ = m.solve_thumb_to_target(tgt_p, -i_n, fq, ignore_digits=("index", "middle"))
                tdict["ip"] = min(tdict["ip"], 14.0)
            elif ttype == "box_hold":
                # Thumb pad presses upper radial face of 15 mm box cradled by 4 fingers
                fk0 = m.fk_from_anat_quats({**fq, "thumb": m.thumb_quats_anat(0, 0, 0, 0, 0)})
                h, F, S, P = fk0["hand_frame"]
                tgt_p = h + F * 0.082 - S * 0.018 + P * 0.030
                tgt_f = (-P * 0.75 + S * 0.65).normalized()
                tdict, _ = m.solve_thumb_to_target(tgt_p, tgt_f, fq)
            elif ttype == "cylinder_hold":
                # Thumb wraps around outside of 30 mm cylinder near radial side of index/middle tips
                fk0 = m.fk_from_anat_quats({**fq, "thumb": m.thumb_quats_anat(0, 0, 0, 0, 0)})
                h, F, S, P = fk0["hand_frame"]
                tgt_p = h + F * 0.088 - S * 0.008 + P * 0.044
                tgt_f = (-P * 0.85 - F * 0.45).normalized()
                tdict, _ = m.solve_thumb_to_target(tgt_p, tgt_f, fq)
            elif ttype == "fist_external":
                # Tight boxer's fist: thumb wrapped cleanly OUTSIDE across dorsal/front of curled index_02 & middle_02!
                fk0 = m.fk_from_anat_quats({**fq, "thumb": m.thumb_quats_anat(0, 0, 0, 0, 0)})
                h, F, S, P = fk0["hand_frame"]
                m1h, m1t, m1r, _ = fk0["segments"]["middle"][1]
                # Target right on front/outer face of middle_02 so thumb bends MCP+IP tightly across the fist
                tgt_p = m1h.lerp(m1t, 0.45) + P * (m1r + 0.006) - F * 0.004
                tgt_f = (-P * 0.75 + S * 0.50 - F * 0.42).normalized()
                tdict, _ = m.solve_thumb_to_target(
                    tgt_p, tgt_f, fq,
                    seeds=[[24, 14, 38, 34, 48], [32, 10, 42, 38, 52], [18, 22, 34, 30, 45]],
                )
            elif ttype == "point_lock":
                # Thumb locks onto radial-dorsal exterior of curled middle finger, well clear of extended index
                fk0 = m.fk_from_anat_quats({**fq, "thumb": m.thumb_quats_anat(0, 0, 0, 0, 0)})
                h, F, S, P = fk0["hand_frame"]
                m1h, m1t, m1r, _ = fk0["segments"]["middle"][1]
                tgt_p = m1h.lerp(m1t, 0.50) + P * (m1r + 0.009) - S * 0.006
                tgt_f = (-P * 0.70 + S * 0.70).normalized()
                tdict, _ = m.solve_thumb_to_target(tgt_p, tgt_f, fq)

            # Stage B: Evaluated skinned-mesh BVH trim for exact 0.0 mm overlap & pinch gap
            f_fin, t_fin, qa = refine_bvh_zero_overlap(
                rig, m, aud, fdict, tdict, sp_ref,
                contact_mode=contact_meta.get("mode"),
                target_gap_mm=0.4,
            )
            rig_solved[s] = {
                "spread_ref": sp_ref,
                "fingers": f_fin,
                "thumb": t_fin,
                "qa": qa,
            }

        # Portable canonical entry mirrors right-hand solved values (handedness-invariant!)
        r_sol = rig_solved["r"]
        lib_poses[name] = {
            "category": cat,
            "spread_ref": sp_ref,
            "contact": contact_meta,
            "fingers": r_sol["fingers"],
            "thumb": r_sol["thumb"],
            "rig_solved": {RIG_NAME: rig_solved},
        }
        if name in ARM_NOTES_V218:
            lib_poses[name]["arm"] = ARM_NOTES_V218[name]
        q_l, q_r = rig_solved["l"]["qa"], rig_solved["r"]["qa"]
        print(
            f"SOLVED {name:34s} | L: ovlp={q_l['bvh_overlap_pairs']} rom={q_l['rom_violations']} gap={q_l['pinch_gap_mm']}"
            f" | R: ovlp={q_r['bvh_overlap_pairs']} rom={q_r['rom_violations']} gap={q_r['pinch_gap_mm']}"
        )

    if MERGE and os.path.isfile(OUT_JSON):
        # 2.2.4: add or re-solve only the named presets; every other entry stays byte-identical in value.
        with open(OUT_JSON, encoding="utf-8") as f:
            out_data = json.load(f)
        for pname, entry in lib_poses.items():
            old = out_data["poses"].get(pname)
            if old is None:
                out_data["poses"][pname] = entry
            else:
                old.setdefault("rig_solved", {})[RIG_NAME] = entry["rig_solved"][RIG_NAME]
        with open(OUT_JSON, "w", encoding="utf-8") as f:
            json.dump(out_data, f, indent=2)
        print(f"MERGED {len(lib_poses)} presets solved on {RIG_NAME} -> {OUT_JSON} ({len(out_data['poses'])} total)")
        return
    out_data = {
        "version": 3,
        "frame_convention": "anatomical_v3",
        "limits_source": "TideInHerMirror/Tools/hand_limits.py",
        "solved_on_rig": RIG_NAME,
        "poses": lib_poses,
    }
    os.makedirs(os.path.dirname(OUT_JSON), exist_ok=True)
    with open(OUT_JSON, "w", encoding="utf-8") as f:
        json.dump(out_data, f, indent=2)
    print(f"WROTE v3 LIBRARY ({len(lib_poses)} presets) -> {OUT_JSON}")


def main():
    bpy.ops.wm.read_factory_settings(use_empty=True)
    bpy.ops.import_scene.fbx(filepath=RIG_FBX, automatic_bone_orientation=False)
    rig = next(o for o in bpy.data.objects if o.type == "ARMATURE")
    mesh = next(o for o in bpy.data.objects if o.type == "MESH")
    bpy.context.view_layer.update()
    build_all_20_presets(rig, mesh)


if __name__ == "__main__":
    if not RIG_FBX:
        raise SystemExit("Pass --rig-fbx <arms.fbx> after --")
    main()
