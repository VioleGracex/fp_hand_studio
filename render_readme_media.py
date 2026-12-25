"""Render the frames of the README clips from solved grips. Never saves the .blend it opens.

  blender -b -P render_readme_media.py -- --job job.json --out <frames folder> [--stills]

job.json: {"blend": ..., "prop": ..., "side": "l", "name": "hammer", "size": [540, 540], "frames": 72,
           "shots": ["loose", "tight", "solved", "close"], "typed": {"loose": [30, 30, 18], "tight": [60, 60, 36]},
           "start": -45, "swing": 50}
  typed   named poses with the same three angles on all four fingers, thumb left as solved: typed, not fitted
  solved  the pose saved in the file
  close   open fingers -> saved pose, thumb resting on the item; stops if a finger cuts through on the way
  swing   the camera sways this many degrees each way round "start"; without it, it makes a full turn
The camera turns round the forearm at a distance worked out from the hand and item together, so neither is ever cut
off; a frame where one would be stops the run. Dots: green = skin touching, red = skin inside the item. The numbers
come from the contact check and are written to <name>.json.
"""
import json
import math
import os
import sys

import bpy
from mathutils import Matrix, Vector
from bpy_extras.object_utils import world_to_camera_view

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [HERE, os.path.join(HERE, "blender_addon")]
import fp_hand_studio as fphs          # noqa: E402
import hand_kinematics as hk           # noqa: E402
import tactile_physics as tp           # noqa: E402

FINGERS = ("index", "middle", "ring", "pinky")
argv = sys.argv[sys.argv.index("--") + 1:]
with open(argv[argv.index("--job") + 1], encoding="utf-8") as fh:
    job = json.load(fh)
out = argv[argv.index("--out") + 1]
stills = "--stills" in argv
os.makedirs(out, exist_ok=True)

bpy.ops.wm.open_mainfile(filepath=job["blend"])
if not hasattr(bpy.types.Scene, "fphs"):
    fphs.register()
sc = bpy.context.scene
rig = next(o for o in bpy.data.objects if o.type == "ARMATURE")
prop, side = bpy.data.objects[job["prop"]], job["side"]
body = tp.find_rig_mesh(rig)
model, scheme = hk.get_hand_model(rig, side), hk.detect_scheme(rig)
solved = model.capture_pose_from_rig()
name, (W, H), N = job["name"], job["size"], job.get("frames", 72)


def pose(p):
    for d in FINGERS:
        a = p["fingers"][d]
        fphs._apply_anat_to_single_digit(rig, model, scheme, side, d, model.finger_quats_anat(
            d, a["spread"], a["mcp"], a["pip"], a["dip"], spread_ref=p.get("spread_ref", "closed")))
    t = p["thumb"]
    fphs._apply_anat_to_single_digit(rig, model, scheme, side, "thumb", model.thumb_quats_anat(
        t["palmar_abd"], t["opp_adduct"], t["pronation_roll"], t["mcp"], t["ip"]))
    bpy.context.view_layer.update()


def mix(a, b, k):
    """a -> b, for nested dicts of numbers."""
    res = {}
    for x, vb in b.items():
        if isinstance(vb, dict):
            res[x] = mix(a[x], vb, k)
        elif isinstance(vb, (int, float)):
            res[x] = a[x] + (vb - a[x]) * k
        else:
            res[x] = vb
    return res


ref = solved.get("spread_ref", "closed")
poses = {"solved": solved}
for key, (mcp_, pip_, dip_) in job.get("typed", {}).items():
    poses[key] = {"spread_ref": ref, "thumb": solved["thumb"],
                  "fingers": {f: {"spread": 0.0, "mcp": mcp_, "pip": pip_, "dip": dip_} for f in FINGERS}}
opened = {"spread_ref": ref, "thumb": solved["thumb"],
          "fingers": {f: {"spread": solved["fingers"][f]["spread"], "mcp": 8.0, "pip": 14.0, "dip": 8.0}
                      for f in FINGERS}}

# ---- checks first, on the untouched scene
report, dots = {}, {}
for key, p in poses.items():
    pose(p)
    r = tp.verify_tactile_physics(rig, side, grip_type="hold", target_prop_name=prop.name)
    dots[key] = r["hud_dots"]
    report[key] = {"passed": r["passed"], "max_pen_mm": r["max_pen_mm"], "contacts": r["active_contacts"],
                   "palm": r["palm"]["touching"], "failures": r["failures"],
                   "gap_mm": {d: v["min_gap_mm"] for d, v in r["per_digit"].items()},
                   "pen_mm": {d: max(v["max_pen_mm"], v["capsule_pen_mm"]) for d, v in r["per_digit"].items()}}
if "close" in job["shots"]:
    for step in range(9):
        pose(mix(opened, solved, step / 8))
        r = tp.verify_tactile_physics(rig, side, grip_type="hold", target_prop_name=prop.name)
        pen = {d: max(v["max_pen_mm"], v["capsule_pen_mm"]) for d, v in r["per_digit"].items()}
        print("CLOSING", name, step, pen)
        if max(pen.values()) > 1.5:
            raise SystemExit(f"CUTS THROUGH: {name} closing step {step}/8: {pen}")
with open(os.path.join(out, name + ".json"), "w", encoding="utf-8") as fh:
    json.dump(report, fh, indent=1)
print("REPORT", name, json.dumps(report))

# ---- only this arm and this item are drawn
for o in bpy.data.objects:
    if o.type in ("MESH", "LIGHT") and o not in (body, prop):
        o.hide_render = True
prop.hide_render = body.hide_render = False
vg_names = {g.index: g.name.lower() for g in body.vertex_groups}
arm_words = ("hand", "lowerarm", "forearm", "upperarm", "wrist", "thumb") + FINGERS
keep = body.vertex_groups.new(name="_readme_arm")
hand_v = []
for v in body.data.vertices:
    mine = {}
    for g in v.groups:
        n = vg_names.get(g.group, "")
        if ("_" + side) in n and any(a in n for a in arm_words):
            mine[n] = g.weight
    if sum(mine.values()) > 0.5:
        keep.add([v.index], 1.0, "REPLACE")
        if sum(x for n, x in mine.items() if "arm" not in n) > 0.5:
            hand_v.append(v.index)
mod = body.modifiers.new("arm", "MASK")
mod.vertex_group = keep.name


def frame_pts():
    """World points that must stay in the picture: the whole hand and the item's box."""
    mod.show_viewport = False
    dg = bpy.context.evaluated_depsgraph_get()
    e = body.evaluated_get(dg)
    me = e.to_mesh()
    pts = [e.matrix_world @ me.vertices[i].co for i in hand_v]
    e.to_mesh_clear()
    mod.show_viewport = True
    pe = prop.evaluated_get(dg)
    return pts + [pe.matrix_world @ Vector(c) for c in pe.bound_box]


all_pts = []
for p in (opened, *poses.values()):
    pose(p)
    all_pts += frame_pts()
W_r = rig.matrix_world
low, _ = hk._arm_chain(rig, model.hand_bone)
wrist = W_r @ rig.pose.bones[model.hand_bone].head
axis = (wrist - W_r @ rig.pose.bones[low].head).normalized()
centre = Vector([(min(p[i] for p in all_pts) + max(p[i] for p in all_pts)) / 2 for i in range(3)])
rad = max((p - centre).length for p in all_pts)
palm_n = model.fk_from_live_rig(use_world=True)[0]["hand_frame"][3]
side_v = (palm_n - axis * palm_n.dot(axis)).normalized()
other = axis.cross(side_v).normalized()

HALF = math.radians(13)
cam = bpy.data.objects.new("ReadmeCam", bpy.data.cameras.new("ReadmeCam"))
sc.collection.objects.link(cam)
sc.camera = cam
cam.data.sensor_fit = "VERTICAL" if W >= H else "HORIZONTAL"
cam.data.angle = HALF * 2
cam.data.clip_start = 0.01
dist = rad / math.sin(HALF)


def aim(o, v):
    z = v.normalized()
    x = axis.cross(z).normalized()
    y = z.cross(x)
    o.matrix_world = Matrix.Translation(centre + v) @ Matrix((x, y, z)).transposed().to_4x4()


def around(deg, el):
    a, e = math.radians(deg), math.radians(el)
    return (side_v * math.cos(a) + other * math.sin(a)) * math.cos(e) + axis * math.sin(e)


lamps = []
for az, el, power, size in ((-48, 40, 1.0, 0.5), (55, 5, 0.38, 0.9), (165, 45, 1.3, 0.4)):
    ld = bpy.data.lights.new("rl", "AREA")
    ld.size = size
    ld.energy = power * job.get("light", 6.5) * (rad / 0.13) ** 2
    lo = bpy.data.objects.new("rl", ld)
    sc.collection.objects.link(lo)
    lamps.append((lo, az, el))


def look(deg):
    aim(cam, around(deg, job.get("tilt", 12)) * dist)
    for lo, az, el in lamps:            # the lights travel with the camera: the same look on every frame
        aim(lo, around(deg + az, el) * rad * 4.5)
    bpy.context.view_layer.update()


wd = bpy.data.worlds.new("rw")
wd.use_nodes = True
bg = next(n for n in wd.node_tree.nodes if n.type == "BACKGROUND")
bg.inputs[0].default_value = (0.55, 0.62, 0.72, 1)
bg.inputs[1].default_value = 0.3
sc.world = wd

dot_obs = {key: [] for key in poses}
for kind, col in (("touch", (0.05, 1.0, 0.25, 1)), ("clip", (1.0, 0.04, 0.03, 1))):
    mt = bpy.data.materials.new("dot_" + kind)
    mt.use_nodes = True
    nt = mt.node_tree
    nt.nodes.clear()
    em = nt.nodes.new("ShaderNodeEmission")
    em.inputs[0].default_value = col
    em.inputs[1].default_value = 1.6
    nt.links.new(em.outputs[0], nt.nodes.new("ShaderNodeOutputMaterial").inputs[0])
    bpy.ops.mesh.primitive_uv_sphere_add(segments=12, ring_count=8, radius=0.0026)
    bpy.context.object.hide_render = True
    ball = bpy.context.object.data
    ball.materials.append(mt)
    for key in dot_obs:
        for q in dots[key].get(kind, []):
            o = bpy.data.objects.new("dot", ball)
            o.location = Vector(q[:3])
            o.visible_shadow = False
            o.hide_render = True
            sc.collection.objects.link(o)
            dot_obs[key].append(o)

sc.render.engine = "BLENDER_EEVEE"
sc.render.resolution_x, sc.render.resolution_y, sc.render.resolution_percentage = W, H, 100
sc.render.film_transparent = True
if hasattr(sc.render.image_settings, "media_type"):
    sc.render.image_settings.media_type = "IMAGE"
sc.render.image_settings.file_format = "PNG"
sc.render.image_settings.color_mode = "RGBA"
sc.eevee.taa_render_samples = 24
sc.view_settings.look = "AgX - Medium High Contrast"


def shot(tag, i, p, deg, show):
    pose(p)
    look(deg)
    for key, obs in dot_obs.items():
        for o in obs:
            o.hide_render = key != show
    for q in frame_pts():
        c = world_to_camera_view(sc, cam, q)
        if not (0.01 < c.x < 0.99 and 0.01 < c.y < 0.99):
            raise SystemExit(f"CUT OFF: {name} {tag} frame {i}: {c.x:.3f} {c.y:.3f}")
    sc.render.filepath = os.path.join(out, f"{name}_{tag}_{i:03d}.png")
    bpy.ops.render.render(write_still=True)


start, swing = job.get("start", 0), job.get("swing")


def angle(i, n):
    return start + (swing * math.sin(2 * math.pi * i / n) if swing else 360.0 * i / n)




def fit():
    """Closest distance and lens shift that keep the hand and item inside the picture in every frame to be drawn."""
    global dist
    views = []
    for tag in job["shots"]:
        if tag in poses:
            pose(poses[tag])
            pts = frame_pts()
            views += [(angle(i, N), pts) for i in range(0, N, 3)]
        else:
            for k in (0.0, 0.25, 0.5, 0.75, 1.0):
                pose(mix(opened, solved, k))
                views.append((start, frame_pts()))
    edge = 0.045
    for _ in range(6):
        xs, ys = [], []
        for deg, pts in views:
            look(deg)
            for q in pts:
                c = world_to_camera_view(sc, cam, q)
                xs.append(c.x)
                ys.append(c.y)
        cam.data.shift_x += (min(xs) + max(xs)) / 2 - 0.5
        cam.data.shift_y += (min(ys) + max(ys)) / 2 - 0.5
        dist *= max(max(xs) - min(xs), max(ys) - min(ys)) / (1 - 2 * edge)
    print("FIT", name, round(dist, 3))


sc.render.resolution_x, sc.render.resolution_y = W, H
fit()
for tag in job["shots"]:
    if tag in poses:
        for i in ([0, N // 4, N // 2, 3 * N // 4] if stills else range(N)):
            shot(tag, i, poses[tag], angle(i, N), tag)
    else:
        hold, close = 8, 26
        for i in ([0, 20, 40] if stills else range(hold + close + hold)):
            k = min(1.0, max(0.0, (i - hold) / close))
            shot("close", i, mix(opened, solved, k * k * (3 - 2 * k)), start, "solved" if i >= hold + close else None)
print("DONE", name)
