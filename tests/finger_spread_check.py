"""Row 92 regression: blender -b <edit.blend> --python tests/finger_spread_check.py -- <bad|good> <result file>
check_hand_collisions must report finger faults on a split hand and none on a fixed one (frame 1, both hands)."""
import os, sys
HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [HERE, os.path.join(HERE, "blender_addon")]
import bpy
import fp_hand_studio as S
if not hasattr(bpy.types.Scene, "fphs"): S.register()
want, out = sys.argv[sys.argv.index("--") + 1:][:2]
bpy.context.scene.frame_set(1); bpy.context.view_layer.update()
faults, lines = [], []
for side in "lr":
    r = S._dispatch_mcp_command_raw("check_hand_collisions", {"side": side})
    faults += r["finger_faults"]
    lines += ["%s %s spread %.1f (limit %.1f) gap %.2f cm" % (side, q["pair"], q["spread_deg"], q["limit_deg"], q["gap_cm"]) for q in r["finger_pairs"]]
ok = bool(faults) == (want == "bad") and len(lines) == 6
open(out, "a", encoding="utf-8").write("FINGER_SPREAD_CHECK %s (%s hand) %s\n  %s\n  faults: %s\n" % ("OK" if ok else "FAIL", want, bpy.path.basename(bpy.data.filepath), "\n  ".join(lines), faults))
