"""Regression: render_hand_preview must write to a non-ASCII out_path (C:/Users/<Cyrillic>/... temp dirs).
Run: blender -b --factory-startup --python tests/render_unicode_path_check.py -- <out_dir_with_unicode>"""
import bpy, os, sys
out_dir = sys.argv[sys.argv.index("--") + 1]
os.makedirs(out_dir, exist_ok=True)
p = os.path.join(out_dir, "fphs_unicode_test.png")
if os.path.exists(p): os.remove(p)
sc = bpy.context.scene
sc.render.engine = "BLENDER_EEVEE"; sc.render.resolution_x = sc.render.resolution_y = 64
sc.render.filepath = p
try:
    bpy.ops.render.render(write_still=True)
except Exception as e:
    print("RENDER_EXC", e)
print("UNICODE_RENDER", "OK" if os.path.exists(p) else "MISSING", p)
