"""Join frames from render_readme_media.py into the README clips (one wide GIF + MP4 each, nothing cropped).

  python compose_readme_media.py --frames <folder> --out media/comparison --ffmpeg <ffmpeg.exe>
      --items hammer=Hammer screwdriver=Screwdriver torch=Torch

Writes typed_vs_studio.(gif|mp4) and grip_closing.(gif|mp4). Every number on screen is read from the <name>.json
contact reports, never typed here.
"""
import argparse
import glob
import json
import os
import shutil
import subprocess
import tempfile

from PIL import Image, ImageDraw, ImageFont

ap = argparse.ArgumentParser()
ap.add_argument("--frames", required=True)
ap.add_argument("--out", required=True)
ap.add_argument("--ffmpeg", default="ffmpeg")
ap.add_argument("--fps", type=int, default=18)
ap.add_argument("--items", nargs=3, required=True, metavar="name=Title",
                help="three rendered jobs; the first is also the typed-vs-studio comparison")
a = ap.parse_args()
a.items = [x.split("=", 1) for x in a.items]

W, PANEL, TOP, FOOT = 1440, 480, 66, 62          # MP4 size; the GIF is scaled to 960 wide
H = TOP + PANEL + FOOT
BG, CARD, INK, DIM = (24, 28, 36), (36, 42, 53), (240, 243, 247), (170, 180, 194)
RED, GREEN = (255, 112, 104), (96, 220, 130)
FINGERS = ("thumb", "index", "middle", "ring", "pinky")


def font(px, bold=False):
    return ImageFont.truetype("C:/Windows/Fonts/segoeui%s.ttf" % ("b" if bold else ""), px)


F_HEAD, F_FOOT = font(28, True), font(25)


def report(name):
    with open(os.path.join(a.frames, name + ".json"), encoding="utf-8") as fh:
        return json.load(fh)


def verdict(r):
    """One measured line: the worst sink, else the worst gap, else what touches."""
    pen = max(r["max_pen_mm"], max(r["pen_mm"].values()))
    gap = max(r["gap_mm"].values())
    if pen > 1.5:
        return "Fingers up to %.0f mm inside" % pen, RED
    if gap > 1.5:
        return "Fingers up to %.0f mm off" % gap, RED
    touch = sum(d in r["contacts"] for d in FINGERS)
    said = "%d fingers%s touch" % (touch, " + palm" if r["palm"] else "")
    return ("Passed: " + said if r["passed"] else said), GREEN


def clip(out_name, panels):
    """panels: (title, [frame files], foot text, colour, frames that show the foot)"""
    n = max(len(p[1]) for p in panels)
    tmp = tempfile.mkdtemp()
    for i in range(n):
        im = Image.new("RGB", (W, H), BG)
        d = ImageDraw.Draw(im)
        for k, (title, files, foot, col, at) in enumerate(panels):
            x = k * PANEL
            d.rounded_rectangle((x + 6, 6, x + PANEL - 6, H - 6), 14, fill=CARD)
            cx = x + PANEL // 2
            d.text((cx, TOP // 2 + 5), title, font=F_HEAD, fill=INK, anchor="mm")
            fr = Image.open(files[min(i, len(files) - 1)]).convert("RGBA")
            assert fr.size == (PANEL, PANEL), files[0]
            im.paste(fr, (x, TOP), fr)
            if i in at:
                assert d.textlength(foot, font=F_FOOT) < PANEL - 48, foot
                d.text((cx, H - FOOT // 2 - 3), foot, font=F_FOOT, fill=col, anchor="mm")
        im.save(os.path.join(tmp, "%04d.png" % i))
    src = ["-framerate", str(a.fps), "-i", os.path.join(tmp, "%04d.png")]
    base = os.path.join(a.out, out_name)
    run = lambda *x: subprocess.run([a.ffmpeg, "-y", "-loglevel", "error", *x], check=True)
    run(*src, "-c:v", "libx264", "-crf", "20", "-pix_fmt", "yuv420p", "-movflags", "+faststart", base + ".mp4")
    run(*src, "-vf", "scale=960:-1:flags=lanczos,split[a][b];[a]palettegen=max_colors=160:stats_mode=full[p];"
        "[b][p]paletteuse=dither=bayer:bayer_scale=5:diff_mode=rectangle", base + ".gif")
    shutil.rmtree(tmp)
    print(out_name, n, "frames", os.path.getsize(base + ".gif") // 1024, "KB gif")


def frames(name, tag):
    f = sorted(glob.glob(os.path.join(a.frames, "%s_%s_*.png" % (name, tag))))
    assert f, (name, tag)
    return f


os.makedirs(a.out, exist_ok=True)
first = a.items[0][0]
rep = report(first)
clip("typed_vs_studio", [(t, frames(first, k), *verdict(rep[k]), range(0, 999)) for t, k in
                         (("Typed angles: too loose", "loose"), ("Typed angles: too tight", "tight"),
                          ("FP Hand Studio", "solved"))])
row = []
for name, title in a.items:
    fs = frames(name, "close")
    fs = fs + [fs[-1]] * 22 + fs[::-1][8:]       # hold the finished grip, then open again so the loop has no jump
    row.append((title, fs, *verdict(report(name)["solved"]), range(34, 64)))
clip("grip_closing", row)
