"""Headless check of motion_guard beat analysis (2.2.4). Plain Python, no Blender.

Builds synthetic tracks: a good clip (counter-move, fast snap, small overshoot, sharp kick + slow recovery)
and a bad one (no counter-move, slow push, dead stop, slow kick). The good one must PASS every beat and the
bad one must FAIL every beat. Also checks every template in motion_templates.json is well formed.

    python tests/motion_beats_check.py
"""
import json
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))
import motion_guard as mg  # noqa: E402  (bpy-free import path)

FPS = 30.0


def track(fn, dur):
    n = int(round(dur * FPS))
    return [(i / FPS, fn(i / FPS)) for i in range(n + 1)]


def smooth(a, b, t0, t1, t):
    if t <= t0:
        return a
    if t >= t1:
        return b
    k = (t - t0) / (t1 - t0)
    k = k * k * (3 - 2 * k)
    return a + (b - a) * k


def good_x(t):
    x = smooth(0.0, -0.01, 0.0, 0.06, t)                 # counter-move back 1 cm
    x = smooth(x, 0.20, 0.06, 0.40, t) if t > 0.06 else x  # main move out 20 cm
    x = smooth(x, 0.21, 0.40, 0.45, t) if t > 0.40 else x  # fast 1 cm snap into contact
    if t > 0.45:                                          # overshoot about 8% of the ~1.1 cm approach, settle
        x = 0.21 + 0.0009 * math.sin(min(1.0, (t - 0.45) / 0.10) * math.pi)
    return x


def bad_x(t):
    return smooth(0.0, 0.21, 0.0, 0.80, t)                # one slow push, no counter-move, dead stop


def kick(peak_t, rec_t):
    def f(t):
        if t <= peak_t:
            return 8.0 * t / peak_t
        return max(0.0, 8.0 * (1.0 - (t - peak_t) / rec_t))
    return f


def main():
    fails = []
    good = track(lambda t: (good_x(t), 0.0, 0.0), 0.8)
    bad = track(lambda t: (bad_x(t), 0.0, 0.0), 0.8)
    good_rec = track(lambda t: (0.0, kick(0.03, 0.12)(t), 0.0), 0.35)
    bad_rec = track(lambda t: (0.0, kick(0.15, 0.10)(t), 0.0), 0.35)

    cases = [
        ("anticipation", lambda s: mg.beat_anticipation(s, (0.0, 0.06), (0.06, 0.40)), good, bad),
        ("contact", lambda s: mg.beat_contact(s, (0.40, 0.46), 0.07, FPS), good, bad),
        ("settle", lambda s: mg.beat_settle(s, (0.46, 0.60), approach_s=0.10), good, bad),
        ("recoil", lambda s: mg.beat_recoil(s, (0.0, 0.35)), good_rec, bad_rec),
    ]
    for name, fn, g, b in cases:
        rg, rb = fn(g), fn(b)
        print(f"{name:12s} good={rg}\n{'':12s} bad ={rb}")
        if rg["passed"] is not True:
            fails.append(f"{name}: good clip did not pass")
        if rb["passed"] is not False:
            fails.append(f"{name}: bad clip was not failed")

    # analyse_beats end to end, with time scaling (clip twice as long as the template)
    tpl = {"duration": 0.4, "beats": [{"type": "anticipation", "track": "hand_r", "window": [0.0, 0.03], "main": [0.03, 0.20]}]}
    res = mg.analyse_beats({"hand_r": {"pos": good, "rot": []}}, tpl, clip_s=0.8, fps=FPS)
    if not res["passed"]:
        fails.append(f"analyse_beats scaled template failed: {res}")

    data = json.load(open(mg.TEMPLATES_PATH, encoding="utf-8"))
    for tname, t in data["templates"].items():
        if t["duration"] <= 0:
            fails.append(f"{tname}: duration")
        last = 0.0
        for ph in t["phases"]:
            if not (0.0 <= ph[1] <= ph[2] <= t["duration"] + 1e-6) or ph[1] + 1e-6 < last - 0.2:
                fails.append(f"{tname}: phase {ph} out of order or range")
            last = ph[2]
        for b in t["beats"]:
            if b["type"] not in ("anticipation", "contact", "settle", "recoil"):
                fails.append(f"{tname}: beat type {b['type']}")
            w = b["window"]
            if not (0.0 <= w[0] < w[1] <= t["duration"] + 1e-6):
                fails.append(f"{tname}: beat window {w}")
            if b["type"] == "anticipation" and "main" not in b:
                fails.append(f"{tname}: anticipation without main")
    print(f"templates checked: {len(data['templates'])}")

    if fails:
        print("BEATS_TEST: FAIL")
        for f in fails:
            print("  -", f)
        return 1
    print("BEATS_TEST: PASS")
    return 0


if __name__ == "__main__":
    sys.exit(main())
