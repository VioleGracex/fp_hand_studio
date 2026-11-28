---
name: fp-video-report
description: >-
  Make a step-by-step MP4 of a first-person hand grip from a Blender 5.3 edit
  file. Trigger with /fp-video-report or when the user asks for a video of the
  posing process.
---

# FP hand posing video (`/fp-video-report`)

Only when the user asks. It reads the saved `.blend` and never saves it.

```powershell
python D:\UnrealProjects\_tools\heavy_lock.py --game <Game> -- python D:\UnrealProjects\_tools\fp_hand_studio\fp_process_video.py --blend <edit.blend> --frame <N> --side <l|r> --prop <Mesh> --mass-kg <prop mass> --out <out.mp4>
```

Stages: open palms, prop in place, fingers curling, colour-coded orbit, drop clip.

The drop clip is an illustration only. It freezes the hand, simplifies the prop to a convex hull and has no pass/fail. Never present it as proof that a grip works. For that, use the checks in `fp-hand-posing`.

Before reporting, check the MP4 exists and is not empty, and give its path.
