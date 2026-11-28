---
name: fp-video-report
description: >-
  Generate a step-by-step Blender 5.3 process and rigid-body gravity physics MP4
  video report for any first-person hand rig and prop grip. Trigger with
  /fp-video-report or when the user asks for a video of the posing process and
  physics simulation.
---

# FP Hand Posing & Physics Video Report (`/fp-video-report`)

When the user asks for a step-by-step video of the posing work and physics simulation (or invokes `/fp-video-report`), run the non-destructive Blender 5.3 video report generator through `heavy_lock.py`:

```powershell
python C:\Ouiki\UnrealProjects_Framework\_tools\heavy_lock.py --game <Game> -- python C:\Ouiki\UnrealProjects_Framework\_tools\fp_hand_studio\fp_process_video.py --blend "<blend_path>" --frame <N> --side <l|r> --prop <PropMeshName> --out "<out_dir>\process_report.mp4"
```

## What the Video Shows (5 Stages)
1. **Base Open Palms:** Neutral straight-wrist open palms (scale `1.000`).
2. **Prop Seated on Open Palm:** Target prop placed onto the open palm before curling fingers.
3. **Finger & Thumb Curl:** Gradual curl into the saved grip with 3/4 orbit.
4. **Color-Coded 360° Contact & Clipping Orbit:** Red=Thumb, Yellow=Index, Green=Middle, Blue=Ring, Purple=Pinky, Grey=Palm, Cyan=Prop.
5. **Rigid-Body Gravity Simulation (`-9.81 m/s²`):** Detaches the prop as an `ACTIVE` rigid body (`friction=0.65`) against the posed `PASSIVE` hand mesh (`72` frames) and stamps live prop displacement (`mm`) on screen so any slip or penetration push-out is immediately visible.

## Delivery Rules
- Always verify the `.mp4` exists and is non-empty, copy it to the conversation artifact directory if presenting it, and report the exact observed physics displacement (`mm`) honestly.
