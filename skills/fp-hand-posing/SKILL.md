---
name: fp-hand-posing
description: >-
  Pose and animate first-person hands holding props in Blender 5.3 with the
  fp-hand-studio MCP server, then check contact and clipping. Use when posing FP
  hands, recreating a reference grip, holding any prop, or animating one- or
  two-handed actions for a UE5 first-person game.
---

# First-person hand posing (`fp-hand-studio`)

Tool folder: `D:\UnrealProjects\_tools\fp_hand_studio`.
Also load `human-anatomy` before posing or judging hands.

## Before posing
1. **Need:** the arms rig (UE bone names), the prop mesh, which hand holds it, and the grip (pinch, hold or other, with a reference or description). If the hand or grip is unclear, ask one question.
2. **Build the edit file** (once per game). Write `<Game>/Tools/fp_rig_config.json`. Required keys: `game_dir`, `out_blend`, `export_dir`, `arms_fbx`, `camera.eye`. Each entry in `props` needs `name`, `fbx`, `bone`, `frame_mode` (`box`: `bone_x`, `bone_z`; `shaft`: `bone_dir`, `bone_n`). The helper bones must exist in the arms FBX.
   ```powershell
   python D:\UnrealProjects\_tools\heavy_lock.py --game <Game> -- D:\steam\steamapps\common\Blender\blender.exe -b -P D:\UnrealProjects\_tools\fp_hand_studio\fp_rig_builder.py -- <config.json>
   ```
3. **Connect:** call `ping`, then `get_rig_state` (prop names, reach, wrist bend). Pass `blend_path` on every call: live calls are refused if another file is open, and headless runs need it. Use live Blender when it is open. Never close the user's Blender.
4. After an error that says a command "may or may not have run", read `get_rig_state` before sending it again.

## Pose order
1. Place the prop (`set_prop_transform`).
2. Place elbows, then hands (`set_hand_transform`). Keep wrists nearly straight (15° or less) and reach at 90% or less, so elbows stay bent. To turn a hand inward, move its elbow out and down. If a wrist stays cocked, pass `max_wrist_bend_deg: 14` to `set_hand_transform` (2.3.0) instead of writing your own aim search, then re-check the grip. A refusal ending in `HINT: forearm_<side> is already rolled ...` means the forearm is twisted near its limit: roll it back before posing fingers.
3. Start from the nearest preset (`apply_hand_preset`), then set each digit (`set_finger_angles`).
4. Close the grip: `squeeze_to_contact` (four fingers, needs `target_prop_name`) and `snap_thumb_pinch` or thumb angles. Or paint finger zones (`paint_grip_zone`) and run `solve_painted_grip` (needs `grip_type`). There is no palm zone.

## What a good grip looks like
- The item could not fall: something carries its weight from below, or two sides squeeze it. Larger or heavier items need more contacts and the palm.
- Soft pads press, not nails or finger sides. Turn the wrist or thumb roll until the pad faces the surface.
- The grip fits the object: wrap a handle, pinch a thin item, cradle a large one. Follow the reference over any habit.
- All five fingers have natural bends. Idle fingers curl loosely and touch nothing by accident.
- The camera can read what the item is and the part that matters.

## Check every held pose
Run both, on each hand that holds something, on every key pose and several in-between frames.

1. **Contact check:** `check_grip_contact` with `side`, `grip_type` (`pinch` = thumb and finger squeeze; `hold` = two or more contacts carry or squeeze it) and `target_prop_name`; add `extra_held` for extra parts of the same item. It measures skin contact and clipping only (limits in `grip_limits.py`). It knows nothing about mass or balance, so `passed` does not prove the item would stay put. Never call a pose passed while it fails, or with `check_environment=false`.
2. **Six-side sheet**, then look at every panel and the first-person view:
   ```powershell
   python D:\UnrealProjects\_tools\heavy_lock.py --game <Game> -- python D:\UnrealProjects\_tools\fp_hand_studio\fp_hand_audit_sheet.py --blend <edit.blend> --frame <N> --side <l|r> --prop <Mesh> --grip <pinch|hold> --xray --out <sheet.png>
   ```
   `PASS`/`FAIL` is the contact check. `NO CLIP` (no `--grip`) says nothing about the grip. Drop `--xray` for a solid colour sheet. A headless sheet reads the saved file, so save first.

Look for: air gaps, anything passing through the item, the other hand or scene, kinked wrists, locked elbows, odd finger bends. If a panel does not show the contact, say so instead of passing it.

For a quick look: `render_hand_preview` with `angle` = `fp`, `palm`, `side` or `three_quarter`.

## Motion rules and timing (2.2.4)
- Read `_tools/fp_hand_studio/Docs/motion_reference/FP_MOTION_RULES.md` before keying any FP action. It covers grip anatomy (metacarpal cup, finger cascade, thumb opposition, trigger finger kept straight outside aim/fire), arm angles, the IK_Gun two-hand socket pattern, the weight beats and phase timelines per weapon and action. Section 0 lists where our joint limits override the research numbers.
- New presets: Musket Stock-Wrist Grip, Trigger Finger Indexed, Forestock Cradle (Musket), C-Clamp, Ramrod Pinch-Draw, Paper Cartridge Pinch, Thumb Cock Pull, Bolt Handle Grasp, Pump Slide Grip, Grenade Spoon Grip, Saber Grip, Pull-Ring Hook. Each has an `arm` note (forearm roll and wrist deviation) for the IK pose.
- Put keys at the phase times in `_tools/fp_hand_studio/motion_templates.json`, scaled to your clip length. After baking, run `python motion_guard.py --blend <file> --start A --end B --beats <template>`. It checks the counter-move before the action, a fast snap into contact that stops, a 3-15% overshoot then settle, and the recoil kick vs recovery. It passes only when SPEED and BEATS both pass.
- Learning from clips we may not ship (`_reference/fp_motion_study/`): watch the strips and use `timing.json`, then key our own motion. Never import, retarget or copy their keys or files. Shippable FP clips: `clip_search.py "<action> first person"` (Pogle FP Melee CC0).

## Animated clips
- Key poses with `save_keyframe`. After keying, run `motion_guard.unwrap_action_eulers(action)` in Blender to stop 360° spins.
- Speed check on every frame (needs the saved file; mark deliberate fast beats with `--fast`):
  ```powershell
  python D:\UnrealProjects\_tools\heavy_lock.py --game <Game> -- python D:\UnrealProjects\_tools\fp_hand_studio\motion_guard.py --blend <edit.blend> --start <F0> --end <F1> --fps 30 --fast <A-B>
  ```
- Show actions as clear beats: reach, grip, act, release. The item moves only while gripped.
- Export with `bake_export_ue5` once the checks pass.

## Report
Say which frames and hands were checked, the results, the sheet paths, and anything not checked.

A worked two-prop case (box in one hand, thin stick in the other): `D:\UnrealProjects\_tools\fp_hand_studio\Docs\examples\matchbox_grip.md`.
