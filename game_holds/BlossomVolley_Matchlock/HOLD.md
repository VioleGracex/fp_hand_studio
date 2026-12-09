# BlossomVolley: two-hand musket hold. Status: UNFINISHED, good enough

Made in FP Hand Studio for BlossomVolley on 8 and 9 Dec. The cards are B-23, B-37, B-42, B-51, B-59 and B-73. It shipped in the game build, and the person accepted it for now. Start from it for any long gun held in two hands, then finish the items under "Not finished".

## Files
| File | What it is |
|---|---|
| `BVArms_B73_r.blend` | Studio edit blend: the SK_BV_FPArms rig with both hands solved on the musket (open it in Blender with the add-on) |
| `SM_BV_FPArmsHold.fbx` | The baked hold: both arms posed round the gun as one static mesh (what the game draws) |
| `SM_BV_MatchlockProp.fbx` | The musket prop the grips were solved on |
| `fp_hold_export.json` | Gun frame data: camera in gun space, muzzle and match points, mesh boxes (cm) |

## The grips (both pass `check_grip_contact`, including the orientation check)
| Hand | Grip | Closest preset |
|---|---|---|
| Right | Wraps the stock wrist from below. Thumb along the top, index straight on the guard (trigger discipline), three fingers wrapped. Forearm runs low to the bottom right; wrist about 9° | Musket Stock-Wrist Grip (Ulnar) + Trigger Finger Indexed |
| Left | Carries the fore-end from below: palm up, thumb along the near side, fingers round the far side | Forestock Cradle (Musket, Deep) |

## The motion set (procedural, in `BlossomVolley/Source/BlossomVolley/Private/BVGunner.cpp`)
There are no keyed clips. The posed hold is one rigid piece that the game moves in camera space, pivoting at the stock wrist.

| Motion | How it moves |
|---|---|
| Hip carry | The solved camera pose (`GunInCam`, made by `Tools/gen_hold_pose.py`). The view sway lags the turn (interp 10, ±1.5°). The walk bob is 1.6 cm. |
| Cheek raise while charging | Lifts 3 cm up and 2 cm back along the view, with no sideways pull |
| Aim down sights (RMB) | Eases hip → sight line in 0.22 s (SmoothStep), with the rear notch and front post on the view axis. The view goes 84 → 62°. |
| Shot kick | Kick 1 → 0 (FInterpTo 7), with a muzzle flash lasting 0.09 s |
| Re-shoulder dip | Moves 3 cm back and 7 cm down, plus 4° pitch and −3° roll, on a sine. The whole hold moves; the arms never swing on their own. |
| Wall pull-back | A sweep along the real barrel line swings the gun muzzle-up across the chest (port arms), so it never goes through walls |
| Hit jolt | Camera shake for 0.35 s (B-84, B-87) |
| Throw / grab | G throws the musket (the hands hide); E grabs one from a rack or from a fallen rifleman (B-60, B-65) |

## Not finished (do these before calling it a reference)
- No keyed hand clips: reload, ramrod, priming and cocking are not animated. The game replaced reloading with picking up new muskets. Key them with the templates `matchlock_fire` and `musket_reload_fast` (`motion_templates.json`), and check them with `motion_guard.py --beats`.
- The hold is baked as one rigid static mesh, so the fingers can't move during the shot or the grab.
- Lane 1's review frames show the left thumb covering the middle of the iron-sight view. That isn't fixed yet.
- There is no six-side audit sheet of the final B-73 pose kept with these files. Render one with `fp_hand_audit_sheet.py` before reusing it.
- The rig is BlossomVolley's own (SK_BV_FPArms). For another game, solve again on that game's arms with these grips as the targets.
