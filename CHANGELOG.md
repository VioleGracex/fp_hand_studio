# FP Hand Studio — Changelog

> **Versioning Rule (`MAJOR.MINOR.PATCH`):**
> - Every update to `_tools/fp_hand_studio/` (including `fp_hand_audit_sheet.py`) increments by `+0.0.1`.
> - `PATCH` and `MINOR` are strictly single-digit (`0..9` — never `0.0.10`): `x.y.9 → x.(y+1).0`, `x.9.9 → (x+1).0.0`.
> - `MAJOR` is unbounded (`9.9.9 → 10.0.0`, `10.0.1`, ...).
> - Always keep `bl_info["version"]` in `blender_addon/fp_hand_studio/__init__.py` synchronized with the top entry here.

---

## 2.4.1 (2026-12-29)
- A load carried between two hands (keg, crate) is no longer refused with NO SUPPORT. Each hand was judged alone, so two palms pressing a keg from opposite sides could never pass. When both hands have 2 or more contacts of their own on the same item, one hand may now push against the other. A single hand, or a second hand that hardly touches, is judged as before. Result field `support_from_both_hands`. Test: `tests/two_hand_support_check.py <PropMesh> [frame]`, on a blend with both hands on one item.

## 2.4.0 (2026-12-26)
- README clips redone with a hand that keeps its shape. The hand in the 2.3.9 clips had a squashed thumb base (skin stretched up to 9.5x, limit 1.9x); the new hammer, screwdriver and torch grips pass every check, skin included.
- `compose_readme_media.py` takes the items to show with `--items`, and says "Passed" only when the full contact check passed.

## 2.3.9 (2026-12-25)
- New README clips: one goblet held with typed angles (too loose, too tight) next to the studio grip, and one hand closing on three items. Hand and item stay fully in the picture, at full README width. The old matchbox clips are removed.
- `render_readme_media.py` renders such clips from any solved grip and stops if a hand or item would be cut off; `compose_readme_media.py` joins them into GIF and MP4 with the measured contact numbers.
- README version and pose count corrected.

## 2.3.8 (2026-12-24)
- `fp_hand_audit_sheet.py` writes `<sheet>.json` beside every sheet (result, grip, side, prop, frame, blend). The v1 gate reads it as proof of a grip (item AN-13).
- `tests/wrist_straighten_check.py` checks the forearm hint against the pronation limit the add-on uses, and no longer stops when a roll can't be read.

## 2.3.7 (2026-12-24)
- T-pose rigs no longer get both arms built backwards. The builder read "forward" from shoulder to hand; with the arms straight out that is a centimetre or so of noise. When it is under a quarter of the arm length, forward now comes from the shoulder line and up. Rigs with the arms reaching forward are unchanged.
- "Fingers together" no longer fans the fingers out on slim hands with close knuckles. The neutral rays opened until a gap test passed that no angle could pass, up to 24 deg; they now stop at the hand's own rest fan. On such a rig a pose script written with `spread_ref: closed` gives narrower fingers when run again (saved poses are unchanged). Test: `tests/neutral_fan_check.py`.

## 2.3.6 (2026-12-22)
- Finger angles read back exactly as written. The pose reader unpacked the knuckle in the wrong rotation order, so spread drifted with flexion (0 at 45 deg read -2.2; worst 20.7 deg at 85) and every read-close-write pass of `close_to_contact` walked the finger sideways, fanning curled fingers apart. Test: `tests/angle_round_trip_check.py` (20.65 -> 0.00 deg; limit audit unchanged).
- Note for scripts: set the four fingers in one `grip_sequence`. One at a time, a straight neighbour blocks the sideways set and the finger keeps its old spread.

## 2.3.5 (2026-12-19)
- ROM v2 coupling (only with `FPHS_ROM=v2`): elbow straight + fingers closed (MCP+PIP > 120) refuses wrist extension over 60 (joint_rom.json "wrist_ext_vs_elbow_fingers").

## 2.3.4 (2026-12-19)
- ROM v2 coupling (only with `FPHS_ROM=v2`): wrist flexed past 40 deg refuses a finger curled more than 120 deg (MCP + PIP), from joint_rom.json "wrist_flexion_vs_grip" (tenodesis). Existing games unchanged.

## 2.3.3 (2026-12-19)
- ROM audit: wrist judged per axis (flex 85 / ext 75 / radial 25 / ulnar 35) instead of a 70 cone; elbow signed (flex 155, hyperext 10 refused); arm limits read from `_shared/JointROM/joint_rom.json` "body"; fallback finger table synced with the json (PIP 0..100, spread 20, twist tol 5). Sources: AAOS 1965, CDC/Soucie 2011 dataset.

## 2.3.2 (2026-12-18)
- Fix (correct pose refused, SodiumSwell diver): `fp_rig_builder.py` guessed the palm from the hand bone's +Z, so on a
  full-body rig with other hand axes both forearms started pronated 85 deg (limit 80) and every squeeze was refused. The
  builder now measures `hk.forearm_roll_deg` and spins CTRL_Hand about the forearm to 15 deg from thumb-up. Rebuild old
  edit files.

## 2.3.1 (2026-12-18)
- Fix (wrong pose passing, AshenBrazier, ANATOMY_MISTAKES row 92): curled fingers fanned 29 deg and 1.9 cm apart passed every
  check. `check_hand_collisions` now returns `fingers_ok`, `finger_pairs` and `finger_faults`: neighbouring first sections may
  spread 20 deg straight down to 3 deg at 90 flexion, and curled neighbours stay within 1 cm. The geometry is in
  `finger_spread.py`, shared with `_tools/anatomy_gate.py clips`. Regression: `tests/finger_spread_check.py`.

## 2.3.0 patch (2026-12-16, version number unchanged so live sessions keep connecting)
- Fix (false refusal, 17 Dec, LeadboundVigil): `set_wrist_sliders` turned the hand alone, so a hand holding a rod
  was refused as "thumb hit SM_Rod" on every turn. It now takes `carry_prop` like `set_hand_transform` and turns the
  held prop rigidly with the hand before the gate runs.
- Fix (wrong pose passing, 17 Dec, CopperShutter): `set_hand_transform` with a `look_basis` the arm cannot take (the
  palm direction needs more forearm roll than the limit) left its 8-round loop 109-149 deg off and still answered
  success, with the wrong pose keyed. Over `LOOK_TOL_DEG` (5 deg) the pose is now restored and the call is REFUSED with a
  hint (turn the prop to the hand's natural roll, or move the elbow pole). Regression: `tests/look_basis_refuse_check.py`.
- Fix (wrong pose passing, 17 Dec, CopperShutter): the forearm-roll limit was measured from the BIND pose. On a T-pose
  palms-down rig (Quaternius UBC) the builder's default pose read +-85 and the gate only refused roll that grew past the
  starting value, so a 170 deg palm flip on the left arm passed. `hand_kinematics.forearm_roll_deg` now measures
  pronation/supination from the ANATOMICAL neutral (thumb toward the shoulder side of the bent forearm, palm to the
  thigh), from joint positions only (shoulder, elbow, wrist, index and pinky knuckles), so no bind pose or bone axis
  enters it: + = pronation (thumb toward the body), - = supination. `measure_arm_violations` fails
  `forearm_<side> roll` past `ARM_LIMITS["FOREARM_PRONATION"]` = 80 deg each way (human range, AAOS); under
  `ANAT_ROLL_MIN_BEND` (15 deg elbow bend) the neutral is undefined and the roll is not judged (straight arms already
  fail reach). The bind-relative per-joint skin caps (wrist twist 35, elbow twist 20, twist-bone forearm 60) are
  unchanged; the old total is kept as `forearm_twist_bind_deg` for reports. The forearm-roll hint uses the new measure.
  Regression: `tests/anatomical_roll_check.py`; `wrist_straighten_check.py` reads the new cap. Version number unchanged
  (2.3.0) so live sessions keep connecting.
  The gate's "joint limit worse" test also refuses a signed limit crossed to the other side (a forearm flipped from 85
  supinated to 85 pronated read as the same size and passed); `look_basis_refuse_check.py` now fails a "reached" answer
  that lands outside the roll range. Run on the CopperShutter and HeckleTheOracle edit files: anatomical_roll,
  look_basis_refuse, wrist_straighten, unkeyed_prop_move and finger_hinge all OK. AshenBrazier's saved file fails
  look_basis/unkeyed (its brazier already sits 3.7-5.2 mm in the pinky) and the left wrist straighten (17.1 deg, straight
  arm so roll is not judged): neither touches roll. joint_distance_check needs RopeExample's OCArms_HBMHold7.blend,
  which is not on this machine.
- Fix (thin prop through a finger passed): `squeeze_to_contact` and `check_grip_contact` judged depth only from skin
  VERTICES inside the prop. A 6 mm iron ring slipped between the ring finger's vertices: the squeeze read "contact, 0 mm"
  with the ring through the finger (26 arm/prop triangle crossings on ring_02/03), and the safety gate, which measures
  bone capsules, then refused the whole squeeze at 6.3 mm, so every squeeze on the AshenBrazier ring grip failed.
  One capsule measure now serves all three: `tactile_physics.digit_capsules_vs_mesh` (the gate's `_digit_vs_prop_mesh`
  delegates to it). The squeeze bisects on max(skin depth, capsule depth) and stops clear; `check_grip_contact` reports
  `capsule_pen_mm` per digit and fails `PROP THROUGH FINGER` over the 1.5 mm limit.
- Fix (squeeze curled a finger into the palm): a finger that could not reach the prop (the pinky under a ring's falling
  arc) walked on to its joint limits into the palm, and the gate refused the whole squeeze (6.2 mm). The squeeze now
  treats a finger-into-palm/neighbour overlap over the gate's limit as too deep and keeps the last clear pose
  (`reached_contact: false` for that finger).
- Fix (SKIN WARP false fail on dense hands, 17 Dec): the stretch ratio counted sub-millimetre edges. On a MakeHuman hand
  two web edges between ring and pinky (0.85 and 1.46 mm long) read 2.0-2.5x in any hook or fist while moving under 1 mm
  (about 1.7 px at the play camera). An edge now counts only if it also grows more than `SKIN_EDGE_MIN_GROWTH_MM`
  (1.0 mm, `grip_limits.py`). The Quaternius UBC hand's 2.4x stretch was on 5 mm edges and still fails.
- Regression: `tests/thin_prop_through_finger_check.py` (arm/prop triangle crossings per finger bone).
- Fix (gate refused with a false 56.9 mm after any refusal, 17 Dec): `_restore_pose` swapped the backed-up action back,
  and the next update re-applied its keys over the pose it had just restored. Every un-keyed change (`save_key: false`
  curls) snapped back to the keyed pose, so the following command was judged on a straight hand. The pose is now set
  again after the action swap.
- Fix (gate and squeeze read a prop clear while the grip check said every finger sinks 4-5 mm, 17 Dec): the gate measured
  only bone capsules. On a MakeHuman hand the palm-side knuckle-crease skin sits 4-10 mm outside the proximal capsules.
  The gate now also runs `tactile_physics.skin_vs_props`, the same skin probe as `check_grip_contact` (finger volar and
  dorsal plus palm vertices against the prop's real triangles), and takes the deeper of the two. Gate and grip check now
  agree (5.17 mm vs 5.17 mm on the AshenBrazier bail).
- Fix (`bake_export_ue5` exported the rest pose, 17 Dec): in Blender 5 setting `PoseBone.select` no longer selects the
  bone, so the bake's `only_selected=True` baked only bones that already had keys. Every arm came out hanging in its rest
  pose and only the prop bone moved (AshenBrazier A_AB_Idle). The bake now runs on all bones (`only_selected=False`,
  as the skill already said) from a clean basis; the CTRL_ bones are still removed before export.
- Fix (clips 100x too small in UE, 17 Dec): clips were exported under the rig's name (`FP_Arms_Rig`). UE folds an armature
  node named like the mesh's own ("Armature" for a Blender export) into the root with its unit scale, but dropped
  `FP_Arms_Rig` with its x100, so the arms played in metres inside a centimetre mesh. `fp_rig_builder` now records the
  arms FBX's armature name (`scene["fp_export_armature_name"]`) and the bake exports under it.
- Fix (clips in metres from a cm rig, 17 Dec): the builder normalises a UE cm rig (scale 0.01) to scale 1, so baked
  clips carried metre bone data while the skinned mesh FBX is in cm; UE left the arms in rest pose, or (imported at
  uniform scale 100) put a x100 scale on the root bone and drew every bone 100x. The builder now records
  `fp_export_cm_rig` and `fp_export_scale_options = FBX_SCALE_ALL` for such rigs; the bake then gives the temp rig the
  source layout back (all heads/tails read first, then x100; location keys x100; object scale 0.01) and exports
  FBX_SCALE_ALL. Proven by importing 4 variants in UE 5.8: only this one reads cm bones with scale 1 on every bone.
- New (17 Dec): `set_hand_transform` takes `carry_prop: "<prop mesh>"`: the held prop moves rigidly with the hand
  (its frame relative to the hand bone is kept) and the safety gate checks the joint move. Moving a holding hand
  alone into the still prop was refused as sinking skin.
- Fix (17 Dec): scripts that remove keyframes must remove by index from a fresh `keyframe_points` read; holding
  KeyFrame wrappers across removals or keying crashed Blender (EXCEPTION_ACCESS_VIOLATION in Keyframe_co_get).
- Fix (17 Dec): a refusal inside a command that had already rolled back once (nested tries) crashed the outer
  rollback with "StructRNA of type Action has been removed". `_restore_pose` now falls back to the rig's live action.
- Also outside the studio: `_tools/twist_check.py` resolved a relative `--rest x.blend` against the drive root after its
  factory reset and died with no verdict; paths are made absolute first.
- Regression: `tests/gate_matches_grip_check.py` (a refused command keeps un-keyed curls; gate depth >= the grip check's skin depth).
- Live Blender: reinstall (`python install_addon.py`) to get the fix there; headless calls use this folder.

## 2.3.0 (2026-12-16)
- New: `set_hand_transform` takes `max_wrist_bend_deg`. After placing, it turns the hand's aim toward the forearm, about the
  wrist, until the wrist bend is under that many degrees (the IK forearm follows, so it re-measures up to 12 rounds), and
  returns `wrist_bend_before_deg`, `wrist_bend_deg` and `aim_turned_deg`, plus a `warning` when the aim alone can't do it.
  Pass 14 to stay under the 15 deg WRIST BEND grip check. PlumbRidiculous (`search()` for the straightest wrist) and
  TerracottaTail (aim-toward-forearm step in `fp_squeeze.py`) each wrote this themselves. Re-check the grip afterwards:
  the hand's aim has changed.
- New: forearm-roll hint. A REFUSED message (single command or `grip_sequence`) now ends with `HINT:` when a forearm was
  already rolled at least 80% of its 60 deg limit before the command, naming the side and the roll. TerracottaTail's arm
  rig left each forearm at 85 deg, so every grip failed on ARM ROM before the fingers closed, and the refusals named only
  a finger. Successful pose commands also report `forearm_roll_deg` per side in `safety_gate`.
- `hand_kinematics.forearm_roll_deg` and `wrist_bend_world_deg` are shared helpers (the same numbers the checks use).
- Regression: `tests/wrist_straighten_check.py` (any studio .blend; run on a copy). Passed on PlumbRidiculous and
  TerracottaTail arms: a 28.5 and 21.2 deg cocked wrist came to 13.7 deg with the hand within 0.01 mm of its place;
  the hint fired at an 85 deg roll and stayed quiet at 21 deg.
- Version 2.2.9 -> 2.3.0: a live Blender GUI with the old addon is told to reinstall (`python install_addon.py`, restart
  Blender). Headless calls use this folder and need nothing.

## 2.2.9 patch 4 (2026-12-16, version number unchanged so live sessions keep connecting)
- Fix (garbled non-ASCII paths): `mcp_server.py` read requests in the Windows ANSI codepage instead of UTF-8, so a path
  under `C:/Users/<Cyrillic name>/...` reached Blender as mojibake and `render_hand_preview` failed with "access denied"
  on a folder that does not exist (SixChargesOfPowder, 14 Dec; the lane worked round it by rendering into the game folder).
  stdin and stdout are now UTF-8, and headless Blender's output is decoded as UTF-8. Regression: `tests/unicode_args_check.py`.
- Fix (move silently undone): `set_prop_transform(save_key=False)` on a prop bone that already has keys looked done,
  but the next frame change put the prop back, so every later check measured the old place (PlumbRidiculous folio,
  14 Dec: "every measurement stays identical to 0.1 mm"). The result now carries `unkeyed_on_animated: true` and a
  `warning`. Regression: `tests/unkeyed_prop_move_check.py` (run on a studio .blend with a keyed prop).
- Live MCP sessions pick the server fix up only after their FP Hand Studio server restarts (a new session, or a
  reconnect).

## 2.2.9 patch 3 (2026-12-14, version number unchanged so live sessions keep connecting)
- Fix (false OPEN WRAP in animated clips): `wrap_check.wrap_coverage` counted fixed 10 deg bins whose zero was
  `ax.orthogonal()`, a direction that turns with the prop's world orientation. Moving the whole arm with an unchanged fist
  shifted the bin edges and flipped the reading between 290 and 300 deg (TerracottaTail: the rest grip passed, every clip
  frame of the same grip failed). The covered arc is now the union of 10 deg arcs centred on each near skin vertex's
  angle: the same for any hand orientation and never larger than the true spread plus 10 deg. Reproduced and re-run on
  TerracottaTail `Tools/blender/fp_clips.py`.

## 2.2.9 patch 2 (2026-12-13, version number unchanged so live sessions keep connecting)
- Fix (correct pose refused): on voxel (blocky) hands the PAD ORIENTATION check failed fingertips whose pad faces the prop
  (TerracottaTail whip grip: middle dot -0.63, ring -0.47). The pad direction was the area-average of every distal vertex
  within 63 deg of the palm side, and a voxel tip's corner and rounded-end normals tilt that average toward the tip.
  `tactile_physics.classify` now also keeps `distal_pad` (the pad's own faces, within ~37 deg), and the check takes the
  better of the two estimates. A nail or side press fails both, so no wrong pose passes; smooth hands are unchanged
  whenever the old estimate already passed. Reproduced and re-run on TerracottaTail `Tools/blender/fp_grip.py`.

## 2.2.9 patch (2026-12-13, version number unchanged so live sessions keep connecting)
- Fix: the palm box ran to the middle knuckle for every finger. Ring and pinky knuckles sit up to 1.5 cm further back, so a
  flat or relaxed hand was refused with "Pinky hit Palm skin". The box now ends at each finger's own knuckle
  (`hand_kinematics.py`, digits vs palm). Found on HeckleTheOracle (whoisEllie hands): Relaxed Idle, Spread and Cupped Palm
  were refused; Closed Fist at full depth must still be refused when the tips go into the palm.

## 2.2.9 (2026-12-11)
- Fix (wrong pose passing): RopeExample's right wrist warped into an S-bend/candy-wrapper (`3.02x` skin edge
  stretch, `60.4 deg` sideways bend, `76.7 deg` twist) and still passed `check_grip_contact` and the audit sheet.
- New: `hand_kinematics.measure_joint_distance_violations(rig, side)` checks parent->child head distance, parent-tail->child-head
  separation, bone length stretch/squash (`2.5%`), non-unit bone scale (`0.02`), and adjacent MCP knuckle spacing
  (`max(2.0 mm, 3.0%)`), wired into both the pose safety gate (`_pose_safety_state`) and `check_grip_contact`.
- New: `tactile_physics.verify_tactile_physics` now checks deformed skin edge stretch (`SKIN WARP`, limit `1.9x`),
  `measure_arm_violations`, and `wrist_bend_deg` (`WRIST BEND`, limit `15 deg`).
- Fix: `measure_arm_violations` only widens the wrist roll cap from `35 deg` to `60 deg` when the skinned mesh actually
  carries `lowerarm_twist_*` vertex weights (`> 0.1`); otherwise it enforces the `35 deg` bare-wrist cap.
- Limits centralized in `grip_limits.py` and `_shared/JointROM/joint_rom.json` (`distances`).
- New regression test `tests/joint_distance_check.py`; `install_addon.py` re-run.

## 2.2.8 (2026-12-10)
- Fix (correct pose REFUSED): `apply_hand_preset` refused a whole fist or handle preset when only its thumb sank 7 to 11 mm
  into the index (presets solved on a slimmer hand, applied to the RopeExample MPFB and Rocketbox gloves). The
  four fingers now keep the full preset and the thumb is eased back from the preset toward its previous pose in 10%
  steps until the gate is clear; the result reports `thumb_eased` per side. Other faults still refuse as before.
- `apply_pose_to_hand` takes `digits` to pose only some digits.

## 2.2.7 (2026-12-10)
- Fix (wrong pose passing): a `hold` on a slender prop passed `check_grip_contact` with the palm 2 cm off the rope and
  the fingers touching one side only (RopeExample rope hold: 180 and 250 deg wrap; the person saw the hand
  sitting on the rope, not round it). New `wrap_check.py` (studio root, called from `tactile_physics.verify_tactile_physics`) measures how far round the prop's long axis the hand's skin
  reaches (10 deg bins within radius + 12 mm). A hold on a prop at least 4x longer than thick now fails with
  `OPEN WRAP` under `wrap_check.MIN_WRAP_DEG` (300). The result carries `wrap` (radius, degrees,
  skin inside the prop). The radius is the 90th-percentile distance from the axis, so a twisted rope is measured at
  its strand crests, not its valleys.
- Fix: the add-on in Blender's user addons was a stale 2.2.3 copy, and headless scripts that `import fp_hand_studio`
  after Blender enabled it got that copy, so dispatch fixes after 2.2.3 did not run there. The wrap check therefore lives
  in the shared modules (always loaded from this folder), and `install_addon.py` was re-run.

## 2.2.6 (2026-12-10)
- Fix: the other-hand clipping check (`OppositeHand_L/R` in `check_grip_contact` / `check_hand_collisions`) reported
  impossible clips of 115 to 205 mm on a two-hand rope hold (RopeExample), with the hands 20 cm apart. The
  other hand is an open skin patch, so its signed distance flips behind the patch. No point can sit more than about
  15 mm inside a hand, so readings past `OPP_HAND_MAX_DEPTH_MM` (40 mm) are now ignored as flipped signs; real clips
  (under 40 mm) are still reported.

## 2.2.5 (2026-12-09)
- New: `game_holds/` keeps the real holds made with the studio in games, with an index (`game_holds.json`) and a
  status for each. First entry, Musket_Matchlock (status unfinished_good_enough). It holds the edit blend, the
  baked hold mesh, the musket prop, the gun-frame export and `HOLD.md`, which covers the grips, the procedural motion
  set with its timings, and what is still missing (no keyed reload clips, fingers baked rigid, thumb over the sight
  centre, no audit sheet).
- Fix: `SERVER_VERSION` was still 2.2.0 while the add-on went to 2.2.3/2.2.4. The live version guard compares them
  exactly, so every live call was refused. Both are now 2.2.5.

## 2.2.4 (2026-12-09)
- New: `Docs/motion_reference/FP_MOTION_RULES.md`, distilled from the person's FP research guides 00-11. It covers grip anatomy (metacarpal cup, cascade, thumb opposition, trigger finger kept straight outside aim/fire), arm angles, the IK_Gun two-hand socket pattern, the weight beats and phase timelines per weapon and action (matchlock included). Every number was checked against JOINT_LIMITS, and section 0 lists where our limits win (supination 65-80 deg capped at 60 forearm + wrist, jab pronation 85 deg, pistol support cant 35-45 deg). `SOURCES.md` lists every bundle source and its licence.
- New: 12 presets in `hand_poses_library.json` (32 total): Musket Stock-Wrist Grip (Ulnar), Trigger Finger Indexed, Forestock Cradle (Musket, Deep), C-Clamp Handguard, Ramrod Pinch-Draw, Paper Cartridge Pinch, Thumb Cock Pull, Bolt Handle Grasp, Pump Slide Grip, Grenade Spoon Grip, Saber Grip, Pull-Ring Hook. They were solved on SK_BV_FPArms because the SK_RuthArmsMH rig is on the unplugged F: drive. Both hands came out with 0 skin overlaps and 0 ROM violations. Each has an `arm` note (forearm roll, wrist deviation). The 20 existing presets are unchanged.
- `solve_preset_library.py`: `--only "A,B"` (or `NEW`), `--merge` and `--rig-name`. These add or re-solve named presets without regenerating the library.
- New: `motion_templates.json` (29 action templates: phase key times plus beats) and `motion_guard.py --beats <template>` (plus `--weapon-object`). The beat check looks for:
  - a counter-move before the action;
  - a snap into contact within `max_s` that then stops;
  - a 3-15% overshoot then settle;
  - a recoil kick of 0.08 s or less, with recovery 2.5-6x the kick.
  The analysis is pure Python (`analyse_beats`), and SPEED and BEATS must both pass.
- New test `tests/motion_beats_check.py`: a good synthetic clip passes every beat and a bad one fails every beat; every template is checked for form.
- Clip catalogue: Pogle FP Melee (CC0) added, 9 first-person clips; it can be found with "... first person". The whoisEllie MIT FP rig was copied to `_library/Animations/` as the socket reference.
- Study sheets for packs we may not ship (LESED, CuiGames) were added in `_reference/fp_motion_study/` (strips plus `timing.json`, no keys). FPSTP has no skeleton in the bundle, so it was not opened.

## 2.2.3 (2026-12-09)
- New: `grip_sequence` runs a list of pose commands (place the open hand, set the prop, squeeze the fingers, thumb)
  as one gated change: only the finished pose is judged against the pose before the first step, with the same
  limits, and every step rolls back on a fault. Gating each step refused every approach to a correct wrap grip,
  because the open hand placed at the stock touches it before the fingers close (musket example B-59). Steps may be
  marked `optional` (a failing optional step is skipped and reported).
- New: `finger_to_point` (contact_solver) aims one finger's pad at a point on a prop face (index on a trigger):
  spread / MCP / PIP searched inside the joint limits, self-contact poses skipped, then closed with close_to_contact;
  reports the pad miss in mm.

## 2.2.2 (2026-12-09)
- Fix: `set_hand_transform` with `look_basis` applied one rotation delta from the current hand frame; the hand's rotation
  rides the IK forearm, so once the elbow moved the result missed the asked frame by 25-75 deg (musket example B-59). It
  now re-applies the remaining delta until the measured frame is within 0.3 deg (8 rounds max) and returns
  `look_error_deg`.

## 2.2.1 (2026-12-09)
- Fix: the safety gate's prop mesh test (`_digit_vs_prop_mesh`) signed the distance by the nearest face's normal only.
  Where the nearest feature is an edge or vertex (points far from the prop, props built from overlapping parts) the
  sign flipped and a hand parked 1.3 m from a musket read as 1253 mm deep, blocking every prop and hand move
  (musket example B-59). A point outside the prop's own box is now always outside, as in `tactile_physics`.

## 2.2.0 (2026-12-08)
- `check_grip_contact` gains `orient` {palm_dir, thumb_dir, tol_deg, space}: the palm normal and the thumb side of the
  hand frame are compared with the asked directions (held prop's axes by default) and a miss fails with
  WRONG GRIP ORIENTATION. Contact alone passed a right hand lying palm-down over a rifle wrist, fingers draped
  across the top (musket example B-39); the expected rifle grip is palm on the stock side, thumb over the top.
- `hand_frame` P is the palm normal (a straight index pad faces +P) and S runs index->pinky; `orient` compares
  palm_dir with P and thumb_dir with -S. (classify_hand_vertices' `palm` list holds every hand vertex with an
  is_gripping_side flag: averaging it does not give the palm direction.)

## 2.1.9 (2026-12-08)
- `fp_hand_audit_sheet.py --extended-ok <digits>`: the sheet's PASS/FAIL badge runs the same contact check as
  `check_grip_contact`, but had no way to pass `extended_ok`, so a trigger-finger grip that passed in the studio
  showed FAIL (STRAIGHT FINGER) on its sheet.

## 2.1.8 (2026-12-08)
- Elbow pole inward bound moved from the shoulder line to the body midline (rig builder + `widen_elbow_pole_ranges`).
  The pole sits on the ray from the shoulder-wrist line through the elbow; with the wrist across the chest (rifle stock,
  two-hand hold) a down-pointing elbow puts the pole inboard of the shoulder, so every such hold was refused
  (MusketExample R1: 0 of 300k sampled holds passed). Elbows crossing the midline are still refused.
- `widen_elbow_pole_ranges` picks the inward side from the sign of the midline offset (it chose by `max_x > 0.3`,
  so a bound already widened on the right was left at the shoulder line).
- `find_rig_mesh` ignores meshes parented to a single bone (held props): a prop with more vertices than the hand was
  taken for the hand, and every squeeze/contact check said "The hand mesh cannot be its own held prop".

## [2.1.7] — 2026-12-08
- **The shared ROM table was missing on this PC:** `_load_joint_rom()` looked for `_shared/JointROM/joint_rom.py` (7d32d56), which never landed here, so every pose used the typed fallback (MCP twist tolerance 0.5 deg, spread 25 deg at any flexion). The table now exists (`_shared/JointROM/joint_rom.json` + `.py`), with sources: AAOS, Hume 1990, a pooled finger-ROM table (PMC4372184), the cascade sign (PMC6436119), MCP abduction vs flexion (collateral ligaments). Finger/thumb rows added to `_reference/JOINT_LIMITS.md`.
- **MCP abduction narrows with flexion:** `spread_limit(mcp)`: 20 deg straight down to 3 deg at 90 deg, measured from the finger's neutral parallel ray. `measure_rom_violations` checks it at every flexion (the old check skipped spread above 70 deg).
- **Flexed fingers converge (cascade sign):** the curled fingertips fanned outward (index-pinky DIP spacing / knuckle spacing 1.06-1.15 in GRIP/CLENCH; a real fist converges). Coupled MCP axial rotation per finger at 90 deg flexion (index +8, middle 0, ring -6, pinky -12, scaled by flexion) now gives 0.87-0.97 (GRIP) and 0.81-0.90 (CLENCH) on the two MusketExample hands. The twist check allows only that coupled value +-5 deg.
- **Neutral finger rays follow the middle finger and respect thickness:** `closed_alpha` assumed the wrist->middle-knuckle line runs along the middle finger (`clamp(mid*0.4, +-4)`). On the MPFB hand the middle finger sits 10.5 deg off it, so the index was pulled 22 deg into the middle finger and crossed it 6.4 mm in a relaxed curl (what read as broken proximal phalanges). The neutral now uses the middle finger's own ray, and `_open_neutral_rays` opens outer fingers until straight neighbours keep `NEUTRAL_GAP_M` (3 mm) of skin clearance. Relaxed overlap 6.4 -> 1.0 mm (side-by-side contact at the knuckle line, which thick fingers really have).
- **Palm box face from the palm hollow:** the palm-side face of the palm OBB came from the 88th percentile of all palm vertices (thenar/hypothenar eminences), about 1 cm proud of the hollow where fingertips land; a fist was refused 10-19 mm short. It now comes from the central/distal palm (35th percentile of its palm-side half). Fist stop 10.9-19.1 -> 6.5-16.4 mm on the MPFB hand: a real-mesh palm test is still to do.
- Pinky MCP flexion to 95 deg, thumb IP hyperextension to -10 deg (pose).
- `SERVER_VERSION` was still 2.1.2 while the add-on was 2.1.6 (the live version guard refuses on a mismatch): both 2.1.7.
- New regression `tests/finger_hinge_check.py` (curl-plane skew, neighbour crossing, convergence ratio, ROM violations per preset and hand).

## [2.1.6] — 2026-12-08
- **Every elbow under a held fore-stock was refused:** `Elbow_Pole_Range` allowed the pole only 0.14 m inward of its rest, and the rest pole sits ~0.5 m outboard of the shoulder, so the pole could never come inside ~0.43 m off the shoulder line. With the elbow forced far out, a left hand on a musket fore-stock needed 75°+ of forearm roll at every pose (musket example B-23: 0 of millions of two-hand holds passed). The inward bound now reaches the shoulder's own line (`_pole_inward_reach`); crossing toward the chest past it is still refused. `widen_elbow_pole_ranges(rig)` applies it to edit blends built before 2.1.6.

## [2.1.5] — 2026-12-08
- **Palm-up support grips were refused on rigs with forearm twist bones:** `set_hand_transform` puts all forearm roll on the hand (the twist bones spread it along the forearm skin), but the gate still capped hand-vs-lowerarm twist at the bare-wrist 35°. A left hand cradling a musket fore-stock palm-up (41–46°, forearm total under 60°) was refused at every elbow (musket example B-23). With `lowerarm_twist_*` bones on that side the cap is now the forearm-roll total (60°, JOINT_LIMITS); rigs without twist bones keep 35°.

## [2.1.4] — 2026-12-08
- **Re-merge after d85f8a5:** that merge took the remote `tactile_physics.py`, `hand_kinematics.py`, `mcp_server.py` and add-on files and dropped the local 2.0.9–2.1.2 fixes (`verify_tactile_physics(extended_ok=...)` failed with an unexpected kwarg, the bisect squeeze was gone). Redone as a 3-way merge (base e91dd34): the bisect `squeeze_to_contact`, STRAIGHT FINGER / extended_ok, the `bake_export_ue5` tool entry and the CMC palm frame are back, and the remote's `close_to_contact` / `thumb_to_face` / `rest_curl` tools and ROM-table limits stay. The remote's `thumb_pad_axis: bone_y` option now applies to MCP/IP only, signed to agree with the measured pad direction.

## [2.1.3] — 2026-12-08
- **Merge d85f8a5 dropped the gate's helpers:** `hand_kinematics._arm_chain`, `_rel_delta`, `measure_arm_violations`, `thumb_pad_dir` and the `ARM_LIMITS` / `_ARM_WORDS` / `_UPPER_WORDS` / `THUMB_TARGET_PALMAR_M` constants were lost when the merge took the remote file, so every gated pose command failed with AttributeError. Restored verbatim from 03e2ec3; the merged ROM-table loading is kept.

## [2.1.2] — 2026-12-08
- **check_hand_collisions agrees with the gate:** it still tested props by their bounding box, so a baton grip that `check_grip_contact` and the safety gate both passed was reported as "Index hit SM_Baton 5.3 mm" (a box corner). It now uses `_hand_overlap` (box broad phase, real-mesh refine), like the gate.

## [2.1.1] — 2026-12-08
- **CMC frame restored:** 2.1.0 also gave the thumb's base joint (thumb_01, CMC) the measured pad frame. From the wrist the index knuckle lies almost along that bone, so the frame came out noisy: palmar abduction swung the thumb into the middle finger (abd 30 -> 13 mm into Middle) and every baton grip's parked thumb sank into the handle. CMC now uses the palm frame S*0.92+P*0.38 (`THUMB_CMC_REF_S/P`, same in `fp_rig_builder`); MCP and IP keep the measured pad frame. Rebuild the edit file.

## [2.1.0] — 2026-12-08
- **Thumb hinge measured, not assumed:** both `HandModel` and `fp_rig_builder` built the thumb's pad direction from a fixed mix of the across-palm and palm-normal directions, and the two used different numbers (S*0.92+P*0.38 vs S*0.85+P*0.52). On the GloveExample glove rig, MCP/IP flexion swung the tip *away* from the index (70 -> 125 mm), the MCP/IP controls' 0..55 deg limit blocked the closing direction (the person was stuck at -0.5 deg), and opposition swung the thumb behind the hand. The new shared `hand_kinematics.thumb_pad_dir` aims the pad at a point 25 mm in front of the index knuckle. Verified on the real control: flexion now closes the tip toward the index (79 -> 43 mm) and into the palm (109 -> 51 mm). Rebuild the edit file (`fp_rig_builder.py`) to get the new control rolls.
- **Snap Thumb to Pinch passes the gate on thick hands:** the solver placed the pads `gap_mm` apart using pad thickness and ignored the target finger in its collision cost, while the gate tests the fatter capsules. Every snap on a glove landed 4.5-4.7 mm deep and was REFUSED. The target gap now opens until the distal capsules only kiss (0.3 mm), and the target finger counts in the solver's collision cost. Verified: the snap now passes the gate, collision-free.
- Not solved: on the fused-finger glove the snap still stops 8.8 mm short of the index pad (thick capsules).

## [2.0.9] — 2026-12-07
- **Gate tests the real prop, not its box:** `_pose_safety_state` (and the live Collision Guard after a box hit) measured finger capsules against the prop's bounding box, so a finger wrapped correctly round a round or tapered handle hit a box corner and was REFUSED. Seen on the BatonExample baton: 3.1 mm by box, 0.61 mm by mesh. The new `_digit_vs_prop_mesh` takes a signed BVH distance to the prop's triangles, and the box stays only as the live guard's broad phase.
- **Squeeze lands on contact:** `squeeze_fingers_to_surface` used fixed steps that jumped over the 0..PEN_MAX window, bounced for 18 steps and left the last pose unchecked (3.3 mm deep). It now walks to a bracket, bisects to contact, and never leaves a pose that sank too deep.
- **Straight fingers fail a hold:** in a `hold`, a finger that touches nothing and curls under `HOLD_FINGER_CURL_MIN_DEG` (45) fails with STRAIGHT FINGER. Name deliberate ones in the new `extended_ok` argument of `check_grip_contact`.
- Server version synced (it still read 2.0.7).
- **Live version guard:** an old 2.0.5 copy in Blender's user addons loaded first and answered the live bridge, so live sessions ran with no safety gate (a thumb-into-middle preset at 4.6 mm went through unrefused). `ping` now reports `addon_version` and `addon_file`, and the server refuses every live command when the live addon's version is not its own: run `install_addon.py`, then restart Blender.

## [2.0.8] — 2026-12-07
- **Opposite-hand obstacle is the hand only:** `check_grip_contact` built its `OppositeHand_*` obstacle from every vertex of the other side, sleeves included. A solidified sleeve (open shell, inward inner faces) flipped the signed distance and failed every grip with an upper arm hundreds of mm "inside" the other hand (BatonExample steward, 518 mm). It now uses the other hand's digit and palm vertices.

## [2.0.7] — 2026-11-30
- **Held prop vs your own arms:** `check_grip_contact` now tests every held prop against both forearms, twist bones and upper arms (every 2nd skin vertex, signed BVH distance). A prop more than `HELD_LIMB_PEN_MAX_MM` (0.5 mm, `grip_limits.py`) inside an arm fails with `PROP THROUGH ARM`. Hands may touch the prop; arms may not pass through it. The result has a `held_vs_limbs` block.
- **Wrist and elbow limits in the safety gate:** `hand_kinematics.measure_arm_violations` reads the live pose against rest (sign-safe, swing/twist about the bone axis): wrist bend 70 / roll 35, elbow bend 145 / twist 20, forearm roll 60 total (`_reference/JOINT_LIMITS.md`). The gate refuses a new arm or finger limit break, or an existing one made more than 1 degree worse; improving a bad joint is allowed.
- **Roll pops:** `motion_guard.audit_motion_speed` fails any wrist or forearm twist change over 45 degrees between two frames (`roll_jump_deg`), in fast windows too.
- **Fixes:** server version matches the addon; `bake_export_ue5` is a mutating command (refused while another file is open, like the others); stale paths in this file; the workflow no longer claims limits stop every break.

## [2.0.6] — 2026-11-29
- **Safety gate on every scripted change:** the live Collision Guard only ran from the open window (Pose mode, active bone), so MCP and headless calls skipped it and a finger-into-palm pose was saved unseen. `dispatch_mcp_command` now checks every pose-changing command (`apply_hand_preset`, `apply_finger_preset`, `set_wrist_sliders`, `move_wrist`, `snap_thumb_pinch`, `set_hand_transform`, `set_prop_transform`, `set_finger_angles`, `squeeze_to_contact`, `solve_painted_grip`) for finger-finger/palm overlap, hand-into-prop depth and new joint-limit breaks. If the command makes any of them worse past `grip_limits.py`, the pose and keys are rolled back and the call fails with `REFUSED` and the reason. A successful call returns a `safety_gate` summary.

## [2.0.5] — 2026-11-29
- **Safety:** headless runs only when nothing could be sent to a live Blender, and need `blend_path` (no default file). A timeout after sending is an error, never a second run. Live calls are refused when another file is open. A bad client no longer stops the bridge. Headless runs use `--factory-startup`, so they use this repo's addon, not an older installed copy.
- **Contact check (breaking):** `verify_grip_physics` is now `check_grip_contact`, with required `grip_type` (`pinch`/`hold`) and `target_prop_name`. The palm is tested, nail and side presses are caught, limits live in `grip_limits.py`, and the made-up holding force is gone. The audit sheet uses the same distance query and limits, takes `--grip`, shows the FP view, and shows `CHECK ERROR` instead of hiding errors.
- **No one-game names:** prop bones are found from the rig; `set_prop_transform` takes any prop and a generic sliding part; placing a prop unhides it. Scripts no longer use fixed `D:` or one-game default paths for their own files. New `install_addon.py`.
- **False successes:** export, thumb snap, wrist sliders, prop transform and studio camera now raise when they do nothing. Paint solve keys the wrist. Palm painting is removed.
- **Motion:** `motion_guard.py` has a speed check command and fails when it checked nothing. The three matchbox-only audits are removed. The video drop clip is labelled as an illustration (`--mass-kg`).
- **Skills:** rewritten as general guides; the matchbox rules are in `Docs/examples/matchbox_grip.md`.
- Not done: bridge authentication, rig spawner, upper-arm limits, cross-rig retargeter, Paint-to-Grip v2.

## [2.0.4] — 2026-11-28
- **Added Inner Volar Pad Orientation Gate (`dot(N_pad, N_prop) <= -0.70`)** in `_tools/fp_hand_studio/tactile_physics.py`:
  - Classifies each digit's distal inner fingerprint patch (`distal_volar`) and computes its world-space mean outward pad normal `N_pad`.
  - Fails `verify_grip_physics` with `PAD ORIENTATION FAIL` whenever a touching digit presses with its side edge or fingernail (`dot(N_pad, N_prop) > -0.70`) instead of its soft inner pad.
- **Added Volar Pad Visual Highlight & Pad-Align Readout** in `_tools/fp_hand_studio/fp_hand_audit_sheet.py`:
  - Brightens each digit's distal inner volar pad patch in `--xray` mode and reports `Pad align: PASS/FAIL` in `audit_stats.json` and the contact sheet header.
- **Updated `.claude/skills/fp-hand-posing/SKILL.md`** with the mandatory inner-pad alignment rule.
- **Files Changed:** `_tools/fp_hand_studio/tactile_physics.py`, `_tools/fp_hand_studio/fp_hand_audit_sheet.py`, `_tools/fp_hand_studio/blender_addon/fp_hand_studio/__init__.py`, `_tools/fp_hand_studio/CHANGELOG.md`, `.claude/skills/fp-hand-posing/SKILL.md`.

## [2.0.3] — 2026-11-28
- **Upgraded `--xray` Audit Mode to Exact Closed-OBB Penetration + Dual X-Ray** in `_tools/fp_hand_studio/fp_hand_audit_sheet.py`:
  - Replaced open-shell raycast parity with exact local-OBB signed distance (`_obb_signed_dist_mm`), eliminating false positives on open-ended sleeves (`SM_MatchboxSleeve`).
  - Made the hand mesh semi-translucent (`72%` opacity) in `--xray` mode so any prop corner buried inside the Grey palm or thumb web is immediately visible from all 6 sides.
  - Added separate **Palm clip** vs **Finger clip** vertex counts & max depths in the header bar plus an automatic **`CLIP FAIL`** (red) / **`CLEAN`** (green) badge.
- **Files Changed:** `_tools/fp_hand_studio/fp_hand_audit_sheet.py`, `_tools/fp_hand_studio/blender_addon/fp_hand_studio/__init__.py`, `_tools/fp_hand_studio/CHANGELOG.md`.

## [2.0.2] — 2026-11-28
- **Added `--xray` Ghost Prop + Glowing Vertex Dot Audit Mode** in `_tools/fp_hand_studio/fp_hand_audit_sheet.py`:
  - Renders props as 12% transparent ghost surfaces with bright emissive outline edges so penetrating and contacting vertices are visible straight through the prop from every angle.
  - Spawns merged emissive dot clouds at exact evaluated world-space vertex positions: **Neon Red** (`(1.0, 0.02, 0.25)`) for penetrating vertices inside the prop BVH, and **Neon Green** (`(0.08, 1.0, 0.28)`) for valid surface contact vertices (`<= 1.5 mm`).
- **Files Changed:** `_tools/fp_hand_studio/fp_hand_audit_sheet.py`, `_tools/fp_hand_studio/blender_addon/fp_hand_studio/__init__.py`, `_tools/fp_hand_studio/CHANGELOG.md`.

## [2.0.1] — 2026-11-28
- **Added `--wireframe` / BVH Vertex-Intersection Audit Mode** in `_tools/fp_hand_studio/fp_hand_audit_sheet.py`:
  - Renders non-destructive `ShaderNodeWireframe` edge overlays on both hand meshes and color-coded props across all 6 close-up views + FP view.
  - Evaluates the target prop's world-space deformed `BVHTree` against every target-side hand vertex, painting penetrating vertices (`inside == True`) in neon magenta-red `(1.0, 0.0, 0.35)` and reporting `Inside verts`, `Max pen (mm)`, and `Contact verts (<=1.5mm)` directly in the contact sheet header.
- **Added Color-Coded 6-Side Audit System** (`_tools/fp_hand_studio/fp_hand_audit_sheet.py`):
  - Paints all 5 digits by bone vertex weight (Thumb=Red, Index=Yellow, Middle=Green, Ring=Blue, Pinky=Purple, Palm=Grey) with proximal-to-tip brightness gradient, paints props in high-contrast Cyan/Orange/Hot Pink, and masks out the opposite hand during close-up shots to eliminate near-clip camera artifacts.
- **Files Changed:** `_tools/fp_hand_studio/fp_hand_audit_sheet.py`, `_tools/fp_hand_studio/blender_addon/fp_hand_studio/__init__.py`, `_tools/fp_hand_studio/CHANGELOG.md`.

## [2.0.0] — Baseline
- Contact-solved 20-pose hand library, right-click per-finger presets, live Snap Thumb to Pinch, Interactive Collision Guard, clamped wrist sliders, tactile physics verification, grip painter, and 1-click UE5 FBX bake & export.
