---
name: fp-hand-posing
description: >-
  Anatomical and physics-credible first-person hand and prop posing workflow
  for Blender 5.3 using the fp-hand-studio MCP server. Use when posing FP hands,
  recreating reference grips/actions, holding props, or animating two-handed
  interactions in UE5 first-person games.
---

# First-Person Hand & Prop Posing (`fp-hand-studio`)

Follow these invariants whenever posing first-person hands or held props from a reference or brief.

## 0. Pre-Posing Rig Normalization Gate (Run on Every Imported FP Hand Rig)
Before posing any newly imported FP hand rig (`.fbx`/`.blend`), verify via `get_rig_state` that the rig is normalized for `fp-hand-studio`. **Never pose or run `solve_painted_grip` / `squeeze_to_contact` on an un-normalized rig.**

1. **Scale == `1.000` (Meters):** `arm_length_m` must be `0.30–0.65 m` (never `> 1.0 m`). If imported at `0.01` (UE5 cm scale), apply object scale on armature + mesh to `(1.0, 1.0, 1.0)` before building `CTRL_*` bones and `WGT_*` widgets.
2. **Exact 1:1 Arm IK, Bicep/Elbow ROM & Twist Safety (`|hand_world_m - ctrl_pos_m| <= 0.005 m`):**
   - Compute `arm_length_m` and `90%` reach clamps from **joint-to-joint head distances** (`(lowerarm.head - upperarm.head) + (hand.head - lowerarm.head)`), never disconnected FBX stub tails.
   - Bridge arms through roll-aligned `CTRL_Bicep_L/R` (`LOCAL YXZ` limit, axial roll `<= 85°`) -> `IK_Upper` -> 1-DOF `IK_Lower` (`lock_ik_y/z = True`, flexion `12°..145°`) -> `IK_Match` (`use_inherit_rotation = False` on `lowerarm`, `POSE` space), with `CTRL_Elbow_L/R` clamped outward & below shoulder height and `Clamp_Reach_90pct` targeting static `Shoulder_Anchor`.
   - Route `lowerarm_twist_01/02` through forearm-aligned `CTRL_TwistDrv -> CTRL_TwistOff` adapters (never direct `LOCAL Y` copy on UE5 FBX twist bones whose local Y points sideways).
3. **Joint-to-Joint Finger Math, Knuckle-Line Roll & Rig-Tag Isolation:**
   - Derive finger `yw` and `seg_len` from joint-to-joint head vectors (`b_next.head_local - b.head_local`) and curl hinges from knuckle line `S_w = pinky_01 - index_01` (`X_curl = +S_w` left, `-S_w` right; `zw = X_curl x yw`) so pre-curled rest poses never squish or reverse `Open Palm (Flat)`.
   - Never apply rig-specific `rig_solved` overrides (e.g. `SK_RuthArmsMH`) unless the rig name explicitly matches.
4. **Pose Mode & Bone Collections:** Put all deform and `IK_*` helper bones in hidden `99_Deform_Internal`, keep `01_Wrists_and_Props` and `02_Fingers` visible, and always leave/save the `.blend` in **`POSE` mode** so color-coded controls and gizmos appear immediately in Blender GUI.

## 1. Forearm-First Alignment (Never Kink the Wrist)
- **Move elbows before rotating hands.** A relaxed human wrist continues straight along the forearm line (`0°–15°` deviation).
- If a hand must aim inward toward the center of the frame, move its elbow pole (`CTRL_Elbow_L/R`) **outward and down** so the forearm approaches at a natural diagonal (~35–45°) and flows straight into the metacarpals.
- **Hard check:** Inspect both sleeves in the camera render. Vertical sleeves with inward-bent hands (`> 25°` ulnar/radial kink) are always a fault.

## 2. Physics-Credible Multi-Point Prop Support
- Judge every hold as if gravity and friction were active: *if physics turned on, would the prop fall or tip?*
- **Box / solid prop hold:** Require at least a **3-point cradle**:
  1. **Thumb** firmly underneath the **bottom face** carrying weight upward (never just brushing a front corner).
  2. **Index + Middle** (2+ fingers) clamping the **top edge and back/side wall** so the prop cannot tip forward or sideways.
  3. **Palm / thenar web** hugging close to the prop side (eliminate hollow triangular air gaps).
- **Thin shaft hold (match, pen, key):**
  - Use **flat-to-flat thumb–index pad pinch** (not a tall hollow "O" arch), with the **middle finger tucked right behind/underneath** for stability.
  - Leave realistic protruding shaft leverage (~2–2.5 cm) clear of the fingertip pads so the working tip reads cleanly in silhouette.

## 3. Prop Orientation & Zero-Gap Contact
- **3/4 Readability:** Yaw held props (~35–40° around vertical) when both a front label and a side interaction surface (e.g. striker strip) matter to the camera.
- **True Contact:** Active tips (e.g. match head on striker strip, finger pads on box faces) must press firmly onto the target surface (`0–0.5 mm` contact, no floating air gap, `0 mm` deep clipping).

## 4. MCP Execution, Live GUI First & Side-by-Side Verification Loop
0. **Live Blender GUI First (Never Default to Headless):**
   - **Never pass `force_headless: true`** on `fp-hand-studio` MCP calls unless the user explicitly asks for headless/batch mode or no GUI can be opened. Always check `ping` first to connect over `live_tcp` so the user sees edits live in Blender.
   - **Opening / Reloading Blender GUI:** Before launching a `.blend` for the user, close any stale `blender.exe` instance holding the old file/TCP port (or reload live), launch the GUI without `-b` in the interactive desktop session (`BypassSandbox: true`), restore/focus the window (`ShowWindow(SW_RESTORE)` + `SetForegroundWindow`), and **verify both** `MainWindowHandle != 0` with a non-empty `MainWindowTitle` **and** `ping` returning `"mode": "live"` (`"_transport": "live_tcp"`) on the target `.blend` path before telling the user it is open.
   - **Bone-Visible GUI Verification (Never Judge Rigging From Bone-Hidden Renders):** When verifying rig normalization, base poses, or bone alignment, capture the live Blender 5.3 GUI viewport with `sp.overlay.show_overlays = True` and `sp.overlay.show_bones = True` using `bpy.ops.screen.screenshot(filepath=...)` (never `render_hand_preview` / `Shift+Alt+Z` alone).
   - **Required Evidence Matrix (Use the Exact Verification Tool for the Task):**
     | Task Type | Required Visual Evidence | Required Numeric / Physics Evidence | Never Use Alone |
     | :--- | :--- | :--- | :--- |
     | **Rig normalization / Base pose / Arm-Elbow-Bicep alignment** | Live Blender GUI screenshot (`bpy.ops.screen.screenshot`) with `show_overlays=True` & `show_bones=True` (3/4 + FP) | `get_rig_state` (`scale=1.0`, `arm_length_m`, `reach_pct <= 90%`, `wrist_bend_deg <= 15°`, `elbow_outward_m > 0`) | Bone-hidden EEVEE renders (`Shift+Alt+Z` / `render_hand_preview`) |
     | **Finger grip / Prop hold / Collision check** | **Color-coded 6-side contact sheet** (`fp_hand_audit_sheet.py`: Red Thumb, Yellow Index, Green Middle, Blue Ring, Purple Pinky, Grey Palm, Cyan Prop; centered on `middle_01_{side}` for long props) | `verify_grip_physics` (`passed == true`, `max_pen_mm <= 1.5 mm`) + `check_hand_collisions` (`0.0 mm`) | Bone-only screenshots or FP-camera-only views |
     | **Multi-frame animation / Action clip** | Color-coded 6-side sheets on key beats + mid-motion frames | `motion_guard.audit_motion_speed` + `verify_grip_physics` on key + mid frames | Frame 1 check only |
   - **Verification Names (User Prompt Shorthand):** When the user requests any of these names, run the exact mapped check:
     | Name | What It Is | Underlying Tool |
     | :--- | :--- | :--- |
     | **`FP Shot`** | Clean first-person camera render | `render_hand_preview(camera="FP_Camera")` |
     | **`Close-Up`** | Tight zoomed crop on one hand/wrist/prop | `FP_Camera` render + tight crop on target hand |
     | **`Color Sheet`** | 6-side solid color-coded contact sheet (no X-Ray) | `fp_hand_audit_sheet.py` |
     | **`X-Ray Sheet`** | 6-side ghost + clip/pad overlay + `CLEAN` badge | `fp_hand_audit_sheet.py --xray` |
     | **`Physics Gate`** | Numeric gravity, pinch, pad-alignment & collision check | `verify_grip_physics` + `check_hand_collisions` |
     | **`Bone Check`** | Live Blender GUI viewport with bones + rig metrics | `get_rig_state` + GUI screenshot (`show_bones=True`) |
     | **`Strip`** | Multi-frame `FP_Camera` sequence strip | Blender headless renders + PIL stitch |
     | **`Speed Check`** | Per-frame wrist/finger speed & Euler-unwrap audit | `motion_guard.audit_motion_speed` |
     - **Combos:** **`Quick check`** = `FP Shot` + `Physics Gate`; **`Full pose check`** = `Close-Up` + `X-Ray Sheet` + `Physics Gate`; **`Full clip check`** = `Strip` + `Speed Check` + `X-Ray Sheet` + `Physics Gate` on key/mid frames.
   - **When Information Is Not Enough (Stop & Ask / Report Gap):**
     - Before posing a prop or action: if handedness (1-hand vs 2-hand), grip style (overhand/underhand/pinch), or prop target/reference is missing or ambiguous, **ask 1–2 targeted questions** instead of guessing.
     - During verification: if a tool returns `NO HELD PROP`, frames the wrong target, or hides required geometry (bones/contact surfaces), **do not claim pass** — fix the framing/detector or report the exact verification gap first.
1. Inspect rig, camera basis, arm reach, and prop OBBs via `get_rig_state`.
2. Orient props first (`set_prop_transform`) to match camera readability and yaw.
3. Align **forearms & elbow poles** first (`set_hand_transform` with `elbow_pos_m` / `elbow_offset_cm`), then position hands with straight wrists (`reach_pct <= 90%`).
4. Apply closest base preset (`apply_hand_preset`), then sculpt per-digit support (`set_finger_angles`) and pinches (`snap_thumb_pinch`).
5. **Mandatory Physics & Multi-Frame Collision Gate (HARD STOP — NEVER SKIP OR RATIONALIZE!):**
   - Run `verify_grip_physics` (`tactile_physics.verify_tactile_physics`, `check_environment=True`) on **both hands across EVERY keyframe AND mid-motion in-betweens** (not just pose 1!).
   - **Hard Pass Criteria for every held prop:**
     - `passed == true` AND `holds_under_gravity == true` AND `pad_alignment_ok == true` (NEVER excuse or rationalize a `GRAVITY FAIL` or `PAD ORIENTATION FAIL`).
     - **Inner Volar Pad Alignment:** Always align each pressing/pinching digit's soft inner volar pad (`dot(N_pad, N_prop) <= -0.70`) via `pronation_roll` (thumb) and wrist roll before closing a pinch or press — **never press with the thumb side, knuckle, or fingernail**.
     - Real opposing pinch (`opposing_dot <= -0.60`, e.g. thumb pressing left/bottom wall vs. 2+ finger pads pressing opposite wall) **AND/OR** real upward bottom support (`push_normal.z > 0.35`) carrying weight against gravity.
     - `max_pen_mm <= 1.5 mm`, `dorsal_clip_mm <= 1.5 mm`, `Palm clip == 0v (0.00 mm)` in `--xray` OBB audit, and zero `environment_collisions` (including `OppositeHand_L/R` or hollow sleeves).
   - Never deliver, save as final, or export a pose/clip while `verify_grip_physics` returns `passed: false`.
6. **Mandatory Color-Coded 6-Side Contact Sheet Audit (All Sides — Never Judge From FP Alone!):**
   - Run the non-destructive color-coded 6-side sheet generator (paints **Thumb=Red, Index=Yellow, Middle=Green, Ring=Blue, Pinky=Purple, Palm=Grey** with proximal→tip brightness gradient, AND paints **held/scene props in high-contrast Cyan / Orange / Hot Pink** so any mesh intersection or overlap pops immediately, masks out the opposite hand so it never slices the camera, and renders Front, Back, Thumb-Side, Fingers-Side, Top, Bottom + full FP):
     ```powershell
     python _tools/fp_hand_audit_sheet.py --blend "<blend_path>" --frame <N> --side <l|r> --prop <PropMeshName> --out "<out_sheet.png>"
     ```
   - Visually inspect EVERY panel of the color-coded sheet + `fp` view to verify:
     - Forearms are diagonal & wrists are straight (`wrist_bend_deg <= 15°`)
     - Soft inner thumb pad (**Red**) presses firmly against its supporting face (no floating gap, no corner clipping)
     - Opposing fingers (**Yellow/Green/Blue/Purple**) genuinely press the opposite side wall / bottom edge with `0 mm` air gap in **side, top, and bottom** views
     - If gravity turned on right now, the prop could NOT slide down, tip forward, or drop out of the hand
     - Zero clipping into props from any angle

## 5. Biomechanical Speed Lock & Euler-Unwrap Guard (`motion_guard.py`)
- **Always run `motion_guard.unwrap_action_eulers(act)`** after keying any animation so `rotation_euler` F-Curves never wrap `±360°` (`+175° → -175°`) and `rotation_quaternion` bones never flip sign.
- **Always run `motion_guard.audit_motion_speed(rig, f0, f1, fast_windows=...)`** across **every single frame**:
  - **Calm Handling:** Wrist linear `≤ 0.45 m/s`, wrist angular `≤ 180°/s`, finger joints `≤ 240°/s`.
  - **Fast Strike / Action Beat (`fast_windows`):** Wrist linear `≤ 1.20 m/s`, wrist angular `≤ 320°/s`, finger joints `≤ 300°/s`.
- Never deliver a clip that fails the speed lock or has any frame-to-frame wrist snap.
