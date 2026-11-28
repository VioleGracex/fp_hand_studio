# FP Hand Studio — Changelog

> **Versioning Rule (`MAJOR.MINOR.PATCH`):**
> - Every update to `_tools/fp_hand_studio/` or `_tools/fp_hand_audit_sheet.py` increments by `+0.0.1`.
> - `PATCH` and `MINOR` are strictly single-digit (`0..9` — never `0.0.10`): `x.y.9 → x.(y+1).0`, `x.9.9 → (x+1).0.0`.
> - `MAJOR` is unbounded (`9.9.9 → 10.0.0`, `10.0.1`, ...).
> - Always keep `bl_info["version"]` in `blender_addon/fp_hand_studio/__init__.py` synchronized with the top entry here.

---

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
- **Added Volar Pad Visual Highlight & Pad-Align Readout** in `_tools/fp_hand_audit_sheet.py`:
  - Brightens each digit's distal inner volar pad patch in `--xray` mode and reports `Pad align: PASS/FAIL` in `audit_stats.json` and the contact sheet header.
- **Updated `.agents/skills/fp-hand-posing/SKILL.md`** with the mandatory inner-pad alignment rule.
- **Files Changed:** `_tools/fp_hand_studio/tactile_physics.py`, `_tools/fp_hand_audit_sheet.py`, `_tools/fp_hand_studio/blender_addon/fp_hand_studio/__init__.py`, `_tools/fp_hand_studio/CHANGELOG.md`, `.agents/skills/fp-hand-posing/SKILL.md`.

## [2.0.3] — 2026-11-28
- **Upgraded `--xray` Audit Mode to Exact Closed-OBB Penetration + Dual X-Ray** in `_tools/fp_hand_audit_sheet.py`:
  - Replaced open-shell raycast parity with exact local-OBB signed distance (`_obb_signed_dist_mm`), eliminating false positives on open-ended sleeves (`SM_MatchboxSleeve`).
  - Made the hand mesh semi-translucent (`72%` opacity) in `--xray` mode so any prop corner buried inside the Grey palm or thumb web is immediately visible from all 6 sides.
  - Added separate **Palm clip** vs **Finger clip** vertex counts & max depths in the header bar plus an automatic **`CLIP FAIL`** (red) / **`CLEAN`** (green) badge.
- **Files Changed:** `_tools/fp_hand_audit_sheet.py`, `_tools/fp_hand_studio/blender_addon/fp_hand_studio/__init__.py`, `_tools/fp_hand_studio/CHANGELOG.md`.

## [2.0.2] — 2026-11-28
- **Added `--xray` Ghost Prop + Glowing Vertex Dot Audit Mode** in `_tools/fp_hand_audit_sheet.py`:
  - Renders props as 12% transparent ghost surfaces with bright emissive outline edges so penetrating and contacting vertices are visible straight through the prop from every angle.
  - Spawns merged emissive dot clouds at exact evaluated world-space vertex positions: **Neon Red** (`(1.0, 0.02, 0.25)`) for penetrating vertices inside the prop BVH, and **Neon Green** (`(0.08, 1.0, 0.28)`) for valid surface contact vertices (`<= 1.5 mm`).
- **Files Changed:** `_tools/fp_hand_audit_sheet.py`, `_tools/fp_hand_studio/blender_addon/fp_hand_studio/__init__.py`, `_tools/fp_hand_studio/CHANGELOG.md`.

## [2.0.1] — 2026-11-28
- **Added `--wireframe` / BVH Vertex-Intersection Audit Mode** in `_tools/fp_hand_audit_sheet.py`:
  - Renders non-destructive `ShaderNodeWireframe` edge overlays on both hand meshes and color-coded props across all 6 close-up views + FP view.
  - Evaluates the target prop's world-space deformed `BVHTree` against every target-side hand vertex, painting penetrating vertices (`inside == True`) in neon magenta-red `(1.0, 0.0, 0.35)` and reporting `Inside verts`, `Max pen (mm)`, and `Contact verts (<=1.5mm)` directly in the contact sheet header.
- **Added Color-Coded 6-Side Audit System** (`_tools/fp_hand_audit_sheet.py`):
  - Paints all 5 digits by bone vertex weight (Thumb=Red, Index=Yellow, Middle=Green, Ring=Blue, Pinky=Purple, Palm=Grey) with proximal-to-tip brightness gradient, paints props in high-contrast Cyan/Orange/Hot Pink, and masks out the opposite hand during close-up shots to eliminate near-clip camera artifacts.
- **Files Changed:** `_tools/fp_hand_audit_sheet.py`, `_tools/fp_hand_studio/blender_addon/fp_hand_studio/__init__.py`, `_tools/fp_hand_studio/CHANGELOG.md`.

## [2.0.0] — Baseline
- Contact-solved 20-pose hand library, right-click per-finger presets, live Snap Thumb to Pinch, Interactive Collision Guard, clamped wrist sliders, tactile physics verification, grip painter, and 1-click UE5 FBX bake & export.
