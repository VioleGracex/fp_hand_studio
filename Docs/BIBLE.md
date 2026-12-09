# FP Hand Studio — Engineering & Animation Bible

> **Repository:** `D:\UnrealProjects\_tools\fp_hand_studio`  
> **Stack:** Blender 5.3+ (Python / `bpy` / `gpu` / `BVHTree`), Unreal Engine 5.8+, Pure-Stdlib JSON-RPC 2.0 MCP Server  
> **License:** 100% CC0 / MIT / In-House ($0.00 Spend, Parsewave-Compliant)

---

## 1. Mission & Core Philosophy
**FP Hand Studio** is a reusable, anatomy-first First-Person Hand & Arm Animation Studio for Unreal Engine 5.8+ games. It bridges **artist-friendly Blender 5.3 controls** (Unity-style gizmos, visual pose gallery, studio cameras, Paint-to-Grip) with **autonomous AI control** via a 20-tool MCP server (`127.0.0.1:9877` live GUI + headless fallback).

### The 5 Non-Negotiable Invariants
1. **Forearm-First Alignment (Never Kink Wrists):** Move elbow poles (`CTRL_Elbow_L/R`) outward/down so forearms flow straight into the hands (`wrist_bend_deg <= 15°`). Forearm twist uses **`YXZ`** Euler order (outer pure-twist Y) so rotating from the wrist handle never gimbal-snaps.
2. **Strict AAOS Anatomical ROM:** Every finger, thumb, wrist, elbow, and shoulder joint stays strictly within clinical AAOS limits (`hand_kinematics.LIMITS`).
3. **Contact on the real skin:** Grips are checked against the evaluated deformed mesh: soft inner skin touches, nails and sides do not count, the palm is tested, and other objects and the other hand must stay clear. This is a geometry check. It does not simulate mass, friction, torque or balance.
4. **Skeleton-Agnostic `(F, S, P)` Representation:** All poses are stored in rig-independent anatomical coordinates (`F` = forward along hand, `S` = index→pinky, `P` = palm normal), intended for cross-rig transfer (the retargeter is not built yet).
5. **Clean UE5.8 Export:** Every clip bakes to deform-only bones and strips all `CTRL_*` helper bones before FBX export.

---

## 2. Module Map

| File | Responsibility |
| :--- | :--- |
| `hand_kinematics.py` | Pure-math `(F, S, P)` hand frame, AAOS ROM limits, depsgraph-free FK, 5-DOF `ThumbSolver`, capsule collision checker |
| `tactile_physics.py` | Deformed-mesh pad, nail and palm classifier, contact and clipping check, `squeeze_fingers_to_surface` |
| `grip_limits.py` | Shared limits for the contact check and audit sheet |
| `motion_guard.py` | Rotation unwrap, the speed check and the timing-beat check (`--beats`, 2.2.4) |
| `motion_templates.json` | Phase key times and beats for 29 FP actions (2.2.4) |
| `game_holds/` | Holds made in games with their status (`game_holds.json`); BlossomVolley matchlock: unfinished, good enough (2.2.5) |
| `Docs/motion_reference/` | `FP_MOTION_RULES.md` (grip, arm, timing rules) and `SOURCES.md` (licences) |
| `fp_hand_audit_sheet.py` | Six-side colour or X-ray audit sheet |
| `install_addon.py` | Installs the addon and points it at the repo |
| `fp_camera_rig.py` | 1-click Studio Camera System (`FP`, `Front`, `Back`, `Left`, `Right`, `Top`, `Bottom`, `3/4 Audit`, `Focus L/R`, `Orbit/Zoom/Lock`) |
| `fp_grip_painter.py` | Interactive 3D raycast Paint-to-Grip brush, persistent prop anchors (`fphs_grip_zones`), 3D overlay, and painted-grip solver |
| `fp_rig_builder.py` | Reusable 2-bone Arm IK + `YXZ` forearm twist + palm-aligned wrist limiter + anatomical `CTRL_<Digit>` rig builder |
| `solve_preset_library.py` | Two-stage Contact + BVH solver generating `hand_poses_library.json` (32 zero-overlap poses × L/R; `--only/--merge` since 2.2.4) |
| `render_pose_thumbnails.py` | Headless studio thumbnail renderer (`256×256` PNGs in `pose_thumbnails/`) |
| `blender_addon/fp_hand_studio/__init__.py` | Blender 5.3 addon: 5 collapsible N-panel sections, Visual Pose Gallery, Collision Guard HUD, 3D Tactile Dots, Live TCP MCP bridge (`127.0.0.1:9877`) |
| `mcp_server.py` | Pure Python stdlib JSON-RPC 2.0 MCP server (20 tools, live TCP + headless Blender fallback) |

---

## 3. MCP Tool Reference (20 Tools)

| Category | Tools |
| :--- | :--- |
| **Session & Inspection** | `ping`, `list_hand_presets`, `get_rig_state` |
| **Posing & Presets** | `apply_hand_preset`, `apply_finger_preset`, `set_finger_angles`, `snap_thumb_pinch`, `squeeze_to_contact` |
| **Arms, Wrists & Props** | `set_wrist_sliders`, `move_wrist`, `set_hand_transform` (with `elbow_pos_m`/`elbow_offset_cm`), `set_prop_transform` |
| **Paint-to-Grip** | `paint_grip_zone`, `solve_painted_grip` |
| **Physics & QA** | `check_hand_collisions`, `check_grip_contact` (needs `grip_type` and `target_prop_name`) |
| **Cameras, Keying & Export** | `set_studio_camera`, `render_hand_preview`, `save_keyframe`, `bake_export_ue5` |

---

## 4. Anatomical Limits Reference (AAOS)
- **Fingers (Index–Pinky):** MCP `-5..90°`, PIP `-5..100°`, DIP `-5..80°`, Spread `±25°`, Axial Twist `±0.5°`.
- **Thumb:** CMC Cone `<= 65°`, CMC Pronation Roll `-10..+55°`, MCP `0..55°`, IP `0..75°`.
- **Wrist & Forearm (`YXZ` pure-twist):** Flexion `-55..+70°`, Forearm Roll `±85°` (shared `33%` `twist_01`, `67%` `twist_02`), Radial/Ulnar Wave `-30..+20°`.
- **Planned Upper Limb (v3):** Elbow hinge `0..145°` (`reach <= 92%`), Shoulder Flex `-50..165°`, Abd `-40..160°`, Roll `±75°`, Clavicle Elev `-5..25°`, Protract `-15..20°`.
