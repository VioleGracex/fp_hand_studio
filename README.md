# FP Hand Studio (`v2.2.5`)

First-person hand and prop posing tools for **Blender 5.3+** and **Unreal Engine 5.8+**: a Blender addon, an MCP server (`mcp_server.py`), a skin contact and clipping check (`tactile_physics.py`), a six-side colour or X-ray audit sheet (`fp_hand_audit_sheet.py`), a wrist and finger speed check plus a timing-beat check (`motion_guard.py --beats`, templates in `motion_templates.json`; rules in `Docs/motion_reference/FP_MOTION_RULES.md`) and two agent skills.

The contact check measures geometry only. It does not simulate mass, torque or balance.

---

## Comparison (Without vs. With FP Hand Studio)

> *Note: These are current baseline comparison clips; updated comparison renders will be added later.*

| Without FP Hand Studio (Baseline) | With FP Hand Studio |
| :--- | :--- |
| ![Without FP Hand Studio](media/comparison/without_fp_studio_v3_matchbox.gif)<br>[Full 720p MP4](media/comparison/without_fp_studio_v3_matchbox.mp4) | ![With FP Hand Studio](media/comparison/with_fp_studio_matchbox.gif)<br>[Full 720p MP4](media/comparison/with_fp_studio_matchbox.mp4) |

---

## Included Agent Skills (`skills/`)

All FP Hand Studio agent skills are bundled inside `skills/`:

| Skill | Path | Purpose |
| :--- | :--- | :--- |
| **`fp-hand-posing`** | [`skills/fp-hand-posing/SKILL.md`](skills/fp-hand-posing/SKILL.md) | Setup, pose order, what a good grip looks like, the contact check, audit sheet and speed check. |
| **`fp-video-report`** | [`skills/fp-video-report/SKILL.md`](skills/fp-video-report/SKILL.md) | Step-by-step MP4 of a grip (`fp_process_video.py`). Its drop clip is an illustration, not a test. |

Copy `skills/*` into your agent's skills folder (for Claude Code: `<project>\.claude\skills\`).

---

## Install the Blender addon
```powershell
python install_addon.py
```
Restart Blender afterwards. The installed copy reads the shared modules from this folder.

---

## Repository Contents

- `blender_addon/fp_hand_studio/` — Blender 5.3+ live addon (20-pose library, Snap Thumb to Pinch, Paint-to-Grip, UE5 FBX export)
- `grip_limits.py` — the one table of limits used by the contact check and the sheet
- `install_addon.py` — installs the addon
- `Docs/examples/` — worked grips for one specific action
- `mcp_server.py` — MCP server with 20 posing, checking and preview tools (live Blender, or headless on a named `.blend`)
- `tactile_physics.py` — contact and clipping check for fingers, nails and palm against the named held prop, other objects and the other hand
- `fp_hand_audit_sheet.py` — six-side colour or X-ray sheet with PASS/FAIL from the same check
- `motion_guard.py` — Euler and quaternion unwrap, plus the speed check command
- `fp_process_video.py` — grip process MP4 with an illustrative drop clip
- `skills/` — Bundled `fp-hand-posing` and `fp-video-report` skills
- `media/comparison/` — Baseline vs. FP Hand Studio comparison videos
- `CHANGELOG.md` — Version history (`0..9` minor/patch rollover, unbounded major; currently `v2.2.5`)
