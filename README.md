# FP Hand Studio (`v2.3.9`)

First-person hand and prop posing tools for **Blender 5.3+** and **Unreal Engine 5.8+**: a Blender addon, an MCP server (`mcp_server.py`), a skin contact and clipping check (`tactile_physics.py`), a six-side colour or X-ray audit sheet (`fp_hand_audit_sheet.py`), a wrist and finger speed check plus a timing-beat check (`motion_guard.py --beats`, templates in `motion_templates.json`; rules in `Docs/motion_reference/FP_MOTION_RULES.md`) and two agent skills.

The contact check measures geometry only. It does not simulate mass, torque or balance.

---

## What it does for you

**The same goblet, hand and thumb, three ways.** Typing one set of finger angles leaves the fingers in the air or pushes them through the cup. The studio closes each finger until it touches.

<img src="media/comparison/typed_vs_studio.gif" width="100%" alt="Goblet held with typed finger angles, too loose and too tight, next to the FP Hand Studio grip">

**One hand, three shapes.** Each grip is fitted to the item itself. Green dots mark where the skin touches it.

<img src="media/comparison/grip_closing.gif" width="100%" alt="Fingers closing on a goblet, an egg on a stand and a pendant">

Full-size videos: [comparison](media/comparison/typed_vs_studio.mp4) and [grips closing](media/comparison/grip_closing.mp4). The numbers under each hand come from the studio's own contact check. That check also flags stretched skin at this hand's thumb in every pose, typed or solved; that comes from the hand model, not the grip.

Make the same clips from your own grips with `render_readme_media.py`, then `compose_readme_media.py`.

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

- `blender_addon/fp_hand_studio/` — Blender 5.3+ live addon (32-pose library, Snap Thumb to Pinch, Paint-to-Grip, UE5 FBX export)
- `grip_limits.py` — the one table of limits used by the contact check and the sheet
- `install_addon.py` — installs the addon
- `Docs/examples/` — worked grips for one specific action
- `mcp_server.py` — MCP server with 20 posing, checking and preview tools (live Blender, or headless on a named `.blend`)
- `tactile_physics.py` — contact and clipping check for fingers, nails and palm against the named held prop, other objects and the other hand
- `fp_hand_audit_sheet.py` — six-side colour or X-ray sheet with PASS/FAIL from the same check
- `motion_guard.py` — Euler and quaternion unwrap, plus the speed check command
- `fp_process_video.py` — grip process MP4 with an illustrative drop clip
- `skills/` — Bundled `fp-hand-posing` and `fp-video-report` skills
- `media/comparison/` — README clips: typed angles vs. studio grips, and grips closing on three items
- `CHANGELOG.md` — Version history (`0..9` minor/patch rollover, unbounded major; currently `v2.3.9`)
