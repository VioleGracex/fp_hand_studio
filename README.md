# FP Hand Studio (`v2.0.4`)

Anatomical, physics-verified first-person hand & prop posing studio for **Blender 5.3+** and **Unreal Engine 5.8+**. Combines a Blender addon, an MCP server (`mcp_server.py`), tactile physics & inner volar-pad orientation verification (`tactile_physics.py`), 6-side Color & X-Ray OBB collision auditing (`fp_hand_audit_sheet.py`), biomechanical speed & Euler-unwrap guarding (`motion_guard.py`), and bundled AI agent skills.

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
| **`fp-hand-posing`** | [`skills/fp-hand-posing/SKILL.md`](skills/fp-hand-posing/SKILL.md) | Rig normalization, forearm-first alignment, 3-point support, inner volar-pad orientation (`dot <= -0.70`), Physics Gate, X-Ray/Color Sheet audits, and Speed Check. |
| **`fp-video-report`** | [`skills/fp-video-report/SKILL.md`](skills/fp-video-report/SKILL.md) | Generates step-by-step Blender 5.3 process and rigid-body gravity physics MP4 video reports (`fp_process_video.py`). |

### Installing Skills into Your Project
Copy `skills/*` into your workspace's `.agents/skills/` directory:
```powershell
Copy-Item -Recurse -Force skills\* <YourProject>\.agents\skills\
```

---

## Verification Shorthand Names

Use these exact names in AI prompts to trigger the corresponding check:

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

- **Combos:** **`Quick check`** = `FP Shot` + `Physics Gate` · **`Full pose check`** = `Close-Up` + `X-Ray Sheet` + `Physics Gate` · **`Full clip check`** = `Strip` + `Speed Check` + `X-Ray Sheet` + `Physics Gate`.

---

## Repository Contents

- `blender_addon/fp_hand_studio/` — Blender 5.3+ live addon (20-pose library, Snap Thumb to Pinch, Paint-to-Grip, UE5 FBX export)
- `mcp_server.py` — MCP server exposing posing, physics, and preview tools (live TCP + headless Blender fallback)
- `tactile_physics.py` — Distal volar pad (`distal_volar`) classification, `dot(N_pad, N_prop) <= -0.70` gate, gravity & environment collision checks
- `fp_hand_audit_sheet.py` — 6-side Color & X-Ray OBB penetration / contact / pad-alignment contact sheet generator
- `motion_guard.py` — `unwrap_action_eulers` (Euler + quaternion continuity) and `audit_motion_speed`
- `fp_process_video.py` — Process & gravity-drop MP4 report generator
- `skills/` — Bundled `fp-hand-posing` and `fp-video-report` skills
- `media/comparison/` — Baseline vs. FP Hand Studio comparison videos
- `CHANGELOG.md` — Version history (`0..9` minor/patch rollover, unbounded major; currently `v2.0.4`)
