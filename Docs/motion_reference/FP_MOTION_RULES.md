# FP Motion Rules (v2.2.4)

How first-person hands and arms really move: grips, arm angles, timing, and phase timelines per action.
Distilled from the person's research guides 00–11 (`ALL-FP-ANIMATIONS-AND-RESEARCH/01-research-docs`). Every number was checked against `_reference/JOINT_LIMITS.md`, `_shared/JointROM/joint_rom.json` (through `hand_kinematics.LIMITS`), `grip_limits.py` and `_tools/twist_check.py`.
**Where a guide number breaks our limits, our limit wins.** Those cases are listed in section 0.
Sources and licences: `SOURCES.md`. Key-time templates: `../../motion_templates.json`. Beat check: `motion_guard.py --beats <template>`.

Sign convention: flexion (curl toward the palm) is positive and extension is negative. Times are seconds from the start of the clip.

---

## 0. Guide numbers that our limits override
| Guide says | Our limit | Use instead |
|---|---|---|
| Support hand under a forestock or pump: forearm supinated 65–80° | Wrist roll ≤ 60° forearm + hand together; forearm twist ≤ 45° with twist bones (`twist_check.py`) | Put 45° on the forearm twist bones and ≤ 15° on the wrist. Get the rest by rolling the upper arm out (shoulder external rotation, ≤ 60°) and lowering the elbow. |
| Jab: forearm pronates 0 → 85° before impact | same 60° cap | 50–55° on forearm + wrist, the rest from upper-arm roll as the elbow lifts. |
| Pistol support wrist canted 35–45° (ulnar deviation) | Anatomical ulnar deviation is about 30–35°, and JOINT_LIMITS hand swing ≤ 70° | Cap ulnar deviation at 30° and add forearm pronation and elbow height to fill the grip panel. |
| Thumb CMC "abduct 30–50° and pronate 25–45°" | Studio thumb: CMC cone ≤ 65°, roll −10..55 | Valid. Enter it as studio thumb parameters (`palmar_abd`, `opp_adduct`, `pronation_roll`); the solver keeps it in the cone. |
| Any finger MCP > 90° (fist 88° OK) | MCP −10..90 (pinky 95), PIP 0..100, DIP −5..80 | Keep all fist values within these (guide fist: MCP 88, PIP 95, DIP 65, which is valid). |
| Wrist twist alone ±15° | same | Distribute the twist 50/50 between forearm twist bone and wrist. `twist_check.py` must print TWIST-OK. |

---

## 1. Grip anatomy rules (checked on every hold preset)
1. **Metacarpal cup:** when gripping a cylinder or grip, the palm is not flat. Index 4–6°, middle 6–8°, ring 8–10°, pinky 10–16° of metacarpal roll/cup. The studio's coupled MCP axial values (`hand_kinematics.LIMITS["AXIAL_AT_90"]`: index +8, middle 0, ring −6, pinky −12 at 90° flexion) produce this; never zero them.
2. **Cascade / convergence:** flexed index and pinky converge toward the middle finger. Curl increases index → pinky by about 5° per finger at the MCP, so a handle sits on a 10–15° diagonal across the palm.
3. **Thumb opposition:** on power grips and pinches the thumb pad faces the object or the index pad, never its nail side or edge. This needs CMC abduction out of the palm plane and a pronation roll together (`check_grip_contact` PAD_ALIGN_DOT ≤ −0.70).
4. **Trigger finger discipline:** during idle, sprint and reload, index is straight along the frame above the trigger guard (MCP 10–15, PIP 10–15, DIP 5–10). It curls onto the trigger (pad centred on the trigger face) only for aim and fire.
5. **Fist:** the thumb wraps across the outside of the middle phalanges of the index and middle fingers, never tucked inside. The wrist is straight with the forearm (0° flexion/deviation).
6. **Hold, never hover:** a finger not touching the prop still curls ≥ 45° total (`HOLD_FINGER_CURL_MIN_DEG`).
7. **Pinch:** pad to pad on opposite faces. The other fingers curl out of the way progressively (MCP 65–78), not straight and not fused.

## 2. Arm and wrist rules
- **Pistol / rifle grip:** forearm pronated 15–25°. Ulnar deviation 8–18° (pistol 12–18, rifle 8–12, musket stock wrist 22–30) so the bore lines up with the forearm.
- **Elbow poles:** never straight out (T) or straight down. Firing hand 35–50° down and out. Support hand 25–40° down and slightly in, under the weapon's centre of mass. Elbow interior angle 120–150°, a 30–60° bend from straight (the limit allows 0–145° of bend; never locked straight, never bent backwards).
- **Support hand under a long barrel:** palm cradles from below, thumb along the left side. Supination per section 0.
- **C-clamp:** forearm pronated 10–25°, thumb over the top at 12 o'clock.
- **Throw:** the arm releases at about 75% extension, never 100%.
- **Viewmodel framing:** hip-fire weapon 12–18 cm right of camera centre, 10–14 cm below the eye, toed in 2–5°. Aiming down sights puts the rear sight on the camera axis by rotating the wrist and forearm inward 5–10°, not by sliding the shoulder. Two-hand carry stays in the lower third of the screen.

## 3. Two-hand attachment pattern
Use the pattern from the MIT rig `_library/Animations/whoisEllie_FPRig_MIT/Hands_Finished.blend`: `Camera → IK_Gun (weapon root) → Socket_Hand_R / Socket_Hand_L`.
- Both hand IK targets follow sockets on the weapon. Moving the weapon root carries both hands with zero slide.
- A hand leaves its socket (reload, bolt, ramrod) by blending IK weight 1 → 0 over 0.10–0.15 s. It travels on an arc in character space, then blends 0 → 1 when it reseats.
- A pump, bolt or ramrod hand is parented to that moving part's bone, so it rides along automatically.
- Two-handed melee: the secondary grip sits 8–12 cm below the primary, both parented to the weapon root.

## 4. Timing rules ("weight")
| Beat | Rule |
|---|---|
| Anticipation | 0.05–0.10 s small counter-move before any big action (dip 2–3° before a tilt-up; wrist drops before a pull). |
| Contact snap | Accelerate into contact in 0.04–0.07 s, then a 1–2 frame jolt of 1–2° on the weapon root (mag seat, bolt lock, ram home, hand closing on a pick-up). |
| Overshoot and settle | On returning to a pose, overshoot by 5–10% and settle over 0.12–0.18 s, ease-out. |
| Recoil | Rotational kick peaks at about 0.03 s; translational kick into the shoulder peaks at about 0.05 s. Recovery takes 3–5× the kick (0.18–0.45 s), with a slight dip below idle (≈ −0.8°) before settling. |
| IK hand-off | 0.10–0.15 s blend off and back on the weapon. |
| Hit-stop | Never baked into a melee clip. Freeze 1–3 frames at runtime only when a hit is confirmed. |
| Arcs | A hand travels on curved arcs (down and back to a pouch, out and up to a rung), never in a straight line. |

## 5. Phase timelines (key-time guides; also in `motion_templates.json`)
Times are guides for where keys go. The beat check reads the template version.

**Pistol**
- **Fire (0.35 s):** press 0 → muzzle flip peak 0.03 (6–9° pitch, 2.5 cm back) → slide return 0.08 → dip −0.8° at 0.22 → settle 0.35.
- **Tactical reload (1.65 s):** break grip and tilt 0–0.20 → mag drop and reach 0.20–0.45 → fresh mag up (index along its front spine) 0.45–0.90 → insert snap 0.05 s and jolt 0.90–1.15 → regrip and settle 1.15–1.65.
- **Empty reload (2.05 s):** as tactical, plus a slide release/rack at 1.15–1.45.

**Revolver**
- **Hammer cock (0.28 s):** thumb up and back 0–0.08 → hook and pull 0.08–0.18 → return 0.18–0.28.
- **Speedloader reload (2.30 s):** latch/tilt → swing out and eject → level → align (0.08 s pause) → twist and seat → close snap (0.06 s) → regrip.

**Rifle**
- **AR empty reload (2.15 s):** cant and release 0–0.20 → drop and reach 0.20–0.55 → grab and align 0.55–1.10 → insert 0.06 s drive 1.10–1.35 → bolt catch slap 1.35–1.70 → regrip 1.70–2.15.
- **AK rock-and-lock (2.45 s):** hook the front lug at about 30°, rock the rear up until the latch clicks, then pull the charging handle 8 cm in 0.14 s and release in 0.04 s.

**SMG:** the MP5 slap (1.95 s): lock the handle → strip the mag → insert → open-hand slap in 0.06 s → regrip. The elbow is tucked tighter than for a rifle (20–30° out).

**Shotgun**
- **Pump (0.50 s):** settle 0–0.12 → pull back 9 cm 0.12–0.26 → 1–2 frame rear dwell → push 0.30–0.42 → settle.
- **Tube reload:** a start / loop / end state machine. Each shell takes 0.42 s: bring it up 0–0.16, thumb pushes it 6 cm until the click 0.16–0.30, hand back 0.30–0.42.

**Bolt action (0.85–1.05 s):** break grip and reach 0–0.18 → lift the bolt 65–90° 0.18–0.32 → pull 9 cm 0.32–0.52 → dwell → push 0.58–0.76 → lock down snap 0.76–0.88 → regrip. The support hand stays locked on the forend the whole time.

**Muzzle-loader (musket; the matchlock variant is below)**
- **Fire:** the trigger pull is followed by a lock delay of 0.06–0.12 s before ignition, then a heavy rolling recoil (14–18° pitch, 4 cm back) and thick smoke.
- **Fast reload (≈ 2.9 s):**
  1. 0–0.50: tilt and prime.
  2. 0.50–1.30: muzzle up, pour and drop the ball in one arc.
  3. 1.30–2.25: draw the ramrod in one pull, one firm ram (0.15 s down-stroke plus a jolt), ramrod back.
  4. 2.25–2.90: back to the shoulder and cock.
- **Full historical reload:** 6–7.5 s.
- **Ramrod:** slides out about 75 cm in pulls of 0.35 s each and flips 180° to face the muzzle. The ram is a double tap: 0.08 s bottom tap with a weapon jolt.

**Matchlock (BlossomVolley):** no frizzen and no flint cock.
- A serpentine (S-shaped arm) holds the smouldering slow match.
- Before firing, the right thumb slides the pan cover open.
- Pressing the trigger (or trigger lever) dips the serpentine and the match into the pan. There is a short lock delay, then the main charge fires.
- After firing, the pan cover is closed. To reload, the match is pulled back from the serpentine so loose powder can't touch it, then the barrel is loaded by ramrod (as above). Finally the pan is primed, the cover closed and the match refitted.

**Grab and carry**
- **Pick-up (0.85 s):** anticipation, hand drops 2 cm and opens 0–0.12 → curved reach out and up 0.12–0.35 → fingers close in 0.06 s and the prop attaches 0.35–0.45 (2–4° wrist micro-jolt) → retract 0.45–0.85. Cancel before 0.35 by blending to idle over 0.12.
- **Inspect (2.0 s):** turn the forearm −35° (0.30 s hold) → +45° (0.30 s hold) → 0. Keep within the wrist-roll cap.
- **Two-hand carry:** walk bob lags 1–2 frames; on each footstep the wrist extension sags 2°.

**Throw**
- **Grenade prep (0.85 s):** spoon grip → the other hand hooks the ring with a 25° supination twist and yanks 12 cm in 0.10 s → into the wind-up.
- **Overhand (0.75 s):** wind-up with wrist −30° (0–0.18) → elbow leads and the forearm whips (0.18–0.28; wrist −30 → +20) → release at 0.28–0.32 with fingers open → follow-through across the body.
- **Underhand lob (0.65 s):** release at 0.30 with the wrist flicking +20°.

**Melee**
- **Jab (0.42 s):** dip 1.5 cm 0–0.05 → snap out 0.05–0.14 → retract 0.14–0.42.
- **Cross / hook (0.60 s):** wind-up 0–0.14 → strike 0.14–0.26 → recover.
- **Blade slash (0.55 s):** wind-up 0–0.15 → whip 0.15–0.26 → recover.
- **Two-hand heavy swing (0.85 s):** wind-up 0–0.25 → swing 0.25–0.40 → recover.

**World**
- **Button (0.50 s):** rise 0–0.16 → poke 4 cm with a 2-frame dwell 0.16–0.24 → rebound.
- **Lever (0.75 s):** lock on 0–0.20 → pull arc 0.20–0.48 → 2-frame bottom jolt → release.
- **Door (0.70 s):** wrap 0–0.18 → turn the forearm 45° to press the handle 0.18–0.34 → push or pull 10 cm 0.34–0.52 → release.
- **Ladder:** 0.80 s per 2 rungs. Hands sync 1:1 with the body's climb, and the free hand arcs 4 cm out from the rungs.
- **Syringe (1.30 s):** draw → insert snap 0.06 s → plunger pressed 3 cm over 0.35 s → withdraw.

## 6. Learning from study-only clips
Study sheets live in `_reference/fp_motion_study/`. They hold frame strips and `timing.json` for clips we may **not** ship: LESED (hands) and CuiGames L49/X50/T12 (weapon motion only, no hands). FPSTP (no skeleton in the bundle), FirstPersonEngine (clip lengths only, in `SOURCES.md`) and the NonCommercial hand model have no sheets. Use them like this:
1. Watch the strip: which joint leads, where the arcs go, how long each phase is.
2. Pick the matching template in `motion_templates.json`, adjusting phase times by eye.
3. Pose each key in FP Hand Studio (presets plus solver) on **our** rig, inside the limits.
4. Run `check_grip_contact` and `motion_guard.py` (speed + `--beats`), then `twist_check.py`.

Never import, retarget, sample or copy keys, curves, meshes or files from a study-only source. The motion we key ourselves this way is our own clip.
