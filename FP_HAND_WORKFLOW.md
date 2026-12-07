# First-Person Hand Animation Workflow (`FP Hand Studio`)

This reusable workflow works for **every Unreal Engine 5.8 first-person game** in this folder.

---

## 1. Generating a Game's Hand-Editing Scene
Create a small `<Game>/Tools/fp_rig_config.json` pointing to the game's FP arms FBX, props, textures, and camera FOV, then run:
```powershell
python D:\UnrealProjects\_tools\heavy_lock.py --game <Game> -- D:\steam\steamapps\common\Blender\blender.exe -b -P D:\UnrealProjects\_tools\fp_hand_studio\fp_rig_builder.py -- <Game>\Tools\fp_rig_config.json
```
This builds `<Game>/_work/hand_edit/<Game>_FP_Edit.blend` with:
- **2-Bone Arm IK** (`CTRL_Hand_L`, `CTRL_Hand_R`) + Elbow Poles (`CTRL_Elbow_L`, `CTRL_Elbow_R`) + 90% reach clamp (arms cannot lock straight or stretch).
- **Smooth Forearm Twist** (`lowerarm_twist_01/02` share `33%` / `67%` of wrist roll automatically).
- **Anatomical Finger Limits** (`LIMIT_ROTATION` + locked hinge axes — fingers cannot twist, splay sideways on PIP/DIP, or bend backwards).
- **Hidden Deform Bones** (`99_Deform_Internal` collection is hidden so you never accidentally click and break underlying bones).
- **Clean `Base_Hold_Edit` Action** (Frame 1 = Open Palms + Straight Neutral Fingers, **Auto-Keying ON**).

---

## 2. Opening & Posing in Blender 5.3
1. Open the `.blend` file in Blender 5.3 (it opens directly in **Pose Mode**).
2. Press **`N`** in the 3D Viewport and click the **`FP Hand Studio`** tab on the right sidebar.
3. Press **`Z` → Material Preview** to see skin, labels, and props clearly.
4. Press **`Numpad 0`** anytime to toggle the exact in-game first-person camera (`55°` FOV); orbit freely with Middle-Mouse.

### Moving Wrists, Props, and Fingers
- **Move / Rotate Wrists**: Click the green wire box **`CTRL_Hand_L`** or **`CTRL_Hand_R`**. Press **`G`** to move the wrist anywhere in 3D space (elbow & shoulder follow automatically) and **`R`** to rotate the palm logically.
- **Adjust Elbow Angle**: Click the gold diamond **`CTRL_Elbow_L`** or **`CTRL_Elbow_R`** and press **`G`**.
- **Seat Held Props**: Props start hidden below the hands: unhide one in the Outliner (or place it with `set_prop_transform`, which shows it). Click its gold prop ring and press **`G`** / **`R`** to align it in the hand.
- **Pose Fingers Instantly**: In the **`FP Hand Studio`** sidebar:
  1. Choose **Left**, **Right**, or **Both**.
  2. Adjust **Blend** (`1.0` = full preset, `0.5` = halfway blend).
  3. Click any preset (**Open Palm**, **Box / Card Hold**, **Pinch**, **Cylinder Grip**, **Closed Fist**, etc.).
  4. Fine-tune any individual finger joint with **`R`** — finger joints are clamped to their range; wrist and elbow are checked by the safety gate on scripted calls, so still look at the pose from the side.
- **Save Your Own Poses**: Sculpt a great grip → type a name in **Pose Name** → choose **Left** or **Right** → click **`+ Save`**. It is saved to the shared `_tools/fp_hand_studio/hand_poses_library.json` for all future games!

---

## 3. Saving Keys & Blocking Multi-Beat Animations (Never Lose Edits!)
- **Auto-Keying** is ON by default, AND you have a big **`Save Key (All Controls)`** button at the top of the `FP Hand Studio` panel.
- **Before pressing `Tab`, changing frames, or switching Actions:** click **`Save Key (All Controls)`** — the status line confirms `Saved key at Frame X`.
- **Blocking a multi-beat animation (e.g. Strike):**
  1. Finish your Base Hold pose on **Frame 1** and click **`Save Key (All Controls)`**.
  2. Click **`Save & Copy Pose -> Next Beat`** — this saves Frame 1, jumps forward (`+6` frames by default), and stamps your pose onto the new frame so you only move what changes next!
  3. Move `CTRL_Hand_R` / `CTRL_Hand_L` into Beat 2 (the contact moment) → click **`Save Key (All Controls)`**.
  4. Repeat for Beat 3 (the action), Beat 4 (follow-through), and Beat 5 (settle).
  5. Press **`Spacebar`** to preview playback.

---

## 4. 1-Click Bake & Export Back to Unreal Engine 5.8
1. Save your `.blend` (`Ctrl+S`).
2. In the **`FP Hand Studio`** sidebar, click **`Bake & Export Active Clip`** (or **`Bake & Export All Clips`**).
3. The addon automatically:
   - Duplicates the rig temporarily (your IK setup stays intact).
   - Bakes visual transforms (`scale = 1.0`) onto the original UE5 deform + prop helper bones.
   - Strips all `CTRL_*` bones so the Unreal skeleton stays **100% identical**.
   - Exports clean `A_*.fbx` directly to `<Game>/asset-library/Models/Generated/Characters/`.
4. Reimport the `.fbx` in Unreal Engine 5.8!
