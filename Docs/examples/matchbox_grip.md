# Example: matchbox and match

Rules for this one action. Do not apply them to other props.

## Box hand (`grip_type: hold`)
- Thumb under the bottom face, carrying weight.
- Index and middle on the top edge and the back or side wall, so the box cannot tip.
- Palm and thumb web close to the box side, with no hollow gap.
- The check passes with any two supporting contacts. These three-point rules are judged on the sheet.
- The drawer is a child mesh: pass both as held (`target_prop_name` for the sleeve, `extra_held` for the tray).
- Open it with `set_prop_transform`: `slide_object`, `slide_cm`, `slide_axis`.

## Match hand (`grip_type: pinch`)
- Flat pad-to-pad pinch between thumb and index, middle finger just behind.
- About 2 to 2.5 cm of stick shows past the fingertips.

## Camera and strike
- Turn the box about 35 to 40 degrees so the label and striker strip both read.
- The match head touches the strip. Check the strike frames with the match as the right hand's target and the box visible, so the other hand and box are tested as obstacles.
