"""The one table of grip-check limits, used by tactile_physics.py and fp_hand_audit_sheet.py.

Change a number here and nowhere else. Distances are in millimetres.
"""

PEN_MAX_MM = 1.5        # deepest a digit (pad, side or nail) may sink into the held prop
PALM_PEN_MAX_MM = 1.0   # deepest the palm may sink into the held prop
TOUCH_GAP_MM = 1.5      # skin within this distance of the surface counts as touching
ENV_PEN_MAX_MM = 0.5    # tolerance against other objects and the other hand (mesh noise only)
HELD_LIMB_PEN_MAX_MM = 0.5  # held prop vs either forearm / upper arm (hands may touch it, arms may not pass through)

PAD_ALIGN_DOT = -0.70   # fingertip pad normal against the contact push direction
OPPOSE_DOT = -0.60      # two push directions at or below this squeeze against each other
SUPPORT_Z = 0.35        # a push with this much world +Z carries the prop from below

MIN_TOUCH_VERTS = 2     # a contact needs this many skin vertices ...
MIN_TOUCH_AREA_MM2 = 4.0  # ... or this much skin area

HOLD_FINGER_CURL_MIN_DEG = 45.0  # hold: a finger not touching the prop still curls (MCP+PIP+DIP) at least this much

GRIP_TYPES = ("pinch", "hold")
# pinch: the thumb and at least one finger touch and squeeze against each other.
# hold:  two or more contacts (digits or palm) that either carry the prop from below
#        or squeeze against each other.
