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

# 2.2.9: joint distance / dislocation, bone stretch/scale, skin warp, and grip wrist-bend limits
JOINT_DRIFT_MAX_MM = 2.0      # max parent->child head or tail->head distance drift from rest (mm)
JOINT_DRIFT_MAX_PCT = 3.0     # ... or this % of rest distance, whichever is larger
BONE_STRETCH_MAX_PCT = 2.5    # max posed bone length change vs rest (%)
BONE_SCALE_TOL = 0.02         # max deviation from unit scale (1.0) on any deform bone
SKIN_EDGE_STRETCH_MAX = 1.9   # max deformed/rest edge length ratio on hand/wrist skin (catches candy-wrapper/spikes)
SKIN_EDGE_MIN_GROWTH_MM = 1.0   # an edge counts as warp only if it also grows more than this (sub-mm web edges on dense hands)
WRIST_GRIP_BEND_MAX_DEG = 15.0  # max wrist bend in a held grip (SKILL.md hard rule)

GRIP_TYPES = ("pinch", "hold")
# pinch: the thumb and at least one finger touch and squeeze against each other.
# hold:  two or more contacts (digits or palm) that either carry the prop from below
#        or squeeze against each other.
