#!/usr/bin/env python3
"""
FP Hand Studio MCP Server (Pure Python stdlib JSON-RPC 2.0 over stdio).

Allows AI agents (Antigravity, Claude, Gemini) to control Blender 5.3's
FP Hand Studio addon directly:
  1. Live GUI mode (default): connects to Blender's local TCP bridge on 127.0.0.1:9877
     so the user watches poses, wrist sliders, pinch snaps, and keyframes update live.
  2. Headless fallback: only when nothing could be sent to a live Blender (or
     force_headless=True). It needs an explicit blend_path, runs Blender in background
     mode on that file, calls the same fp_hand_studio.dispatch_mcp_command(), and
     saves the file only after a successful mutating command.
"""

import json
import os
import shutil
import socket
import subprocess
import sys

SERVER_NAME = "fp-hand-studio"
SERVER_VERSION = "2.3.2"
PROTOCOL_VERSION = "2024-11-05"

TCP_HOST = os.environ.get("FPHS_TCP_HOST", "127.0.0.1")
TCP_PORT = int(os.environ.get("FPHS_TCP_PORT", "9877"))
def _find_blender():
    env = os.environ.get("FPHS_BLENDER_EXE")
    if env:
        return env
    for c in (r"C:\Program Files\Blender Foundation\Blender 5.3\blender.exe",
              r"D:\steam\steamapps\common\Blender\blender.exe",
              r"C:\Program Files (x86)\Steam\steamapps\common\Blender\blender.exe"):
        if os.path.isfile(c):
            return c
    return shutil.which("blender") or r"C:\Program Files\Blender Foundation\Blender 5.3\blender.exe"


BLENDER_EXE = _find_blender()
ADDON_PARENT_DIR = os.path.join(
    os.path.dirname(os.path.abspath(__file__)), "blender_addon"
)

MUTATING_COMMANDS = {
    "apply_hand_preset",
    "apply_finger_preset",
    "set_wrist_sliders",
    "move_wrist",
    "snap_thumb_pinch",
    "save_keyframe",
    "set_hand_transform",
    "set_prop_transform",
    "set_finger_angles",
    "squeeze_to_contact",
    "paint_grip_zone",
    "solve_painted_grip",
    "bake_export_ue5",
    "close_to_contact",
    "thumb_to_face",
    "rest_curl",
}

COMMON_ROUTING_PROPS = {
    "frame": {
        "type": "integer",
        "description": "Optional timeline frame to jump to before executing the command.",
    },
    "blend_path": {
        "type": "string",
        "description": "The .blend you mean to work on. Required for headless runs. In live mode the call "
            "is refused if Blender has a different file open.",
    },
    "force_headless": {
        "type": "boolean",
        "description": "If true, skip the live Blender TCP bridge and run headless Blender directly.",
        "default": False,
    },
}


def _schema(props, required=None):
    merged = dict(props)
    merged.update(COMMON_ROUTING_PROPS)
    out = {"type": "object", "properties": merged}
    if required:
        out["required"] = required
    return out


TOOLS = [
    {
        "name": "ping",
        "description": (
            "Check FP Hand Studio connection status (live Blender GUI vs headless), "
            "active .blend file, rig name, active animation clip, current frame, and preset count."
        ),
        "inputSchema": _schema({}),
    },
    {
        "name": "list_hand_presets",
        "description": (
            "List all 20 BVH-solved zero-overlap full-hand presets grouped by category "
            "and all 9 single-finger presets."
        ),
        "inputSchema": _schema({}),
    },
    {
        "name": "apply_hand_preset",
        "description": (
            "Apply a full-hand anatomical preset (from list_hand_presets) to the left, right, "
            "or both hands with optional blend factor (0.0-1.0) and automatic keyframing."
        ),
        "inputSchema": _schema(
            {
                "preset": {
                    "type": "string",
                    "description": "Exact preset name from list_hand_presets (e.g. 'Delicate Pinch (Tip-to-Tip)', 'Open Palm (Flat)', 'Relaxed Idle').",
                },
                "side": {
                    "type": "string",
                    "enum": ["l", "r", "both"],
                    "default": "both",
                    "description": "Which hand(s) to apply the preset to.",
                },
                "blend": {
                    "type": "number",
                    "minimum": 0.0,
                    "maximum": 1.0,
                    "default": 1.0,
                    "description": "Blend weight from current pose (0.0) to target preset (1.0).",
                },
                "save_key": {
                    "type": "boolean",
                    "default": True,
                    "description": "Whether to insert keyframes on all hand/arm controls.",
                },
            },
            required=["preset"],
        ),
    },
    {
        "name": "apply_finger_preset",
        "description": (
            "Apply a single-finger preset (STRAIGHT, RELAXED, HOLD, PINCH, GRIP, HOOK, "
            "CLENCH, SPREAD_OUT, SPREAD_IN) to one specific finger on one hand."
        ),
        "inputSchema": _schema(
            {
                "side": {
                    "type": "string",
                    "enum": ["l", "r"],
                    "default": "r",
                    "description": "Hand side ('l' or 'r').",
                },
                "finger": {
                    "type": "string",
                    "enum": ["thumb", "index", "middle", "ring", "pinky"],
                    "default": "index",
                    "description": "Target finger.",
                },
                "preset": {
                    "type": "string",
                    "enum": [
                        "STRAIGHT",
                        "RELAXED",
                        "HOLD",
                        "PINCH",
                        "GRIP",
                        "HOOK",
                        "CLENCH",
                        "SPREAD_OUT",
                        "SPREAD_IN",
                    ],
                    "default": "PINCH",
                    "description": "Single-finger preset ID.",
                },
                "save_key": {
                    "type": "boolean",
                    "default": True,
                    "description": "Whether to insert keyframes on the finger controls.",
                },
            },
            required=["side", "finger", "preset"],
        ),
    },
    {
        "name": "set_wrist_sliders",
        "description": (
            "Set anatomically clamped wrist/forearm orientation sliders in degrees: "
            "flex (-55..+70), roll (-85..+85), wave (-30..+20)."
        ),
        "inputSchema": _schema(
            {
                "side": {
                    "type": "string",
                    "enum": ["l", "r"],
                    "default": "r",
                    "description": "Arm/wrist side ('l' or 'r').",
                },
                "flex": {
                    "type": "number",
                    "minimum": -55.0,
                    "maximum": 70.0,
                    "default": 0.0,
                    "description": "Wrist flexion/extension in degrees (-55..+70).",
                },
                "roll": {
                    "type": "number",
                    "minimum": -85.0,
                    "maximum": 85.0,
                    "default": 0.0,
                    "description": "Forearm pronation/supination roll in degrees (-85..+85).",
                },
                "wave": {
                    "type": "number",
                    "minimum": -30.0,
                    "maximum": 20.0,
                    "default": 0.0,
                    "description": "Wrist radial/ulnar deviation in degrees (-30..+20).",
                },
                "save_key": {
                    "type": "boolean",
                    "default": True,
                    "description": "Whether to keyframe all controls after updating sliders.",
                },
            },
            required=["side"],
        ),
    },
    {
        "name": "move_wrist",
        "description": (
            "Translate the 2-bone Arm IK wrist target (CTRL_Hand_L/R) by relative delta "
            "(dx_cm, dy_cm, dz_cm) in centimeters."
        ),
        "inputSchema": _schema(
            {
                "side": {
                    "type": "string",
                    "enum": ["l", "r"],
                    "default": "r",
                    "description": "Arm side ('l' or 'r').",
                },
                "dx_cm": {"type": "number", "default": 0.0, "description": "Delta X in cm."},
                "dy_cm": {"type": "number", "default": 0.0, "description": "Delta Y in cm."},
                "dz_cm": {"type": "number", "default": 0.0, "description": "Delta Z in cm."},
                "save_key": {
                    "type": "boolean",
                    "default": True,
                    "description": "Whether to keyframe all controls after moving.",
                },
            },
            required=["side"],
        ),
    },
    {
        "name": "snap_thumb_pinch",
        "description": (
            "Run the live 5-DOF ThumbSolver to bring the thumb volar pad smoothly to meet "
            "the target finger tip with exact surface clearance (default 0.3 mm) and zero overlap."
        ),
        "inputSchema": _schema(
            {
                "side": {
                    "type": "string",
                    "enum": ["l", "r"],
                    "default": "r",
                    "description": "Hand side ('l' or 'r').",
                },
                "target_finger": {
                    "type": "string",
                    "enum": ["index", "middle", "ring", "pinky"],
                    "default": "index",
                    "description": "Which finger tip the thumb should pinch against.",
                },
                "gap_mm": {
                    "type": "number",
                    "minimum": 0.0,
                    "maximum": 5.0,
                    "default": 0.3,
                    "description": "Desired skin-to-skin clearance gap in millimeters.",
                },
                "save_key": {
                    "type": "boolean",
                    "default": True,
                    "description": "Whether to keyframe all controls after snapping.",
                },
            },
            required=["side"],
        ),
    },
    {
        "name": "check_hand_collisions",
        "description": (
            "Quick capsule/box finger collision test and joint range-of-motion check for one hand "
            "(0.3 mm allowance). Not the mesh-accurate check: use check_grip_contact for that."
        ),
        "inputSchema": _schema(
            {
                "side": {
                    "type": "string",
                    "enum": ["l", "r"],
                    "default": "r",
                    "description": "Hand side ('l' or 'r').",
                },
                "include_props": {
                    "type": "boolean",
                    "default": True,
                    "description": "Whether to also test finger collisions against the held props (as boxes).",
                },
            },
            required=["side"],
        ),
    },
    {
        "name": "save_keyframe",
        "description": (
            "Keyframe all FP Hand Studio rig controls on the current (or specified) frame, "
            "optionally stepping to the next beat and saving the .blend file."
        ),
        "inputSchema": _schema(
            {
                "step_next": {
                    "type": "boolean",
                    "default": False,
                    "description": "If true, advance timeline by beat_step and copy the pose.",
                },
                "beat_step": {
                    "type": "integer",
                    "minimum": 1,
                    "maximum": 60,
                    "default": 6,
                    "description": "Number of frames to advance when step_next is true.",
                },
                "save_blend": {
                    "type": "boolean",
                    "default": False,
                    "description": "If true, save the .blend file to disk.",
                },
            }
        ),
    },
    {
        "name": "render_hand_preview",
        "description": (
            "Render a fast EEVEE preview PNG of the hands from first-person ('fp'), "
            "palm close-up ('palm'), or pinch side profile ('side') angle."
        ),
        "inputSchema": _schema(
            {
                "angle": {
                    "type": "string",
                    "enum": ["fp", "palm", "side", "three_quarter"],
                    "default": "fp",
                    "description": "Camera angle preset ('three_quarter' gives an elevated 3D depth-audit view).",
                },
                "side": {
                    "type": "string",
                    "enum": ["l", "r"],
                    "default": "r",
                    "description": "Target hand side for 'palm' or 'side' close-up angles.",
                },
                "target_prop_name": {"type": "string", "description": "Mesh to aim at for 'three_quarter'."},
                "out_path": {
                    "type": "string",
                    "description": "Optional output PNG path. Defaults to temp directory.",
                },
            }
        ),
    },
    {
        "name": "bake_export_ue5",
        "description": (
            "Bake the active clip (or all clips) to deform-only UE5 skeleton FBX, "
            "stripping all CTRL_* helper bones."
        ),
        "inputSchema": _schema(
            {
                "export_all": {
                    "type": "boolean",
                    "default": False,
                    "description": "If true, bake and export all clips; otherwise only the active clip.",
                }
            }
        ),
    },
    {
        "name": "get_rig_state",
        "description": (
            "Inspect live scene state: camera basis, left/right wrist transforms, arm reach %, "
            "elbow bend angle, fingertip pad world positions, finger joint angles, and prop OBB bounds/axes."
        ),
        "inputSchema": _schema({}),
    },
    {
        "name": "set_hand_transform",
        "description": (
            "Set CTRL_Hand_L/R position (world_pos_m or camera-relative cam_offset_cm) and orientation "
            "(world_euler_deg or look_basis {F, P}), automatically clamping arm reach <= 90%. max_wrist_bend_deg "
            "straightens a cocked wrist by turning the aim toward the forearm."
        ),
        "inputSchema": _schema(
            {
                "side": {"type": "string", "enum": ["l", "r"], "default": "r"},
                "world_pos_m": {"type": "array", "items": {"type": "number"}, "minItems": 3, "maxItems": 3},
                "cam_offset_cm": {"type": "array", "items": {"type": "number"}, "minItems": 3, "maxItems": 3},
                "world_euler_deg": {"type": "array", "items": {"type": "number"}, "minItems": 3, "maxItems": 3},
                "look_basis": {
                    "type": "object",
                    "properties": {
                        "F": {"type": "array", "items": {"type": "number"}, "minItems": 3, "maxItems": 3},
                        "P": {"type": "array", "items": {"type": "number"}, "minItems": 3, "maxItems": 3},
                    },
                    "required": ["F", "P"],
                },
                "elbow_pos_m": {
                    "type": "array",
                    "items": {"type": "number"},
                    "minItems": 3,
                    "maxItems": 3,
                    "description": "Optional world position for CTRL_Elbow_L/R pole to align the forearm.",
                },
                "elbow_offset_cm": {
                    "type": "array",
                    "items": {"type": "number"},
                    "minItems": 3,
                    "maxItems": 3,
                    "description": "Optional camera-frame [right, forward, up] offset (cm) from wrist for CTRL_Elbow_L/R.",
                },
                "max_wrist_bend_deg": {
                    "type": "number",
                    "description": "Optional (2.3.0): after placing, turn the hand's aim toward the forearm, about the wrist, "
                    "until the wrist bend is at most this many degrees (14 keeps a grip under the 15 deg WRIST BEND "
                    "check). Returns wrist_bend_before_deg, wrist_bend_deg and aim_turned_deg; re-check the grip after.",
                },
                "save_key": {"type": "boolean", "default": True},
            },
            required=["side"],
        ),
    },
    {
        "name": "set_prop_transform",
        "description": (
            "Position and orient a held prop by its prop bone (or bone-parented mesh) name: exact mesh box "
            "center_world_m and axes_world ({x, z} or {y, z}) or world_euler_deg. Optionally slide a named "
            "part (drawer, lid, tray) along one local axis."
        ),
        "inputSchema": _schema(
            {
                "prop": {"type": "string", "description": "Prop bone or mesh name; get_rig_state lists them."},
                "center_world_m": {"type": "array", "items": {"type": "number"}, "minItems": 3, "maxItems": 3},
                "axes_world": {"type": "object"},
                "world_euler_deg": {"type": "array", "items": {"type": "number"}, "minItems": 3, "maxItems": 3},
                "world_pos_m": {"type": "array", "items": {"type": "number"}, "minItems": 3, "maxItems": 3},
                "slide_object": {"type": "string"},
                "slide_cm": {"type": "number"},
                "slide_axis": {"type": "string", "enum": ["x", "y", "z"], "default": "x"},
                "save_key": {"type": "boolean", "default": True},
            },
            required=["prop"],
        ),
    },
    {
        "name": "set_finger_angles",
        "description": (
            "Set exact AAOS-clamped anatomical angles for one digit: "
            "fingers use {splay, mcp, pip, dip}; thumb uses {abd, flex, pron, mcp, ip}."
        ),
        "inputSchema": _schema(
            {
                "side": {"type": "string", "enum": ["l", "r"], "default": "r"},
                "finger": {"type": "string", "enum": ["thumb", "index", "middle", "ring", "pinky"]},
                "angles": {"type": "object"},
                "spread_ref": {"type": "string", "enum": ["closed", "rest"], "default": "closed"},
                "save_key": {"type": "boolean", "default": True},
            },
            required=["side", "finger", "angles"],
        ),
    },
    {
        "name": "check_grip_contact",
        "description": (
            "Skin contact and clipping check on the deformed mesh: fingers, nails and palm against the held "
            "prop, plus other objects and the other hand. Geometry only: no mass, torque or balance."
        ),
        "inputSchema": _schema(
            {
                "side": {"type": "string", "enum": ["l", "r"]},
                "grip_type": {
                    "type": "string",
                    "enum": ["pinch", "hold"],
                    "description": "pinch: thumb and a finger squeeze. hold: 2+ contacts carry or squeeze the prop.",
                },
                "target_prop_name": {"type": "string", "description": "Mesh this hand is holding."},
                "extra_held": {
                    "type": "array",
                    "items": {"type": "string"},
                    "description": "Other meshes that are part of the same held item.",
                },
                "extended_ok": {
                    "type": "array",
                    "items": {"type": "string"},
                    "description": "Fingers left straight on purpose in a hold (e.g. a trigger finger). Any other finger that touches nothing and curls under 45 deg fails a hold.",
                },
                "min_wrap_deg": {"type": "number", "default": 300,
                                 "description": "hold on a slender prop (4x longer than thick): the hand must reach this far round its axis; 0 turns the check off."},
                "check_environment": {"type": "boolean", "default": True,
                                      "description": "false can never pass; use only for quick contact readings."},
                "orient": {
                    "type": "object",
                    "description": "Optional grip orientation: {palm_dir:[x,y,z], thumb_dir:[x,y,z], tol_deg:35, space:'prop'|'world'}. palm_dir = where the palm skin faces, thumb_dir = the side the thumb lies on, in the held prop's local axes. Off by more than tol_deg fails with WRONG GRIP ORIENTATION.",
                },
            },
            required=["side", "grip_type", "target_prop_name"],
        ),
    },
    {
        "name": "squeeze_to_contact",
        "description": (
            "Curl fingers (not the thumb) until their inner skin touches the held prop, backing off if "
            "they sink in. Each finger reports reached_contact."
        ),
        "inputSchema": _schema(
            {
                "side": {"type": "string", "enum": ["l", "r"], "default": "r"},
                "fingers": {
                    "type": "array",
                    "items": {"type": "string", "enum": ["index", "middle", "ring", "pinky"]},
                    "default": ["index", "middle"],
                },
                "pinch_strength": {"type": "number", "minimum": 0.0, "maximum": 1.0, "default": 0.55,
                                   "description": "How deep the soft skin may press (never past the 1.5 mm limit)."},
                "target_prop_name": {"type": "string"},
                "grip_type": {"type": "string", "enum": ["pinch", "hold"], "default": "hold"},
                "save_key": {"type": "boolean", "default": True},
            },
            required=["side", "target_prop_name"],
        ),
    },
    {
        "name": "set_studio_camera",
        "description": (
            "Instantly switch the active Blender 3D viewport to a clean studio camera angle "
            "(fp, front, back, left, right, top, bottom, three_quarter, focus_l, focus_r) "
            "with optional orbit/pitch/zoom adjustments."
        ),
        "inputSchema": _schema(
            {
                "view": {
                    "type": "string",
                    "enum": ["fp", "front", "back", "left", "right", "top", "bottom", "three_quarter", "focus_l", "focus_r"],
                    "default": "fp",
                },
                "orbit_deg": {"type": "number", "default": 0.0},
                "pitch_deg": {"type": "number", "default": 0.0},
                "zoom_factor": {"type": "number", "default": 1.0},
            },
            required=["view"],
        ),
    },
    {
        "name": "paint_grip_zone",
        "description": (
            "Paint a target grip zone for one digit on a prop mesh "
            "by face_side ('left','right','top','bottom','front','back') or explicit world_point."
        ),
        "inputSchema": _schema(
            {
                "prop_name": {"type": "string", "description": "Prop mesh object name."},
                "side": {"type": "string", "enum": ["l", "r"], "default": "r"},
                "surface": {"type": "string", "enum": ["thumb", "index", "middle", "ring", "pinky"], "default": "thumb"},
                "face_side": {"type": "string", "enum": ["left", "right", "top", "bottom", "front", "back"], "default": "left"},
                "world_point": {"type": "array", "items": {"type": "number"}, "minItems": 3, "maxItems": 3},
            },
            required=["prop_name", "side", "surface"],
        ),
    },
    {
        "name": "solve_painted_grip",
        "description": (
            "Move the wrist and fingers onto the painted finger zones of a prop mesh, "
            "then run the contact check."
        ),
        "inputSchema": _schema(
            {
                "side": {"type": "string", "enum": ["l", "r"], "default": "r"},
                "prop_name": {"type": "string"},
                "grip_type": {"type": "string", "enum": ["pinch", "hold"]},
                "save_key": {"type": "boolean", "default": True},
            },
            required=["side", "prop_name", "grip_type"],
        ),
    },
    {
        "name": "close_to_contact",
        "description": (
            "Close one digit joint by joint on the deformed skin: MCP until the finger touches the held prop, "
            "then PIP, then DIP (thumb: MCP then IP). Every step is clamped to the joint limits table; a joint "
            "that reaches its limit first stops and reports the gap in mm. Passes the safety gate."
        ),
        "inputSchema": _schema(
            {
                "side": {"type": "string", "enum": ["l", "r"], "default": "r"},
                "finger": {"type": "string", "enum": ["thumb", "index", "middle", "ring", "pinky"]},
                "target_prop_name": {"type": "string"},
                "extra_held": {"type": "array", "items": {"type": "string"}},
                "joints": {"type": "array", "items": {"type": "string", "enum": ["mcp", "pip", "dip", "ip"]}},
                "step_deg": {"type": "number", "minimum": 0.5, "maximum": 5.0, "default": 2.0},
                "save_key": {"type": "boolean", "default": True},
            },
            required=["side", "finger", "target_prop_name"],
        ),
    },
    {
        "name": "thumb_to_face",
        "description": (
            "Aim the thumb pad at a point on a prop face (5-DOF thumb solver, pad facing into the face), then "
            "close thumb MCP and IP to skin contact. Passes the safety gate."
        ),
        "inputSchema": _schema(
            {
                "side": {"type": "string", "enum": ["l", "r"], "default": "l"},
                "target_prop_name": {"type": "string"},
                "point_world": {"type": "array", "items": {"type": "number"}, "minItems": 3, "maxItems": 3},
                "normal_world": {"type": "array", "items": {"type": "number"}, "minItems": 3, "maxItems": 3,
                                 "description": "Outward normal of the face at the point."},
                "extra_held": {"type": "array", "items": {"type": "string"}},
                "gap_mm": {"type": "number", "minimum": 0.0, "maximum": 3.0, "default": 0.3},
                "save_key": {"type": "boolean", "default": True},
            },
            required=["side", "target_prop_name", "point_world", "normal_world"],
        ),
    },
    {
        "name": "rest_curl",
        "description": (
            "Curl fingers that hold nothing in a natural cascade (MCP <= PIP, DIP = 0.66 PIP) until each touches "
            "a neighbouring finger or the palm, never entering a held prop. Passes the safety gate."
        ),
        "inputSchema": _schema(
            {
                "side": {"type": "string", "enum": ["l", "r"], "default": "r"},
                "fingers": {"type": "array", "items": {"type": "string", "enum": ["index", "middle", "ring", "pinky"]}},
                "avoid_props": {"type": "array", "items": {"type": "string"}},
                "save_key": {"type": "boolean", "default": True},
            },
            required=["side", "fingers"],
        ),
    },
]

TOOL_NAMES = {t["name"] for t in TOOLS}


class LiveBridgeUnavailable(Exception):
    """Nothing was sent to a live Blender, so running headless instead is safe."""


def _call_live_blender(cmd, args, expect_blend=None, timeout=30.0):
    """Call the running Blender GUI addon over localhost TCP.

    Only a failed CONNECT raises LiveBridgeUnavailable. Once the request is sent, any
    failure is a plain error: the command may already have run, so never repeat it.
    """
    request = {"cmd": cmd, "args": args}
    if expect_blend:
        request["expect_blend"] = os.path.abspath(expect_blend)
    payload = (json.dumps(request) + "\n").encode("utf-8")
    try:
        sock = socket.create_connection((TCP_HOST, TCP_PORT), timeout=3.0)
    except OSError as exc:
        raise LiveBridgeUnavailable(str(exc)) from exc
    try:
        with sock:
            sock.settimeout(timeout)
            sock.sendall(payload)
            chunks = []
            while True:
                chunk = sock.recv(65536)
                if not chunk:
                    break
                chunks.append(chunk)
                if b"\n" in chunk:
                    break
    except OSError as exc:
        raise RuntimeError(
            f"Lost the live Blender link after sending '{cmd}' ({exc}). It may or may not have run. "
            "Nothing was run headless. Check with get_rig_state before sending it again."
        ) from exc
    raw = b"".join(chunks).decode("utf-8").strip()
    if not raw:
        raise RuntimeError(
            f"Empty reply from live Blender after sending '{cmd}'. It may or may not have run. "
            "Check with get_rig_state before sending it again."
        )
    resp = json.loads(raw)
    if not resp.get("ok"):
        raise RuntimeError(resp.get("error", "Unknown error from live Blender."))
    res = resp.get("result", {})
    if isinstance(res, dict):
        res.setdefault("_transport", "live_tcp")
    return res


_LIVE_VERSION_OK = {"t": 0.0}


def _check_live_version(blend_path):
    """Refuse to drive a live Blender whose FP Hand Studio addon is not this version.

    An old copy in Blender's user addons loads first and answers the bridge: a 2.0.5 copy ran live sessions with
    no safety gate and none of the later check fixes (BatonExample, 7 Dec). Checked before every live command
    (cached 20 s); a missing version means a pre-2.0.9 addon."""
    import time
    if time.time() - _LIVE_VERSION_OK["t"] < 20.0:
        return
    info = _call_live_blender("ping", {}, expect_blend=blend_path)
    live = info.get("addon_version")
    if live != SERVER_VERSION:
        raise RuntimeError(
            f"Live Blender runs FP Hand Studio {live or 'older than 2.0.9'} from {info.get('addon_file', 'its user addons')}, "
            f"but this server is {SERVER_VERSION}. Nothing was sent. Run `python install_addon.py`, restart Blender, then retry."
        )
    _LIVE_VERSION_OK["t"] = time.time()


def _call_headless_blender(cmd, args, blend_path):
    """Fallback: run Blender 5.3 headless on blend_path and invoke dispatch_mcp_command."""
    if not os.path.isfile(BLENDER_EXE):
        raise RuntimeError(f"Blender executable not found: {BLENDER_EXE}")
    if not os.path.isfile(blend_path):
        raise RuntimeError(f"Target .blend file not found: {blend_path}")

    auto_save = cmd in MUTATING_COMMANDS
    expr = (
        "import sys, json, bpy; "
        f"sys.path.insert(0, {ADDON_PARENT_DIR!r}); "
        "import fp_hand_studio; "
        "fp_hand_studio.register() if not hasattr(bpy.types.Scene, 'fphs') else None; "
        f"res = fp_hand_studio.dispatch_mcp_command({cmd!r}, json.loads({json.dumps(args)!r})); "
        f"(bpy.ops.wm.save_mainfile() if ({auto_save!r} and bpy.data.filepath) else None); "
        "print('FPHS_MCP_JSON:' + json.dumps({'ok': True, 'result': res}))"
    )
    proc = subprocess.run(
        # --factory-startup: use this repo's addon, never an older installed copy
        [BLENDER_EXE, "-b", "--factory-startup", blend_path, "--python-expr", expr],
        capture_output=True,
        text=True,
        encoding="utf-8",  # Blender prints UTF-8; the default ANSI codepage garbled paths in errors
        errors="replace",
        timeout=120,
    )
    marker = "FPHS_MCP_JSON:"
    for line in reversed(proc.stdout.splitlines()):
        if line.startswith(marker):
            resp = json.loads(line[len(marker):])
            if not resp.get("ok"):
                raise RuntimeError(resp.get("error", "Headless Blender command failed."))
            res = resp.get("result", {})
            if isinstance(res, dict):
                res.setdefault("_transport", "headless_blender")
            return res

    err_tail = "\n".join((proc.stderr or proc.stdout).splitlines()[-15:])
    raise RuntimeError(
        f"Headless Blender exited with code {proc.returncode} without FPHS_MCP_JSON output:\n{err_tail}"
    )


def execute_tool(name, raw_args):
    if name not in TOOL_NAMES:
        raise ValueError(f"Unknown tool: {name}")
    args = dict(raw_args or {})
    blend_path = args.pop("blend_path", None)
    force_headless = bool(args.pop("force_headless", False))

    reason = "force_headless was set"
    if not force_headless:
        try:
            if name != "ping":
                _check_live_version(blend_path)
            return _call_live_blender(name, args, expect_blend=blend_path)
        except LiveBridgeUnavailable as exc:
            reason = f"no live Blender on {TCP_HOST}:{TCP_PORT} ({exc})"

    if not blend_path:
        raise RuntimeError(
            f"Cannot run '{name}' headless ({reason}): pass blend_path. There is no default file."
        )
    return _call_headless_blender(name, args, blend_path)


def _send(msg):
    sys.stdout.write(json.dumps(msg) + "\n")
    sys.stdout.flush()


def handle_request(req):
    method = req.get("method")
    req_id = req.get("id")
    params = req.get("params") or {}

    # Notifications have no id and expect no response
    if req_id is None:
        return None

    if method == "initialize":
        return {
            "jsonrpc": "2.0",
            "id": req_id,
            "result": {
                "protocolVersion": PROTOCOL_VERSION,
                "capabilities": {"tools": {}},
                "serverInfo": {"name": SERVER_NAME, "version": SERVER_VERSION},
            },
        }

    if method == "ping":
        return {"jsonrpc": "2.0", "id": req_id, "result": {}}

    if method == "tools/list":
        return {"jsonrpc": "2.0", "id": req_id, "result": {"tools": TOOLS}}

    if method == "tools/call":
        tool_name = params.get("name", "")
        tool_args = params.get("arguments") or {}
        try:
            result = execute_tool(tool_name, tool_args)
            return {
                "jsonrpc": "2.0",
                "id": req_id,
                "result": {
                    "content": [
                        {"type": "text", "text": json.dumps(result, indent=2)}
                    ],
                    "isError": False,
                },
            }
        except Exception as exc:
            return {
                "jsonrpc": "2.0",
                "id": req_id,
                "result": {
                    "content": [{"type": "text", "text": f"Error: {exc}"}],
                    "isError": True,
                },
            }

    return {
        "jsonrpc": "2.0",
        "id": req_id,
        "error": {"code": -32601, "message": f"Method not found: {method}"},
    }


def main():
    # MCP messages are UTF-8. On Windows a piped stdin/stdout defaults to the ANSI codepage (cp1251 here), which
    # garbled every non-ASCII path (C:/Users/<Cyrillic>/... temp dirs) before it reached Blender.
    for stream in (sys.stdin, sys.stdout):
        if hasattr(stream, "reconfigure"):
            stream.reconfigure(encoding="utf-8", errors="replace")
    for raw_line in sys.stdin:
        line = raw_line.strip()
        if not line:
            continue
        try:
            req = json.loads(line)
        except json.JSONDecodeError as exc:
            _send(
                {
                    "jsonrpc": "2.0",
                    "id": None,
                    "error": {"code": -32700, "message": f"Parse error: {exc}"},
                }
            )
            continue

        resp = handle_request(req)
        if resp is not None:
            _send(resp)


if __name__ == "__main__":
    main()
