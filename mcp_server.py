#!/usr/bin/env python3
"""
FP Hand Studio MCP Server (Pure Python stdlib JSON-RPC 2.0 over stdio).

Allows AI agents (Antigravity, Claude, Gemini) to control Blender 5.3's
FP Hand Studio addon directly:
  1. Live GUI mode (default): connects to Blender's local TCP bridge on 127.0.0.1:9877
     so the user watches poses, wrist sliders, pinch snaps, and keyframes update live.
  2. Headless fallback: if Blender GUI is not open (or force_headless=True), runs
     Blender 5.3 in background mode on the target .blend file, invokes the exact same
     fp_hand_studio.dispatch_mcp_command(), and auto-saves on mutating commands.
"""

import json
import os
import socket
import subprocess
import sys

SERVER_NAME = "fp-hand-studio"
SERVER_VERSION = "1.0.0"
PROTOCOL_VERSION = "2024-11-05"

TCP_HOST = os.environ.get("FPHS_TCP_HOST", "127.0.0.1")
TCP_PORT = int(os.environ.get("FPHS_TCP_PORT", "9877"))
BLENDER_EXE = os.environ.get(
    "FPHS_BLENDER_EXE",
    r"C:\Program Files\Blender Foundation\Blender 5.3\blender.exe",
)
DEFAULT_BLEND = os.environ.get(
    "FPHS_DEFAULT_BLEND",
    r"C:\Ouiki\UnrealProjects_Framework\TideInHerMirror\_work\hand_edit\RuthHands_Edit.blend",
)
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
}

COMMON_ROUTING_PROPS = {
    "frame": {
        "type": "integer",
        "description": "Optional timeline frame to jump to before executing the command.",
    },
    "blend_path": {
        "type": "string",
        "description": "Optional .blend file path used when falling back to headless Blender.",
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
            "Run the exact capsule/OBB collision engine and AAOS anatomical ROM validator "
            "on a hand. Returns overlap_mm, blocker/hint if obstructed, and any ROM violations."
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
                    "description": "Whether to also test finger collisions against scene props (e.g. matchbox, match).",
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
            "(world_euler_deg or look_basis {F, P}), automatically clamping arm reach <= 90%."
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
                "save_key": {"type": "boolean", "default": True},
            },
            required=["side"],
        ),
    },
    {
        "name": "set_prop_transform",
        "description": (
            "Position and orient a prop bone (box_l or match_r) by exact mesh OBB center_world_m "
            "and axes_world ({x, z} or {y, z}) or world_euler_deg; optionally slide SM_MatchboxTray open."
        ),
        "inputSchema": _schema(
            {
                "prop": {"type": "string", "enum": ["box_l", "match_r"], "default": "box_l"},
                "center_world_m": {"type": "array", "items": {"type": "number"}, "minItems": 3, "maxItems": 3},
                "axes_world": {"type": "object"},
                "world_euler_deg": {"type": "array", "items": {"type": "number"}, "minItems": 3, "maxItems": 3},
                "tray_open_cm": {"type": "number"},
                "tray_axis": {"type": "string", "enum": ["x", "y", "z"], "default": "x"},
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
        "name": "verify_grip_physics",
        "description": (
            "Run real deformed-mesh inner-surface (volar) vertex tactile sensing, Pinch Strength "
            "holding-force physics, and full scene-wide collision checks (held props + ALL surrounding "
            "scene items + opposite hand)."
        ),
        "inputSchema": _schema(
            {
                "side": {"type": "string", "enum": ["l", "r"], "default": "l"},
                "prop_type": {"type": "string", "enum": ["box", "match"]},
                "pinch_strength": {
                    "type": "number",
                    "minimum": 0.0,
                    "maximum": 1.0,
                    "default": 0.55,
                    "description": "Grip pressure (0.0 = feather touch, 0.55 = normal hold, 1.0 = firm pinch).",
                },
                "check_environment": {
                    "type": "boolean",
                    "default": True,
                    "description": "Also test collisions against all surrounding scene items and the opposite hand.",
                },
                "target_prop_name": {"type": "string", "description": "Optional explicit target mesh name."},
            },
            required=["side"],
        ),
    },
    {
        "name": "squeeze_to_contact",
        "description": (
            "Automatically curl finger(s) smoothly until their real inner-surface vertices touch "
            "the held prop at the compression depth for pinch_strength, stopping before clipping."
        ),
        "inputSchema": _schema(
            {
                "side": {"type": "string", "enum": ["l", "r"], "default": "r"},
                "fingers": {
                    "type": "array",
                    "items": {"type": "string", "enum": ["index", "middle", "ring", "pinky"]},
                    "default": ["index", "middle"],
                },
                "pinch_strength": {"type": "number", "minimum": 0.0, "maximum": 1.0, "default": 0.55},
                "target_prop_name": {"type": "string"},
                "save_key": {"type": "boolean", "default": True},
            },
            required=["side"],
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
            "Paint a target grip zone on a prop mesh (e.g. left side of SM_Match for Thumb Pad) "
            "by face_side ('left','right','top','bottom','front','back') or explicit world_point."
        ),
        "inputSchema": _schema(
            {
                "prop_name": {"type": "string", "description": "Prop object name (e.g. 'SM_Match', 'SM_MatchboxSleeve')."},
                "side": {"type": "string", "enum": ["l", "r"], "default": "r"},
                "surface": {"type": "string", "enum": ["thumb", "index", "middle", "ring", "pinky", "palm"], "default": "thumb"},
                "face_side": {"type": "string", "enum": ["left", "right", "top", "bottom", "front", "back"], "default": "left"},
                "world_point": {"type": "array", "items": {"type": "number"}, "minItems": 3, "maxItems": 3},
            },
            required=["prop_name", "side", "surface"],
        ),
    },
    {
        "name": "solve_painted_grip",
        "description": (
            "Solve the hand wrist and fingers onto all painted grip zones on a prop mesh, "
            "then verify with real tactile inner-surface physics."
        ),
        "inputSchema": _schema(
            {
                "side": {"type": "string", "enum": ["l", "r"], "default": "r"},
                "prop_name": {"type": "string"},
                "pinch_strength": {"type": "number", "minimum": 0.0, "maximum": 1.0, "default": 0.55},
                "save_key": {"type": "boolean", "default": True},
            },
            required=["side"],
        ),
    },
]

TOOL_NAMES = {t["name"] for t in TOOLS}


def _call_live_blender(cmd, args, timeout=30.0):
    """Attempt to call the running Blender GUI addon over localhost TCP."""
    payload = (json.dumps({"cmd": cmd, "args": args}) + "\n").encode("utf-8")
    with socket.create_connection((TCP_HOST, TCP_PORT), timeout=1.5) as sock:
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
    raw = b"".join(chunks).decode("utf-8").strip()
    if not raw:
        raise RuntimeError("Empty response from live Blender TCP bridge.")
    resp = json.loads(raw)
    if not resp.get("ok"):
        raise RuntimeError(resp.get("error", "Unknown error from live Blender."))
    res = resp.get("result", {})
    if isinstance(res, dict):
        res.setdefault("_transport", "live_tcp")
    return res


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
        [BLENDER_EXE, "-b", blend_path, "--python-expr", expr],
        capture_output=True,
        text=True,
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
    blend_path = args.pop("blend_path", None) or DEFAULT_BLEND
    force_headless = bool(args.pop("force_headless", False))

    if not force_headless:
        try:
            return _call_live_blender(name, args)
        except (ConnectionRefusedError, TimeoutError, OSError):
            pass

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
