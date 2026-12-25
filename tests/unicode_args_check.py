"""Regression: the MCP server must read requests as UTF-8 (MCP spec), so non-ASCII paths reach Blender intact.
Sends a tools/call with a Cyrillic blend_path that does not exist; the error must echo the path unchanged.
Run: python tests/unicode_args_check.py"""
import json, os, subprocess, sys
here = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
bad = "C:/Users/Ан/нет_такого/рука.blend"
req = {"jsonrpc": "2.0", "id": 1, "method": "tools/call",
       "params": {"name": "get_rig_state", "arguments": {"blend_path": bad, "force_headless": True}}}
env = dict(os.environ); env.pop("PYTHONIOENCODING", None); env.pop("PYTHONUTF8", None)
p = subprocess.run([sys.executable, os.path.join(here, "mcp_server.py")],
                   input=(json.dumps(req, ensure_ascii=False) + "\n").encode("utf-8"),
                   capture_output=True, env=env, timeout=60)
out = p.stdout.decode("utf-8", "replace")
ok = "нет_такого" in json.loads(out.strip().splitlines()[-1]).get("result", {}).get("content", [{}])[0].get("text", "") if out.strip() else False
if not ok:
    try: ok = "нет_такого" in json.dumps(json.loads(out.strip().splitlines()[-1]), ensure_ascii=False)
    except Exception: pass
print("UNICODE_ARGS", "OK" if ok else "MANGLED", out.strip()[-300:])
sys.exit(0 if ok else 1)
