"""Copy the FP Hand Studio addon into Blender's user addons and point it at this folder.

    python install_addon.py [--blender-version 5.3] [--dest <addons folder>]

Restart Blender (or re-enable the addon) afterwards.
"""
import argparse
import os
import shutil

STUDIO_DIR = os.path.dirname(os.path.abspath(__file__))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--blender-version", default="5.3")
    parser.add_argument("--dest", default="", help="Addons folder (default: the user's Blender addons).")
    args = parser.parse_args()
    if args.dest:
        addons = args.dest
    else:
        appdata = os.environ.get("APPDATA")
        if not appdata:
            raise SystemExit("APPDATA is not set: pass --dest <addons folder>.")
        addons = os.path.join(appdata, "Blender Foundation", "Blender", args.blender_version, "scripts", "addons")
    target = os.path.join(addons, "fp_hand_studio")
    os.makedirs(target, exist_ok=True)
    shutil.copy2(os.path.join(STUDIO_DIR, "blender_addon", "fp_hand_studio", "__init__.py"),
                 os.path.join(target, "__init__.py"))
    with open(os.path.join(target, "studio_dir.txt"), "w", encoding="utf-8") as fh:
        fh.write(STUDIO_DIR)
    print("Installed to", target)
    print("Shared modules:", STUDIO_DIR)


if __name__ == "__main__":
    main()
