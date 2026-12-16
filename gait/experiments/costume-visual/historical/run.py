"""Run the original Microduck physics with an independent visual chick costume."""
from __future__ import annotations

import argparse
from datetime import datetime
from pathlib import Path
import os
import sys
import traceback

ROOT = Path(__file__).resolve().parent
SOURCE_ROOT = Path(r"D:\Microduck")
ERROR_LOG = ROOT / "artifacts" / "last-error.txt"


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--frames", type=int, help="Close after this many rendered frames")
    parser.add_argument("--screenshot", type=Path, help="Save the last rendered frame to this path")
    parser.add_argument("--no-demo", action="store_true", help="Start standing; W or G starts walking")
    args = parser.parse_args()
    if args.frames is not None and args.frames < 1:
        parser.error("--frames must be positive")

    # Import original controllers read-only, including when launched with pythonw.
    sys.dont_write_bytecode = True
    if not (SOURCE_ROOT / "duck_sim.py").is_file():
        raise FileNotFoundError(f"Original Microduck simulator is missing: {SOURCE_ROOT}")
    scene = ROOT / "model" / "scene.xml"
    if not scene.is_file():
        raise FileNotFoundError(f"Costume model is missing: {scene}. Run build_model.py first.")
    # Keep our copied viewer ahead of the original controller directory.
    sys.path.insert(0, str(ROOT))
    sys.path.insert(1, str(SOURCE_ROOT))
    from duck_sim import Simulation
    from viewer import run

    # This MuJoCo Windows build cannot open a full Unicode path. The scene and
    # local meshes therefore load relative to model/, then restore the caller's
    # working directory so screenshot paths keep their normal meaning.
    previous_directory = Path.cwd()
    try:
        os.chdir(scene.parent)
        sim = Simulation(scene=Path(scene.name), posture="tempo")
    finally:
        os.chdir(previous_directory)
    frames = run(sim, max_frames=args.frames, screenshot=args.screenshot, demo=not args.no_demo)
    if sys.stdout is not None:
        print(f"Rendered {frames} frames; simulation time {sim.data.time:.3f} s")
    return 0


if __name__ == "__main__":
    try:
        ERROR_LOG.parent.mkdir(parents=True, exist_ok=True)
        ERROR_LOG.write_text("", encoding="utf-8")
        raise SystemExit(main())
    except Exception:
        details = f"{datetime.now().isoformat(timespec='seconds')}\n{traceback.format_exc()}"
        ERROR_LOG.write_text(details, encoding="utf-8")
        if sys.stderr is not None:
            print(details, file=sys.stderr)
        raise SystemExit(1)
