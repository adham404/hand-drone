#!/usr/bin/env python3
"""Engineering drawings of the printed parts: SolidCraft's standard views (front, top, right, isometric; third-angle,
mm) on an A3 sheet with its title block (material and mass from the model), as PDF and PNG in drawings/.

Feature-by-feature auto-dimensions clutter these scripted parts beyond use, so the drawings carry the views and the
title block; the dimensions that matter for printing and fit are listed in docs/build-guide.md.

    python3 hardware/cad/drawings.py
"""
import json
import subprocess
from pathlib import Path

from sc import CLI, PARTS

HERE = Path(__file__).resolve().parent
OUT = HERE / "drawings"
PRINTED = ["frame", "canopy", "foot-tpu", "band-base", "band-lid", "band-button"]


def draw(part: str) -> None:
    OUT.mkdir(exist_ok=True)
    script = OUT / f".{part}.drawing.json"
    cmds = [{"command": "drawing.create", "params": {"name": part, "standard_views": True, "projection": "third",
                                                      "units": "mm"}}]
    for fmt, extra in (("pdf", {}), ("png", {"dpi": 110})):
        cmds.append({"command": "drawing.export",
                     "params": {"format": fmt, "sheet": "Sheet 1", "path": str(OUT / f"{part}.{fmt}"), **extra}})
    script.write_text(json.dumps({"commands": cmds}))
    r = subprocess.run([CLI, "run", str(script), "--in", str(PARTS / f"{part}.sc"), "--quiet"], capture_output=True, text=True)
    script.unlink()
    if r.returncode:
        raise SystemExit(f"{part}: {r.stderr[-1500:]}")
    print(f"  drawings/{part}.pdf, .png")


if __name__ == "__main__":
    for p in PRINTED:
        draw(p)
