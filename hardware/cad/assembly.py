"""Assemblies: every part placed as drone.placements() / band.placements() say, in one SolidCraft design each.

For each assembly it writes parts/<name>.sc (linked components), export/<name>.step and .glb, and
export/<name>-placements.json: the same table, with each part's GLB, for the simulator. It then runs SolidCraft's
interference check over the whole assembly and fails on any overlap that is not declared below.
"""

from __future__ import annotations

import json
import math
import os
import subprocess
from pathlib import Path

from sc import CLI, EXPORT, PARTS, Part, check

ROOT = Path(__file__).resolve().parents[2]
PCB_EXPORT = ROOT / "hardware" / "pcb"

# Overlaps that are meant to be there, with the reason. Bodies are named "<component>/<body>".
INTENDED: list[tuple[str, str, str]] = []


def assemble(name: str, placements: list[dict]) -> dict:
    p = Part(name)
    for pl in placements:
        if pl.get("source") == "pcb":
            path = PCB_EXPORT / pl["part"] / "export" / f"{pl['part']}.step"
            # a built-in STEP import takes its placement as a matrix (translate/angle are for importer plugins)
            c, s_ = math.cos(math.radians(pl["rz"])), math.sin(math.radians(pl["rz"]))
            x, y, z = pl["at"]
            matrix = [round(c, 12), round(-s_, 12), 0, x, round(s_, 12), round(c, 12), 0, y, 0, 0, 1, z]
            p.cmd("file.insert_step", path=os.path.relpath(path, PARTS), name=pl["id"], matrix=matrix)
        else:
            params = {"path": f"{pl['part']}.sc", "name": pl["id"], "translate": pl["at"]}
            if pl["rz"]:
                params.update(axis=[0, 0, 1], angle=f"{pl['rz']} deg", origin=[0, 0, 0])
            p.cmd("component.insert_design", **params)
    p.cmd("inspect.interference", budget_s=120)
    script = PARTS / f"{name}.json"
    script.write_text(json.dumps({"commands": p.commands}, indent=1) + "\n")
    res = PARTS / f".{name}.results.json"
    # paths in the script are relative to parts/ (--script-relative): nothing machine-specific is written
    r = subprocess.run([CLI, "run", str(script), "--script-relative", "--quiet", "--results", "--json-out", str(res),
                        "--save", str(PARTS / f"{name}.sc"),
                        "--out", str(EXPORT / f"{name}.step"), "--out", str(EXPORT / f"{name}.glb")],
                       capture_output=True, text=True)
    if r.returncode:
        raise SystemExit(f"{name}: solidcraft-cli failed\n{r.stdout[-3000:]}\n{r.stderr[-3000:]}")
    out = json.loads(res.read_text())
    res.unlink()
    steps = out["results"] if isinstance(out, dict) else out
    inter = steps[-1]
    inter = inter.get("result", inter) if isinstance(inter, dict) else inter
    # the table for the simulator: part GLBs (CAD parts from export/, boards from hardware/pcb/*/export/)
    table = []
    for pl in placements:
        glb = (f"../pcb/{pl['part']}/export/{pl['part']}.glb" if pl.get("source") == "pcb" else f"{pl['part']}.glb")
        table.append({**pl, "glb": glb})
    (EXPORT / f"{name}-placements.json").write_text(json.dumps(
        {"assembly": name, "units": "mm", "frame": "x right, y forward/up the board, z up", "parts": table},
        indent=1) + "\n")
    return inter


def report(name: str, inter: dict) -> None:
    pairs = inter.get("pairs") or inter.get("interferences") or []
    unintended = [q for q in pairs if q.get("intent", "unintended") == "unintended"]
    for q in unintended[:20]:
        print("        overlap:", q.get("a") or q.get("bodies"), q.get("b", ""), q.get("volume_mm3", ""))
    complete = not (inter.get("unchecked") or inter.get("budget_exceeded") or inter.get("truncated"))
    check(complete, f"{name}: the interference check covered every body")
    check(not unintended, f"{name}: no unintended overlaps ({len(pairs)} found)")


if __name__ == "__main__":
    import band
    import drone

    for nm, pls in (("drone-assembly", drone.placements()), ("band-assembly", band.placements())):
        res = assemble(nm, pls)
        Path(PARTS / f".{nm}.interference.json").write_text(json.dumps(res, indent=1))
        report(nm, res)
