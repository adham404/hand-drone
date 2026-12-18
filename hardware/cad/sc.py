"""A thin Python layer over SolidCraft command scripts (`solidcraft-cli run script.json`).

Each part is a function that fills a `Part` with SolidCraft commands. `Part.build()` writes the command
script next to the design (`parts/<name>.json`), runs it, saves the design (`parts/<name>.sc`) and exports
the files asked for (`export/<name>.<ext>`), then measures every body and returns the measurement, so the
build script can check it against numbers computed independently.
"""

from __future__ import annotations

import json
import math
import os
import subprocess
from dataclasses import dataclass, field
from pathlib import Path

CLI = os.environ.get("SOLIDCRAFT_CLI", "/Applications/SolidCraft.app/Contents/MacOS/solidcraft-cli")
HERE = Path(__file__).resolve().parent
PARTS = HERE / "parts"
EXPORT = HERE / "export"

# Materials: densities in g/cm3 from the makers' datasheets (typical values).
MATERIALS = {
    "PA-CF": (1.17, "#2b2d30"),     # carbon-fibre nylon, e.g. Polymaker PA6-CF / Bambu PAHT-CF
    "PETG": (1.27, "#dfe3e8"),
    "TPU 95A": (1.21, "#202124"),
    "FR-4": (1.85, "#1d2b22"),
}


@dataclass
class Part:
    name: str
    commands: list = field(default_factory=list)
    materials: set = field(default_factory=set)

    # ---- raw ------------------------------------------------------------------------------------------
    def cmd(self, command: str, **params) -> "Part":
        self.commands.append({"command": command, "params": params})
        return self

    # ---- primitives -------------------------------------------------------------------------------------
    def box(self, body: str | None, size, center=None, corner=None, op="new", targets=None, name=None):
        p = {"length": size[0], "width": size[1], "height": size[2]}
        if center is not None:
            p["center"] = list(center)
        if corner is not None:
            p["corner"] = list(corner)
        if op != "new":
            p["operation"] = op
        if targets:
            p["targets"] = list(targets)
        if body and op == "new":
            p["body_name"] = body
        if name:
            p["name"] = name
        return self.cmd("solid.box", **p)

    def cyl(self, body: str | None, d: float, h: float, base=(0, 0, 0), axis="Z", op="new", targets=None, top_d=None):
        p = {"diameter": d, "height": h, "base": list(base), "axis": axis, "operation": op}
        if targets:
            p["targets"] = list(targets)
        if body and op == "new":
            p["body_name"] = body
        if top_d is not None:
            p.pop("diameter")
            p["radius"] = d / 2
            p["top_radius"] = top_d / 2
            return self.cmd("solid.cone", **p)
        return self.cmd("solid.cylinder", **p)

    def move(self, bodies, translate=(0, 0, 0), angle_deg=0.0, axis=(0, 0, 1), origin=(0, 0, 0), copy=False):
        p = {"bodies": list(bodies), "translate": list(translate)}
        if angle_deg:
            p.update(angle=f"{angle_deg} deg", axis=list(axis), origin=list(origin))
        if copy:
            p["copy"] = True
        return self.cmd("solid.move", **p)

    def join(self, target: str, tools):
        return self.cmd("solid.combine", target=target, tools=list(tools), operation="join")

    def cut(self, target: str, tools, keep=False):
        return self.cmd("solid.combine", target=target, tools=list(tools), operation="cut", keep_tools=keep)

    def color(self, bodies, hex_color: str, metal=False, rough=0.5):
        p = {"bodies": list(bodies), "color": hex_color}
        if metal:
            p["pbr"] = {"metallic": 1, "roughness": rough, "dielectric_ior": 1.5}
        return self.cmd("appearance.assign", **p)

    def material(self, bodies, mat: str):
        if mat not in self.materials:
            dens, col = MATERIALS[mat]
            self.cmd("material.create", name=mat, density_g_cm3=dens, color=col)
            self.materials.add(mat)
        return self.cmd("material.assign", bodies=list(bodies), material=mat)

    # ---- build --------------------------------------------------------------------------------------------
    def build(self, exports=("step", "glb"), save=True) -> dict:
        PARTS.mkdir(exist_ok=True)
        EXPORT.mkdir(exist_ok=True)
        script = PARTS / f"{self.name}.json"
        script.write_text(json.dumps({"commands": self.commands}, indent=1) + "\n")
        args = [CLI, "run", str(script), "--quiet", "--json-out", str(PARTS / f".{self.name}.measure.json")]
        if save:
            args += ["--save", str(PARTS / f"{self.name}.sc")]
        for ext in exports:
            args += ["--out", str(EXPORT / f"{self.name}.{ext}")]
        r = subprocess.run(args, capture_output=True, text=True)
        if r.returncode:
            raise SystemExit(f"{self.name}: solidcraft-cli failed\n{r.stdout[-2000:]}\n{r.stderr[-2000:]}")
        ev = subprocess.run([CLI, "eval", "--in", str(PARTS / f"{self.name}.sc"), "--quiet",
                             "--json-out", str(PARTS / f".{self.name}.measure.json")], capture_output=True, text=True)
        if ev.returncode:
            raise SystemExit(f"{self.name}: eval failed\n{ev.stderr[-2000:]}")
        m = json.loads((PARTS / f".{self.name}.measure.json").read_text())
        (PARTS / f".{self.name}.measure.json").unlink()
        return {b["name"]: b for b in m["bodies"]}


def check(ok: bool, what: str) -> None:
    print(("  ok    " if ok else "  FAIL  ") + what)
    if not ok:
        check.failures += 1


check.failures = 0


def near(a: float, b: float, tol: float) -> bool:
    return abs(a - b) <= tol


def bbox(m: dict, body: str):
    b = m[body]["bbox"]
    return b["min"], b["max"]


def polar(r: float, deg: float):
    return r * math.cos(math.radians(deg)), r * math.sin(math.radians(deg))
