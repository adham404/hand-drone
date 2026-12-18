#!/usr/bin/env python3
"""Turn each board's Via output into the files a fab, an assembler, the CAD and the simulator take.

Run after `workcenter gates <board> --strict` is GREEN (it writes <board>/build/fab/):

    python3 scripts/pcb_release.py            # every board under hardware/pcb/
    python3 scripts/pcb_release.py band       # one board

For each board it writes, in hardware/pcb/<board>/:
    fab/<board>-gerbers.zip   Gerbers + drill, the file to upload to the fab
    fab/<board>-jlc-bom.csv   JLCPCB assembly BOM (Comment, Designator, Footprint, MPN, LCSC Part #)
    fab/<board>-jlc-cpl.csv   JLCPCB pick-and-place (Designator, Mid X, Mid Y, Layer, Rotation)
    fab/bom.csv, placement.csv, schematic.pdf, assembly-top.pdf, <board>.ipc2581.xml   (Via's, copied)
    export/<board>.step       3D board with parts, for the SolidCraft assembly
    export/<board>.glb        the same for the simulator (three.js)
"""

from __future__ import annotations

import csv
import os
import shutil
import subprocess
import sys
import zipfile
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
PCB = ROOT / "hardware" / "pcb"
KICAD_CLI = os.environ.get(
    "KICAD_CLI", str(Path.home() / "Applications/KiCad/KiCad.app/Contents/MacOS/kicad-cli")
)

# Not placed by the assembler: test pads, holes and the coin motor's solder pads.
NOT_ASSEMBLED = ("TP", "H", "MOT")

# Manufacturer part numbers by (value, footprint name). Passives are generic: any maker's part of that
# value, size, 1 % (resistors) or X7R/X5R 10 % at >= 10 V (capacitors) will do. LCSC numbers are filled
# from the assembler's catalogue at order time (stock changes); see hardware/bom/README.md.
MPN = {
    "ESP32-C6-MINI-1-N4": "Espressif ESP32-C6-MINI-1-N4",
    "ESP32-S3-MINI-1-N8": "Espressif ESP32-S3-MINI-1-N8",
    "AP2112K-3.3": "Diodes Inc AP2112K-3.3TRG1",
    "B5819W": "B5819W (SOD-123, 40 V 1 A Schottky)",
    "LSM6DSL": "STMicroelectronics LSM6DSLTR",
    "LPS22DF": "STMicroelectronics LPS22DFTR",
    "DRV2605L": "Texas Instruments DRV2605LDGSR",
    "MCP73831-2": "Microchip MCP73831T-2ACI/OT",
    "USBLC6-2SC6": "STMicroelectronics USBLC6-2SC6",
    "AO3401A": "Alpha & Omega AO3401A",
    "USB-C": "HRO TYPE-C-31-M-12",
    "BATTERY": "JST S2B-PH-SM4-TB",
    "FC UART": "JST SM04B-SRSS-TB",
    "RESET": "C&K PTS810 SJM 250 SMTR LFS",
    "BOOT": "C&K PTS810 SJM 250 SMTR LFS",
    "BTN": "C&K PTS810 SJM 250 SMTR LFS",
    "GREEN": "0603 green LED, 2.0-2.2 V",
    "RED": "0603 red LED, 1.8-2.0 V",
}


def passive(value: str, footprint: str) -> str:
    size = footprint.split("_")[1] if "_" in footprint else footprint
    if footprint.startswith("R_"):
        return f"{value} 1% {size} resistor"
    if footprint.startswith("C_"):
        return f"{value} X7R/X5R 10% >=10V {size} capacitor"
    return ""


def assembled(ref: str) -> bool:
    return not any(ref.startswith(p) and ref[len(p):].isdigit() for p in NOT_ASSEMBLED)


def release(board: Path) -> None:
    name = board.name
    fab_in = board / "build" / "fab"
    if not fab_in.is_dir():
        sys.exit(f"{name}: no build/fab: run `workcenter gates {board} --strict` first")
    fab, export = board / "fab", board / "export"
    fab.mkdir(exist_ok=True)
    export.mkdir(exist_ok=True)

    # Gerbers + drill in one zip: only the layers a fab uses.
    keep = ("_Cu.", "_Mask.", "_Paste.", "_Silkscreen.", "Edge_Cuts", ".drl", "-job.gbrjob")
    with zipfile.ZipFile(fab / f"{name}-gerbers.zip", "w", zipfile.ZIP_DEFLATED) as z:
        for f in sorted((fab_in / "gerbers").iterdir()):
            if any(k in f.name for k in keep):
                z.write(f, f.name)
    for f in ("bom.csv", "placement.csv", "schematic.pdf", "assembly-top.pdf", f"{name}.ipc2581.xml"):
        if (fab_in / f).exists():
            shutil.copy2(fab_in / f, fab / f)

    # JLCPCB BOM: one row per value + footprint, assembled parts only.
    rows: dict[tuple[str, str], list[str]] = {}
    with open(fab_in / "bom.csv", newline="") as fh:
        for r in csv.DictReader(fh):
            refs = [x.strip() for x in r["Refs"].split(",") if assembled(x.strip())]
            if refs and not r.get("DNP"):
                rows.setdefault((r["Value"], r["Footprint"].split(":")[-1]), []).extend(refs)
    with open(fab / f"{name}-jlc-bom.csv", "w", newline="") as fh:
        w = csv.writer(fh)
        w.writerow(["Comment", "Designator", "Footprint", "MPN", "LCSC Part #"])
        for (value, fp), refs in sorted(rows.items(), key=lambda kv: kv[1][0]):
            w.writerow([value, ",".join(refs), fp, MPN.get(value) or passive(value, fp), ""])

    # JLCPCB CPL: KiCad's placement with JLC's headers (y is already negated by KiCad).
    with open(fab_in / "placement.csv", newline="") as fh, open(fab / f"{name}-jlc-cpl.csv", "w", newline="") as out:
        w = csv.writer(out)
        w.writerow(["Designator", "Mid X", "Mid Y", "Layer", "Rotation"])
        for r in csv.DictReader(fh):
            if assembled(r["Ref"]):
                w.writerow([r["Ref"], f'{float(r["PosX"]):.4f}mm', f'{float(r["PosY"]):.4f}mm',
                            "Top" if r["Side"] == "top" else "Bottom", f'{float(r["Rot"]):.1f}'])

    pcb = board / f"{name}.kicad_pcb"
    cx, cy = outline_center(pcb)
    for fmt in ("step", "glb"):
        # Origin at the centre of the board outline, x right, y up (toward the outline's top edge), z up from
        # the board's bottom face: the frame the SolidCraft assemblies place the boards in.
        cmd = [KICAD_CLI, "pcb", "export", fmt, "--force", "--subst-models", "--user-origin", f"{cx}x{cy}mm",
               "-o", str(export / f"{name}.{fmt}"), str(pcb)]
        if fmt == "glb":
            cmd.remove("--subst-models")
        subprocess.run(cmd, check=True, capture_output=True)
    print(f"{name}: fab/ ({len(rows)} BOM lines) and export/{name}.step, export/{name}.glb written")


def outline_center(pcb: Path) -> tuple[float, float]:
    """The centre of the Edge.Cuts outline's bounding box, from the board file's own coordinates."""
    import re

    xs, ys = [], []
    for m in re.finditer(r'\((?:gr_line|gr_arc|gr_rect)\b(.*?)\(layer "Edge\.Cuts"\)', pcb.read_text(), re.S):
        for x, y in re.findall(r"\((?:start|end|mid) ([-\d.]+) ([-\d.]+)\)", m.group(1)):
            xs.append(float(x))
            ys.append(float(y))
    return round((min(xs) + max(xs)) / 2, 4), round((min(ys) + max(ys)) / 2, 4)


def main() -> None:
    boards = [PCB / a for a in sys.argv[1:]] or sorted(p.parent for p in PCB.glob("*/design.py"))
    for b in boards:
        release(b)


if __name__ == "__main__":
    main()
