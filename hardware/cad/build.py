#!/usr/bin/env python3
"""Build every CAD part and both assemblies, in dependency order, and run every check.

    python3 hardware/cad/build.py

1. purchased.py   bodies KiCad lacks (ESP32 modules, USB-C, JST-PH): the PCB exports need them
2. drone.py       motor, props, FC, flow sensor, battery, spacers, frame, canopy, feet
3. band.py        enclosure base, lid, button, cell, coin motor
4. ../../scripts/pcb_release.py   board STEP/GLB with the bodies from step 1
5. assembly.py    drone and band assemblies, interference checks, placement tables for the simulator
6. drawings.py    A3 drawings (PDF/PNG) of the printed parts
"""
import subprocess
import sys
from pathlib import Path

import sc

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

import assembly  # noqa: E402
import band  # noqa: E402
import drone  # noqa: E402
import purchased  # noqa: E402
import drawings  # noqa: E402

purchased.build_board_parts()
drone.build_drone_parts()
band.build_band_parts()
subprocess.run([sys.executable, str(HERE.parents[1] / "scripts" / "pcb_release.py")], check=True)
for name, pls in (("drone-assembly", drone.placements()), ("band-assembly", band.placements())):
    assembly.report(name, assembly.assemble(name, pls))
for part in drawings.PRINTED:
    drawings.draw(part)
print(f"\n{sc.check.failures} check(s) failed" if sc.check.failures else "\nall checks pass")
sys.exit(1 if sc.check.failures else 0)
