"""The band: the enclosure worn on the back of the hand, its button plunger, and the parts inside.

Band coordinates: origin under the centre of the band PCB, on the outside of the enclosure floor; x along the
board's long side (across the back of the hand), y toward the antenna end (toward the fingers), z up (away from
the hand). PCB positions come from hardware/pcb/band/design.py: KiCad (X, Y) -> band (X - 120, 115 - Y).

    python3 band.py
"""

from __future__ import annotations

from sc import Part, bbox, check, near

PCB_W, PCB_H, PCB_T = 40.0, 30.0, 1.0
ANTENNA = 4.5          # the module's overhang past the PCB's top edge
GAP = 0.4              # clearance round the PCB
WALL = 1.6
FLOOR = 1.2
LID = 1.2
CELL = (20.0, 30.0, 5.0)   # 502030 LiPo, 300 mAh
CELL_Z = FLOOR + 0.3
PCB_Z = CELL_Z + CELL[2] + 0.5          # 7.0: the PCB's bottom face
TALLEST = 4.8                            # the JST-PH housing on the board's top
LID_Z = PCB_Z + PCB_T + TALLEST + 0.4    # 13.2: the lid's underside
R_OUT = 4.0                              # corner radius of the shell, in plan

X_IN = PCB_W / 2 + GAP
Y_IN0, Y_IN1 = -PCB_H / 2 - GAP, PCB_H / 2 + ANTENNA + GAP
X_OUT = X_IN + WALL
Y_OUT0, Y_OUT1 = Y_IN0 - WALL, Y_IN1 + WALL


def kicad(X: float, Y: float):
    return round(X - 120.0, 4), round(115.0 - Y, 4)


HOLES = [kicad(137.4, 102.6), kicad(102.6, 126.0)]
BUTTON = kicad(136.6, 113.8)
LEDS = [kicad(101.4, 113.4), kicad(101.6, 119.5)]
USB = kicad(112.0, 125.85)
MOTOR = (14.0, -3.0)            # the coin motor, glued to the floor clear of the cell and the bosses
CELL_AT = (-3.0, -0.4)          # the cell's centre, clear of both bosses

PETG = "#e8eaed"
CORAL = "#ff7a59"


def rounded_box(p: Part, body: str, x0, x1, y0, y1, z0, z1, r):
    """A box with its 4 vertical edges rounded to r (a plan-view stadium-cornered block)."""
    p.box(body, (x1 - x0 - 2 * r, y1 - y0, z1 - z0), center=((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2))
    p.box(f"{body}_b", (x1 - x0, y1 - y0 - 2 * r, z1 - z0), center=((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2))
    corners = []
    for i, (cx, cy) in enumerate(((x0 + r, y0 + r), (x1 - r, y0 + r), (x0 + r, y1 - r), (x1 - r, y1 - r))):
        p.cyl(f"{body}_c{i}", 2 * r, z1 - z0, (cx, cy, z0), op="new")
        corners.append(f"{body}_c{i}")
    p.join(body, [f"{body}_b", *corners])


def base() -> Part:
    p = Part("band-base")
    rounded_box(p, "Base", -X_OUT, X_OUT, Y_OUT0, Y_OUT1, 0, LID_Z, R_OUT)
    rounded_box(p, "Cavity", -X_IN, X_IN, Y_IN0, Y_IN1, FLOOR, LID_Z + 1, R_OUT - WALL)
    p.cut("Base", ["Cavity"])
    # strap lugs on both short ends: a 20 mm strap through a 2.5 x 21 mm slot
    for s in (-1, 1):
        n = f"Lug{'L' if s < 0 else 'R'}"
        p.box(n, (6.5, 26.0, 4.0), center=(s * (X_OUT + 2.75), (Y_OUT0 + Y_OUT1) / 2 - 2.0, 2.0))
        p.join("Base", [n])
        p.box(None, (2.5, 21.0, 4.4), center=(s * (X_OUT + 3.3), (Y_OUT0 + Y_OUT1) / 2 - 2.0, 2.0), op="cut",
              targets=["Base"])
    # PCB bosses: floor to the PCB's bottom face, 1.7 mm pilot for an M2 self-tapping screw from the lid
    for i, (x, y) in enumerate(HOLES):
        p.cyl(f"Boss{i}", 5.0, PCB_Z - FLOOR + 0.2, (x, y, FLOOR - 0.2), op="new")
        p.join("Base", [f"Boss{i}"])
        p.cyl(None, 1.7, PCB_Z - FLOOR, (x, y, FLOOR + 0.6), op="cut", targets=["Base"])
    # USB-C opening in the wall toward the wrist, round the receptacle's shell
    p.box(None, (9.8, WALL + 2.0, 4.2), center=(USB[0], Y_OUT0 + WALL / 2, PCB_Z + PCB_T + 1.63), op="cut",
          targets=["Base"])
    p.material(["Base"], "PETG")
    p.color(["Base"], PETG)
    p.cmd("body.print_face", body="Base", point=[0, 0, 0])
    return p


def lid() -> Part:
    p = Part("band-lid")
    rounded_box(p, "Lid", -X_OUT, X_OUT, Y_OUT0, Y_OUT1, LID_Z, LID_Z + LID, R_OUT)
    # locating lip inside the walls
    rounded_box(p, "Lip", -X_IN + 0.15, X_IN - 0.15, Y_IN0 + 0.15, Y_IN1 - 0.15, LID_Z - 1.5, LID_Z + 0.01,
                R_OUT - WALL - 0.15)
    rounded_box(p, "LipCut", -X_IN + 0.95, X_IN - 0.95, Y_IN0 + 0.95, Y_IN1 - 0.95, LID_Z - 1.6, LID_Z + 0.02,
                R_OUT - WALL - 0.95)
    p.cut("Lip", ["LipCut"])
    p.join("Lid", ["Lip"])
    # bosses down to the PCB's top face: they clamp the board onto the base's bosses
    top = PCB_Z + PCB_T
    for i, (x, y) in enumerate(HOLES):
        p.cyl(f"LBoss{i}", 5.0, LID_Z - top + 0.2, (x, y, top), op="new")
        p.join("Lid", [f"LBoss{i}"])
        p.cyl(None, 2.3, LID_Z + LID - top + 0.2, (x, y, top - 0.1), op="cut", targets=["Lid"])
        p.cyl(None, 4.2, 1.06, (x, y, LID_Z + LID - 1.05), op="cut", targets=["Lid"], top_d=4.2)  # head recess
    p.cyl(None, 4.2, LID + 0.2, (BUTTON[0], BUTTON[1], LID_Z - 0.1), op="cut", targets=["Lid"])
    for x, y in LEDS:
        p.cyl(None, 1.6, LID + 0.2, (x, y, LID_Z - 0.1), op="cut", targets=["Lid"])
    p.material(["Lid"], "PETG")
    p.color(["Lid"], PETG)
    p.cmd("body.print_face", body="Lid", point=[0, 0, LID_Z + LID])
    return p


def button() -> Part:
    """The plunger: a cap over the lid, a stem through its 4.2 mm hole onto the PTS810, a flange under the lid
    that keeps it in. PTS810: 2.5 mm tall."""
    p = Part("band-button")
    sw_top = PCB_Z + PCB_T + 2.5
    x, y = BUTTON
    p.cyl("Button", 3.8, LID_Z + LID + 0.8 - (sw_top + 0.1), (x, y, sw_top + 0.1), op="new")
    p.cyl("Flange", 5.4, 0.8, (x, y, LID_Z - 0.9), op="new")  # clear of the lid's lip (inner edge 2.85 mm away)
    p.cyl("Cap", 5.5, 0.8, (x, y, LID_Z + LID + 0.3), op="new")
    p.join("Button", ["Flange", "Cap"])
    p.material(["Button"], "PETG")
    p.color(["Button"], CORAL)
    p.cmd("body.print_face", body="Button", point=[x, y, LID_Z + LID + 1.1])
    return p


def cell() -> Part:
    """502030 LiPo pouch with protection board, 300 mAh. Origin: centre of its bottom face."""
    p = Part("cell-502030")
    p.box("Cell", CELL, center=(0, 0, CELL[2] / 2))
    p.color(["Cell"], "#9aa0a6", metal=True, rough=0.6)
    return p


def coin_motor() -> Part:
    """8 mm ERM coin vibration motor, 2.7 mm thick. Origin: centre of its bottom face."""
    p = Part("erm-coin-8mm")
    p.cyl("Motor", 8.0, 2.7, (0, 0, 0), op="new")
    p.color(["Motor"], "#bdc1c6", metal=True)
    return p


def placements() -> list[dict]:
    return [
        {"id": "base", "part": "band-base", "at": [0, 0, 0], "rz": 0},
        {"id": "lid", "part": "band-lid", "at": [0, 0, 0], "rz": 0},
        {"id": "button", "part": "band-button", "at": [0, 0, 0], "rz": 0},
        {"id": "pcb", "part": "band", "at": [0, 0, PCB_Z], "rz": 0, "source": "pcb"},
        {"id": "cell", "part": "cell-502030", "at": [CELL_AT[0], CELL_AT[1], CELL_Z], "rz": 0},
        {"id": "motor", "part": "erm-coin-8mm", "at": [MOTOR[0], MOTOR[1], FLOOR], "rz": 0},
    ]


def build_band_parts() -> dict:
    meas = {}
    meas["base"] = m = base().build(("step", "glb", "3mf"))
    lo, hi = bbox(m, "Base")
    check(m["Base"]["closed"], "base is one closed solid")
    check(near(hi[2], LID_Z, 0.01), f"base walls reach the lid at {LID_Z:.1f} mm")
    meas["lid"] = m = lid().build(("step", "glb", "3mf"))
    check(m["Lid"]["closed"], "lid is one closed solid")
    total_h = bbox(m, "Lid")[1][2]
    w = hi[0] - lo[0]
    d = Y_OUT1 - Y_OUT0
    print(f"  info  enclosure {w:.1f} x {d:.1f} x {total_h:.1f} mm (with lugs), shell {2 * X_OUT:.1f} x {d:.1f}")
    check(total_h <= 15.0, f"enclosure is {total_h:.1f} mm tall (limit 15)")
    meas["button"] = m = button().build(("step", "glb", "3mf"))
    check(m["Button"]["closed"], "button is one closed solid")
    meas["cell"] = cell().build(("step", "glb"))
    meas["motor"] = coin_motor().build(("step", "glb"))
    # the cell and the motor clear the bosses (in plan) and each other
    cx0, cx1 = CELL_AT[0] - CELL[0] / 2, CELL_AT[0] + CELL[0] / 2
    cy0, cy1 = CELL_AT[1] - CELL[1] / 2, CELL_AT[1] + CELL[1] / 2
    for x, y in HOLES:
        dx = max(cx0 - x, 0, x - cx1)
        dy = max(cy0 - y, 0, y - cy1)
        check((dx * dx + dy * dy) ** 0.5 >= 2.5 + 0.5, f"cell clears the boss at ({x}, {y})")
    check(MOTOR[0] - 4.0 >= cx1 + 0.5, "coin motor clears the cell")
    check(cy0 >= Y_IN0 and cy1 <= Y_IN1 and cx0 >= -X_IN and cx1 <= X_IN, "cell fits the cavity")
    mass = sum(meas[k][b]["mass_g"] for k, b in (("base", "Base"), ("lid", "Lid"), ("button", "Button")))
    print(f"  info  printed parts {mass:.1f} g in PETG")
    return meas


if __name__ == "__main__":
    build_band_parts()
