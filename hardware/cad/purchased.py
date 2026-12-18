"""Purchased parts, modelled to the dimensions in their makers' datasheets (envelope accuracy, not
internal detail). Each is checked against its datasheet envelope after it builds.

Board parts are modelled in KiCad's 3D-model frame so KiCad can place them on the footprint as they are:
origin = footprint origin, x to the right, y = -(footprint y) (KiCad's footprint y points down), z up
from the board's top face. The PCB exports (STEP, GLB) then carry them, and so do the simulator's models.
"""

from __future__ import annotations

from sc import Part, bbox, check, near

PCB_BLUE = "#1f2a44"
TIN = "#c8ccd0"
GOLD = "#c9a227"
BLACK = "#1b1c1e"
NYLON = "#efe9dc"


def esp32_mini(name: str, w: float, body_y: tuple, antenna_y0: float, h: float = 2.4) -> Part:
    """An Espressif MINI module: a 0.8 mm module PCB, a shield can over everything but the antenna end, and
    the antenna's copper on the PCB. body_y = (y_min, y_max) in the model frame; the antenna end is above
    antenna_y0."""
    y0, y1 = body_y
    p = Part(name)
    p.box("Module PCB", (w, y1 - y0, 0.8), corner=(-w / 2, y0, 0))
    can_y1 = antenna_y0 - 0.3
    p.box("Shield", (w - 0.6, can_y1 - (y0 + 0.3), h - 0.8), corner=(-w / 2 + 0.3, y0 + 0.3, 0.8))
    p.box("Antenna", (w - 2.2, (y1 - antenna_y0) - 1.6, 0.04), corner=(-w / 2 + 1.1, antenna_y0 + 0.8, 0.8))
    p.color(["Module PCB"], PCB_BLUE).color(["Shield"], TIN, metal=True, rough=0.35).color(["Antenna"], GOLD, metal=True)
    return p


def build_board_parts() -> None:
    # ESP32-C6-MINI-1: 13.2 x 16.6 x 2.4 mm (Espressif datasheet v1.x, "Physical dimensions"). KiCad's land
    # puts the body at x +-6.6, footprint y -11..5.6 (antenna end above y = -5.6): model y -5.6..11.
    m = esp32_mini("esp32-c6-mini-1", 13.2, (-5.6, 11.0), 5.6).build(("step", "glb"))
    lo, hi = bbox(m, "Module PCB")
    check(near(hi[0] - lo[0], 13.2, 0.01) and near(hi[1] - lo[1], 16.6, 0.01), "ESP32-C6-MINI-1 is 13.2 x 16.6 mm")
    check(near(bbox(m, "Shield")[1][2], 2.4, 0.01), "ESP32-C6-MINI-1 is 2.4 mm tall")

    # ESP32-S3-MINI-1: 15.4 x 20.5 x 2.4 mm. KiCad's land (shared with the S2-MINI-1): body x +-7.7,
    # footprint y -9.75..10.25, antenna end above y = -5.25: model y -10.25..9.75.
    m = esp32_mini("esp32-s3-mini-1", 15.4, (-10.25, 9.75), 5.25).build(("step", "glb"))
    lo, hi = bbox(m, "Module PCB")
    check(near(hi[0] - lo[0], 15.4, 0.01) and near(hi[1] - lo[1], 20.0, 0.01), "ESP32-S3-MINI-1 land body is 15.4 x 20.0 mm")

    # HRO TYPE-C-31-M-12, top-mount USB-C receptacle: 8.94 wide, 7.35 long, 3.26 tall (HRO drawing).
    # On KiCad's land the opening faces footprint +y (the board edge): model y -3.95 (front) .. 3.40.
    p = Part("usb-c-hro-type-c-31-m-12")
    p.box("Shell", (8.94, 7.35, 3.26), corner=(-4.47, -3.95, 0))
    p.box(None, (8.34, 5.6, 2.56), corner=(-4.17, -3.96, 0.35), op="cut", targets=["Shell"])
    p.box("Tongue", (6.6, 4.8, 0.7), corner=(-3.3, -3.2, 1.28))
    p.color(["Shell"], TIN, metal=True, rough=0.3).color(["Tongue"], BLACK)
    m = p.build(("step", "glb"))
    lo, hi = bbox(m, "Shell")
    check(near(hi[0] - lo[0], 8.94, 0.01) and near(hi[2], 3.26, 0.01), "USB-C shell is 8.94 wide, 3.26 tall")

    # JST S2B-PH-SM4-TB, side-entry SMD header: body about 6.0 wide (2 x 2.0 pitch + 2.0), 4.8 tall, 7.4 deep
    # (JST PH catalogue drawing). The cable enters from footprint +y: model y -4.6 (front) .. 2.8.
    p = Part("jst-ph-s2b-ph-sm4-tb")
    p.box("Housing", (6.0, 7.4, 4.8), corner=(-3.0, -4.6, 0))
    for x in (-1.0, 1.0):
        p.box(None, (1.6, 6.0, 3.2), center=(x, -1.6, 2.6), op="cut", targets=["Housing"])
    for x in (-3.6, 3.6):  # the solder tabs, against the housing's sides
        p.box(f"Tab {'L' if x < 0 else 'R'}", (1.2, 3.0, 0.2), center=(x, -2.9, 0.1))
    p.color(["Housing"], NYLON).color(["Tab L", "Tab R"], TIN, metal=True)
    m = p.build(("step", "glb"))
    lo, hi = bbox(m, "Housing")
    check(near(hi[0] - lo[0], 6.0, 0.01) and near(hi[2], 4.8, 0.01), "JST PH housing is 6.0 wide, 4.8 tall")


if __name__ == "__main__":
    build_board_parts()
