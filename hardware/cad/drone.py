"""The drone: purchased parts, the printed frame and canopy, and where everything sits.

Frame coordinates: origin at the centre of the frame plate's bottom face, x to the right, y forward (the
nose), z up. Every number the parts share is in PARAMS; change one and run `python3 build.py` again.

    python3 drone.py      # builds the drone's parts (parts/*.sc, export/*.step|glb|3mf) and checks them
"""

from __future__ import annotations

import math

from sc import Part, bbox, check, near

PARAMS = {
    "S": 41.2,            # motor offset in x and y: adjacent ducts 2S - duct_od = 2.4 mm apart
    "T": 3.0,             # frame plate, arm, spoke and motor-mount thickness
    "prop_d": 76.0,       # 76 mm ducted props (D76 class)
    "tip_gap": 1.0,       # radial gap between prop tip and duct wall
    "wall": 0.9,          # duct wall: 2 lines of a 0.45 mm extrusion
    "duct_z0": 0.0,       # duct bottom, flush with the plate: the frame prints flat, no supports
    "duct_h": 23.0,       # duct height: 0 .. 23, past the blade plane (about 17.5 .. 20.3)
    "arm_w": 7.0,
    "spoke_w": 4.0,
    "mount_d": 22.0,      # motor mount disc
    "plate": 40.0,        # centre plate, square
    "window": 39.0,       # the ducts are open above the plate inside this centred square (the stack's room)
    "stack": 25.5,        # FC / link / canopy hole square
    "insert_d": 3.2,      # M2 x 3 heat-set insert hole
    "fc_z": 7.0,          # FC PCB bottom (4 mm spacers on the plate)
    "link_z": 12.6,       # link PCB bottom (4 mm spacers on the FC): its top stays 3 mm under the blades
    "canopy_z": 24.0,     # canopy plate bottom, above the duct tops (23) and the blades
    "motor_h": 13.1,      # motor mount face to bell top (prop hub seat)
    "foot_h": 6.0,        # TPU feet under the 4 bridges: the landing surface at z = -6
}
P = PARAMS
DUCT_ID = P["prop_d"] + 2 * P["tip_gap"]
DUCT_OD = DUCT_ID + 2 * P["wall"]
MOTORS = [(sx * P["S"], sy * P["S"]) for sx, sy in ((1, 1), (-1, 1), (-1, -1), (1, -1))]  # FR, FL, RL, RR
# Props: front-right and rear-left spin counter-clockwise seen from above (ArduPilot quad X, motors 1..4 =
# FR, RL, FL, RR with 1 and 2 CCW).
SPIN = {0: "CCW", 1: "CW", 2: "CCW", 3: "CW"}
FEET = [(P["S"], 0), (-P["S"], 0), (0, P["S"]), (0, -P["S"])]  # under the bridges between ducts

DARK = "#1b1c1e"
GREY = "#5f6368"
TIN = "#c8ccd0"
ORANGE = "#f28b30"


# ---------------------------------------------------------------------------------------------------------------
# purchased parts (each in its own frame; PLACEMENTS puts them on the drone)
# ---------------------------------------------------------------------------------------------------------------
def motor() -> Part:
    """T-Motor F1404 3800KV: bell 17.9 mm across, 16.6 mm overall with the shaft (T-Motor spec sheet), 4 x M2
    mounting holes (12 mm circle drawn; the frame's slots take 9 to 12 mm). Origin: centre of the mounting face."""
    p = Part("motor-f1404")
    p.cyl("Base", 14.0, 1.6, (0, 0, 0), op="new")
    p.cyl(None, 6.0, 1.7, (0, 0, -0.05), op="cut", targets=["Base"])
    for a in (45, 135, 225, 315):
        x, y = 6.0 * math.cos(math.radians(a)), 6.0 * math.sin(math.radians(a))
        p.cyl(None, 2.0, 1.2, (x, y, -0.05), op="cut", targets=["Base"])
    p.cyl("Stator", 12.0, 0.3, (0, 0, 1.6), op="new")
    p.cyl("Bell", 17.9, P["motor_h"] - 1.9, (0, 0, 1.9), op="new")
    p.cyl("Shaft", 1.5, 16.6 - P["motor_h"], (0, 0, P["motor_h"]), op="new")
    p.color(["Base", "Stator"], GREY, metal=True).color(["Bell"], DARK, metal=True, rough=0.4).color(["Shaft"], TIN, metal=True)
    return p


def prop(spin: str) -> Part:
    """76 mm 5-blade ducted prop (Gemfan D76-5 / HQ DT76x5 class): hub 7 mm, 5.5 mm tall; blades as pitched
    plates. Origin: centre of the hub's bottom face (it sits on the motor bell)."""
    p = Part(f"prop-76-5-{spin.lower()}")
    p.cyl("Hub", 7.0, 5.5, (0, 0, 0), op="new")
    p.cyl(None, 1.6, 5.7, (0, 0, -0.1), op="cut", targets=["Hub"])
    r0, r1, chord, thick = 3.0, P["prop_d"] / 2 - 0.2, 7.0, 0.9
    pitch = 16.0 if spin == "CCW" else -16.0
    names = []
    for i in range(5):
        n = f"Blade{i + 1}"
        p.box(n, (r1 - r0, chord, thick), center=((r0 + r1) / 2, 0, 2.8))
        p.move([n], angle_deg=pitch, axis=(1, 0, 0), origin=(0, 0, 2.8))
        p.move([n], angle_deg=72 * i, axis=(0, 0, 1), origin=(0, 0, 0))
        names.append(n)
    p.join("Hub", names)
    p.color(["Hub"], ORANGE)
    return p


def fc() -> Part:
    """MicoAir743v2 AIO (FC + 45 A ESC): 36 x 36 x 8 mm, holes 3 mm on a 25.5 mm square (MicoAir).
    Origin: centre of the PCB's bottom face."""
    p = Part("fc-micoair743v2")
    p.box("FC PCB", (36, 36, 1.6), center=(0, 0, 0.8))
    h = P["stack"] / 2
    for x in (-h, h):
        for y in (-h, h):
            p.cyl(None, 3.0, 1.8, (x, y, -0.1), op="cut", targets=["FC PCB"])
    p.box("MCU side", (20, 30, 3.4), center=(0, 0, 1.6 + 1.7))
    p.box("MCU side b", (30, 20, 3.4), center=(0, 0, 1.6 + 1.7))
    p.join("MCU side", ["MCU side b"])
    p.box("ESC side", (22, 22, 3.0), center=(0, 0, -1.5))
    p.color(["FC PCB"], "#101010").color(["MCU side"], "#2a2a2a").color(["ESC side"], "#3c4043")
    return p


def flow() -> Part:
    """MicoAir MTF-01 optical flow + ToF: 29.3 x 17 mm board (MicoAir), lens and ToF on the face that looks down.
    Origin: centre of the board's top face (taped into the frame's pocket); the sensors point -z."""
    p = Part("flow-mtf-01")
    p.box("Flow PCB", (29.3, 17.0, 1.2), center=(0, 0, -0.6))
    p.box("Lens", (7.0, 7.0, 4.0), center=(-5.0, 0, -1.2 - 2.0))
    p.box("ToF", (4.4, 2.4, 1.5), center=(7.0, 0, -1.2 - 0.75))
    p.color(["Flow PCB"], "#0b3d91").color(["Lens"], DARK).color(["ToF"], DARK)
    return p


def battery() -> Part:
    """4S 650 mAh 75C LiPo in the common 60 x 31 x 21 mm, 74 g format (Tattu / PULSE listings; measure the pack
    you buy). Origin: centre of its bottom face; long side along y."""
    p = Part("battery-4s-650")
    p.box("Pack", (31, 60, 21), center=(0, 0, 10.5))
    p.box("Lead", (6, 8, 4), center=(0, -30 - 4, 3))
    p.color(["Pack"], "#283593").color(["Lead"], "#b71c1c")
    return p


def spacer(length: float) -> Part:
    """M2 nylon spacer, 4 mm across, 2.2 mm bore. Origin: centre of its bottom face."""
    p = Part(f"spacer-m2-{str(length).replace('.', 'p')}")
    p.cyl("Spacer", 4.0, length, (0, 0, 0), op="new")
    p.cyl(None, 2.2, length + 0.2, (0, 0, -0.1), op="cut", targets=["Spacer"])
    p.color(["Spacer"], "#f1f3f4")
    return p


# ---------------------------------------------------------------------------------------------------------------
# printed parts (modelled in place, in frame coordinates)
# ---------------------------------------------------------------------------------------------------------------
def frame() -> Part:
    """The frame: centre plate, 4 arms, 4 motor mounts with 2 spokes each, 4 ducts that double as prop guards
    and landing gear, bridges between neighbouring ducts. PA-CF, about 45 g budgeted."""
    p = Part("frame")
    T = P["T"]
    p.box("Frame", (P["plate"], P["plate"], T), center=(0, 0, T / 2))
    parts = []
    rin = DUCT_ID / 2
    for i, (mx, my) in enumerate(MOTORS):
        a = math.degrees(math.atan2(my, mx))
        d = math.hypot(mx, my)
        # arm: centre to the duct wall beyond the motor
        L = d + rin + 0.4
        p.box(f"Arm{i}", (L, P["arm_w"], T), center=(L / 2, 0, T / 2))
        p.move([f"Arm{i}"], angle_deg=a, origin=(0, 0, 0))
        parts.append(f"Arm{i}")
        # motor mount
        p.cyl(f"Mount{i}", P["mount_d"], T, (mx, my, 0), op="new")
        parts.append(f"Mount{i}")
        # 2 spokes from the mount to the duct at +-120 degrees from the arm
        for k, da in enumerate((120, -120)):
            n = f"Spoke{i}{k}"
            Ls = rin + 0.4
            p.box(n, (Ls, P["spoke_w"], T), center=(Ls / 2, 0, T / 2))
            p.move([n], angle_deg=a + da, origin=(0, 0, 0))
            p.move([n], translate=(mx, my, 0))
            parts.append(n)
        # duct
        p.cyl(f"Duct{i}", DUCT_OD, P["duct_h"], (mx, my, P["duct_z0"]), op="new")
        p.cyl(None, DUCT_ID, P["duct_h"] + 2, (mx, my, P["duct_z0"] - 1), op="cut", targets=[f"Duct{i}"])
        parts.append(f"Duct{i}")
    # bridges between neighbouring ducts
    gap = 2 * P["S"] - DUCT_OD
    for n, (cx, cy, sx, sy) in enumerate(((P["S"], 0, 10, gap + 2), (-P["S"], 0, 10, gap + 2),
                                           (0, P["S"], gap + 2, 10), (0, -P["S"], gap + 2, 10))):
        p.box(f"Bridge{n}", (sx, sy, P["duct_h"]), center=(cx, cy, P["duct_z0"] + P["duct_h"] / 2))
        parts.append(f"Bridge{n}")
    p.join("Frame", parts)
    # holes: heat-set inserts for the stack, motor shaft clearance and M2 slots (9 to 12 mm circles)
    h = P["stack"] / 2
    # (round holes as solid.hole features: cylinder cuts after the big join left phantom tubes on their axes)
    for x in (-h, h):
        for y in (-h, h):
            p.cmd("solid.hole", position=[x, y, T], diameter=P["insert_d"], depth=T, name=f"Insert {x:+.1f},{y:+.1f}")
    for i, (mx, my) in enumerate(MOTORS):
        p.cmd("solid.hole", position=[mx, my, T], diameter=6.0, depth=T, name=f"Shaft {i}")
        for a in (45, 135, 225, 315):
            ux, uy = math.cos(math.radians(a)), math.sin(math.radians(a))
            for r in (4.5, 6.0):
                p.cmd("solid.hole", position=[round(mx + r * ux, 4), round(my + r * uy, 4), T], diameter=2.2, depth=T)
            p.box(f"SlotBox", (1.5, 2.2, T + 0.2), center=(mx + 5.25 * ux, my + 5.25 * uy, T / 2))
            p.move(["SlotBox"], angle_deg=a, origin=(mx + 5.25 * ux, my + 5.25 * uy, 0))
            p.cut("Frame", ["SlotBox"])
    # M2 heat-set inserts in the bridges' bottoms for the TPU feet
    for cx, cy in FEET:
        p.cmd("solid.hole", position=[cx, cy, P["duct_z0"]], diameter=P["insert_d"], depth=4.0)
    # The duct walls pass through the centre (2S - duct_od leaves only 2.4 mm between neighbours, and each wall
    # comes within 18.3 mm of the centre on the diagonals): open them above the plate inside a 39 x 39 mm window,
    # where the FC (36 mm) and the stack sit. The stack shields that side of each prop.
    p.box(None, (P["window"], P["window"], P["duct_h"] - T + 0.4), center=(0, 0, T + (P["duct_h"] - T + 0.4) / 2),
          op="cut", targets=["Frame"])
    # flow sensor pocket on the underside, and a cable slot
    p.box(None, (29.8, 17.5, 1.5), center=(0, 0, 0.75), op="cut", targets=["Frame"])
    p.box(None, (3.0, 8.0, T + 0.2), center=(16.5, 0, T / 2), op="cut", targets=["Frame"])
    p.material(["Frame"], "PA-CF")
    p.color(["Frame"], "#2b2d30")
    p.cmd("body.print_face", body="Frame", point=[MOTORS[0][0], MOTORS[0][1] + DUCT_ID / 2 + 0.5, P["duct_z0"]])
    return p


def foot() -> Part:
    """A landing foot, TPU 95A: 8 mm across, 6 mm tall, M2 x 8 button screw up into the bridge's insert.
    Origin: centre of its top face (against the frame)."""
    p = Part("foot-tpu")
    p.cyl("Foot", 8.0, P["foot_h"], (0, 0, -P["foot_h"]), op="new")
    p.cyl(None, 2.3, P["foot_h"] + 0.2, (0, 0, -P["foot_h"] - 0.1), op="cut", targets=["Foot"])
    p.cyl(None, 4.4, 2.2, (0, 0, -P["foot_h"] - 0.1), op="cut", targets=["Foot"])  # screw head recess
    p.material(["Foot"], "TPU 95A")
    p.color(["Foot"], "#202124")
    p.cmd("body.print_face", body="Foot", point=[3.0, 0, 0])
    return p


def canopy() -> Part:
    """The canopy: a 2 mm plate over the link board on 4 posts (the stack screws pass through), with slots for
    the battery strap. PA-CF."""
    p = Part("canopy")
    z0 = P["canopy_z"]
    post_z0 = P["link_z"] + 1.6
    p.box("Canopy", (40, 34, 2), center=(0, 0, z0 + 1))
    h = P["stack"] / 2
    posts = []
    for i, (x, y) in enumerate(((-h, -h), (h, -h), (-h, h), (h, h))):
        p.cyl(f"Post{i}", 5.5, z0 - post_z0 + 0.5, (x, y, post_z0), op="new")
        posts.append(f"Post{i}")
    p.join("Canopy", posts)
    for x in (-h, h):
        for y in (-h, h):
            p.cyl(None, 2.3, z0 + 3 - post_z0, (x, y, post_z0 - 0.1), op="cut", targets=["Canopy"])
    for x in (-17.4, 17.4):
        p.box(None, (2.5, 14, 2.4), center=(x, 0, z0 + 1), op="cut", targets=["Canopy"])
    p.material(["Canopy"], "PA-CF")
    p.color(["Canopy"], "#2b2d30")
    p.cmd("body.print_face", body="Canopy", point=[0, 0, z0 + 2])
    return p


# Where each part sits on the drone: (part file, translate, rotation about z in degrees). The assembly and the
# simulator both read this table (export/drone-placements.json).
def placements() -> list[dict]:
    out = []
    T = P["T"]
    out.append({"id": "frame", "part": "frame", "at": [0, 0, 0], "rz": 0})
    out.append({"id": "canopy", "part": "canopy", "at": [0, 0, 0], "rz": 0})
    for i, (mx, my) in enumerate(MOTORS):
        out.append({"id": f"motor{i + 1}", "part": "motor-f1404", "at": [mx, my, T], "rz": 0})
        out.append({"id": f"prop{i + 1}", "part": f"prop-76-5-{SPIN[i].lower()}", "at": [mx, my, T + P["motor_h"]],
                    "rz": 0, "spin": SPIN[i]})
    out.append({"id": "fc", "part": "fc-micoair743v2", "at": [0, 0, P["fc_z"]], "rz": 0})
    # the link board: antenna to the rear (the board's own top edge turned to -y)
    out.append({"id": "link", "part": "link", "at": [0, 0, P["link_z"]], "rz": 180, "source": "pcb"})
    out.append({"id": "flow", "part": "flow-mtf-01", "at": [0, 0, 1.5], "rz": 0})
    for k, (x, y) in enumerate(FEET):
        out.append({"id": f"foot{k + 1}", "part": "foot-tpu", "at": [x, y, P["duct_z0"]], "rz": 0})
    out.append({"id": "battery", "part": "battery-4s-650", "at": [0, 0, P["canopy_z"] + 2], "rz": 0})
    h = P["stack"] / 2
    for k, (x, y) in enumerate(((-h, -h), (h, -h), (-h, h), (h, h))):
        out.append({"id": f"spacer_fc{k}", "part": "spacer-m2-4p0", "at": [x, y, T], "rz": 0})
        out.append({"id": f"spacer_link{k}", "part": "spacer-m2-4p0", "at": [x, y, P["fc_z"] + 1.6], "rz": 0})
    return out


def build_drone_parts() -> dict:
    meas = {}
    meas["motor-f1404"] = m = motor().build(("step", "glb"))
    lo, hi = bbox(m, "Bell")
    check(near(hi[0] - lo[0], 17.9, 0.01), "motor bell is 17.9 mm across")
    check(near(bbox(m, "Shaft")[1][2], 16.6, 0.01), "motor is 16.6 mm overall")
    for spin in ("CCW", "CW"):
        meas[f"prop-{spin}"] = m = prop(spin).build(("step", "glb"))
        lo, hi = bbox(m, "Hub")
        tip = 2 * max(hi[0], -lo[0])  # blade 1 lies along +x: its outer corners set the swept diameter
        check(75.5 <= tip <= DUCT_ID - 2 * 0.8, f"prop {spin} sweeps {tip:.2f} mm, at least 0.8 mm inside the {DUCT_ID} mm duct")
    meas["fc"] = m = fc().build(("step", "glb"))
    check(near(bbox(m, "MCU side")[1][2] - bbox(m, "ESC side")[0][2], 8.0, 0.01), "FC is 8 mm tall")
    meas["flow"] = flow().build(("step", "glb"))
    meas["battery"] = battery().build(("step", "glb"))
    spacer(4.0).build(("step", "glb"))
    meas["frame"] = m = frame().build(("step", "glb", "3mf"))
    lo, hi = bbox(m, "Frame")
    span = hi[0] - lo[0]
    check(near(span, 2 * P["S"] + DUCT_OD, 0.05), f"frame is {span:.1f} mm across ({2 * P['S'] + DUCT_OD:.1f} expected)")
    check(near(lo[2], P["duct_z0"], 0.01) and near(hi[2], P["duct_z0"] + P["duct_h"], 0.01), "ducts run 0 .. 23 mm")
    blade_top = P["T"] + P["motor_h"] + 2.8 + 0.45 + 7.0 * math.sin(math.radians(16)) / 2
    check(hi[2] - blade_top >= 2.0, f"duct top is {hi[2] - blade_top:.1f} mm above the blade tips' top")
    check(m["Frame"]["closed"], "frame is one closed solid")
    check(m["Frame"]["mass_g"] <= 50.0, f"frame is {m['Frame']['mass_g']:.1f} g in PA-CF (budget 45 g, limit 50 g)")
    meas["foot"] = m = foot().build(("step", "glb", "3mf"))
    lens_low = 1.5 - 1.2 - 4.0
    check(-P["foot_h"] < lens_low - 2.0, f"the flow sensor's lens ({lens_low:.1f} mm) is {lens_low + P['foot_h']:.1f} mm above the ground")
    meas["canopy"] = m = canopy().build(("step", "glb", "3mf"))
    check(m["Canopy"]["closed"], "canopy is one closed solid")
    print(f"  info  canopy {m['Canopy']['mass_g']:.1f} g")
    return meas


if __name__ == "__main__":
    build_drone_parts()
