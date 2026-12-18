"""Hand-Drone link board v0.1: ESP-NOW from the band in, MAVLink to the flight controller out.

30 x 31 mm, 2 layers, 1.6 mm, stacks on the MicoAir743v2 flight controller (M2 holes on its 25.5 mm square).

U1, an ESP32-C6-MINI-1, receives the band's commands over ESP-NOW and talks MAVLink2 to the flight
controller on UART1 (IO18 TX, IO19 RX), through J1, a JST-SH 4-pin cable to a free FC UART. Its antenna
hangs 5.4 mm over the top edge, as Espressif's footprint asks: no board, copper or part under or beside
it. U2, an AP2112K-3.3, makes +3V3 from the FC's 5 V pad; D1, a Schottky, stops a reversed cable.
R1/C5 hold EN low for about 10 ms at power-up (Espressif's 10k + 1u). SW1 resets, SW2 holds IO9 low
for the ROM bootloader. D2 is the status light on IO2. The bottom face carries 6 test pads for a pogo
jig: 5 V, GND, USB D+/D- (IO13/IO12, the C6's USB serial/JTAG) and UART0 for the boot log.

    workcenter design design.py --route
    workcenter gates . --strict
"""

from __future__ import annotations

import uuid
from pathlib import Path

import kicadgen

R0603 = "Resistor_SMD:R_0603_1608Metric"
C0603 = "Capacitor_SMD:C_0603_1608Metric"
C0805 = "Capacitor_SMD:C_0805_2012Metric"
TP = "TestPoint:TestPoint_Pad_D1.0mm"
HOLE = "MountingHole:MountingHole_2.2mm_M2"

X0, Y0, X1, Y1 = 100.0, 100.0, 130.0, 131.0
CX = (X0 + X1) / 2
PITCH = 25.5  # the flight controller's stack holes
HY0 = Y0 + 2.75  # top row of holes, clear of the antenna's edge
HOLES = [(CX - PITCH / 2, HY0), (CX + PITCH / 2, HY0), (CX - PITCH / 2, HY0 + PITCH), (CX + PITCH / 2, HY0 + PITCH)]
# The module's antenna edge (y = -5.6 in its footprint) on the board's top edge.
U1_AT = (CX, Y0 + 5.6)


def build() -> kicadgen.Design:
    d = kicadgen.Design(
        name="link",
        namespace=uuid.UUID("d4b7844e-6d44-4f39-9e15-cc4bdc99f5b7"),
        outline=(X0, Y0, X1, Y1),
        corner_radius=1.5,
        sheet="A4",
        mask_color="Black",
        silk_color="White",
    )
    d.fab = "jlcpcb-2layer"
    # KiCad's ESP32-C6-MINI-1 with its silk outline stopped 0.5 mm inside the board edge, where the
    # antenna end hangs over it (pads, courtyard and keep-out unchanged).
    d.footprint_dirs = {"Link": str(Path(__file__).parent / "footprints" / "Link.pretty")}
    d.power_nets = {"VIN": "VBUS", "+5V": "+5V", "+3V3": "+3V3", "GND": "GND"}
    # VIN arrives on J1; +5V sits behind D1 (a passive part), so both need a flag. U2 drives +3V3.
    d.flagged_nets = ["VIN", "+5V", "GND"]
    d.sch_wires = True
    d.check_sim = True
    d.check_pulls = True
    d.place_designators = True

    def add(ref, lib, value, fp, nets, sch, pcb, rot=0.0, layer="F.Cu"):
        return d.add(ref, lib, value, fp, sch_at=sch, pcb_at=pcb, pcb_rot=rot, pcb_layer=layer, nets=nets)

    # ---- the module ----------------------------------------------------------------------------
    gnd = {p: "GND" for p in ["1", "2", "11", "14", *[str(n) for n in range(36, 54)]]}
    add("U1", "RF_Module:ESP32-C6-MINI-1", "ESP32-C6-MINI-1-N4", "Link:ESP32-C6-MINI-1_EdgeOverhang",
        {**gnd, "3": "+3V3", "8": "EN", "23": "BOOT", "5": "LED",
         "24": "MCU_TX", "25": "MCU_RX",          # IO18 UART1 TX, IO19 UART1 RX (GPIO matrix)
         "17": "USB_DM", "18": "USB_DP",          # IO12, IO13: USB serial/JTAG
         "31": "U0_TX", "30": "U0_RX"},           # boot log
        (127.0, 88.9), U1_AT)  # fmt: skip
    d.no_sim("U1", "a radio module: its behaviour is firmware, not a circuit ngspice runs")
    add("C3", "Device:C", "10u", C0805, {"1": "+3V3", "2": "GND"}, (152.4, 76.2), (CX - 8.7, 106.5))
    add("C4", "Device:C", "100n", C0603, {"1": "+3V3", "2": "GND"}, (160.02, 76.2), (CX - 8.7, 104.0))
    add("R1", "Device:R", "10k", R0603, {"1": "+3V3", "2": "EN"}, (101.6, 96.52), (CX - 8.7, 108.6))
    add("C5", "Device:C", "1u", C0603, {"1": "EN", "2": "GND"}, (101.6, 106.68), (CX - 8.7, 110.4))

    # ---- power: J1 -> D1 -> U2 ------------------------------------------------------------------
    add("J1", "Connector_Generic_MountingPin:Conn_01x04_MountingPin", "FC UART",
        "Connector_JST:JST_SH_SM04B-SRSS-TB_1x04-1MP_P1.00mm_Horizontal",
        {"1": "GND", "2": "VIN", "3": "LINK_TX", "4": "LINK_RX", "MP": "GND"},
        (50.8, 88.9), (CX, Y1 - 3.15))
    d.no_sim("J1", "a connector: its pins are the board's terminals")
    add("D1", "Device:D_Schottky", "B5819W", "Diode_SMD:D_SOD-123", {"1": "+5V", "2": "VIN"},
        (63.5, 63.5), (CX - 9.0, 114.0))
    d.no_sim("D1", "reverse-polarity guard; drop and current are within its rating at 0.2 A")
    add("U2", "Regulator_Linear:AP2112K-3.3", "AP2112K-3.3", "Package_TO_SOT_SMD:SOT-23-5",
        {"1": "+5V", "3": "+5V", "2": "GND", "5": "+3V3"}, (88.9, 63.5), (CX - 9.0, 118.5))
    d.no_sim("U2", "a fixed LDO run far inside its 600 mA rating (0.35 A peak)")
    add("C1", "Device:C", "1u", C0603, {"1": "+5V", "2": "GND"}, (76.2, 71.12), (CX - 4.7, 117.6), 90)
    add("C2", "Device:C", "1u", C0603, {"1": "+3V3", "2": "GND"}, (101.6, 71.12), (CX - 4.7, 121.0), 90)

    # ---- UART to the flight controller -----------------------------------------------------------
    add("R4", "Device:R", "100", R0603, {"1": "MCU_TX", "2": "LINK_TX"}, (76.2, 99.06), (CX - 0.9, 114.5), 90)
    add("R5", "Device:R", "100", R0603, {"1": "LINK_RX", "2": "MCU_RX"}, (76.2, 106.68), (CX + 0.9, 114.5), 90)

    # ---- buttons and light ------------------------------------------------------------------------
    add("SW1", "Switch:SW_Push", "RESET", "Button_Switch_SMD:SW_SPST_PTS810", {"1": "EN", "2": "GND"},
        (101.6, 116.84), (CX + 5.5, 115.0))
    d.no_sim("SW1", "a push button")
    add("SW2", "Switch:SW_Push", "BOOT", "Button_Switch_SMD:SW_SPST_PTS810", {"1": "BOOT", "2": "GND"},
        (152.4, 116.84), (CX + 5.5, 120.0))
    d.no_sim("SW2", "a push button")
    add("R2", "Device:R", "10k", R0603, {"1": "+3V3", "2": "BOOT"}, (152.4, 106.68), (CX + 10.5, 118.0), 90)
    add("R3", "Device:R", "1k", R0603, {"1": "LED", "2": "LED_A"}, (165.1, 101.6), (CX + 8.6, 107.2), 90)
    add("D2", "Device:LED", "GREEN", "LED_SMD:LED_0603_1608Metric", {"1": "GND", "2": "LED_A"},
        (165.1, 111.76), (CX + 8.6, 110.2), 90)
    d.no_sim("D2", "an indicator LED at about 1 mA")

    # ---- pogo pads on the bottom face --------------------------------------------------------------
    for i, (name, net, x) in enumerate((("5V", "VIN", CX - 10.5), ("GND", "GND", CX - 8.0),
                                        ("D+", "USB_DP", CX - 5.5), ("D-", "USB_DM", CX + 5.5),
                                        ("TX0", "U0_TX", CX + 8.0), ("RX0", "U0_RX", CX + 10.5))):
        ref = f"TP{i + 1}"
        add(ref, "Connector_Generic:Conn_01x01", name, TP, {"1": net}, (190.5, 66.04 + 7.62 * i), (x, 123.5), layer="B.Cu")
        d.no_sim(ref, "a test pad")

    for i, (x, y) in enumerate(HOLES):
        ref = f"H{i + 1}"
        add(ref, "Mechanical:MountingHole", "M2", HOLE, {}, (215.9, 66.04 + 7.62 * i), (x, y))
        d.no_sim(ref, "a mounting hole")

    d.defined_nets = {
        "LINK_RX": "driven push-pull by the flight controller's UART TX through J1",
        "MCU_RX": "driven by the flight controller's UART TX through R5",
        "U0_RX": "IO17's internal pull-up while UART0 is enabled (ROM default); a test pad only",
        "USB_DP": "the C6's USB PHY pull-up; a test pad only",
        "USB_DM": "the C6's USB PHY; a test pad only",
    }

    # The sheet, in 2.54 mm steps: power along the top left to right, the module in the middle, its
    # EN, BOOT and light networks on its left, the UART on its right, test pads and holes at the edge.
    G = 2.54
    SCHEMATIC = {
        "J1": (10, 30, 180), "D1": (22, 22, 180), "C1": (30, 30, 0), "U2": (40, 24, 0), "C2": (50, 30, 0),
        "C3": (60, 30, 0), "C4": (66, 30, 0), "U1": (86, 46, 0),
        "R1": (62, 42, 0), "C5": (62, 54, 0), "SW1": (54, 50, 90),
        "R2": (44, 56, 0), "SW2": (38, 64, 90), "R3": (60, 72, 90), "D2": (50, 72, 0),
        "R4": (104, 40, 90), "R5": (104, 50, 90),
        **{f"TP{i + 1}": (110, 30 + 6 * i, 0) for i in range(6)},
        **{f"H{i + 1}": (96 + 4 * i, 76, 0) for i in range(4)},
    }
    for part in d.parts:
        x, y, rot = SCHEMATIC[part.ref]
        part.sch_at, part.sch_rot = (x * G, y * G), rot

    # 3D bodies KiCad's library lacks, modelled in SolidCraft (hardware/cad/purchased.py).
    d.model("U1", "${KIPRJMOD}/../../cad/export/esp32-c6-mini-1.step", replace=True)
    d.zone("GND", layers=("F.Cu", "B.Cu"), connect="solid")
    # The legend on the bottom face, each in a strip no via or bottom track may enter.
    for text, y in (("HAND-DRONE LINK v0.1", 117.0), ("GND 5V TX RX", Y1 - 1.9)):
        half = 0.42 * len(text) + 0.4
        d.keepout([(CX - half, y - 0.9), (CX + half, y - 0.9), (CX + half, y + 0.9), (CX - half, y + 0.9)],
                  layers=("B.Cu",), name=f"legend {text}")
        d.text(text, CX, y, "B.SilkS", 1.0, 0.15)
    return d
