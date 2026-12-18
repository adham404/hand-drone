"""Hand-Drone band board v0.1: the controller worn on the back of the hand.

40 x 30 mm, 2 layers, 1.0 mm. The module's antenna hangs 4.5 mm over the top edge (inside the plastic
enclosure), so the whole board is 40 x 34.5 mm.

U1, an ESP32-S3-MINI-1, runs the sensor fusion and the control mapping (spec/control-mapping.md),
sends commands over ESP-NOW and streams raw hand data to the simulator over USB.
U2, an LSM6DSL, is the 6-axis IMU; U3, an LPS22DF, the barometer for hand height; both on I2C
(IO4 SDA, IO5 SCL, pull-ups R4/R5), at 0x6A and 0x5C. U4, a DRV2605L, drives the ERM coin motor
soldered to MOT+/MOT-; it runs from VSYS for a strong buzz. SW1 (IO0) is the one button: take-off,
land, emergency stop, wake from deep sleep, and the ROM bootloader when held at power-up.

Power: J1 (USB-C, 5.1k on each CC: a 5 V sink) feeds U5, an MCP73831 charging the cell on J2 at
100 mA (R3 = 10k). D1 and Q1 share the load: on USB, VSYS comes from VBUS through D1 and Q1 cuts the
cell off; on the cell, Q1 conducts. U6, an AP2112K-3.3, makes +3V3. The cell must carry its own
protection circuit (a protected 1S pouch cell). VBAT_SENSE and VBUS_SENSE are halved for the ADC.
D4 lights while charging; D3 is the status light. The bottom face has pogo pads for UART0 and EN.

    workcenter design design.py --route
    workcenter gates . --strict
"""

from __future__ import annotations

import uuid
from pathlib import Path

import kicadgen

R0402 = "Resistor_SMD:R_0402_1005Metric"
C0402 = "Capacitor_SMD:C_0402_1005Metric"
C0603 = "Capacitor_SMD:C_0603_1608Metric"
LED0603 = "LED_SMD:LED_0603_1608Metric"
HOLE = "MountingHole:MountingHole_2.2mm_M2"

X0, Y0, X1, Y1 = 100.0, 100.0, 140.0, 130.0
# The module's antenna edge (y = -5.25 in its footprint) on the board's top edge.
U1_AT = (112.0, Y0 + 5.25)


def build() -> kicadgen.Design:
    d = kicadgen.Design(
        name="band",
        namespace=uuid.UUID("90139730-e28f-4b0a-807e-7c856ca4080b"),
        outline=(X0, Y0, X1, Y1),
        corner_radius=2.0,
        thickness=1.0,
        sheet="A2",
        mask_color="Black",
        silk_color="White",
    )
    d.fab = "jlcpcb-2layer"
    # The LGA sensors' 0.5 mm-pitch lands leave 0.15 mm between pads; JLCPCB makes 0.10 mm (its rule set).
    d.clearance = 0.127
    # KiCad's ESP32-S3-MINI-1 land (shared with the S2-MINI-1) with its silk outline stopped 0.5 mm
    # inside the board edge, where the antenna end hangs over it (pads, courtyard and keep-out unchanged).
    d.footprint_dirs = {"Band": str(Path(__file__).parent / "footprints" / "Band.pretty")}
    d.power_nets = {"VBUS": "VBUS", "VSYS": "+BATT", "VBAT": "+BATT", "+3V3": "+3V3", "GND": "GND"}
    # VBUS arrives on J1; VSYS sits behind D1 and Q1 (passive parts). U5 drives VBAT, U6 drives +3V3.
    d.flagged_nets = ["VBUS", "VSYS", "GND"]
    d.sch_wires = True
    d.check_sim = True
    d.check_pulls = True
    d.place_designators = True

    def add(ref, lib, value, fp, nets, pcb, rot=0.0, layer="F.Cu", why=None):
        part = d.add(ref, lib, value, fp, sch_at=(0, 0), pcb_at=pcb, pcb_rot=rot, pcb_layer=layer, nets=nets)
        if why:
            d.no_sim(ref, why)
        return part

    def r(ref, value, a, b, pcb, rot=0.0, fp=R0402):
        return add(ref, "Device:R", value, fp, {"1": a, "2": b}, pcb, rot)

    def c(ref, value, a, pcb, rot=0.0, fp=C0402, b="GND"):
        return add(ref, "Device:C", value, fp, {"1": a, "2": b}, pcb, rot)

    # ---- U1, the module, and its left-hand column ---------------------------------------------------
    gnd = {p: "GND" for p in ["1", "2", "42", "43", *[str(n) for n in range(46, 66)]]}
    add("U1", "RF_Module:ESP32-S3-MINI-1", "ESP32-S3-MINI-1-N8", "Band:ESP32-S3-MINI-1_EdgeOverhang",
        {**gnd, "3": "+3V3", "45": "EN",
         "4": "BTN",            # IO0: button, deep-sleep wake (RTC GPIO), boot strap
         "5": "VBAT_SENSE",     # IO1: ADC1_CH0
         "6": "VBUS_SENSE",     # IO2: ADC1_CH1
         "8": "I2C_SDA", "9": "I2C_SCL",   # IO4, IO5
         "10": "IMU_INT",       # IO6
         "11": "BARO_INT",      # IO7
         "12": "HAPTIC_EN",     # IO8
         "13": "HAPTIC_TRIG",   # IO9
         "14": "LED",           # IO10
         "23": "USB_DM", "24": "USB_DP",
         "39": "U0_TX", "40": "U0_RX"},
        U1_AT, why="a radio module: its behaviour is firmware, not a circuit ngspice runs")  # fmt: skip
    c("C10", "10u", "+3V3", (102.2, 103.6), 90, C0603)
    c("C11", "100n", "+3V3", (102.2, 106.3), 90)
    r("R13", "10k", "+3V3", "EN", (102.2, 108.4), 90)
    c("C14", "1u", "EN", (102.2, 110.5), 90)
    r("R12", "1k", "LED", "LED_A", (103.2, 113.4), 90)
    add("D3", "Device:LED", "GREEN", LED0603, {"1": "GND", "2": "LED_A"}, (101.4, 113.4), 90,
        why="an indicator LED at about 1 mA")

    # ---- sensors: IMU, barometer, bus pull-ups --------------------------------------------------------
    add("U2", "Sensor_Motion:LSM6DSL", "LSM6DSL", "Package_LGA:LGA-14_3x2.5mm_P0.5mm_LayoutBorder3x4y",
        {"1": "IMU_SA0", "2": "IMU_SA0", "3": "GND",   # SA0 low through R15 (0x6A); unused aux SDx with it, SCx to GND
         "4": "IMU_INT", "5": "+3V3", "6": "GND", "7": "GND", "8": "+3V3",
         "12": "+3V3",                           # CS high: I2C
         "13": "I2C_SCL", "14": "I2C_SDA"},
        (126.0, 103.8), why="a digital sensor: its behaviour is its registers")  # fmt: skip
    c("C2", "100n", "+3V3", (122.6, 102.6))   # VDDIO
    r("R15", "10k", "IMU_SA0", "GND", (124.0, 100.9))
    c("C3", "100n", "+3V3", (122.6, 105.0))   # VDD
    add("U3", "Sensor_Pressure:LPS22DF", "LPS22DF", "Package_LGA:ST_HLGA-10_2x2mm_P0.5mm_LayoutBorder3x2y",
        {"1": "+3V3", "2": "I2C_SCL", "3": "GND", "4": "I2C_SDA", "5": "GND",   # SA0 low: 0x5C
         "6": "+3V3", "7": "BARO_INT", "8": "GND", "9": "GND", "10": "+3V3"},
        (131.8, 103.8), why="a digital sensor: its behaviour is its registers")  # fmt: skip
    c("C4", "100n", "+3V3", (131.8, 106.6))
    r("R4", "4.7k", "I2C_SCL", "+3V3", (128.9, 101.2), 90)
    r("R5", "4.7k", "I2C_SDA", "+3V3", (128.9, 104.2), 90)

    # ---- haptics ------------------------------------------------------------------------------------------
    add("U4", "Driver:DRV2605LDGS", "DRV2605L", "Package_SO:TSSOP-10_3x3mm_P0.5mm",
        {"1": "HAPTIC_REG", "2": "I2C_SCL", "3": "I2C_SDA", "4": "HAPTIC_TRIG", "5": "HAPTIC_EN",
         "6": "VSYS", "7": "MOT_P", "8": "GND", "9": "MOT_N", "10": "VSYS"},
        (127.0, 111.0), why="a haptic driver IC: its behaviour is its registers and waveform library")  # fmt: skip
    c("C5", "1u", "VSYS", (123.3, 111.0), 90)
    c("C6", "1u", "HAPTIC_REG", (130.7, 111.0), 90)
    for ref, name, net, y in (("MOT1", "MOT+", "MOT_P", 109.8), ("MOT2", "MOT-", "MOT_N", 112.6)):
        add(ref, "Connector_Generic:Conn_01x01", name, "TestPoint:TestPoint_Pad_1.5x1.5mm", {"1": net},
            (132.6, y), why="a solder pad for the coin motor's lead")

    # ---- button ---------------------------------------------------------------------------------------------
    add("SW1", "Switch:SW_Push", "BTN", "Button_Switch_SMD:SW_SPST_PTS810", {"1": "BTN", "2": "GND"},
        (136.6, 113.8), 90, why="a push button")
    r("R14", "10k", "+3V3", "BTN", (133.4, 116.6))

    # ---- USB-C -----------------------------------------------------------------------------------------------
    add("J1", "Connector:USB_C_Receptacle_USB2.0_16P", "USB-C", "Connector_USB:USB_C_Receptacle_HRO_TYPE-C-31-M-12",
        {"A4": "VBUS", "A9": "VBUS", "B4": "VBUS", "B9": "VBUS",
         "A1": "GND", "A12": "GND", "B1": "GND", "B12": "GND", "SH": "GND",
         "A5": "CC1", "B5": "CC2", "A6": "USB_DP", "B6": "USB_DP", "A7": "USB_DM", "B7": "USB_DM"},
        (112.0, 125.85), why="a connector: its pins are the board's terminals")  # fmt: skip
    r("R1", "5.1k", "CC1", "GND", (108.0, 119.0), 90)
    r("R2", "5.1k", "CC2", "GND", (109.5, 119.0), 90)
    add("U7", "Power_Protection:USBLC6-2SC6", "USBLC6-2SC6", "Package_TO_SOT_SMD:SOT-23-6",
        {"1": "USB_DP", "6": "USB_DP", "3": "USB_DM", "4": "USB_DM", "5": "VBUS", "2": "GND"},
        (114.5, 118.4), why="ESD protection: it conducts only above its clamping voltage")
    c("C7", "4.7u", "VBUS", (118.0, 118.4), 90, C0603)

    # ---- charger, power path, regulator ---------------------------------------------------------------------
    add("U5", "Battery_Management:MCP73831-2-OT", "MCP73831-2", "Package_TO_SOT_SMD:SOT-23-5",
        {"1": "CHG_STAT", "2": "GND", "3": "VBAT", "4": "VBUS", "5": "PROG"},
        (122.0, 119.0), why="a linear charger at 100 mA (R3); its dissipation at 5.25 V in is 0.3 W")
    r("R3", "10k", "PROG", "GND", (122.0, 121.8))
    c("C8", "4.7u", "VBAT", (124.9, 119.0), 90, C0603)
    add("J2", "Connector_Generic_MountingPin:Conn_01x02_MountingPin", "BATTERY",
        "Connector_JST:JST_PH_S2B-PH-SM4-TB_1x02-1MP_P2.00mm_Horizontal",
        {"1": "VBAT", "2": "GND", "MP": "GND"}, (134.6, 124.6),
        why="a connector: its pins are the cell's terminals")
    add("D1", "Device:D_Schottky", "B5819W", "Diode_SMD:D_SOD-123", {"1": "VSYS", "2": "VBUS"}, (120.8, 125.6),
        why="the power path's USB leg; 0.3 A at most")
    add("Q1", "Transistor_FET:AO3401A", "AO3401A", "Package_TO_SOT_SMD:SOT-23",
        {"1": "VBUS", "2": "VSYS", "3": "VBAT"}, (126.2, 125.6),
        why="the power path's cell leg: on (gate low) without USB, off with it")
    r("R6", "100k", "VBUS", "GND", (126.2, 128.6))
    add("U6", "Regulator_Linear:AP2112K-3.3", "AP2112K-3.3", "Package_TO_SOT_SMD:SOT-23-5",
        {"1": "VSYS", "3": "VSYS", "2": "GND", "5": "+3V3"}, (127.6, 117.8), 90,
        why="a fixed LDO run inside its 600 mA rating (0.35 A peak)")
    c("C9", "1u", "VSYS", (132.2, 118.2), 90)
    c("C12", "1u", "+3V3", (129.0, 121.4))

    # ---- sensing and the charge light ---------------------------------------------------------------------
    r("R7", "220k", "VBAT", "VBAT_SENSE", (119.2, 128.6))
    r("R8", "220k", "VBAT_SENSE", "GND", (121.4, 128.6))
    c("C13", "100n", "VBAT_SENSE", (123.6, 128.6))
    r("R9", "100k", "VBUS", "VBUS_SENSE", (119.0, 123.0))
    r("R10", "100k", "VBUS_SENSE", "GND", (124.4, 123.0))
    r("R11", "1k", "VBUS", "CHG_LED_A", (103.4, 119.5), 90)
    add("D4", "Device:LED", "RED", LED0603, {"1": "CHG_STAT", "2": "CHG_LED_A"}, (101.6, 119.5), 90,
        why="the charge light, lit while U5's STAT pulls low")

    # ---- pogo pads on the bottom face, and the enclosure's 2 screws -------------------------------------------
    for i, (name, net, x) in enumerate((("TX0", "U0_TX", 107.0), ("RX0", "U0_RX", 110.0),
                                        ("GND", "GND", 113.0), ("EN", "EN", 116.0))):
        add(f"TP{i + 1}", "Connector_Generic:Conn_01x01", name, "TestPoint:TestPoint_Pad_D1.0mm", {"1": net},
            (x, 110.0), layer="B.Cu", why="a test pad")
    for i, (x, y) in enumerate(((137.4, 102.6), (102.6, 126.0))):
        add(f"H{i + 1}", "Mechanical:MountingHole", "M2", HOLE, {}, (x, y), why="a mounting hole")

    d.defined_nets = {
        "U0_RX": "IO44's internal pull-up while UART0 is enabled (ROM default); a test pad only",
        "HAPTIC_TRIG": "IO9 driven low by firmware; the DRV2605L's IN/TRIG has an internal pull-down",
        "HAPTIC_EN": "IO8 driven by firmware; low = DRV2605L standby",
        "CHG_STAT": "MCP73831 STAT drives it (push-pull, high-Z with no cell); D4 to VBUS",
    }

    _schematic(d)
    # 3D bodies KiCad's library lacks, modelled in SolidCraft (hardware/cad/purchased.py).
    d.model("U1", "${KIPRJMOD}/../../cad/export/esp32-s3-mini-1.step", replace=True)
    d.model("J1", "${KIPRJMOD}/../../cad/export/usb-c-hro-type-c-31-m-12.step", replace=True)
    d.model("J2", "${KIPRJMOD}/../../cad/export/jst-ph-s2b-ph-sm4-tb.step", replace=True)
    d.zone("GND", layers=("F.Cu", "B.Cu"), connect="solid")
    for text, x, y in (("HAND-DRONE BAND v0.1", 112.0, 116.6),):
        half = 0.42 * len(text) + 0.4
        d.keepout([(x - half, y - 0.9), (x + half, y - 0.9), (x + half, y + 0.9), (x - half, y + 0.9)],
                  layers=("B.Cu",), name=f"legend {text}")
        d.text(text, x, y, "B.SilkS", 1.0, 0.15)
    return d


def _schematic(d: kicadgen.Design) -> None:
    """The sheet (A2), in 2.54 mm steps: USB and power along the top left to right, the module in the
    middle, sensors and haptics on its right, the button, lights and pads below."""
    g = 2.54
    table = {
        # USB in, ESD, CC
        "J1": (14, 30, 0), "R1": (30, 44, 0), "R2": (34, 44, 0), "U7": (40, 30, 0), "C7": (48, 26, 0),
        # charger, power path, regulator
        "U5": (60, 30, 0), "R3": (52, 38, 0), "C8": (72, 34, 0), "J2": (82, 40, 0),
        "D1": (66, 16, 180), "Q1": (80, 22, 90), "R6": (90, 28, 0),
        "U6": (104, 18, 0), "C9": (96, 24, 0), "C12": (114, 24, 0),
        # sensing, charge light
        "R7": (90, 46, 0), "R8": (90, 56, 0), "C13": (96, 56, 0),
        "R9": (58, 48, 0), "R10": (58, 58, 0), "R11": (44, 56, 0), "D4": (44, 66, 90),
        # module and its column
        "U1": (80, 92, 0), "C10": (66, 64, 0), "C11": (70, 64, 0), "R13": (60, 72, 0), "C14": (60, 82, 0),
        "R12": (54, 100, 90), "D3": (46, 108, 0),
        # sensors and haptics
        "U2": (126, 64, 0), "C2": (122, 50, 0), "C3": (130, 50, 0), "R15": (110, 56, 0),
        "U3": (126, 92, 0), "C4": (118, 82, 0), "R4": (104, 66, 0), "R5": (108, 66, 0),
        "U4": (126, 118, 0), "C5": (118, 108, 0), "C6": (140, 124, 0),
        "MOT1": (146, 110, 0), "MOT2": (146, 114, 0),
        "SW1": (60, 120, 90), "R14": (66, 110, 0),
        "TP1": (100, 130, 0), "TP2": (106, 130, 0), "TP3": (112, 130, 0), "TP4": (118, 130, 0),
        "H1": (140, 140, 0), "H2": (146, 140, 0),
    }
    for part in d.parts:
        x, y, rot = table[part.ref]
        part.sch_at, part.sch_rot = (x * g, y * g), rot
