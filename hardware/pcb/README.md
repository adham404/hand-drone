# Electronics (Via)

Two boards, each described in Python (`design.py`) and built with [Via](https://via.computer)
(`reagent-systems/via`, MIT) on KiCad 10.0.8, ngspice and FreeRouting. The `.kicad_*` files are generated:
change `design.py` and run the commands again, never edit them in KiCad.

| Board | Size | Layers | Gates | Fab files |
|---|---|---|---|---|
| [link](link/design.py): on the drone, ESP-NOW ↔ MAVLink | 30 × 31 mm, 1.6 mm (+5.4 mm antenna overhang) | 2 | **GREEN --strict** | [link/fab/](link/fab/) |
| [band](band/design.py): on the hand, IMU + baro + haptics + charger | 40 × 30 mm, 1.0 mm (+4.5 mm antenna overhang) | 2 | **GREEN --strict** (incl. I2C rise-time deck, 60 corner runs) | [band/fab/](band/fab/) |

![band](../../docs/images/band-iso.png) ![link, top](../../docs/images/link-top.png)

## Rebuild

```bash
export PATH="$HOME/.local/bin:$HOME/Applications/KiCad/KiCad.app/Contents/MacOS:$PATH"
cd hardware/pcb/band
workcenter design design.py --route --passes 60   # schematic + routed board
workcenter gates . --strict                       # ERC, DRC (JLCPCB rules), SIM, EXPORT -> GREEN
cd ../../.. && python3 scripts/pcb_release.py      # fab/ and export/ (STEP, GLB) for every board
```

## Ordering (JLCPCB, or any fab)

Upload `fab/<board>-gerbers.zip`. For assembly, add `fab/<board>-jlc-bom.csv` and `fab/<board>-jlc-cpl.csv`.

| Option | link | band |
|---|---|---|
| Layers / thickness | 2 / 1.6 mm | 2 / 1.0 mm |
| Mask / legend | black / white | black / white |
| Min track / space used | 0.2 / 0.2 mm | 0.2 / 0.127 mm (0.5 mm-pitch LGA sensors) |
| Min via | 0.6 / 0.3 mm | 0.6 / 0.3 mm |
| Assembly side | top (test pads on the bottom are bare copper) | top |

Before ordering: fill the `LCSC Part #` column from the assembler's catalogue (stock changes daily), and check the
rotations in the assembler's preview. Passives are generic; ICs, modules and connectors have their MPN in the BOM.
Not placed by the assembler: the test pads, the holes, and the coin motor (soldered by hand to MOT+/MOT−).

## Link board

| Ref | Part | Why |
|---|---|---|
| U1 | ESP32-C6-MINI-1-N4 | Wi-Fi radio with ESP-NOW, PCB antenna, in KiCad's library (the C3-MINI is not); USB serial/JTAG for flashing |
| U2 | AP2112K-3.3 | 600 mA LDO from the FC's 5 V pad; the C6 peaks at about 350 mA |
| D1 | B5819W | stops a reversed cable from killing the board |
| R1, C5 | 10k, 1u | Espressif's EN power-up delay |
| R4, R5 | 100 Ω | UART series resistors toward the FC |
| SW1, SW2 | PTS810 | reset, and IO9 low for the ROM bootloader |

Contacts:

| Contact | Net | Where |
|---|---|---|
| J1.1 | GND | JST-SH 4-pin, bottom edge, cable to a free FC UART |
| J1.2 | VIN (5 V from FC) | |
| J1.3 | LINK_TX → FC RX | MAVLink2, 460800 baud |
| J1.4 | LINK_RX ← FC TX | |
| TP1–TP6 (bottom) | 5V, GND, USB D+, USB D−, UART0 TX, RX | pogo jig for flashing |
| H1–H4 | M2, 25.5 mm square | the FC stack |

## Band board

| Ref | Part | Why |
|---|---|---|
| U1 | ESP32-S3-MINI-1-N8 | native USB (Web Serial to the sim), BLE, enough CPU for 500 Hz fusion |
| U2 | LSM6DSL | 6-axis IMU in KiCad's library with a proven land (Via's ring-mouse example uses it). Replaces the ICM-42688-P picked in phase 1, which has no KiCad symbol or land |
| U3 | LPS22DF | barometer, ≈ 0.3 Pa RMS noise (≈ 3 cm), in KiCad's library. Replaces the BMP390 for the same reason |
| U4 | DRV2605L | haptic driver with built-in effects library, ERM coin motor |
| U5, R3 | MCP73831-2, 10k | 100 mA linear charge of a 300 mAh cell (0.33 C) |
| D1, Q1, R6 | B5819W, AO3401A, 100k | load sharing: USB powers the system while the cell charges |
| U6 | AP2112K-3.3 | +3V3 from VSYS |
| U7, R1, R2 | USBLC6-2SC6, 5.1k ×2 | USB ESD protection; 5 V sink on CC |
| SW1, R14 | PTS810, 10k | the one button; IO0 also wakes from deep sleep and enters the bootloader |

Contacts: J1 USB-C (bottom edge), J2 battery (JST-PH 2-pin: **pin 1 = +, pin 2 = −**; use a protected 1S cell),
MOT+/MOT− (1.5 mm pads, coin motor leads), TP1–TP4 on the bottom (UART0 TX/RX, GND, EN), H1/H2 M2 enclosure screws.

Simulation: `band/sim/i2c_rise.cir`: SDA/SCL rise time with 4.7k pull-ups and 60 pF of bus, 20–300 ns (UM10204
Fast-mode) held over 0–45 °C and part tolerances.

3D bodies KiCad's library lacks (both ESP32 modules, the USB-C receptacle, the PH connector) are modelled in
SolidCraft (`hardware/cad/purchased.py`) and attached with `d.model(...)`, so the STEP/GLB exports are complete.

## Not done yet

- **Ratings and verification** (`workcenter ratings`, `workcenter verify`): hold every part to its datasheet limits.
  The boards pass all gates without them; they are the next level of proof before a production run.
- First articles: build, power up, flash, and measure before a larger order.
