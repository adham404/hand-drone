# Build guide (v0.1)

Everything here comes from the files in the repository: parts from [hardware/bom/](../hardware/bom/README.md), prints
from `hardware/cad/export/*.3mf`, drawings from `hardware/cad/drawings/`, boards from `hardware/pcb/*/fab/`.
Wiring: [wiring.md](wiring.md). Testing: [test-plan.md](test-plan.md).

> **Safety.** Props stay off until the test plan says otherwise. LiPo packs: charge on a balance charger, in a LiPo bag,
> never unattended. Keep a way to cut power within reach for every bench test.

## Tools and consumables

Soldering iron (with a heat-set insert tip), 0.4 mm hardened nozzle for PA-CF, M2 hex driver, flush cutters,
heat-shrink, double-sided foam tape, a little CA glue, a USB-C cable, a USB-serial adapter (for the MTF-01 setup),
a computer with Mission Planner or QGroundControl and ESP-IDF (or the release's firmware binaries and `esptool`).

## 1. Order and print

| What | From | Notes |
|---|---|---|
| Band board ×1, link board ×1 | `hardware/pcb/<board>/fab/` | Gerbers zip + JLC BOM + CPL; band 1.0 mm, link 1.6 mm, 2 layers. See the PCB README's ordering table |
| Purchased parts | `hardware/bom/*.csv` | Sourcing notes in `hardware/bom/README.md` (the LPS22DF may need consigning) |
| Prints | `hardware/cad/export/*.3mf` (already laid on their print faces) | below |

| Part | Material | Settings |
|---|---|---|
| frame | PA-CF (PETG works, heavier and softer) | 0.2 mm layers, **2 walls at 0.45 mm** (the ducts are exactly 2 lines: 0.9 mm), 5 top/bottom layers, 100 % infill (the plate and arms are only 3 mm thick), no supports; dry the filament; enclosure for PA-CF |
| canopy | PA-CF | as the frame; prints on its top face, posts up |
| foot-tpu ×4 | TPU 95A | 3 walls, 30 % infill |
| band-base, band-lid | PETG | 0.16 mm layers, 3 walls, 20 % infill; base on its floor, lid on its top face |
| band-button | PETG | 0.12 mm layers |

Dimensions that matter (check them on the first print):

| Feature | Size | Why |
|---|---|---|
| duct inner diameter | 78.0 mm | 76 mm props with 1 mm per side |
| stack holes | Ø 3.2 mm on a 25.5 mm square | M2 × 3 heat-set inserts (FC, link, canopy) |
| motor mount | Ø 6 mm centre, M2 slots covering 9–12 mm bolt circles | any 14xx motor pattern |
| foot inserts | Ø 3.2 × 4 mm in the 4 bridges' undersides | TPU feet |
| flow-sensor pocket | 29.8 × 17.5 × 1.5 mm, plate underside | MTF-01 (29.3 × 17 mm) |
| band cavity | PCB 40 × 30 mm + 0.4 mm each side, + 4.5 mm antenna overhang | |
| band lid screws | Ø 2.3 through, Ø 4.2 head recess | M2 × 12 countersunk self-tapping |
| band button hole / plunger | Ø 4.2 / Ø 3.8 stem, Ø 5.4 flange | plunger must move freely |
| USB-C opening | 9.8 × 4.2 mm | the receptacle's shell |
| strap slots | 2.5 × 21 mm | 20 mm hook-and-loop strap |

## 2. Drone

1. **Inserts.** Press 8 M2 × 3 heat-set inserts with the iron at about 230 °C: 4 in the stack holes from the top,
   4 in the bridge undersides. Keep them square and flush.
2. **Motors.** Each motor on its mount with 4 × M2 × 6 button-head screws through the slots. Check a screw cannot
   reach the windings (3 mm plate + 3 mm into the motor; use M2 × 5 if your motor's holes are shallow). Motor wires
   run along the arm to the centre; tie them down.
3. **Flow sensor.** Configure the MTF-01 first (firmware/ardupilot/README.md, step 2). Tape it into the plate's
   underside pocket with thin double-sided tape, **lens and ToF facing down**, the cable through the slot beside the pocket.
4. **Flight controller.** Grommets in its 4 holes, 4 mm nylon spacers on the plate, FC on top with its arrow toward the
   nose (+y). Solder the motors (wiring.md: M1 front-right, M2 rear-left, M3 front-left, M4 rear-right), the XT30
   pigtail to the battery pads (**check polarity**), the MTF-01 to the SERIAL5 pads.
5. **Link board.** 4 mm spacers on the FC, the link board with its antenna to the **rear** (the ESP32's antenna end
   hangs over the board's edge: keep wires away from it). JST-SH cable from J1 to the SERIAL4 pads (5 V, GND, TX→RX, RX→TX).
6. **Canopy.** On top, posts down onto the link board. 4 × M2 × 25 socket screws from the canopy into the inserts:
   snug, without crushing the FC's grommets.
7. **Feet.** 4 TPU feet with M2 × 6 screws into the bridge inserts.
8. **Software.** Flash ArduPilot and load the parameters (firmware/ardupilot/README.md). Flash the link firmware
   (firmware/README.md). Calibrate, then work through the test plan's bench section **with no props**.
9. **Props last**, only when the test plan says: CCW props on M1 and M2, CW on M3 and M4 (the motor test confirms).
10. **Battery** on the canopy, strapped through its two slots, lead to the rear.

## 3. Band

1. **Coin motor.** Solder its leads to the MOT+ (red) and MOT− pads. Glue the motor to the base floor at its spot:
   14 mm right of centre, 3 mm toward the wrist (beside the cell, clear of both screw bosses).
2. **Cell.** A *protected* 1S 502030 (300 mAh) with a JST-PH lead. **Check the polarity: J2 pin 1 is +** (pin 1 is
   marked on `hardware/pcb/band/fab/assembly-top.pdf`). Many cells come wired the other way round: swap the crimps if needed.
   Foam-tape the cell to the floor, centred 3 mm left of the middle.
3. **Button.** Drop the plunger into the lid's hole from the inside, flange under the lid.
4. **Board.** Plug the cell into J2. Lay the board on the base's bosses, USB-C into its opening, the antenna end over
   the empty space toward the fingers.
5. **Lid.** On, with the plunger over the switch; 2 × M2 × 12 countersunk self-tapping screws through the lid and the
   board into the base. Press the button: it must click and spring back.
6. **Strap.** 20 mm hook-and-loop strap through both lugs.
7. **Firmware.** USB-C to the computer: `idf.py -p <port> flash` in `firmware/band/`, or the release's binaries with
   `esptool`. Then pair it with the link board (firmware/README.md).

Wear it on the back of the hand, USB-C toward the wrist, the antenna end toward the fingers.
