# Hand-Drone: Engineering Plan

A 3-inch ducted quadcopter flown by an IMU band worn on the back of the hand. Everything needed to build it is
published under MIT: CAD, PCBs, Gerbers, BOMs, firmware, assembly guide, and a browser simulation whose 3D model is
exported from the same CAD files.

---

## 1. Decisions so far

| Topic | Decision |
|---|---|
| Drone | 3" ducted brushless (cinewhoop), **stock flight controller + 4-in-1 ESC**: MicoAir743v2 AIO (25.5 mm whoop mount), ArduPilot |
| Frame | 3D-printed, parametric, modelled in **SolidCraft**; the ducts double as prop guards |
| Custom PCBs (Via) | **Band board** (on the hand) and **link board** (on the drone, talks to the FC) |
| Controller | IMU band on the back of the hand; altitude follows **raising/lowering the hand** |
| Simulation | **Next.js**, used only for the sim; camera hand tracking; deployed to GitHub Pages |
| Sim model | Exported by `solidcraft-cli` from the same `.sc` files, plus the PCBs exported from KiCad |
| License | MIT |

Toolchain on this Mac: SolidCraft 0.67.1 (app + `solidcraft-cli`), Via in `~/via` (`workcenter`, KiCad 10.0.8,
ngspice 47, FreeRouting), Node 26, pnpm, Docker.

---

## 2. System architecture

```
 ┌──────────── BAND (back of hand) ────────────┐        ESP-NOW 2.4 GHz         ┌──────────── DRONE ────────────────────────┐
 │ LSM6DSL IMU     ─┐                           │      commands 100 Hz ─────►   │ LINK BOARD (ESP32-C6)                       │
 │ LPS22DF baro ────┼─► ESP32-S3: sensor fusion │                               │   ESP-NOW rx → MAVLink RC override → FC UART│
 │ button, haptics  │   + gesture state machine │   ◄───── telemetry 10 Hz      │   FC telemetry → back to the band           │
 │ 1S LiPo, USB-C   ┘   + control mapping       │   (altitude, battery, state)  │ MicoAir743v2 AIO FC+ESC (ArduPilot)        │
 └──────────────────────────────────────────────┘                               │   angle mode, baro alt-hold,                │
          │ USB-C / Web Bluetooth                                               │   optical flow + ToF position hold          │
          ▼                                                                     │ 4× 1404 motors, 3" props in printed ducts   │
   SIMULATION (Next.js) can be flown by the camera OR by the real band          └─────────────────────────────────────────────┘
```

Why this split:
- The **link board acts as a ground station** and sends RC overrides over MAVLink. Stabilisation, failsafe and
  motor control stay on proven firmware; our code never sits in the motor control loop.
- **Optical flow + ToF** (a small off-the-shelf module on the FC) gives real position hold indoors, so "let go"
  means the drone stays put instead of drifting. This is the biggest single factor for intuitive control.
- **ArduPilot** (chosen in phase 1): its LOITER mode with optical flow + rangefinder is the most mature indoor
  position hold, sticks there already mean velocity and throttle means climb rate, and it has a GCS failsafe for a
  silent link. The MicoAir743v2 has an official ArduPilot target. INAV stays a fallback. Details: `spec/protocol.md`.

---

## 3. Control design (the part that has to feel natural)

**Mental model: your hand is the drone.** Hold your hand flat, palm down, and the drone copies it.

| You do | Drone does | Detail |
|---|---|---|
| Tilt hand forward / back | Flies forward / back | Hand tilt → speed setpoint. 8° deadzone, full speed at 35°, smooth curve |
| Tilt hand left / right | Strafes left / right | Same curve |
| Twist hand (turn it like a dial) | Turns (yaw) | Twist angle from neutral → turn rate |
| Raise / lower hand | Climbs / descends | Hand height from the engage point × gain (default 1 cm hand = 5 cm drone), as an altitude setpoint |
| **Turn palm up** | **Pauses: hovers in place** | The clutch. Turn palm down again to re-engage with a new neutral, so you can re-centre your arm at any time |
| Hold band button 1 s (landed) | Takes off to 1 m and hovers | Button pressed with the other hand. Take-off is rare and deliberate |
| Hold band button 1 s (flying) | Lands | |
| Double-press button | Emergency motor stop | Also: band out of range or off → FC failsafe → hover, then land |

Feedback, so you never have to look at a screen:
- Haptic buzz: short = engaged, double = paused, long = low battery or weak link.
- RGB LED: idle / armed / flying / failsafe.

Engineering details:
- **Orientation**: Mahony filter on the IMU at 500 Hz, gyro bias calibrated when the hand is still.
- **Hand height**: complementary filter of vertical acceleration (double-integrated, short term) and the LPS22DF
  (long term, about ±3 cm relative). Drift is limited because height is measured from the engage point and every
  pause/re-engage resets it.
- **Altitude loop**: the band sends a target altitude. The drone's own baro/ToF altitude comes back as telemetry,
  and the band converts the difference into a climb-rate command for ArduPilot LOITER.
- **Neutral calibration**: when you engage, the current hand pose becomes neutral, so any comfortable wrist angle works.
- **Single source of truth**: the mapping is specified in `spec/control-mapping.md` with JSON test vectors in
  `spec/fixtures/`. The TypeScript (sim) and C (band firmware) versions must both pass the same vectors in CI.

---

## 4. Hardware

### 4.1 Drone (≈ 200 g all-up estimated, limit 250 g; see `spec/budgets.md`, BOM in `hardware/bom/`)
| Item | Choice (exact parts chosen in phase 2) |
|---|---|
| Frame | SolidCraft: printed body + 4 integrated ducts, PA-CF or PETG; 25.5 mm M2 soft-mounted FC; battery strap slots |
| FC + ESC | MicoAir743v2 AIO: H743, dual IMU, baro, 45 A 4-in-1 ESC, 36×36 mm, 10 g, ArduPilot ≥ 4.6 |
| Motors | 4× T-Motor F1404 3800 KV (4S) |
| Props | 76 mm ducted 5-blade (Gemfan D76-5 / HQProp DT76×5), hub fit to verify |
| Position | MicoAir MTF-01 optical flow + ToF (MAVLink), mounted facing down |
| Link | **Custom link board** (below), stacked on the FC |
| Battery | 4S 450–650 mAh LiPo, XT30 |

### 4.2 Link board (Via) ✅ 30×31 mm, M2 holes matching the FC stack (25.5 mm)
- ESP32-C6-MINI-1 module (PCB antenna, kept clear of the frame per Espressif's keep-out)
- 5 V from the FC pad → 3.3 V LDO; reverse-polarity and ESD protection
- JST-SH 4-pin to the FC UART (MAVLink2 at 460800 baud), status LED, boot/reset pads, USB pads for flashing

### 4.3 Band board (Via) ✅ 40×30 mm
- ESP32-S3-MINI-1 (native USB for flashing and Web Serial, BLE for Web Bluetooth to the sim)
- LSM6DSL 6-axis IMU, LPS22DF barometer (the phase 1 picks ICM-42688-P and BMP390 have no KiCad parts)
- DRV2605L haptic driver + 8 mm ERM coin motor, RGB LED, one side button
- 1S LiPo 300 mAh: MCP73831 charger, battery voltage sense, load switch, AP2112K 3.3 V LDO
- USB-C (UFP, 5.1 kΩ CC pull-downs) with USBLC6-2 ESD protection

### 4.4 Band enclosure (SolidCraft)
Two-part printed shell (snap fit + 2 M2 screws), button cap, light pipe, slots for a 20 mm hook-and-loop strap.
Sits on the back of the hand behind the knuckles. Modelled with the band PCB imported as STEP, so the fit is checked in CAD.

---

## 5. Repository layout (target)

```
hardware/
  cad/
    drone.sc                 assembly: frame, ducts, purchased-part models, PCBs
    band.sc                  band enclosure assembly
    parts/*.sc               parametric parts (frame, duct, canopy, flow mount, band shell…)
    scripts/                 solidcraft-cli command scripts that build/verify the parts
    export/                  STEP, STL/3MF for printing, OBJ/3MF for the sim (generated)
  pcb/
    band/design.py           Via design → KiCad project → build/fab/
    link/design.py
  bom/
    drone-bom.csv            system BOM: purchased parts, printed parts, fasteners, PCBs, cost
    band-bom.csv
firmware/
  common/                    control mapping (C), protocol, fusion, link logic, host tests
  radio/                     ESP-NOW + pairing (shared ESP-IDF component)
  band/                      ESP-IDF: drivers, fusion, gestures, ESP-NOW, haptics, USB/BLE stream
  link/                      ESP-IDF: ESP-NOW ↔ MAVLink bridge, failsafe
  ardupilot/                 params.parm + setup notes
spec/
  control-mapping.md, protocol.md, fixtures/*.json
sim/                         Next.js app (simulation only), static export → GitHub Pages
docs/                        assembly guide, wiring, bring-up and test procedures, images
scripts/
  export-cad.sh              solidcraft-cli + kicad-cli → sim/public/models (+ hash manifest)
.github/workflows/
  pages.yml                  build sim → Pages
  ci.yml                     firmware unit tests, mapping fixtures (TS + C), CAD export hash check
```

The current plain-HTML sim in `docs/` is replaced by `sim/`, and `docs/` becomes documentation.

---

## 6. Simulation (Next.js, simulation only)

- Next.js (App Router), TypeScript, `output: 'export'` with `basePath` for GitHub Pages; React Three Fiber + drei.
- **Model:** `scripts/export-cad.sh` runs `solidcraft-cli run --in hardware/cad/drone.sc --out …` per body, writing
  OBJ/3MF with the CAD colours, and `kicad-cli pcb export glb` for both boards. The output goes into
  `sim/public/models/` with a manifest of source-file hashes, and CI fails if the model is older than the CAD.
  The sim places parts with the assembly transforms from the `.sc` file, so it is an exact copy, not a look-alike.
  Purchased parts (motors, FC, battery) are modelled in SolidCraft from datasheet dimensions.
- **Input:** MediaPipe hand landmarks → a *virtual IMU* (palm-normal roll/pitch, twist, wrist height), fed into
  the **same control mapping** as the firmware. Practising in the sim trains the same gestures as the real band.
  Keyboard/gamepad fallback. Later: the **real band over Web Serial / Web Bluetooth**, so you can fly the sim with the hardware.
- **Flight model:** rigid-body quad with motor thrust/drag curves from the chosen motor + prop, emulating ArduPilot
  LOITER (velocity sticks, climb-rate throttle, position hold); drag, ground effect, optional wind, battery sag.
- **UI:** HUD (attitude, altitude, link, battery), gesture tutorial with on-screen hints, settings for gains,
  exploded view of the CAD model.

---

## 7. Manufacturing pack (what "done" means)

| Output | Source | Check |
|---|---|---|
| Gerbers, drill, schematic PDF, BOM per board | `workcenter gates` → `build/fab/` | ERC/DRC/SIM/EXPORT all **GREEN**, fab rules (JLCPCB/PCBWay) |
| Pick-and-place (CPL) + BOM with LCSC part numbers | KiCad export from the Via project | Every part in stock (checked at release) |
| STEP of each board | `kicad-cli pcb export step` | Fits the SolidCraft assembly with no interference |
| Printable parts (3MF/STL) + print settings | `solidcraft-cli` | Wall thickness, overhangs, fastener clearances checked by scripts |
| Assembly STEP + drawings | SolidCraft | Drawing check clean |
| System BOM with cost | `hardware/bom/*.csv` | Totals and links checked |
| Firmware binaries | ESP-IDF CI build | Unit tests + mapping fixtures pass |
| Assembly, wiring, bring-up and flight-test guide | `docs/` | |

Honest limits: passing every automated check makes the files *ready to order*. A first batch of boards and
prints still has to be built, bench-tested and flown before calling it production-proven. That part needs you
and real hardware, and the plan includes a bring-up checklist for it.

---

## 8. Phases

| # | Phase | Output | Depends on |
|---|---|---|---|
| 1 | **Spec** ✅ | `spec/control-mapping.md` + reference code + 13 fixture scenarios, `spec/protocol.md`, `spec/budgets.md`, `hardware/bom/*.csv` | – |
| 2 | **Sim, Next.js** ✅ | `sim/`: camera, keyboard and USB-band input, virtual IMU, TS mapping passing the fixtures, Rapier physics (CAD mass and inertia, motors, drag, wind) under a LOITER flight controller, CAD models from the exports, Inspect view, Pages workflow | 1 |
| 3 | **PCBs, Via** ✅ | band + link boards GREEN --strict, Gerbers, JLC BOM/CPL, STEP/GLB (`hardware/pcb/`) | 1 |
| 4 | **CAD, SolidCraft** ✅ | scripted parts (`hardware/cad/`), frame 42.4 g, band enclosure, purchased-part models, both assemblies with 0 interferences, STEP/GLB/3MF | 1, 3 |
| 5 | **Sim model swap** ✅ (with phase 2) | the sim loads the CAD and PCB GLBs and placement tables directly; `public/models/manifest.json` records each file's hash | 2, 3, 4 |
| 6 | **Firmware** ✅ | `firmware/`: shared C (mapping passes the fixtures, protocol, fusion, link logic: 40 host checks), band (ESP32-S3) and link (ESP32-C6) ESP-IDF apps, ArduPilot params | 1 |
| 7 | **Manufacturing pack** ✅ | LCSC numbers on every board BOM line, priced system BOMs (≈ USD 265), drawings, build guide, wiring, test plan, `scripts/make_release.py`, tag v0.1.0 | 3, 4, 6 |
| 8 | **Bring-up & flight (you)** | bench tests props-off → tethered hover → first flight | 7 + parts in hand |

Phases 2, 3 and 6 can run in parallel once phase 1 is done.

## 9. Safety
Ducts on every prop. Props off for all bench work. A manual override with a normal RC transmitter stays available
during testing; how it is wired alongside the link board depends on the FC and is settled in phase 1. Fly in a cage or open space and follow local drone
rules. The drone is designed to stay under 250 g.
