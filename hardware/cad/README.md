# Mechanical CAD (SolidCraft)

Every part is built by a Python script that drives [SolidCraft](https://solidcraft.io)'s command line
(`solidcraft-cli run`), so the CAD is reproducible, reviewable in git, and checked on every build.

```bash
python3 hardware/cad/build.py      # all parts, both board exports, both assemblies, every check (~25 s)
```

| File | What |
|---|---|
| [sc.py](sc.py) | thin layer over SolidCraft command scripts: primitives, materials, build + measure |
| [purchased.py](purchased.py) | bodies KiCad's library lacks: ESP32-C6/S3-MINI-1, HRO USB-C, JST-PH (attached to the PCBs) |
| [drone.py](drone.py) | `PARAMS`, purchased drone parts, printed frame, canopy, TPU feet, placements |
| [band.py](band.py) | band enclosure (base, lid, button plunger), cell, coin motor, placements |
| [assembly.py](assembly.py) | both assemblies + SolidCraft's interference check |
| `parts/*.sc` | the SolidCraft designs (open them in the app); `parts/*.json` the command scripts that made them |
| `export/` | STEP (CAD), GLB (simulator), 3MF (printing, laid on their print faces), `*-placements.json` |

![drone assembly](../../docs/images/cad-drone-assembly.png) ![band assembly](../../docs/images/cad-band-assembly.png)

## Checks (all pass)

| Check | Result |
|---|---|
| Module, USB-C and connector bodies match their datasheet envelopes | ✅ |
| Motor bell 17.9 mm, 16.6 mm overall; FC 8 mm tall | ✅ |
| Props sweep 75.6 mm inside a 78 mm duct (≥ 0.8 mm per side) | ✅ |
| Duct top 2.7 mm above the blades' highest point | ✅ |
| Frame is one closed solid, **42.4 g** in PA-CF (budget 45 g) | ✅ |
| Flow sensor lens 2.3 mm above the ground on the TPU feet | ✅ |
| Band: cell and coin motor clear the screw bosses; enclosure 14.4 mm tall (limit 15) | ✅ |
| **Drone assembly: 0 overlaps** (SolidCraft interference check over every body, boards included) | ✅ |
| **Band assembly: 0 overlaps** | ✅ |

Two design problems the checks caught and the design now fixes:
- **Ducts vs stack:** with neighbouring ducts only 2.4 mm apart, each duct wall passed through the corners of the
  flight controller and the stack screws. The ducts are now open above the plate inside a 39 × 39 mm centre
  window, where the stack itself shields that side of each prop.
- **Board vs blades:** the first stack height put the link board within 1 mm of the blades. Spacers are now 4 mm,
  so the link board's top sits 3.3 mm under the blades and the canopy 3.7 mm above them.

## Drone stack (frame coordinates, z up from the plate's bottom)

| z (mm) | Part |
|---|---|
| −6 … 0 | 4 TPU feet (M2 × 6 into heat-set inserts in the duct bridges) |
| −3.7 … 1.5 | MTF-01 flow sensor, taped into the plate's underside pocket, lens down |
| 0 … 3 | frame plate, arms, motor mounts; ducts 0 … 23 |
| 3 … 7 | 4 mm M2 nylon spacers |
| 7 … 8.6 | MicoAir743v2 FC (ESC side down, 4 … 7) |
| 8.6 … 12.6 | 4 mm M2 nylon spacers |
| 12.6 … 14.2 | link board (antenna to the rear) |
| 14.2 … 26 | canopy posts and plate |
| 26 … 53 | 4S 650 mAh battery, strapped through the canopy slots |

Stack screws: 4 × M2 × 25 from the canopy top into M2 × 3 heat-set inserts in the plate.

## Printing

| Part | Material | Mass | Notes |
|---|---|---|---|
| frame | PA-CF (or PETG) | 42.4 g | prints flat on the plate/duct bottoms, no supports; 0.9 mm duct walls = 2 lines at 0.45 mm |
| canopy | PA-CF | 3.9 g | prints on its top face |
| foot-tpu ×4 | TPU 95A | 0.3 g each | |
| band-base | PETG | 7.5 g | prints on its floor |
| band-lid | PETG | 2.9 g | prints on its top face |
| band-button | PETG | 0.1 g | |

Use the `.3mf` files in `export/`: each body is laid on its print face.

## Accuracy of purchased-part models

Purchased parts are modelled from their makers' published dimensions (envelope, mounting holes, heights).
Internal detail is simplified. Where a maker publishes no drawing (MTF-01 height, the battery pack, the FC's
component heights) the model uses typical values: measure the real part before a production run and update
`drone.py`.
