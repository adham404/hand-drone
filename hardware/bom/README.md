# Bills of materials and cost

| File | What |
|---|---|
| [drone-bom.csv](drone-bom.csv) | everything on the drone: purchased parts, the link board, printed parts, fasteners, wiring |
| [band-bom.csv](band-bom.csv) | everything in the band: the band board's key ICs, cell, coin motor, enclosure, strap |
| `../pcb/<board>/fab/<board>-jlc-bom.csv` | the assembler's BOM for each board, with an LCSC number on every line |
| `../pcb/<board>/fab/<board>-jlc-cpl.csv` | pick-and-place |

## Cost (one drone + one band, ordering 10 boards)

| | USD | Notes |
|---|---|---|
| Drone | **≈ 240** | FC 105, 4 motors 68, flow sensor 33, battery 13, props 4, link board ≈ 9, prints ≈ 3, hardware ≈ 5 |
| Band | **≈ 24** | board ≈ 16 assembled, cell ≈ 5, strap ≈ 2, coin motor ≈ 1 |
| **Total** | **≈ 265** | excludes shipping, tax, tools, a charger and an ELRS test receiver |

Prices are retail listings found on 2026-12-18 (sources in each CSV's `price_source`); lines marked *est.* are
estimates. Board costs: LCSC part prices at 10 boards (band ≈ USD 11 of parts, link ≈ USD 4) plus a share of the
assembly order. JLCPCB's economic assembly charges roughly a setup fee (~USD 8), a stencil (~USD 1.5) and a loading fee per
unique *extended* part (~USD 3 each; the band has about 12, the link about 4). These fees are approximate: the
assembler's quote decides.

## Sourcing notes (checked 2026-12-18)

- **LPS22DF (band U3) showed out of stock at LCSC.** Options: order it elsewhere (Digi-Key, Mouser, Farnell list it)
  and consign it to the assembler, or wait for stock. A drop-in alternative needs a board change (the LPS22HH has the
  same 2 × 2 mm HLGA-10 land and register map family; check its pinout first).
- **ESP32-C6-MINI-1-N4 (link U1):** LCSC pages disagreed on stock (0 vs 3,495). Check before ordering.
- **MicoAir743v2:** retailers list it under several names (MicoAir743v2 AIO 45A, H743 V2 AIO 45A AM32); prices ranged
  from about EUR 86 to USD 297 (a marketplace reseller). Buy from an FPV retailer.
- **Props:** buy the *ducted* D76 (not BetaFPV's non-ducted D76), with the 1.5 mm T-mount insert for the F1404's shaft.
- **Battery:** the CAD models the 60 × 31 × 21 mm format; a different pack may need the canopy strap position changed.

LCSC numbers for ICs, modules and connectors were confirmed on their LCSC/JLCPCB part pages. Passive numbers are
JLCPCB basic parts as commonly used (10 µF 0603 C19702 and 220 k 0402 C25767 confirmed; C25767 is an extended
part). Upload the JLC BOM to the assembler's BOM tool and accept its matches before ordering.
