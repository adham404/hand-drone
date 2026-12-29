# Hand-Drone

A drone you fly with one hand. A motion-sensing band on the back of your hand turns tilt, twist and height into
flight commands for a 3-inch ducted quadcopter. Everything to build it is here under MIT: CAD, PCBs, Gerbers, BOMs,
firmware specs, and a browser simulator that uses the same models and the same control code.

**▶ Try the simulation:** https://adham404.github.io/hand-drone/ (built from `sim/` by `.github/workflows/pages.yml`)

| You do | The drone does |
|---|---|
| Hold the band's button 1 s | Takes off to 1 m (holding it again lands) |
| Palm down, hold still | Takes control: the drone now follows your hand |
| Tilt your hand | Flies that way |
| Twist your hand | Turns |
| Raise / lower your hand | Climbs / descends |
| Turn your palm up | Pauses and hovers; re-centre and carry on |
| Double-press the button | Emergency stop (in the air) |
| Double-press while landed, then tilt your hand ahead and hold | Teaches the band which way is forward for you (once) |

The real controller is an IMU band on the back of the hand. The simulator reads the same gestures from your webcam
(or keyboard, or the band itself over USB) and runs the same control code.

![drone](docs/images/cad-drone-assembly.png)

## Build one

- [Build guide](docs/build-guide.md): ordering, printing, assembling the drone and the band
- [Wiring](docs/wiring.md) and [test plan](docs/test-plan.md): bench bring-up to first flight
- [BOMs and cost](hardware/bom/README.md): about USD 265 for a drone and a band
- Release package: `python3 scripts/make_release.py v0.1.1` (Gerbers, BOMs, CPL, prints, drawings, firmware, docs);
  see [RELEASE_NOTES.md](RELEASE_NOTES.md). v0.1.1 is ready to order and build; it has not been flown yet.

## Repository layout

```
spec/            control mapping (reference code + test vectors), radio protocol, budgets
sim/             browser simulator: Next.js + React Three Fiber + MediaPipe + Rapier physics (simulation only)
hardware/cad/    SolidCraft CAD, scripted: frame, ducts, canopy, band enclosure, assemblies (STEP/GLB/3MF)
hardware/pcb/    Via (KiCad 10) boards: band and link, Gerbers, JLC BOM/CPL, STEP/GLB
hardware/bom/    system BOMs for the drone and the band
firmware/        band and link firmware (phase 6)
docs/images/     renders
PLAN.md          engineering plan and status
```

## Build everything

```bash
python3 hardware/cad/build.py                            # CAD parts, board exports, assemblies, all checks
(cd hardware/pcb/band && workcenter gates . --strict)    # each board: ERC, DRC, SIM, EXPORT
(cd sim && npm install && npm test && npm run dev)       # simulator at http://localhost:3000
```

Toolchain: SolidCraft (CAD), Via + KiCad 10 (PCBs), Next.js 16 + three.js + MediaPipe + Rapier (simulator), ArduPilot
(flight controller), ESP-IDF (firmware, phase 6).

## License

[MIT](LICENSE)
