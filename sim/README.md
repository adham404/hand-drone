# Hand-Drone simulator (Next.js)

The browser simulation of the Hand-Drone. Next.js is used for the simulator only.

- **Same models as the hardware.** `scripts/sync-assets.mjs` copies the GLBs SolidCraft and KiCad exported
  (`hardware/cad/export/`, `hardware/pcb/*/export/`) and the assemblies' placement tables; the scene places each part
  where the CAD did. "Inspect CAD" takes the drone apart.
- **Same control mapping as the band.** `lib/control/mapping.ts` is a line-by-line port of
  `spec/reference/control_mapping.mjs` and must reproduce `spec/fixtures/control-mapping.json` (`npm test`).
- **Inputs:** camera (MediaPipe hand landmarks → a *virtual IMU*, `lib/input/virtualImu.ts`), keyboard (a virtual
  hand), or the real band over USB (Web Serial, RAW packets of `spec/protocol.md`, `lib/input/serialBand.ts`).
- **Flight model:** ArduPilot LOITER behaviour with optical flow (`lib/sim/flight.ts`): sticks are velocity,
  throttle is climb rate, centred sticks hold position.

```bash
npm install
npm run dev        # http://localhost:3000 (copies the models first)
npm test           # mapping fixtures + unit tests
npm run build      # static export in out/ (GitHub Pages)
```

Camera: tilt comes from the whole palm, height from the wrist, scaled by how large the hand looks; the hand (left or
right) is recognised by itself. **Record 10 s** saves the tracked hand points and the resulting commands as JSON (no
picture, nothing uploaded), for tuning `lib/input/virtualImu.ts` against real hands.

Keyboard: Space = the band's button (hold 1 s: take off / land; double-tap: emergency stop), W/S A/D tilt,
Q/E twist, R/F raise/lower, P palm up/down.
