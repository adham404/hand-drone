# Hand-Drone simulator (Next.js)

The browser simulation of the Hand-Drone. Next.js is used for the simulator only.

- **Same models as the hardware.** `scripts/sync-assets.mjs` copies the GLBs SolidCraft and KiCad exported
  (`hardware/cad/export/`, `hardware/pcb/*/export/`) and the assemblies' placement tables; the scene places each part
  where the CAD did. "Inspect CAD" takes the drone apart.
- **Same control mapping as the band.** `lib/control/mapping.ts` is a line-by-line port of
  `spec/reference/control_mapping.mjs` and must reproduce `spec/fixtures/control-mapping.json` (`npm test`).
- **Inputs:** camera (MediaPipe hand landmarks → a *virtual IMU*, `lib/input/virtualImu.ts`), keyboard (a virtual
  hand), or the real band over USB (Web Serial, RAW packets of `spec/protocol.md`, `lib/input/serialBand.ts`).
- **Physics:** [Rapier](https://rapier.rs) (open source, Apache-2.0) does gravity, rigid-body motion, collisions and
  friction, at 400 steps a second. `lib/sim/flight.ts` adds what is this drone's own:
  - its mass (197 g), centre of mass and inertia, worked out from the CAD parts and `spec/budgets.md` by
    `scripts/mass-properties.mjs` into `lib/sim/drone-body.json` (run it again after changing either);
  - four motors with spin-up lag, thrust and reaction torque, up to 300 g each, limited by the sagging battery;
  - air drag on the body and through the ducts, ground effect, and wind with gusts (weaker near the floor);
  - a flight controller like ArduPilot's LOITER, with the limits in `firmware/ardupilot/params.parm`: sticks are
    velocity, throttle is climb rate, centred sticks hold position. It can only set the four motor speeds.

  Drag, motor lag and propeller torque are estimates until measured on a thrust stand and in flight. Sensor noise is
  not modelled: the simulated drone always knows where it is, so a real one will hold its place less well.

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
