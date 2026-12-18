# Hand-Drone

A drone you fly with hand gestures. A webcam tracks your hand, gestures become flight commands, and those commands
go to a small quadcopter: first in a browser simulation, then on real hardware.

**▶ Try the simulation:** `https://<your-user>.github.io/hand-drone/` (published from `docs/`)

| Gesture | Action |
|---|---|
| Open palm, move left / right | Strafe |
| Open palm, move up / down | Climb / descend |
| Open palm, move closer / farther | Forward / back |
| Open palm, tilt | Turn (yaw) |
| Fist | Hover in place |
| Pinch and hold ~0.6 s | Take off / land |

Keyboard fallback: W/S, A/D, arrow keys, Space.

## Repository layout

```
docs/            Browser simulation (GitHub Pages). Plain HTML + ES modules, no build step.
  js/gestures.js   Gesture → command mapping (pure functions, to be ported to firmware)
  js/sim.js        three.js scene, flight model, MediaPipe hand tracking
hardware/cad/    Frame and mechanical parts, SolidCraft (https://solidcraft.io)
hardware/pcb/    Electronics, described in Python and built with Via (https://via.computer)
firmware/        Ground-link and drone-side firmware
PLAN.md          Roadmap
```

## Run the simulation locally

```bash
python3 -m http.server 8765 --directory docs
```

Then open http://localhost:8765. The browser needs camera permission for hand control
(it is allowed on `localhost` and on the HTTPS GitHub Pages site).

## Toolchain

- **Hand tracking:** MediaPipe Hand Landmarker (in-browser, loaded from CDN)
- **3D sim:** three.js
- **Mechanical CAD:** SolidCraft, an open-source parametric CAD app with an MCP server Claude can drive
- **PCB:** Via, an open-source agent toolkit on KiCad 10, ngspice and FreeRouting
- **Hosting:** GitHub Pages, deployed by `.github/workflows/pages.yml`

## License

[MIT](LICENSE)
