# Hand-Drone: Project Plan

## Goal

Fly a small quadcopter with one hand in front of a webcam. Build and test everything in simulation first,
then the hardware. Publish everything as open source (MIT).

## Architecture

```
 webcam ─► hand tracking (MediaPipe) ─► gestures.js ─► command {throttle, roll, pitch, yaw, mode}
                                                         │
                         ┌───────────────────────────────┴────────────────────────┐
                         ▼                                                        ▼
               browser sim (three.js)                         ground link ─► radio/Wi-Fi ─► drone FC
               [GitHub Pages]                                 [laptop or ESP32]            [custom or off-the-shelf]
```

The **command** object is the contract between all parts. The sim and the real drone consume the same thing.

## Key decision to make early

**Flight controller: custom board (Via) or off-the-shelf?**

- *Recommended for v1:* buy an off-the-shelf FC (Betaflight/ArduPilot) plus ESCs, and use Via for a
  smaller **companion/receiver board** (ESP32-S3 that receives gesture commands over Wi-Fi/ESP-NOW and talks MSP or
  MAVLink to the FC). This keeps the safety-critical control loop on proven hardware.
- *v2:* a full custom FC board in Via (IMU, MCU, ESC drive) once v1 flies.

## Phases

### Phase 0: Setup (done in this scaffold)
- [x] Repo layout, MIT license, `.gitignore`
- [x] Browser sim with MediaPipe hand tracking and keyboard fallback
- [x] GitHub Pages workflow (`docs/` → Pages)
- [ ] Create the GitHub repo, push, enable Pages (Settings → Pages → Source: **GitHub Actions**)
- [ ] Install SolidCraft (desktop, or use solidcraft.io/app) and optionally connect its MCP server to Claude
- [ ] Install Via (`git clone https://github.com/reagent-systems/via`; Ubuntu 24.04 native, Mac via its guide or a VM)

### Phase 1: Gesture control and simulation (1–2 weeks)
- [ ] Tune deadzones, gains and smoothing in `gestures.js` (add a low-pass filter on landmarks)
- [ ] Safety gestures: no hand for >1 s → hover; a dedicated "kill" gesture
- [ ] Calibration screen (neutral position + hand size)
- [ ] Better flight model: mass, drag, wind, battery drain
- [ ] Unit tests for `gestures.js` with recorded landmark fixtures
- [ ] Record demo GIF for the README

### Phase 2: Mechanical design in SolidCraft (parallel with phase 1)
- [ ] Pick a size class (suggest 3" / ~130 mm wheelbase for indoor safety) and motors/props
- [ ] Parametric frame: arm length, plate thickness and motor mount pattern as parameters
- [ ] Mounts: FC/companion board (match the Via board outline), battery tray, prop guards
- [ ] Export STEP/STL, 3D print a test frame, check weight against the motor thrust budget (≥2:1 thrust-to-weight)

### Phase 3: Electronics in Via
- [ ] `hardware/pcb/design.py`: ESP32-S3 receiver board (power from the flight battery via a buck regulator, UART to FC, status LED)
- [ ] Pass all `workcenter gates` (ERC/DRC/SIM/EXPORT GREEN), then order from PCBWay/OSH Park
- [ ] Feed the board outline and mounting holes back into the SolidCraft model

### Phase 4: Firmware and link
- [ ] Ground side: browser → WebSerial/WebSocket → ESP32 dongle, or laptop script
- [ ] Drone side: ESP32 receives commands, sends MSP_SET_RAW_RC (Betaflight) or MAVLink RC override
- [ ] Failsafe: link lost → hover, then land
- [ ] Hardware-in-the-loop: sim shows the real command stream

### Phase 5: Integration and flight
- [ ] Bench test with props off
- [ ] Tethered/caged hover test
- [ ] First gesture-controlled flight indoors, low altitude
- [ ] Publish build guide, BOM and video; tag v1.0

## Safety
Props off for all bench work. Fly in a cage or open space, keep a manual RC transmitter bound as override,
and follow local drone rules.

## Working conventions
- `main` is always deployable (the Pages sim builds from it). Work on feature branches with PRs.
- Keep CAD sources and `design.py` in git. Generated files (STL, Gerbers) are build outputs.
- Changes to the command contract update `gestures.js`, the sim and the firmware together.
