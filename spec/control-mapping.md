# Control mapping spec

How the band turns hand motion into drone commands. **Source of truth:** [`reference/control_mapping.mjs`](reference/control_mapping.mjs).
Ports (sim TypeScript, band firmware C) must reproduce [`fixtures/control-mapping.json`](fixtures/control-mapping.json)
within `1e-4`, checked with `node spec/tools/check-fixtures.mjs <port>`. To change behaviour, change the reference,
run `node spec/tools/gen-fixtures.mjs` (it asserts the behaviour below before writing), then update the ports.

## Frames and inputs (100 Hz)

| Input | Meaning |
|---|---|
| `t` | seconds |
| `q` | hand orientation in the world, unit quaternion `[w,x,y,z]`. World: z up. Hand: **x toward the fingers, y to the left, z out of the back of the hand** |
| `h` | hand height in metres (band fusion; only differences matter) |
| `button` | band button pressed |
| `droneAlt` | drone altitude in metres (telemetry from the drone) |

The band firmware rotates the IMU's own axes into this hand frame (fixed by how the PCB sits in the enclosure).
The simulator builds the same `q` and `h` from camera landmarks (a "virtual IMU").

## Outputs

`roll` (+1 strafe right), `pitch` (+1 forward), `yaw` (+1 turn clockwise seen from above), `climb` (+1 full climb
rate), all in −1..1; plus `mode`, `targetAlt` and one-shot `events`: `takeoff`, `engage`, `pause`, `land`, `disarm`.
On the drone these become RC override channels in ArduPilot LOITER mode, where sticks mean velocity and throttle means
climb rate (see [protocol.md](protocol.md)). Events drive haptics on the band and mode changes on the drone.

## States

```
            hold 1 s                    palm down 0.3 s
  LANDED ───────────────► PAUSED ─────────────────────────► ENGAGED
     ▲     (takeoff)    (hover)  ◄─────────────────────────  (follows hand)
     │                     │         palm up (pause)            │
     │                     └──────────── hold 1 s ──────────────┤
     │                                    (land)                ▼
     ├──────────── droneAlt < 5 cm ───────────────────────── LANDING
     └──────────── double press, any flying state (disarm) ──────
```

## Rules

1. **Neutral is wherever your hand is when you engage.** Orientation `q0` and height `h0` are captured then, so any
   comfortable arm position works, and pausing + re-engaging re-centres.
2. **Tilt** = rotation from `q0`, expressed in the neutral hand frame as Z-Y-X angles. Pitch (fingers down) → forward,
   roll (tilt right) → strafe right. Twist (yaw) → turn, clockwise twist turns clockwise.
3. **Response curve:** `t = clamp((|angle| − deadzone) / (max − deadzone), 0, 1)`, `out = sign · ((1−e)·t + e·t³)`.
   Tilt deadzone 8°, full at 35°; twist deadzone 10°, full at 45°; expo `e = 0.3`.
4. **Altitude:** `targetAlt = clamp(alt0 + 5 · (h − h0), 0.3, 3.0)`; `climb = clamp(1.0 · (targetAlt − droneAlt), −1, 1)`.
   The loop closes on the drone's own measured altitude, so band height drift only moves the target, and every
   pause resets it.
5. **Pause:** palm turned up (hand-z · world-up < −0.3, over ~107°). Outputs go to zero, `targetAlt` is frozen,
   the drone holds position. Engaging needs palm down (> 0.6, within ~53°) for 0.3 s: the hysteresis gap means
   strong sideways tilts never pause by accident.
6. **Button** (pressed with the other hand): hold 1 s when landed = take off to 1.0 m; hold 1 s when flying = land;
   two presses each ≤ 0.4 s with a gap ≤ 0.4 s = **emergency disarm** (any flying state, highest priority).
7. **Haptics:** `engage` short buzz, `pause` double buzz, `takeoff`/`land` long buzz, `disarm` three long buzzes.

All numbers are parameters (`DEFAULT_PARAMS`) and will be tuned in the simulator and on real hardware.

## Scenarios covered by the fixtures

idle, short press, take-off, engage + tilt, deadzone, saturation, twist, raise hand, altitude limits,
pause + re-centre, land, emergency stop, slow double press (must not stop).
