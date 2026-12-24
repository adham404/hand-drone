# Test plan: bring-up to first flight (v0.1)

Work down the list. Each test has a pass criterion; record the result in the table at the end. Do not skip ahead:
later tests rely on earlier ones. **Props stay off until section C.**

## A. Boards on the bench (no battery on the drone)

| # | Test | How | Pass |
|---|---|---|---|
| A1 | Band powers from USB | plug USB-C, read the UART0 log (TP1/TP3, 115200) | `running`; current < 150 mA |
| A2 | Band sensors | same log | `LSM6DSL WHO_AM_I 0x6a`, `LPS22DF WHO_AM_I 0xb4` |
| A3 | Band charges | cell plugged, USB in | red light on; cell voltage rises; charge current ≈ 100 mA |
| A4 | Band IMU axes | simulator, "Band (USB)": tilt fingers down, then right, then twist clockwise | band view follows; pitch bar rises, roll rises, yaw rises |
| A5 | Band height | raise the band 10 cm, hold | target altitude in the simulator +0.5 m (± 0.15) |
| A6 | Band haptics | hold the button 1 s (no drone) | one long buzz |
| A7 | Band battery life | full cell, unplugged, idle on the desk | ≥ 2 h before the low-battery buzz |
| A8 | Link board power | 5 V on TP1, USB console | `not paired` or `paired with …`; current < 150 mA |
| A9 | Pairing | power the link, then wake + hold the band's button 5 s | long buzz; link light from fast blink to slow blink |
| A10 | Forward setup | landed: double press, hold the hand as you fly, tilt ahead and hold; then "Band (USB)": take off, tilt ahead | double, short, long buzz; only the pitch bar moves; still so after a power cycle (UART0 log prints the angle) |

## B. Drone on the bench (battery on, **props off**)

| # | Test | How | Pass |
|---|---|---|---|
| B1 | FC and link talk | link light | slow blink (FC seen, band off) → steady with the band on |
| B2 | Telemetry to the band | band in Band (USB) mode in the simulator, or the link log | altitude from the FC appears; no weak-link buzz |
| B3 | Sensors | Mission Planner | EKF healthy; rangefinder reads the bench distance; flow reads movement |
| B4 | Flow orientation | move the drone forward by hand over a textured floor | EKF velocity +forward (VERIFY FLOW_ORIENT_YAW) |
| B5 | Stick directions | engage with the band, tilt forward/right, twist clockwise, raise | RC override: ch2 below 1500, ch1 above, ch4 above, ch3 above |
| B6 | Motor order and direction | Mission Planner motor test, 5 % for 2 s each | M1 FR CCW, M2 RL CCW, M3 FL CW, M4 RR CW |
| B7 | Arm from the band | hold the button 1 s | LOITER, armed, motors at spin-arm; double press disarms instantly |
| B8 | Hold after 0.2 s | armed, unplug the band's cell (lid off for these tests) | RC overrides go to 1500 on all 4 channels within 0.3 s (Mission Planner, RC_CHANNELS) |
| B9 | Land after 1 s | keep the band off | mode LAND within 1.2 s (link log `actions 0x02`) |
| B10 | GCS failsafe | disarmed, unplug the link board | FC reports GCS failsafe within 2 s |
| B11 | Safety-pilot override | ELRS fitted, RC7 switch | switch low: transmitter flies; high: band flies |

## C. First flights (props on, in a cage or a clear room, safety pilot with the transmitter)

| # | Test | How | Pass |
|---|---|---|---|
| C1 | Take-off and hover | band: hold 1 s; hands off (palm up) | climbs to ≈ 1 m and hovers; hover throttle 15–30 % (MOT_THST_HOVER learns) |
| C2 | Position hold | hover 30 s untouched | drift < 0.3 m, height ± 0.1 m |
| C3 | Engage and fly | after the forward setup (A10), drone's nose pointing away from you: palm down; small tilts each way, twist, raise 5 cm | the drone moves the way the hand does; no jumps when engaging |
| C4 | Pause | palm up while moving | stops within 1.5 m and holds |
| C5 | Speed limit | full forward tilt for 2 s | ≤ 2.5 m/s (LOIT_SPEED) |
| C6 | Land | hold 1 s | descends at ≈ 0.5 m/s, disarms on the ground |
| C7 | Link loss in flight | at 1 m over a soft floor, a helper unplugs the band's cell (lid off) | holds 1 s, then lands |
| C8 | Emergency stop | at 0.3 m over a soft floor: double press | motors stop at once |
| C9 | Endurance | gentle hovering from full to 3.5 V/cell | ≥ 4.5 min (budget 6–7 min) |

## Record

| # | Date | Result | Notes |
|---|---|---|---|
| | | | |
