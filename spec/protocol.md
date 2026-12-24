# Protocol spec

```
 BAND (ESP32-S3) ──ESP-NOW── LINK BOARD (ESP32-C6) ──MAVLink2 / UART── FC (MicoAir743v2, ArduPilot)
       │ USB CDC (Web Serial) / BLE
       ▼
   SIMULATOR (raw hand data, runs the same mapping)
```

All multi-byte fields little-endian, structs packed. Every packet starts with the same header and ends with
CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF) over all preceding bytes.

| Header field | Type | Value |
|---|---|---|
| `magic` | u16 | `0x4448` ("HD") |
| `version` | u8 | `1` |
| `type` | u8 | packet type below |
| `seq` | u16 | increments per packet of that type |

## 1. Band → link: `CMD` (type 1), 100 Hz, 23 bytes

| Field | Type | Notes |
|---|---|---|
| header | 6 B | |
| `mode` | u8 | 0 LANDED, 1 PAUSED, 2 ENGAGED, 3 LANDING |
| `event_id` | u8 | increments on each new event |
| `event` | u8 | 0 none, 1 takeoff, 2 engage, 3 pause, 4 land, 5 disarm. Repeated in every packet until the next event, so a lost packet never loses an event. The link acts once per `event_id` |
| `roll`, `pitch`, `yaw`, `climb` | i16 ×4 | command × 10000 (−10000..10000) |
| `target_alt_mm` | u16 | |
| `band_batt_mv` | u16 | |
| `crc` | u16 | |

The mapping only produces one event per tick (take-off, land and disarm come from the button, engage and pause
from the hand), so a single `event` field is enough. The forward setup's events are for the band's own buzzer and are
not sent.

## 2. Link → band: `TELEM` (type 2), 10 Hz, 20 bytes

| Field | Type | Notes |
|---|---|---|
| header | 6 B | |
| `fc_mode` | u8 | ArduPilot custom mode (5 LOITER, 9 LAND, …) |
| `flags` | u8 | bit0 armed, bit1 EKF healthy, bit2 flow OK, bit3 rangefinder OK, bit4 failsafe active, bit5 manual override active |
| `alt_mm` | i16 | `−LOCAL_POSITION_NED.z` (EKF height, rangefinder-aided) → the mapping's `droneAlt` |
| `drone_batt_mv` | u16 | `SYS_STATUS.voltage_battery` |
| `drone_batt_pct` | u8 | |
| `rssi` | i8 | ESP-NOW RSSI of the last `CMD`, dBm |
| `last_event_id` | u8 | event the link has acted on (the band uses it to confirm with haptics) |
| `reserved` | 3 B | |
| `crc` | u16 | |

## 3. Band → simulator: `RAW` (type 3), 100 Hz over USB CDC or BLE, 31 bytes

| Field | Type |
|---|---|
| header | 6 B |
| `q` | f32 ×4 (w, x, y, z), hand frame as in control-mapping.md |
| `h` | f32, hand height m |
| `button` | u8 |
| `band_batt_mv` | u16 |
| `crc` | u16 |

The simulator feeds `RAW` into its own copy of the mapping, so you can fly the sim with the real band.

## 3b. Pairing packets (unencrypted, broadcast / unicast)

| Packet | Type | Bytes | Fields after the header |
|---|---|---|---|
| `PAIR_REQ` band → broadcast | 4 | 14 | band MAC (6), crc |
| `PAIR_ACK` link → band | 5 | 31 | link MAC (6), LMK (16), channel (1), crc |

## 4. Radio link (ESP-NOW)

- Fixed Wi-Fi channel (default 1, set over USB). ESP-NOW long-range mode is optional.
- **Pairing:** power the link board (or press its BOOT button) and, within 30 s, wake the band with its button and
  keep holding it for 5 s. The band broadcasts `PAIR_REQ`; the link answers the first one with `PAIR_ACK` carrying a
  random LMK, and both store the peer MAC and the LMK in NVS.
  After that, traffic is unicast and encrypted (ESP-NOW CCMP).
- **Loss handling on the link board:**
  - no valid `CMD` for 0.2 s → send centred sticks (LOITER holds position and altitude)
  - no valid `CMD` for 1.0 s → command LAND
  - link board itself dies → ArduPilot GCS failsafe (no heartbeat) → LAND

## 5. Link board → flight controller (MAVLink2, ArduPilot ≥ 4.6, target `MicoAir743v2`)

UART at 460800 baud to an FC serial port set to MAVLink2 (`SERIALn_PROTOCOL = 2`). The link board acts as a ground
station (sysid 255, compid 190).

| Link board sends | When |
|---|---|
| `HEARTBEAT` | 1 Hz |
| `RC_CHANNELS_OVERRIDE` | 50 Hz while flying: ch1 roll = 1500 + 500·roll, ch2 pitch = 1500 − 500·pitch (ArduPilot: pitch forward = low PWM), ch3 throttle = 1500 + 500·climb (LOITER: mid = hold altitude), ch4 yaw = 1500 + 500·yaw |
| `SET_MODE` LOITER + `COMMAND_LONG` ARM | on `takeoff` |
| `SET_MODE` LAND | on `land` or link loss |
| `COMMAND_LONG` DISARM, param2 = 21196 (force) | on `disarm` |
| `REQUEST_DATA_STREAM` / `SET_MESSAGE_INTERVAL` | at start-up: HEARTBEAT, SYS_STATUS, LOCAL_POSITION_NED, DISTANCE_SENSOR, EKF_STATUS_REPORT at 10 Hz |

Key ArduPilot parameters (full list in `firmware/ardupilot/params.parm`, phase 6):

| Parameter | Value | Why |
|---|---|---|
| `FLOW_TYPE` | 5 (MAVLink) | MTF-01 optical flow |
| `RNGFND1_TYPE` | 10 (MAVLink) | MTF-01 rangefinder |
| `EK3_SRC1_POSXY` / `VELXY` / `POSZ` | 0 / 5 / 2 | position from optical flow, height from rangefinder |
| `RC_OVERRIDE_TIME` | 0.5 s | overrides expire quickly if the link stops |
| `FS_GCS_ENABLE` | 5 (Land) | link board silent → land |
| `FS_THR_ENABLE` | 0 in production (no receiver), 1 when the test receiver is fitted | |
| `RCx_OPTION` | 46 (RC Override Enable) on a switch of the test transmitter | the safety pilot can take over |

**Values to verify on the bench** (they depend on firmware version and the actual sensor orientation): the pitch
channel direction in the radio calibration screen, `FLOW_ORIENT_YAW`, the MTF-01 `mav_id` (MicoAir says set 200
for ArduPilot ≥ 4.5), and whether `FS_GCS_TIMEOUT` exists in the installed version.

## 6. Test receiver (bring-up only)

An ELRS receiver on the FC's RC serial port, bound to a normal transmitter. Its override-enable switch decides whether
the band (via MAVLink overrides) or the safety pilot flies. It is removed for the production configuration.
