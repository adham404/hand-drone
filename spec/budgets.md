# Budgets (phase 1 estimates)

Numbers marked *est.* are estimates to be replaced by measurements: CAD mass from `solidcraft-cli eval`,
board mass after assembly, thrust and current from a thrust stand.

## Drone mass (target < 250 g)

| Item | Mass | Source |
|---|---|---|
| Printed frame + 4 ducts + canopy (PA-CF) | 45 g *est.* | replaced by SolidCraft mass in phase 4 |
| MicoAir743v2 AIO (FC + 45 A ESC) | 10 g | vendor |
| 4× T-Motor F1404 3800 KV | 37.4 g | vendor, 9.34 g each incl. cable |
| 4× 76 mm ducted 5-blade props | 9 g *est.* | |
| MicoAir MTF-01 flow + ToF | 4.5 g | vendor |
| Link board | 3 g *est.* | |
| 4S 650 mAh LiPo, XT30 | 80 g *est.* | typical for the class |
| Wiring, XT30 lead, M2 screws, grommets, strap | 12 g *est.* | |
| **Total** | **≈ 201 g** | ~49 g margin |

An 850 mAh 4S (≈ 100 g) still fits under 250 g if more flight time is needed.

## Thrust and flight time

- Motor maximum thrust in this class is about 300–385 g each at 4S (vendor figures, prop not stated). Using a
  conservative 300 g on a ducted 76 mm prop: 1.2 kg total, **thrust-to-weight ≈ 6:1**, hover at about 17 % of maximum thrust.
- Hover power at 3–3.5 g/W (typical for small ducted props): 57–67 W, so 3.8–4.4 A at 15.2 V, plus 0.3 A electronics.
- With 80 % of 650 mAh usable: **about 6–7 minutes of hover** *est.*; plan on 5 min of real flying.

## Drone 5 V rail (FC BEC)

| Load | Current |
|---|---|
| MTF-01 | 40 mA |
| Link board (ESP32-C6, radio always on) | 100 mA average, 350 mA peak |
| **Total** | 140 mA average, < 0.5 A peak |

## Band

| Item | Value |
|---|---|
| Current: ESP32-S3 with the radio always on (needed to receive telemetry) | ≈ 100 mA *est.* |
| IMU + baro + LED + haptics (average) | ≈ 8 mA |
| Battery | 1S 300 mAh LiPo → **≈ 2.5 h** (400 mAh option → ≈ 3.5 h) |
| Mass: PCB + battery + enclosure + strap | ≈ 25 g *est.* |
| Size | board 40 × 30 mm + 4.5 mm antenna overhang → enclosure about 44 × 39 × 13 mm |

## Latency (hand motion → motors)

| Stage | Worst case |
|---|---|
| IMU fusion (500 Hz) + mapping tick (100 Hz) | 12 ms |
| ESP-NOW air time + retries | 5 ms |
| Link board → RC override (50 Hz) | 20 ms |
| ArduPilot loop (400 Hz) + ESC | 5 ms |
| **Total** | **≈ 42 ms**, well under the ~100 ms at which control starts to feel laggy |

## Radio range

ESP-NOW with the modules' PCB antennas reaches well over 50 m line of sight. This project needs about 20 m
(you must see the drone to fly it by hand), so there is a large margin. Indoors, metal and bodies reduce it.
