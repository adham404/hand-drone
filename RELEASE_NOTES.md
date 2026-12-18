# Hand-Drone v0.1.0 (first release: ready to order and build, not yet flight-proven)

A 3-inch ducted quadcopter flown by an IMU band on the back of the hand, with everything needed to make it.

## In the release package (`hand-drone-v0.1.0.zip`)

| Folder | Contents |
|---|---|
| `boards/band`, `boards/link` | Gerbers + drill (zip), JLCPCB BOM with LCSC numbers, pick-and-place, schematic PDF, assembly drawing, STEP |
| `print/` | 3MF files laid on their print faces, and an A3 drawing of each printed part |
| `cad/` | STEP of every part and both assemblies |
| `firmware/band`, `firmware/link` | merged images (`esptool.py write_flash 0x0 <file>`) and app binaries; `ardupilot/` parameters |
| `bom/` | drone and band BOMs with prices (2026-12-18 listings) and sourcing notes |
| `docs/` | build guide, wiring, test plan |
| `spec/` | control mapping, radio protocol, budgets |

Simulator: the GitHub Pages site built from `sim/`.

## Status

| Area | State |
|---|---|
| PCBs | both boards pass Via's strict gates (ERC, DRC against JLCPCB rules, SIM, EXPORT) |
| CAD | all parts scripted in SolidCraft; checks pass; both assemblies have 0 interferences |
| Firmware | builds for ESP32-S3 and ESP32-C6 (ESP-IDF 5.4); shared code passes 40 host checks incl. the mapping fixtures |
| Simulator | mapping port passes the fixtures; 11 unit tests; keyboard flight verified in a browser |
| Hardware | **not yet built or flown.** First articles go through docs/test-plan.md |

## Known issues and things to verify on the first build

- LPS22DF (band barometer) showed out of stock at LCSC on 2026-12-18: consign it or wait (hardware/bom/README.md).
- Sensor register settings, the IMU axis orientation and every `VERIFY` ArduPilot parameter need their bench checks
  (firmware/README.md, firmware/ardupilot/README.md).
- Purchased-part models (flow sensor height, FC component heights) use typical dimensions: measure the real parts.
- Camera control in the simulator was not tested end to end here (no webcam in the test browser).
- The MAVLink C library carries no licence file in its repository; the MAVLink project states MIT for its generated
  libraries (firmware/link/components/mavlink/VENDORED.md).
