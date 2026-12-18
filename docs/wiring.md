# Wiring (v0.1)

```mermaid
flowchart LR
  BAT["4S 650 mAh LiPo<br/>XT30"] -->|"VBAT, GND (18 AWG)"| FC
  subgraph Drone
    FC["MicoAir743v2 AIO<br/>FC + 45 A 4-in-1 ESC"]
    M1["M1 front-right · CCW"]
    M2["M2 rear-left · CCW"]
    M3["M3 front-left · CW"]
    M4["M4 rear-right · CW"]
    LINK["Link board<br/>J1 JST-SH 4-pin"]
    FLOW["MTF-01<br/>flow + ToF"]
    RX["ELRS receiver<br/>(bring-up only)"]
    FC --- M1 & M2 & M3 & M4
    FC <-->|"SERIAL4: 5 V, GND, TX↔RX<br/>MAVLink2 460800"| LINK
    FC <-->|"SERIAL5: 5 V, GND, TX↔RX<br/>MAVLink 115200"| FLOW
    FC <-->|"SERIAL6 / RC in"| RX
  end
  LINK <-.->|"ESP-NOW 2.4 GHz, channel 1"| BAND["Band<br/>ESP32-S3"]
  BAND <-->|"USB-C: RAW stream, charging"| PC["Computer<br/>simulator / flashing"]
```

## Drone

| From | To | Notes |
|---|---|---|
| XT30 pigtail | FC battery pads | red = +. Mind the polarity: the FC has no reverse protection |
| Motor 1 (front-right) | ESC M1 pads | ArduPilot quad X order; spin direction set in the ESC or by swapping 2 wires |
| Motor 2 (rear-left) | ESC M2 | |
| Motor 3 (front-left) | ESC M3 | |
| Motor 4 (rear-right) | ESC M4 | |
| Link J1.1 GND | FC GND | JST-SH 4-pin, 80 mm |
| Link J1.2 VIN | FC 5 V | the link draws < 0.4 A peak |
| Link J1.3 LINK_TX | SERIAL4 RX | |
| Link J1.4 LINK_RX | SERIAL4 TX | |
| MTF-01 5 V / GND / TX / RX | SERIAL5 5 V / GND / RX / TX | MicoAir's cable |
| ELRS receiver (bring-up) | SERIAL6 (RC input) | removed for production |

Which physical pads are SERIAL4/5/6 depends on the FC's labelling: use MicoAir's wiring diagram for the
MicoAir743v2 together with the ArduPilot hardware page for the `MicoAir743v2` target (its SERIALn ↔ UARTn table).

## Band (all on the board)

| Contact | Net | Notes |
|---|---|---|
| J1 USB-C | VBUS, D+, D− | 5 V sink (5.1 k on CC1/CC2), charges at 100 mA, RAW stream to the simulator |
| J2 JST-PH 2-pin | pin 1 = VBAT +, pin 2 = GND | protected 1S cell |
| MOT+ / MOT− | DRV2605L OUT+ / OUT− | 8 mm ERM coin motor |
| TP1–TP4 (bottom) | UART0 TX, RX, GND, EN | console log at 115200, pogo jig |

## Link board test pads (bottom)

TP1 5 V, TP2 GND, TP3 USB D+, TP4 USB D−, TP5 UART0 TX, TP6 UART0 RX: flashing and console through a pogo jig
(the ESP32-C6's USB serial/JTAG on D+/D−).
