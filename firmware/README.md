# Firmware

| Folder | What | Target |
|---|---|---|
| [common/](common/) | the shared, host-tested C: control mapping (port of `spec/reference`), packets of `spec/protocol.md`, sensor fusion, link-board decisions | any |
| [radio/](radio/) | ESP-NOW with one encrypted, paired peer stored in NVS | ESP-IDF |
| [band/](band/) | the band: LSM6DSL + LPS22DF fusion at 400 Hz, mapping at 100 Hz, CMD over ESP-NOW, RAW over USB for the simulator, DRV2605L haptics, auto power-off | ESP32-S3 |
| [link/](link/) | the link board: CMD in, MAVLink RC overrides / modes / arming out, telemetry back, link-loss failsafe | ESP32-C6 |
| [ardupilot/](ardupilot/) | flight controller parameters and setup | MicoAir743v2 |

## Test and build

```bash
make -C firmware test        # host tests: mapping fixtures, protocol, fusion, link logic (45 checks)
docker run --rm -v "$PWD/firmware":/project -w /project/band espressif/idf:v5.4 idf.py build
docker run --rm -v "$PWD/firmware":/project -w /project/link espressif/idf:v5.4 idf.py build
```

On macOS, if linking the host tests fails with "unknown architecture" in `libSystem.tbd`, point the build at an
older SDK: `SDKROOT=/Library/Developer/CommandLineTools/SDKs/MacOSX26.5.sdk make -C firmware test`.

Flash over USB (the band's USB-C; the link board's D+/D− pogo pads) with ESP-IDF installed natively:
`idf.py -p <port> flash monitor` in `band/` or `link/`. The band's console is on its UART0 test pads; its USB carries
the RAW stream the simulator reads (choose "Band (USB)" in the simulator).

## Using it

1. **Pair** (once): power the link board (it accepts a band for 30 s, or press its BOOT button to reopen the
   window). Wake the band with its button and keep holding for 5 s. A long buzz confirms.
2. **Set forward** (once per person): while landed, double-press the button (double buzz). Hold your hand the way you
   will fly, palm down, until a short buzz; then tilt it straight ahead and hold it until the long buzz. Three short
   buzzes: try again. The band remembers it.
3. **Fly:** spec/control-mapping.md. Hold the button 1 s to take off, palm down to take control, palm up to pause,
   hold 1 s to land, double-press to stop the motors.
4. **Lights.** Band: blinking = landed, steady = flying, fast = not paired. Link: fast = pairing window, short
   blips = no flight controller, slow = no band, steady = band and FC linked.
5. **Off:** the band sleeps after 5 minutes landed and still (not while on USB); press the button to wake it.

## Safety behaviour

| Event | Result |
|---|---|
| band packets stop for 0.2 s | link board centres the sticks: LOITER holds position and height |
| … for 1 s | link board commands LAND |
| link board dies | ArduPilot GCS failsafe (no heartbeat for 2 s): LAND |
| hand leaves the band's control (palm up) | pause: hover |
| double press | forced disarm (motors stop: the drone falls) |
| band loses telemetry while flying | the band buzzes every 3 s |
| band battery below 3.4 V | the band buzzes every 30 s |

## Bring-up

1. Power the band from USB: the UART0 log shows `LSM6DSL WHO_AM_I 0x6a` and `LPS22DF WHO_AM_I 0xb4`. Other values:
   check the I2C bus and the register maps in `band/main/sensors.c` against the datasheets.
2. **IMU axes.** Lay the band flat, open the simulator in "Band (USB)" mode and watch the band view: tilt the
   fingers down, the band in the view must tilt the same way and the pitch bar must rise. If not, fix
   `hd_sensor_to_hand()` in `common/src/fusion.c` (the LSM6DSL's axes vs the board).
3. **Height.** Raise the hand 10 cm: the altitude target in the simulator rises 50 cm.
4. **Haptics:** take-off (hold 1 s) gives a long buzz without a drone.
5. Link board with props off: follow `ardupilot/README.md`.
