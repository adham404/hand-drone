# ArduPilot setup (MicoAir743v2)

1. Flash ArduCopter ≥ 4.6 for the `MicoAir743v2` target with Mission Planner or QGroundControl.
2. Set up the MTF-01 with MicoAssistant (USB-serial adapter): output protocol `mav-apm`, `mav_id` 200 (MicoAir says
   ArduPilot ≥ 4.5 may not see it otherwise).
3. Wire: link board J1 → a free FC UART used as SERIAL4 (5 V, GND, TX→RX, RX→TX); MTF-01 → SERIAL5; optional ELRS
   test receiver → SERIAL6 (the board's RC input).
4. Load [`params.parm`](params.parm), reboot, calibrate accelerometers and compass.
5. Work through every `VERIFY` line in the file:
   - **Pitch direction:** in the radio calibration screen, a link board command of "forward" (tilt your hand
     forward with the band paired, props off) must move the pitch bar the same way a transmitter's stick-forward does.
   - **Flow orientation:** with props off, move the drone forward by hand over a textured floor: `OPTICAL_FLOW.flow_comp_m_x`
     sign and the EKF's velocity must agree. Wrong orientation causes a flyaway.
   - **Arming without a receiver:** if pre-arm complains about RC, keep the RC1–4 MIN/MAX/TRIM values from the file.
   - **GCS failsafe:** switch the link board off while disarmed: the FC must report "GCS failsafe" within 2 s.
6. First flights with the ELRS test receiver fitted, `FS_THR_ENABLE,1`, and its switch on `RC7_OPTION,46` so a safety pilot
   can take over.
