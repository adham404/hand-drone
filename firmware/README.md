# Firmware

Two pieces (see PLAN.md, phase 3):

1. **Ground link** – reads gesture commands (same mapping as `docs/js/gestures.js`) and sends them over radio / Wi-Fi.
2. **Drone side** – either a custom ESP32-S3 flight board or an off-the-shelf flight controller (Betaflight/ArduPilot)
   receiving commands over MSP / MAVLink.
