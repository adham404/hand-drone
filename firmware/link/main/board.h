// Link board v0.1 pins (hardware/pcb/link/design.py, U1 = ESP32-C6-MINI-1).
#pragma once
#define PIN_LED     2    // D2, green, through R3 1k
#define PIN_BOOT    9    // SW2 (BOOT): held at power-up = ROM bootloader; pressed later = pairing window again
#define PIN_FC_TX   18   // UART1 TX -> R4 -> J1.3 -> FC RX
#define PIN_FC_RX   19   // UART1 RX <- R5 <- J1.4 <- FC TX
#define FC_UART     1
#define FC_BAUD     460800
