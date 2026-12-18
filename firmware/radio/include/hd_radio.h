// ESP-NOW between the band and the link board (spec/protocol.md section 4): fixed channel, one encrypted peer
// stored in NVS after pairing. Shared by both firmwares.
#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

#define HD_RADIO_CHANNEL 1

typedef void (*hd_radio_rx_cb)(const uint8_t mac[6], const uint8_t *data, int len, int rssi);

esp_err_t hd_radio_init(hd_radio_rx_cb cb);         // Wi-Fi in STA mode, ESP-NOW, the stored peer if any
bool hd_radio_has_peer(void);
void hd_radio_peer(uint8_t mac[6]);
void hd_radio_own_mac(uint8_t mac[6]);
esp_err_t hd_radio_send(const uint8_t *data, int len);       // to the paired peer, encrypted
esp_err_t hd_radio_broadcast(const uint8_t *data, int len);  // pairing only, unencrypted
esp_err_t hd_radio_send_plain(const uint8_t mac[6], const uint8_t *data, int len); // pairing reply
esp_err_t hd_radio_set_peer(const uint8_t mac[6], const uint8_t lmk[16]);        // store + use encrypted
