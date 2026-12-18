#include "hd_radio.h"

#include <string.h>
#include "esp_event.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_now.h"
#include "esp_wifi.h"
#include "nvs.h"
#include "nvs_flash.h"

static const char *TAG = "radio";
// The primary master key is the same in every unit (it only wraps the per-pair LMK, made at pairing).
static const uint8_t PMK[16] = {'H', 'a', 'n', 'd', 'D', 'r', 'o', 'n', 'e', 'P', 'M', 'K', '-', 'v', '0', '1'};
static const uint8_t BCAST[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

static hd_radio_rx_cb s_cb;
static bool s_has_peer;
static uint8_t s_peer[6];

static void on_recv(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
  if (s_cb) s_cb(info->src_addr, data, len, info->rx_ctrl ? info->rx_ctrl->rssi : 0);
}

static esp_err_t add_peer(const uint8_t mac[6], const uint8_t *lmk) {
  esp_now_peer_info_t p = {.channel = HD_RADIO_CHANNEL, .ifidx = WIFI_IF_STA, .encrypt = lmk != NULL};
  memcpy(p.peer_addr, mac, 6);
  if (lmk) memcpy(p.lmk, lmk, 16);
  if (esp_now_is_peer_exist(mac)) return esp_now_mod_peer(&p);
  return esp_now_add_peer(&p);
}

esp_err_t hd_radio_init(hd_radio_rx_cb cb) {
  s_cb = cb;
  esp_err_t err = nvs_flash_init();
  if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
    ESP_ERROR_CHECK(nvs_flash_erase());
    err = nvs_flash_init();
  }
  ESP_ERROR_CHECK(err);
  ESP_ERROR_CHECK(esp_netif_init());
  ESP_ERROR_CHECK(esp_event_loop_create_default());
  wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
  ESP_ERROR_CHECK(esp_wifi_init(&cfg));
  ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));
  ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
  ESP_ERROR_CHECK(esp_wifi_start());
  ESP_ERROR_CHECK(esp_wifi_set_ps(WIFI_PS_NONE)); // lowest latency: the radio never sleeps while flying
  ESP_ERROR_CHECK(esp_wifi_set_channel(HD_RADIO_CHANNEL, WIFI_SECOND_CHAN_NONE));
  ESP_ERROR_CHECK(esp_now_init());
  ESP_ERROR_CHECK(esp_now_set_pmk(PMK));
  ESP_ERROR_CHECK(esp_now_register_recv_cb(on_recv));
  ESP_ERROR_CHECK(add_peer(BCAST, NULL));

  nvs_handle_t h;
  if (nvs_open("hd_radio", NVS_READONLY, &h) == ESP_OK) {
    uint8_t lmk[16];
    size_t n1 = 6, n2 = 16;
    if (nvs_get_blob(h, "peer", s_peer, &n1) == ESP_OK && nvs_get_blob(h, "lmk", lmk, &n2) == ESP_OK) {
      s_has_peer = add_peer(s_peer, lmk) == ESP_OK;
      ESP_LOGI(TAG, "paired with " MACSTR, MAC2STR(s_peer));
    }
    nvs_close(h);
  }
  if (!s_has_peer) ESP_LOGW(TAG, "not paired");
  return ESP_OK;
}

bool hd_radio_has_peer(void) { return s_has_peer; }
void hd_radio_peer(uint8_t mac[6]) { memcpy(mac, s_peer, 6); }
void hd_radio_own_mac(uint8_t mac[6]) { esp_wifi_get_mac(WIFI_IF_STA, mac); }

esp_err_t hd_radio_send(const uint8_t *data, int len) {
  if (!s_has_peer) return ESP_ERR_INVALID_STATE;
  return esp_now_send(s_peer, data, len);
}

esp_err_t hd_radio_broadcast(const uint8_t *data, int len) { return esp_now_send(BCAST, data, len); }

esp_err_t hd_radio_send_plain(const uint8_t mac[6], const uint8_t *data, int len) {
  esp_err_t e = add_peer(mac, NULL);
  if (e != ESP_OK) return e;
  return esp_now_send(mac, data, len);
}

esp_err_t hd_radio_set_peer(const uint8_t mac[6], const uint8_t lmk[16]) {
  nvs_handle_t h;
  ESP_ERROR_CHECK(nvs_open("hd_radio", NVS_READWRITE, &h));
  nvs_set_blob(h, "peer", mac, 6);
  nvs_set_blob(h, "lmk", lmk, 16);
  nvs_commit(h);
  nvs_close(h);
  memcpy(s_peer, mac, 6);
  s_has_peer = add_peer(mac, lmk) == ESP_OK;
  ESP_LOGI(TAG, "paired with " MACSTR, MAC2STR(mac));
  return s_has_peer ? ESP_OK : ESP_FAIL;
}
