/*
 * Copyright 2026 Scramble Tools
 * License: MIT
 *
 * The Wi-Fi coprocessor's standby station. On a board whose Wi-Fi is an
 * ESP-Hosted coprocessor, the endpoint keeps Ethernet as its link and has
 * the coprocessor join the bridge's access point as a station, ready for
 * wired-to-wireless failover. The esp_wifi calls here run on the
 * coprocessor through esp-hosted. The station carries no traffic yet.
 */
#include "copro_station.h"

#include <string.h>

#include "esp_avb.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "sdkconfig.h"

#define REJOIN_DELAY_MS 2000
#define REPORT_PERIOD_MS 60000

static const char *TAG = "copro_sta";
static volatile bool s_associated;
static uint8_t s_station_mac[6];
static TaskHandle_t s_task;

static void on_wifi_event(void *arg, esp_event_base_t base, int32_t id,
                          void *data) {
  switch (id) {
  case WIFI_EVENT_STA_START:
    esp_wifi_connect();
    break;
  case WIFI_EVENT_STA_CONNECTED: {
    const wifi_event_sta_connected_t *event = data;
    s_associated = true;
#if CONFIG_ESP_AVB_WIFI_FAILOVER
    esp_avb_failover_set_station(true, s_station_mac);
#endif
    ESP_LOGW(TAG, "Joined '%.*s' (BSSID %02x:%02x:%02x:%02x:%02x:%02x, "
                  "channel %u, AID %u)",
             event->ssid_len, (const char *)event->ssid, event->bssid[0],
             event->bssid[1], event->bssid[2], event->bssid[3],
             event->bssid[4], event->bssid[5], event->channel, event->aid);
    break;
  }
  case WIFI_EVENT_STA_DISCONNECTED: {
    const wifi_event_sta_disconnected_t *event = data;
    if (s_associated)
      ESP_LOGW(TAG, "Left the access point (reason %u)", event->reason);
    s_associated = false;
#if CONFIG_ESP_AVB_WIFI_FAILOVER
    esp_avb_failover_set_station(false, NULL);
#endif
    if (s_task)
      xTaskNotifyGive(s_task); /* rejoin from the task, after a pause */
    break;
  }
  default:
    break;
  }
}

/* Rejoins after a drop, and reports the link now and then. Runs at low
 * priority: every call here is an RPC to the coprocessor. */
static void station_task(void *arg) {
  for (;;) {
    if (ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(REPORT_PERIOD_MS)) > 0) {
      vTaskDelay(pdMS_TO_TICKS(REJOIN_DELAY_MS));
      if (!s_associated)
        esp_wifi_connect();
      continue;
    }
    wifi_ap_record_t ap;
    if (s_associated && esp_wifi_sta_get_ap_info(&ap) == ESP_OK)
      ESP_LOGI(TAG, "Standby link: RSSI %d dBm, channel %u", ap.rssi,
               ap.primary);
  }
}

static bool step(esp_err_t err, const char *what) {
  if (err != ESP_OK)
    ESP_LOGE(TAG, "%s: %s; no standby station", what, esp_err_to_name(err));
  return err == ESP_OK;
}

void copro_station_start(void) {
#if CONFIG_ESP_AVB_WIFI_FAILOVER
  /* esp-hosted delivers the station's frames only to a netif with the
   * default station key; esp_avb takes them from there. Layer 2 only: no
   * address, no DHCP. */
  esp_netif_inherent_config_t netif = ESP_NETIF_INHERENT_DEFAULT_WIFI_STA();
  netif.flags = ESP_NETIF_FLAG_AUTOUP;
  netif.ip_info = NULL;
  netif.if_key = "WIFI_STA_DEF";
  netif.if_desc = "sta0";
  if (!esp_netif_create_wifi(WIFI_IF_STA, &netif))
    ESP_LOGE(TAG, "No station netif; its frames are dropped");
  else
    step(esp_wifi_set_default_wifi_sta_handlers(),
         "esp_wifi_set_default_wifi_sta_handlers");
#else
  /* No network interface takes the station's frames, so esp-hosted
   * drops each one, with a warning per frame that would flood the log. */
  esp_log_level_set("eh_rx_guard", ESP_LOG_ERROR);
#endif
  wifi_init_config_t init = WIFI_INIT_CONFIG_DEFAULT();
  if (!step(esp_wifi_init(&init), "esp_wifi_init"))
    return; /* the coprocessor isn't up: Ethernet only */
  step(esp_wifi_set_storage(WIFI_STORAGE_RAM), "esp_wifi_set_storage");
  /* Power save off, as on the native station: beacon timing and FTM
   * degrade with it on. */
  step(esp_wifi_set_ps(WIFI_PS_NONE), "esp_wifi_set_ps");
  if (!step(esp_wifi_set_mode(WIFI_MODE_STA), "esp_wifi_set_mode"))
    return;

  /* The station takes the second address of the board's run (the
   * registry's wifi_sta), applied before the station starts. */
  uint8_t mac[6];
  if (avb_registry_base_mac(mac)) {
    mac[5] += 1;
    memcpy(s_station_mac, mac, sizeof(s_station_mac));
    if (step(esp_wifi_set_mac(WIFI_IF_STA, mac), "esp_wifi_set_mac"))
      ESP_LOGI(TAG, "Station MAC %02x:%02x:%02x:%02x:%02x:%02x", mac[0],
               mac[1], mac[2], mac[3], mac[4], mac[5]);
  }

  wifi_config_t config = {0};
  strlcpy((char *)config.sta.ssid, CONFIG_EXAMPLE_AVB_WIFI_SSID,
          sizeof(config.sta.ssid));
  strlcpy((char *)config.sta.password, CONFIG_EXAMPLE_AVB_WIFI_PASSWORD,
          sizeof(config.sta.password));
  config.sta.threshold.authmode = WIFI_AUTH_OPEN;
  if (config.sta.password[0] != '\0') {
    config.sta.threshold.authmode = WIFI_AUTH_WPA2_PSK;
    config.sta.sae_pwe_h2e = WPA3_SAE_PWE_BOTH;
  }
  if (!step(esp_wifi_set_config(WIFI_IF_STA, &config), "esp_wifi_set_config"))
    return;

  if (xTaskCreate(station_task, "copro_sta", 3072, NULL, 2, &s_task) !=
      pdPASS) {
    ESP_LOGE(TAG, "No task; no standby station");
    return;
  }
  if (!step(esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID,
                                       on_wifi_event, NULL),
            "esp_event_handler_register"))
    return;
  if (step(esp_wifi_start(), "esp_wifi_start"))
    ESP_LOGI(TAG, "Joining '%s' as the standby station",
             CONFIG_EXAMPLE_AVB_WIFI_SSID);
}

bool copro_station_associated(void) { return s_associated; }
