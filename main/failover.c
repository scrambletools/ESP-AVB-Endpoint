/*
 * Copyright 2026 Scramble Tools
 * License: MIT
 *
 * Wired-to-Wi-Fi failover (see failover.h): the time plane. Each Wi-Fi
 * time measurement, already on this PTP clock through the clock link,
 * goes to esp_ptp's external time source. In standby it steers the clock
 * only while the wired source is lost; the test cycle alternates shadow
 * and forced so the forced periods show, against wired gPTP, how well
 * the Wi-Fi time alone holds the clock.
 */
#include "failover.h"

#include <hosted_avb_wifi_time.h>

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "ptp_external.h"
#include "sdkconfig.h"

#define TEST_SHADOW_S 120
#define TEST_FORCED_S 300

static const char *TAG = "failover";

static void on_wifi_time(const hosted_avb_wifi_time_sample_t *sample,
                         void *context) {
  ptp_external_sample_t external = {
      .local_ns = sample->host_ns,
      .reference_ns = sample->reference_ns,
      .received_us = sample->received_us,
  };
  ptpd_external_observe(&external);
}

#if CONFIG_EXAMPLE_WIFI_FAILOVER_TEST_CYCLE
static void test_cycle_task(void *arg) {
  for (unsigned cycle = 1;; cycle++) {
    ptpd_external_set_mode(PTP_EXTERNAL_SHADOW);
    ESP_LOGW(TAG, "FAILOVERTEST,%u,shadow for %d s", cycle, TEST_SHADOW_S);
    vTaskDelay(pdMS_TO_TICKS(TEST_SHADOW_S * 1000));
    ptpd_external_set_mode(PTP_EXTERNAL_FORCED);
    ESP_LOGW(TAG, "FAILOVERTEST,%u,Wi-Fi time steers the clock for %d s",
             cycle, TEST_FORCED_S);
    vTaskDelay(pdMS_TO_TICKS(TEST_FORCED_S * 1000));
  }
}
#endif

void failover_start(void) {
  hosted_avb_wifi_time_set_callback(on_wifi_time, NULL);
#if CONFIG_EXAMPLE_WIFI_FAILOVER_SHADOW
  ptpd_external_set_mode(PTP_EXTERNAL_SHADOW);
  ESP_LOGI(TAG, "Wi-Fi time in shadow: measured, never steering");
#elif CONFIG_EXAMPLE_WIFI_FAILOVER_TEST_CYCLE
  if (xTaskCreate(test_cycle_task, "failover_test", 2560, NULL, 2, NULL) !=
      pdPASS)
    ESP_LOGE(TAG, "No test task");
#else
  ptpd_external_set_mode(PTP_EXTERNAL_STANDBY);
  ESP_LOGI(TAG, "Wi-Fi time on standby for a lost wired source");
#endif
}
