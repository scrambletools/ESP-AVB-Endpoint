/*
 * Copyright 2026 Scramble Tools
 * License: MIT
 *
 * Wired-to-Wi-Fi failover (see failover.h).
 *
 * Time: each Wi-Fi time measurement, already on this PTP clock through the
 * clock link, goes to esp_ptp's external time source. In standby it
 * steers the clock only while the wired source is lost.
 *
 * Control traffic: wired is preferred. When the Ethernet link drops and
 * the coprocessor station is associated, esp_avb sends and receives the
 * entity's control traffic through the station. When the link is back
 * and wired gPTP has been good for the hold-off, it moves back. esp_avb
 * restarts the streams over the new path on each switch.
 *
 * Tests: the test cycle alternates measuring and Wi-Fi steering with
 * wired up; the link test powers the Ethernet PHY down for a while every
 * cycle, a real link loss at both ends, and lets the failover act.
 */
#include "failover.h"

#include <hosted_avb_clock_link.h>
#include <hosted_avb_wifi_time.h>
#include <inttypes.h>

#include "copro_station.h"
#include "esp_avb.h"
#include "esp_log.h"
#include "esp_ptp.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "ptp_external.h"
#include "sdkconfig.h"

/* A lost link is acted on within the debounce plus a poll: the switch
 * withdraws the stream from its listeners about 1 s after the link goes,
 * and the declaration over Wi-Fi must reach it first, or the listeners
 * reserve again and the stream stops 0.8 s longer. */
#define POLL_MS 50
#define LINK_LOSS_DEBOUNCE_US (300 * 1000LL)
/* Wired gPTP lost with the link still up (a switch that stopped
 * forwarding time, say), after it had been good since the link came up. */
#define WIRED_LOSS_US (5 * 1000 * 1000LL)
#define HOLD_OFF_US (CONFIG_EXAMPLE_WIFI_FAILOVER_HOLD_OFF_S * 1000000LL)
/* Wired gPTP drops for a moment every 3 s for about a minute after the
 * link returns. Polled every 50 ms, each drop restarted the fail-back
 * hold-off (back after 77 s, not 15) and the standby cadence, so a drop
 * counts only once it has lasted this long. */
#define WIRED_DIP_US (1000 * 1000LL)
#define TEST_WIRED_S 120
#define TEST_AWAY_S 300

static const char *TAG = "failover";
static esp_eth_handle_t s_eth;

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
    esp_avb_failover_use_wifi(false);
    ESP_LOGW(TAG, "FAILOVERTEST,%u,wired for %d s", cycle, TEST_WIRED_S);
    vTaskDelay(pdMS_TO_TICKS(TEST_WIRED_S * 1000));
    ptpd_external_set_mode(PTP_EXTERNAL_FORCED);
    esp_avb_failover_use_wifi(true);
    ESP_LOGW(TAG, "FAILOVERTEST,%u,on Wi-Fi (time and control) for %d s",
             cycle, TEST_AWAY_S);
    vTaskDelay(pdMS_TO_TICKS(TEST_AWAY_S * 1000));
  }
}
#else
/* Wired gPTP good: link up, the wired source selected and valid (not the
 * Wi-Fi-held one), and the port asCapable. */
static bool wired_good(void) {
  if (!ptpd_port_link_up(0))
    return false;
  struct ptpd_status_s status;
  /* While Wi-Fi time holds the clock, status reports the last source
   * as valid; that is not wired gPTP. */
  return ptpd_status(0, &status) == 0 && status.clock_source_valid &&
         status.as_capable && !status.external_holding;
}

/* The coprocessor's Wi-Fi time sessions: the standby cadence while wired
 * gPTP is good and control is on Ethernet, the engine's default otherwise.
 * Sent on every change and again every CADENCE_RESEND_US, so a coprocessor
 * that restarted (back at its default) gets it too. */
#define CADENCE_RESEND_US (10 * 1000 * 1000LL)
/* Standby only after wired gPTP has been good this long: a blip of a few
 * seconds otherwise flipped the cadence back and forth. */
#define CADENCE_STANDBY_AFTER_US (10 * 1000 * 1000LL)
static void update_cadence(bool wired_holds, int64_t now) {
  static int requested = -1;
  static int64_t sent_at, holds_since;
  if (!wired_holds)
    holds_since = 0;
  else if (!holds_since)
    holds_since = now;
  bool standby = holds_since && now - holds_since >= CADENCE_STANDBY_AFTER_US;
  int cadence = standby ? CONFIG_EXAMPLE_WIFI_FAILOVER_STANDBY_CADENCE_MS : 0;
  if (cadence == requested && now - sent_at < CADENCE_RESEND_US)
    return;
  if (hosted_avb_wifi_time_set_cadence((uint16_t)cadence) != ESP_OK)
    return;
  if (cadence != requested)
    ESP_LOGI(TAG, "FAILOVER,Wi-Fi time sessions %s", standby ? "at standby cadence"
                                                             : "every 125 ms");
  requested = cadence;
  sent_at = now;
}

#if CONFIG_HOSTED_AVB_CLOCK_LINK
/* The coprocessor stopped answering the host (seen: under a stream to the
 * station its Wi-Fi receive path wedged, and esp-hosted's requests, the
 * clock link and Wi-Fi time all went quiet for good). Only a reset brings
 * it back, which the coprocessor gets as this board boots. Carrying the
 * entity, nothing works without it, so restart at once; as the standby,
 * restart once no stream runs rather than cut the wired audio. */
#define COPRO_QUIET_LIMIT_US (30 * 1000 * 1000LL)

static void copro_watchdog(bool on_wifi) {
  static bool waiting_logged;
  int64_t quiet_us = hosted_avb_clock_link_quiet_us();
  if (quiet_us < COPRO_QUIET_LIMIT_US) {
    waiting_logged = false;
    return;
  }
  if (on_wifi || !esp_avb_busy()) {
    ESP_LOGE(TAG, "FAILOVER,coprocessor silent %" PRId64 " s %s; restarting "
                  "to reset it",
             quiet_us / 1000000,
             on_wifi ? "while it carries the entity" : "with no stream");
    vTaskDelay(pdMS_TO_TICKS(200));
    esp_avb_restart();
  }
  if (!waiting_logged)
    ESP_LOGW(TAG, "FAILOVER,coprocessor silent %" PRId64 " s, no standby; "
                  "restarting once no stream runs",
             quiet_us / 1000000);
  waiting_logged = true;
}
#endif

static void failover_task(void *arg) {
  bool on_wifi = false, no_path_logged = false, seen_good = false;
  int64_t link_down_since = 0, good_since = 0, wired_bad_since = 0;
  int64_t wired_dip_since = 0;
  for (;;) {
    vTaskDelay(pdMS_TO_TICKS(POLL_MS));
    int64_t now = esp_timer_get_time();
    bool link = ptpd_port_link_up(0);
    bool good_now = wired_good();
    if (good_now)
      wired_dip_since = 0;
    else if (!wired_dip_since)
      wired_dip_since = now;
    bool wired_holds = good_now || now - wired_dip_since < WIRED_DIP_US;
    update_cadence(!on_wifi && wired_holds, now);
#if CONFIG_HOSTED_AVB_CLOCK_LINK
    copro_watchdog(on_wifi);
#endif
    if (!on_wifi) {
      const char *reason = NULL;
      int64_t lost_ms = 0;
      if (link) {
        link_down_since = 0;
        /* With the link up, wired gPTP that was good and has been lost
         * for a while is lost too. */
        if (good_now) {
          seen_good = true;
          wired_bad_since = 0;
        } else if (seen_good) {
          if (!wired_bad_since)
            wired_bad_since = now;
          if (now - wired_bad_since >= WIRED_LOSS_US) {
            reason = "wired gPTP lost";
            lost_ms = (now - wired_bad_since) / 1000;
          }
        }
      } else {
        seen_good = false;
        wired_bad_since = 0;
        if (!link_down_since)
          link_down_since = now;
        if (now - link_down_since >= LINK_LOSS_DEBOUNCE_US) {
          reason = "Ethernet link down";
          lost_ms = (now - link_down_since) / 1000;
        }
      }
      if (!reason) {
        no_path_logged = false;
        continue;
      }
      if (!copro_station_associated()) {
        if (!no_path_logged)
          ESP_LOGW(TAG, "FAILOVER,%s and no Wi-Fi station: no path", reason);
        no_path_logged = true;
        continue;
      }
      on_wifi = true;
      good_since = 0;
      esp_avb_failover_use_wifi(true);
      ESP_LOGW(TAG, "FAILOVER,to Wi-Fi (%s %" PRId64 " ms)", reason, lost_ms);
      continue;
    }
    /* On Wi-Fi: back once wired gPTP has held for the hold-off, at a
     * moment it is good. */
    if (!wired_holds) {
      good_since = 0;
      continue;
    }
    if (!good_since) {
      if (!good_now)
        continue;
      good_since = now;
      ESP_LOGI(TAG, "FAILOVER,wired gPTP good again; back in %d s",
               CONFIG_EXAMPLE_WIFI_FAILOVER_HOLD_OFF_S);
    }
    if (now - good_since < HOLD_OFF_US || !good_now)
      continue;
    on_wifi = false;
    link_down_since = 0;
    wired_bad_since = 0;
    seen_good = true;
    esp_avb_failover_use_wifi(false);
    ESP_LOGW(TAG, "FAILOVER,back to Ethernet");
  }
}
#endif

#if CONFIG_EXAMPLE_WIFI_FAILOVER_TEST_LINK
#define PHY_BMCR 0
#define BMCR_POWER_DOWN (1U << 11)
#define BMCR_RESTART_AUTONEG (1U << 9)
#define BMCR_AUTONEG (1U << 12)

static void set_phy_power(bool on) {
  uint32_t value = 0;
  esp_eth_phy_reg_rw_data_t reg = {.reg_addr = PHY_BMCR, .reg_value_p = &value};
  if (esp_eth_ioctl(s_eth, ETH_CMD_READ_PHY_REG, &reg) != ESP_OK) {
    ESP_LOGE(TAG, "PHY read failed");
    return;
  }
  value = on ? (value & ~BMCR_POWER_DOWN) |
                   ((value & BMCR_AUTONEG) ? BMCR_RESTART_AUTONEG : 0)
             : value | BMCR_POWER_DOWN;
  if (esp_eth_ioctl(s_eth, ETH_CMD_WRITE_PHY_REG, &reg) != ESP_OK)
    ESP_LOGE(TAG, "PHY write failed");
}

/* Powers the Ethernet PHY down for a while every cycle: the link drops
 * at both ends, as with a pulled cable, and the failover acts. */
static void test_link_task(void *arg) {
  for (unsigned cycle = 1;; cycle++) {
    ESP_LOGW(TAG, "FAILOVERTEST,%u,wired for %d s", cycle, TEST_WIRED_S);
    vTaskDelay(pdMS_TO_TICKS(TEST_WIRED_S * 1000));
    ESP_LOGW(TAG, "FAILOVERTEST,%u,Ethernet PHY off for %d s", cycle,
             TEST_AWAY_S);
    set_phy_power(false);
    vTaskDelay(pdMS_TO_TICKS(TEST_AWAY_S * 1000));
    set_phy_power(true);
    ESP_LOGW(TAG, "FAILOVERTEST,%u,Ethernet PHY on", cycle);
  }
}
#endif

void failover_start(esp_eth_handle_t eth) {
  s_eth = eth;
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
  /* Core 0: unpinned, a low priority task sits behind a talker's
   * busy-waiting task on core 1 while a stream plays. */
  if (xTaskCreatePinnedToCore(failover_task, "failover", 3072, NULL, 3, NULL,
                              0) != pdPASS) {
    ESP_LOGE(TAG, "No failover task");
    return;
  }
  ESP_LOGI(TAG, "Failover armed: Wi-Fi takes over when Ethernet drops, "
                "back %d s after wired gPTP is good",
           CONFIG_EXAMPLE_WIFI_FAILOVER_HOLD_OFF_S);
#if CONFIG_EXAMPLE_WIFI_FAILOVER_TEST_LINK
  if (xTaskCreate(test_link_task, "failover_link", 2560, NULL, 2, NULL) !=
      pdPASS)
    ESP_LOGE(TAG, "No link test task");
#endif
#endif
}
