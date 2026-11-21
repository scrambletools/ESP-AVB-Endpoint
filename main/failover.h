/*
 * Copyright 2026 Scramble Tools
 * License: MIT
 *
 * Wired-to-Wi-Fi failover for a board with a Wi-Fi coprocessor
 * (CONFIG_EXAMPLE_WIFI_FAILOVER). The coprocessor station's FTM time
 * keeps the PTP clock on gPTP while the wired source is lost, and the
 * entity's control traffic moves to the station while Ethernet is down.
 * Streams are not moved yet.
 */
#pragma once

#include "esp_eth.h"

/* eth: the Ethernet driver, for the link test's PHY power-down. */
void failover_start(esp_eth_handle_t eth);
