/*
 * Copyright 2026 Scramble Tools
 * License: MIT
 *
 * Wired-to-Wi-Fi failover for a board with a Wi-Fi coprocessor
 * (CONFIG_EXAMPLE_WIFI_FAILOVER). So far the time plane: the
 * coprocessor station's FTM time feeds esp_ptp's external time source,
 * which keeps the PTP clock on gPTP while the wired source is lost.
 */
#pragma once

void failover_start(void);
