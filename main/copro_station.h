/*
 * Copyright 2026 Scramble Tools
 * License: MIT
 */
#pragma once

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Starts the Wi-Fi coprocessor's standby station
 * (CONFIG_EXAMPLE_WIFI_COPROCESSOR_STATION): it joins
 * CONFIG_EXAMPLE_AVB_WIFI_SSID with the second address of the board's run
 * and rejoins whenever it drops. Returns at once; does nothing when the
 * coprocessor isn't up. */
void copro_station_start(void);

/* True while the standby station is associated. */
bool copro_station_associated(void);

#ifdef __cplusplus
}
#endif
