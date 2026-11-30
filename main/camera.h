/*
 * Copyright 2026 Scramble Tools
 * License: MIT
 *
 * MIPI CSI camera (EXAMPLE_CAMERA): the sensor through esp_video and the
 * P4's ISP, the first step toward video over AVB.
 */
#pragma once

#include "esp_err.h"

/* Finds the sensor over SCCB, starts capture and a task that logs the
 * frame rate and level every few seconds ("CAMERA," lines). */
esp_err_t camera_start(void);
