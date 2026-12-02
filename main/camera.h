/*
 * Copyright 2026 Scramble Tools
 * License: MIT
 *
 * MIPI CSI camera (EXAMPLE_CAMERA): the sensor through esp_video and the
 * P4's ISP, the first step toward video over AVB.
 */
#pragma once

#include "esp_err.h"
#include "sdkconfig.h"

/* Finds the sensor over SCCB, starts capture and a task that logs the
 * frame rate and level every few seconds ("CAMERA," lines). */
esp_err_t camera_start(void);

#if CONFIG_ESP_AVB_VIDEO &&                                                    \
    (CONFIG_EXAMPLE_CAMERA_ENCODE_MJPEG || CONFIG_EXAMPLE_CAMERA_ENCODE_H264)
/* The encoded frames go out as esp_avb's video stream (Stream Output 2),
 * MJPEG or H.264 at any of the sensor's modes as a controller picks. */
#define CAMERA_VIDEO_STREAM 1
/* Registers the camera as esp_avb's video source; before avb_start. */
esp_err_t camera_video_register(void);
#endif
