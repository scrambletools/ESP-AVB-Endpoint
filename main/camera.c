/*
 * Copyright 2026 Scramble Tools
 * License: MIT
 *
 * MIPI CSI camera bring-up (EXAMPLE_CAMERA).
 *
 * esp_video finds the sensor over SCCB and runs it through the P4's ISP;
 * /dev/video0 then gives frames V4L2-style. This captures continuously
 * into memory-mapped buffers and logs, every CAMERA_REPORT_S seconds, the
 * frames received, the frame rate, the frame size and a coarse level (the
 * mean of bytes sampled across the frame), so a covered or dark sensor
 * shows up. The frames are not used yet; encoding and the AVB video
 * stream build on this.
 */
#include "camera.h"

#include <fcntl.h>
#include <inttypes.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <unistd.h>

#include "esp_log.h"
#include "esp_timer.h"
#include "esp_video_device.h"
#include "esp_video_init.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "linux/videodev2.h"
#include "sdkconfig.h"

#define CAMERA_BUFFERS 3
#define CAMERA_REPORT_S 5
#define CAMERA_LEVEL_SAMPLES 256

static const char *TAG = "camera";

static void fourcc(uint32_t format, char out[5]) {
  for (int i = 0; i < 4; i++)
    out[i] = (char)((format >> (8 * i)) & 0xff);
  out[4] = 0;
}

static unsigned level_of(const uint8_t *frame, uint32_t length) {
  if (!length)
    return 0;
  uint32_t sum = 0;
  for (uint32_t i = 0; i < CAMERA_LEVEL_SAMPLES; i++)
    sum += frame[(uint64_t)i * length / CAMERA_LEVEL_SAMPLES];
  return sum / CAMERA_LEVEL_SAMPLES;
}

static void camera_task(void *arg) {
  (void)arg;
  int fd = open(ESP_VIDEO_MIPI_CSI_DEVICE_NAME, O_RDONLY);
  if (fd < 0) {
    ESP_LOGE(TAG, "CAMERA,open %s failed", ESP_VIDEO_MIPI_CSI_DEVICE_NAME);
    vTaskDelete(NULL);
  }
  struct v4l2_capability capability = {0};
  if (ioctl(fd, VIDIOC_QUERYCAP, &capability) == 0)
    ESP_LOGI(TAG, "CAMERA,device %s, driver %s", (const char *)capability.card,
             (const char *)capability.driver);

  struct v4l2_format format = {.type = V4L2_BUF_TYPE_VIDEO_CAPTURE};
  if (ioctl(fd, VIDIOC_G_FMT, &format) != 0) {
    ESP_LOGE(TAG, "CAMERA,no format");
    goto fail;
  }
  /* The ISP turns the sensor's RAW into YUV 4:2:0, the H.264 encoder's
   * input; keep the sensor's size. */
  format.fmt.pix.pixelformat = V4L2_PIX_FMT_YUV420;
  if (ioctl(fd, VIDIOC_S_FMT, &format) != 0) {
    ESP_LOGW(TAG, "CAMERA,YUV 4:2:0 refused; keeping the default format");
    ioctl(fd, VIDIOC_G_FMT, &format);
  }
  char name[5];
  fourcc(format.fmt.pix.pixelformat, name);
  ESP_LOGI(TAG, "CAMERA,format %" PRIu32 "x%" PRIu32 " %s", format.fmt.pix.width,
           format.fmt.pix.height, name);

  struct v4l2_requestbuffers request = {.count = CAMERA_BUFFERS,
                                        .type = V4L2_BUF_TYPE_VIDEO_CAPTURE,
                                        .memory = V4L2_MEMORY_MMAP};
  if (ioctl(fd, VIDIOC_REQBUFS, &request) != 0) {
    ESP_LOGE(TAG, "CAMERA,no buffers");
    goto fail;
  }
  uint8_t *buffers[CAMERA_BUFFERS] = {0};
  for (int i = 0; i < CAMERA_BUFFERS; i++) {
    struct v4l2_buffer buffer = {.type = V4L2_BUF_TYPE_VIDEO_CAPTURE,
                                 .memory = V4L2_MEMORY_MMAP,
                                 .index = i};
    if (ioctl(fd, VIDIOC_QUERYBUF, &buffer) != 0) {
      ESP_LOGE(TAG, "CAMERA,buffer %d not found", i);
      goto fail;
    }
    buffers[i] = mmap(NULL, buffer.length, PROT_READ | PROT_WRITE, MAP_SHARED,
                      fd, buffer.m.offset);
    if (!buffers[i] || ioctl(fd, VIDIOC_QBUF, &buffer) != 0) {
      ESP_LOGE(TAG, "CAMERA,buffer %d not mapped or queued", i);
      goto fail;
    }
  }
  int type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
  if (ioctl(fd, VIDIOC_STREAMON, &type) != 0) {
    ESP_LOGE(TAG, "CAMERA,stream not started");
    goto fail;
  }
  ESP_LOGI(TAG, "CAMERA,streaming into %d buffers", CAMERA_BUFFERS);

  uint32_t frames = 0, total = 0, window_frames = 0, errors = 0;
  uint64_t window_bytes = 0;
  unsigned level = 0;
  int64_t window_start = esp_timer_get_time();
  for (;;) {
    struct v4l2_buffer buffer = {.type = V4L2_BUF_TYPE_VIDEO_CAPTURE,
                                 .memory = V4L2_MEMORY_MMAP};
    if (ioctl(fd, VIDIOC_DQBUF, &buffer) != 0) {
      errors++;
      vTaskDelay(pdMS_TO_TICKS(10));
      continue;
    }
    if (buffer.flags & V4L2_BUF_FLAG_DONE) {
      frames++;
      window_frames++;
      window_bytes += buffer.bytesused;
      if (buffer.index < CAMERA_BUFFERS && window_frames == 1)
        level = level_of(buffers[buffer.index], buffer.bytesused);
    }
    if (ioctl(fd, VIDIOC_QBUF, &buffer) != 0)
      errors++;
    int64_t now = esp_timer_get_time();
    if (now - window_start >= CAMERA_REPORT_S * 1000000LL) {
      total += window_frames;
      uint32_t tenths = (uint32_t)(window_frames * 10000000LL / (now - window_start));
      ESP_LOGI(TAG,
               "CAMERA,frames %" PRIu32 ",%" PRIu32 ".%" PRIu32 " fps,%" PRIu32
               " bytes a frame,level %u,errors %" PRIu32,
               total, tenths / 10, tenths % 10,
               window_frames ? (uint32_t)(window_bytes / window_frames) : 0, level,
               errors);
      window_frames = 0;
      window_bytes = 0;
      window_start = now;
    }
  }

fail:
  close(fd);
  vTaskDelete(NULL);
}

esp_err_t camera_start(void) {
  static const esp_video_init_csi_config_t csi = {
      .sccb_config =
          {
              .init_sccb = true,
              .i2c_config =
                  {
                      .port = CONFIG_EXAMPLE_CAMERA_SCCB_PORT,
                      .scl_pin = CONFIG_EXAMPLE_CAMERA_SCCB_SCL,
                      .sda_pin = CONFIG_EXAMPLE_CAMERA_SCCB_SDA,
                  },
              .freq = 100000,
          },
      .reset_pin = CONFIG_EXAMPLE_CAMERA_RESET_PIN,
      .pwdn_pin = CONFIG_EXAMPLE_CAMERA_PWDN_PIN,
  };
  static const esp_video_init_config_t config = {.csi = &csi};
  esp_err_t err = esp_video_init(&config);
  if (err != ESP_OK) {
    ESP_LOGE(TAG, "CAMERA,no sensor found (SCCB port %d, SCL %d, SDA %d): %s",
             CONFIG_EXAMPLE_CAMERA_SCCB_PORT, CONFIG_EXAMPLE_CAMERA_SCCB_SCL,
             CONFIG_EXAMPLE_CAMERA_SCCB_SDA, esp_err_to_name(err));
    return err;
  }
  /* Core 0 at a low priority: the AVB talker's busy-waiting task holds
   * core 1 while a stream plays. */
  if (xTaskCreatePinnedToCore(camera_task, "camera", 4096, NULL, 2, NULL, 0) !=
      pdPASS)
    return ESP_ERR_NO_MEM;
  return ESP_OK;
}
