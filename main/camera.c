/*
 * Copyright 2026 Scramble Tools
 * License: MIT
 *
 * MIPI CSI camera (EXAMPLE_CAMERA).
 *
 * esp_video finds the sensor over SCCB and runs it through the P4's ISP;
 * /dev/video0 then gives YUV 4:2:0 frames V4L2-style, captured into
 * memory-mapped PSRAM buffers. With an encoder selected, each frame goes
 * straight from its capture buffer into the hardware H.264 encoder
 * (/dev/video11) or JPEG encoder (/dev/video10), no copy, and the
 * encoded frame is handed to camera_encoded(). Every CAMERA_REPORT_S
 * seconds a CAMERA line logs the frame rate, frame sizes, bitrate and
 * encode time; for H.264 it also names the NAL units of the first frames,
 * to show SPS and PPS ahead of each IDR.
 */
#include "camera.h"

#include <fcntl.h>
#include <inttypes.h>
#include <stdatomic.h>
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
#define CAMERA_NAL_REPORT_FRAMES 3

#if CONFIG_EXAMPLE_CAMERA_ENCODE_H264
#define ENCODER_DEVICE ESP_VIDEO_H264_DEVICE_NAME
#define ENCODER_FORMAT V4L2_PIX_FMT_H264
#define ENCODER_NAME "H.264"
#elif CONFIG_EXAMPLE_CAMERA_ENCODE_MJPEG
#define ENCODER_DEVICE ESP_VIDEO_JPEG_DEVICE_NAME
#define ENCODER_FORMAT V4L2_PIX_FMT_JPEG
#define ENCODER_NAME "MJPEG"
#endif

#if CAMERA_VIDEO_STREAM
#include "esp_avb.h"

/* esp_avb needs the frame size and rate before the camera starts: the
 * sensor mode's. The encode allowance (capture to push) sets the
 * presentation time with one frame interval to send and the max transit
 * time (2 ms in Class A). */
#if CONFIG_CAMERA_OV5647_MIPI_DEFAULT_FMT_RAW10_1920X1080_30FPS
#define CAMERA_VIDEO_WIDTH 1920
#define CAMERA_VIDEO_HEIGHT 1080
#define CAMERA_VIDEO_FPS 30
#if CONFIG_EXAMPLE_CAMERA_ENCODE_H264
/* 35.5 ms an encode (about 27 fps): capture + 75 ms. */
#define CAMERA_VIDEO_LATENCY_US 40000
#else
/* 21-23 ms an encode while streaming, 26 ms at most: capture + 60 ms. */
#define CAMERA_VIDEO_LATENCY_US 24667
#endif
#elif CONFIG_CAMERA_OV5647_MIPI_DEFAULT_FMT_RAW10_1280X960_BINNING_45FPS
#define CAMERA_VIDEO_WIDTH 1280
#define CAMERA_VIDEO_HEIGHT 960
#define CAMERA_VIDEO_FPS 45
#if CONFIG_EXAMPLE_CAMERA_ENCODE_H264
/* 21 ms an encode, with room to send a ~300 KB spike: capture + 59 ms. */
#define CAMERA_VIDEO_LATENCY_US 35000
#else
/* About 13 ms an encode by pixel count: capture + 40 ms. */
#define CAMERA_VIDEO_LATENCY_US 16000
#endif
#else
#error "The video stream needs this camera mode's size and rate"
#endif
#if CONFIG_EXAMPLE_CAMERA_ENCODE_H264
#define CAMERA_VIDEO_CODEC ESP_AVB_VIDEO_CODEC_H264
#else
#define CAMERA_VIDEO_CODEC ESP_AVB_VIDEO_CODEC_MJPEG
/* MJPEG frames are sized to the stream's reservation (rate control). */
#define CAMERA_RATE_CONTROL 1
#endif
#endif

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

/* Per report window. */
typedef struct {
  uint32_t frames;
  uint64_t bytes;
  uint32_t max_bytes;
  uint32_t key_frames;
  int64_t encode_us;
  int64_t max_encode_us;
} camera_window_t;

static camera_window_t s_window;
static uint32_t s_encoded_total;

#if CAMERA_VIDEO_STREAM
/* Frames handed to esp_avb per report window: queued, refused while the
 * stream is not streaming, and dropped (queue full or not carried). */
typedef struct {
  uint32_t queued;
  uint32_t not_streaming;
  uint32_t dropped;
  uint32_t forced_idrs;
} camera_video_window_t;

static camera_video_window_t s_video_window;

#if CONFIG_EXAMPLE_CAMERA_ENCODE_H264
/* esp_avb asks for a key frame after it drops one: the decoder's
 * references are broken until the next IDR. The encoder has no force-IDR
 * control, so its I-frame period drops to 1 until an IDR comes out. */
#define CAMERA_FORCE_IDR 1
static atomic_bool s_want_idr;
static bool s_forcing_idr; /* camera task */

static void camera_want_keyframe(void *context) {
  (void)context;
  atomic_store(&s_want_idr, true);
}
#endif

esp_err_t camera_video_register(void) {
  static const esp_avb_video_source_t source = {
      .codecs = ESP_AVB_VIDEO_CODEC_BIT(CAMERA_VIDEO_CODEC),
      .codec = CAMERA_VIDEO_CODEC,
      .width = CAMERA_VIDEO_WIDTH,
      .height = CAMERA_VIDEO_HEIGHT,
      .mjpeg_type = 1, /* MJPEG: the encoder is set to 4:2:0 */
      .frame_interval_us = 1000000 / CAMERA_VIDEO_FPS,
      .latency_us = CAMERA_VIDEO_LATENCY_US,
#if CAMERA_FORCE_IDR
      .want_keyframe = camera_want_keyframe,
#endif
  };
  return esp_avb_video_register(&source);
}
#endif

#ifdef ENCODER_DEVICE
#if CONFIG_EXAMPLE_CAMERA_ENCODE_H264
/* H.264 Annex B: true for an IDR access unit; names its NAL units into
 * names (types 7 SPS, 8 PPS, 5 IDR, 1 slice, 6 SEI) for the first
 * frames. */
static bool h264_scan(const uint8_t *data, uint32_t length, char *names,
                      size_t size) {
  bool idr = false;
  size_t used = 0;
  names[0] = 0;
  for (uint32_t i = 0; i + 3 < length; i++) {
    if (data[i] || data[i + 1] || data[i + 2] != 1)
      continue;
    uint8_t type = data[i + 3] & 0x1f;
    if (type == 5)
      idr = true;
    if (used + 4 < size)
      used += snprintf(names + used, size - used, "%s%u", used ? "," : "", type);
    i += 3;
  }
  return idr;
}
#endif

#if CONFIG_EXAMPLE_CAMERA_ENCODE_MJPEG
/* RFC 2435 carries a JPEG's scan with its quantization tables but assumes
 * the standard Huffman tables (ITU T.81 Annex K) and gives the type from
 * the sampling, so log what the encoder writes: the markers in order, each
 * DQT's precision and id, SOF0's size and sampling factors, whether each
 * DHT has the standard code-length counts, and any restart interval. */
static void jpeg_probe(const uint8_t *data, uint32_t length) {
  static const uint8_t standard_bits[4][16] = {
      {0, 1, 5, 1, 1, 1, 1, 1, 1, 0, 0, 0, 0, 0, 0, 0},        /* DC luma */
      {0, 3, 1, 1, 1, 1, 1, 1, 1, 1, 1, 0, 0, 0, 0, 0},        /* DC chroma */
      {0, 2, 1, 3, 3, 2, 4, 3, 5, 5, 4, 4, 0, 0, 1, 0x7d},     /* AC luma */
      {0, 2, 1, 2, 4, 4, 3, 4, 7, 5, 4, 4, 0, 1, 2, 0x77},     /* AC chroma */
  };
  char line[192];
  size_t used = 0;
  uint32_t i = 2;
  if (length < 4 || data[0] != 0xff || data[1] != 0xd8) {
    ESP_LOGW(TAG, "CAMERA,JPEG without SOI");
    return;
  }
  while (i + 4 <= length && data[i] == 0xff) {
    uint8_t marker = data[i + 1];
    uint32_t size = ((uint32_t)data[i + 2] << 8) | data[i + 3];
    const uint8_t *body = data + i + 4;
    if (used + 40 < sizeof(line))
      used += snprintf(line + used, sizeof(line) - used, "%s%02X", used ? " " : "", marker);
    if (marker == 0xdb) {
      for (uint32_t j = 0; j + 1 <= size - 2; j += 1 + ((body[j] >> 4) ? 128 : 64))
        ESP_LOGI(TAG, "CAMERA,JPEG DQT precision %u id %u", body[j] >> 4, body[j] & 15);
    } else if (marker == 0xc0) {
      unsigned components = body[5];
      ESP_LOGI(TAG, "CAMERA,JPEG SOF0 %ux%u, %u components", (body[3] << 8) | body[4],
               (body[1] << 8) | body[2], components);
      for (unsigned c = 0; c < components && c < 3; c++)
        ESP_LOGI(TAG, "CAMERA,JPEG component %u sampling %ux%u table %u", body[6 + 3 * c],
                 body[7 + 3 * c] >> 4, body[7 + 3 * c] & 15, body[8 + 3 * c]);
    } else if (marker == 0xc4) {
      for (uint32_t j = 0; j + 17 <= size - 2;) {
        unsigned table_class = body[j] >> 4, id = body[j] & 15, values = 0;
        for (int b = 0; b < 16; b++)
          values += body[j + 1 + b];
        int which = table_class * 2 + (id ? 1 : 0);
        bool standard = which < 4 && memcmp(body + j + 1, standard_bits[which], 16) == 0;
        ESP_LOGI(TAG, "CAMERA,JPEG DHT class %u id %u, %u codes, %s", table_class, id, values,
                 standard ? "standard" : "NOT standard");
        j += 17 + values;
      }
    } else if (marker == 0xdd) {
      ESP_LOGI(TAG, "CAMERA,JPEG DRI restart interval %u", (body[0] << 8) | body[1]);
    } else if (marker == 0xda) {
      break; /* scan data follows */
    }
    i += 2 + size;
  }
  ESP_LOGI(TAG, "CAMERA,JPEG markers %s, header %" PRIu32 " of %" PRIu32 " bytes", line, i, length);
}
#endif

/* The encoded frame: counted for the stats and, with the video stream,
 * handed to esp_avb, which copies it before the encoder's buffer is
 * queued again. capture_us is when the camera frame was dequeued. True
 * for a key frame. */
static bool camera_encoded(const uint8_t *data, uint32_t length,
                           int64_t capture_us, int64_t encode_us) {
  bool key = true;
#if CONFIG_EXAMPLE_CAMERA_ENCODE_MJPEG
  if (s_encoded_total == 1)
    jpeg_probe(data, length);
#endif
#if CONFIG_EXAMPLE_CAMERA_ENCODE_H264
  char names[48];
  key = h264_scan(data, length, names, sizeof(names));
  if (s_encoded_total < CAMERA_NAL_REPORT_FRAMES || (key && s_window.key_frames == 0))
    ESP_LOGI(TAG, "CAMERA,frame %" PRIu32 ",%" PRIu32 " bytes,NAL %s%s",
             s_encoded_total, length, names, key ? " (IDR)" : "");
#endif
#if CAMERA_VIDEO_STREAM
  esp_err_t pushed = esp_avb_video_push(CAMERA_VIDEO_CODEC, data, length, capture_us,
                                        key ? ESP_AVB_VIDEO_FLAG_KEY_FRAME : 0);
  if (pushed == ESP_OK)
    s_video_window.queued++;
  else if (pushed == ESP_ERR_INVALID_STATE)
    s_video_window.not_streaming++;
  else
    s_video_window.dropped++;
#else
  (void)capture_us;
#endif
  s_encoded_total++;
  s_window.frames++;
  s_window.bytes += length;
  if (length > s_window.max_bytes)
    s_window.max_bytes = length;
  if (key)
    s_window.key_frames++;
  s_window.encode_us += encode_us;
  if (encode_us > s_window.max_encode_us)
    s_window.max_encode_us = encode_us;
  return key;
}

typedef struct {
  int fd;
  uint8_t *capture_buffer;
  uint32_t capture_length;
} camera_encoder_t;

static bool encoder_set(int fd, uint32_t id, int32_t value) {
  struct v4l2_ext_control control = {.id = id, .value = value};
  struct v4l2_ext_controls controls = {
      .ctrl_class = V4L2_CTRL_ID2CLASS(id), .count = 1, .controls = &control};
  return ioctl(fd, VIDIOC_S_EXT_CTRLS, &controls) == 0;
}

#if CAMERA_RATE_CONTROL
/* JPEG rate control: keeps frames inside what the video stream's
 * reservation carries in one frame period (esp_avb_video_frame_budget),
 * so a busy scene comes out softer instead of dropped. A frame at
 * CAMERA_RATE_HIGH_PERCENT of the budget or more steps the quality down
 * at once, one step more for each further CAMERA_RATE_STEP_PERCENT.
 * CAMERA_RATE_RAISE_FRAMES frames in a row under CAMERA_RATE_LOW_PERCENT
 * step it back up, never above EXAMPLE_CAMERA_MJPEG_QUALITY. The encoder
 * takes the new quality from the next frame. */
#define CAMERA_RATE_HIGH_PERCENT 90
#define CAMERA_RATE_STEP_PERCENT 5
#define CAMERA_RATE_MAX_STEP 8
#define CAMERA_RATE_LOW_PERCENT 80
#define CAMERA_RATE_RAISE_FRAMES 16
#define CAMERA_RATE_MIN_QUALITY 5

typedef struct {
  int quality;
  uint32_t calm_frames;
  bool set_failed;
  /* Per report window. */
  int lowest_quality;
  uint32_t steps_down, steps_up;
  uint32_t peak_percent;
} camera_rate_t;

static camera_rate_t s_rate = {
    .quality = CONFIG_EXAMPLE_CAMERA_MJPEG_QUALITY,
    .lowest_quality = CONFIG_EXAMPLE_CAMERA_MJPEG_QUALITY,
};

static void camera_rate_control(int fd, uint32_t length) {
  size_t budget = esp_avb_video_frame_budget();
  if (budget == 0)
    return;
  uint32_t percent = (uint32_t)((uint64_t)length * 100 / budget);
  if (percent > s_rate.peak_percent)
    s_rate.peak_percent = percent;
  int quality = s_rate.quality;
  if (percent >= CAMERA_RATE_HIGH_PERCENT) {
    int step = 1 + (int)(percent - CAMERA_RATE_HIGH_PERCENT) / CAMERA_RATE_STEP_PERCENT;
    if (step > CAMERA_RATE_MAX_STEP)
      step = CAMERA_RATE_MAX_STEP;
    quality -= step;
    if (quality < CAMERA_RATE_MIN_QUALITY)
      quality = CAMERA_RATE_MIN_QUALITY;
    s_rate.calm_frames = 0;
  } else if (percent < CAMERA_RATE_LOW_PERCENT) {
    if (++s_rate.calm_frames >= CAMERA_RATE_RAISE_FRAMES) {
      s_rate.calm_frames = 0;
      if (quality < CONFIG_EXAMPLE_CAMERA_MJPEG_QUALITY)
        quality++;
    }
  } else {
    s_rate.calm_frames = 0;
  }
  if (quality == s_rate.quality)
    return;
  if (!encoder_set(fd, V4L2_CID_JPEG_COMPRESSION_QUALITY, quality)) {
    if (!s_rate.set_failed)
      ESP_LOGW(TAG, "CAMERA,JPEG quality %d not set", quality);
    s_rate.set_failed = true;
    return;
  }
  if (quality < s_rate.quality)
    s_rate.steps_down++;
  else
    s_rate.steps_up++;
  s_rate.quality = quality;
  if (quality < s_rate.lowest_quality)
    s_rate.lowest_quality = quality;
}
#endif

static bool encoder_open(camera_encoder_t *encoder, uint32_t width,
                         uint32_t height) {
  encoder->fd = open(ENCODER_DEVICE, O_RDONLY);
  if (encoder->fd < 0) {
    ESP_LOGE(TAG, "CAMERA,open %s failed", ENCODER_DEVICE);
    return false;
  }
  int fd = encoder->fd;
#if CONFIG_EXAMPLE_CAMERA_ENCODE_H264
  /* The maximum first: the driver keeps min <= max. */
  if (!encoder_set(fd, V4L2_CID_MPEG_VIDEO_H264_I_PERIOD, CONFIG_EXAMPLE_CAMERA_H264_GOP) ||
      !encoder_set(fd, V4L2_CID_MPEG_VIDEO_BITRATE, CONFIG_EXAMPLE_CAMERA_H264_BITRATE) ||
      !encoder_set(fd, V4L2_CID_MPEG_VIDEO_H264_MAX_QP, CONFIG_EXAMPLE_CAMERA_H264_MAX_QP) ||
      !encoder_set(fd, V4L2_CID_MPEG_VIDEO_H264_MIN_QP, CONFIG_EXAMPLE_CAMERA_H264_MIN_QP))
    ESP_LOGW(TAG, "CAMERA,H.264 IDR period, bitrate or QP range not set");
#else
  if (!encoder_set(fd, V4L2_CID_JPEG_COMPRESSION_QUALITY, CONFIG_EXAMPLE_CAMERA_MJPEG_QUALITY) ||
      !encoder_set(fd, V4L2_CID_JPEG_CHROMA_SUBSAMPLING, V4L2_JPEG_CHROMA_SUBSAMPLING_420))
    ESP_LOGW(TAG, "CAMERA,JPEG quality or subsampling not set");
#endif
  struct v4l2_format input = {.type = V4L2_BUF_TYPE_VIDEO_OUTPUT,
                              .fmt.pix = {.width = width,
                                          .height = height,
                                          .pixelformat = V4L2_PIX_FMT_YUV420}};
  struct v4l2_format output = {.type = V4L2_BUF_TYPE_VIDEO_CAPTURE,
                               .fmt.pix = {.width = width,
                                           .height = height,
                                           .pixelformat = ENCODER_FORMAT}};
  struct v4l2_requestbuffers in_request = {
      .count = 1, .type = V4L2_BUF_TYPE_VIDEO_OUTPUT, .memory = V4L2_MEMORY_USERPTR};
  struct v4l2_requestbuffers out_request = {
      .count = 1, .type = V4L2_BUF_TYPE_VIDEO_CAPTURE, .memory = V4L2_MEMORY_MMAP};
  if (ioctl(fd, VIDIOC_S_FMT, &input) != 0 || ioctl(fd, VIDIOC_REQBUFS, &in_request) != 0 ||
      ioctl(fd, VIDIOC_S_FMT, &output) != 0 || ioctl(fd, VIDIOC_REQBUFS, &out_request) != 0) {
    ESP_LOGE(TAG, "CAMERA,%s encoder formats or buffers refused", ENCODER_NAME);
    return false;
  }
  struct v4l2_buffer buffer = {.type = V4L2_BUF_TYPE_VIDEO_CAPTURE,
                               .memory = V4L2_MEMORY_MMAP, .index = 0};
  if (ioctl(fd, VIDIOC_QUERYBUF, &buffer) != 0)
    return false;
  encoder->capture_length = buffer.length;
  encoder->capture_buffer = mmap(NULL, buffer.length, PROT_READ | PROT_WRITE,
                                 MAP_SHARED, fd, buffer.m.offset);
  int type_out = V4L2_BUF_TYPE_VIDEO_OUTPUT, type_cap = V4L2_BUF_TYPE_VIDEO_CAPTURE;
  if (!encoder->capture_buffer || ioctl(fd, VIDIOC_QBUF, &buffer) != 0 ||
      ioctl(fd, VIDIOC_STREAMON, &type_cap) != 0 ||
      ioctl(fd, VIDIOC_STREAMON, &type_out) != 0) {
    ESP_LOGE(TAG, "CAMERA,%s encoder not started", ENCODER_NAME);
    return false;
  }
  ESP_LOGI(TAG, "CAMERA,%s encoder on, %" PRIu32 "x%" PRIu32 ", output buffer %" PRIu32 " bytes",
           ENCODER_NAME, width, height, encoder->capture_length);
  return true;
}

/* One raw frame through the encoder; false on a failure. */
static bool encoder_run(camera_encoder_t *encoder, uint8_t *frame, uint32_t length,
                        int64_t capture_us) {
  int fd = encoder->fd;
#if CAMERA_FORCE_IDR
  if (!s_forcing_idr && atomic_exchange(&s_want_idr, false)) {
    if (encoder_set(fd, V4L2_CID_MPEG_VIDEO_H264_I_PERIOD, 1))
      s_forcing_idr = true;
    else
      ESP_LOGW(TAG, "CAMERA,IDR not forced");
  }
#endif
  int64_t start = esp_timer_get_time();
  struct v4l2_buffer in = {.type = V4L2_BUF_TYPE_VIDEO_OUTPUT,
                           .memory = V4L2_MEMORY_USERPTR,
                           .index = 0,
                           .m.userptr = (unsigned long)frame,
                           .length = length};
  if (ioctl(fd, VIDIOC_QBUF, &in) != 0)
    return false;
  struct v4l2_buffer out = {.type = V4L2_BUF_TYPE_VIDEO_CAPTURE, .memory = V4L2_MEMORY_MMAP};
  bool ok = ioctl(fd, VIDIOC_DQBUF, &out) == 0;
  struct v4l2_buffer done = {.type = V4L2_BUF_TYPE_VIDEO_OUTPUT, .memory = V4L2_MEMORY_USERPTR};
  ok = ioctl(fd, VIDIOC_DQBUF, &done) == 0 && ok;
  if (ok && (out.flags & V4L2_BUF_FLAG_DONE) && out.bytesused) {
    bool key = camera_encoded(encoder->capture_buffer, out.bytesused,
                              capture_us, esp_timer_get_time() - start);
#if CAMERA_FORCE_IDR
    /* The IDR is out: back to the configured period. */
    if (s_forcing_idr && key) {
      encoder_set(fd, V4L2_CID_MPEG_VIDEO_H264_I_PERIOD, CONFIG_EXAMPLE_CAMERA_H264_GOP);
      s_forcing_idr = false;
      s_video_window.forced_idrs++;
    }
#else
    (void)key;
#endif
#if CAMERA_RATE_CONTROL
    camera_rate_control(fd, out.bytesused);
#endif
  }
  out.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
  out.memory = V4L2_MEMORY_MMAP;
  return ioctl(fd, VIDIOC_QBUF, &out) == 0 && ok;
}
#endif /* ENCODER_DEVICE */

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
  /* The ISP turns the sensor's RAW into YUV 4:2:0, both encoders' input;
   * keep the sensor's size. */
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
  uint32_t lengths[CAMERA_BUFFERS] = {0};
  for (int i = 0; i < CAMERA_BUFFERS; i++) {
    struct v4l2_buffer buffer = {.type = V4L2_BUF_TYPE_VIDEO_CAPTURE,
                                 .memory = V4L2_MEMORY_MMAP,
                                 .index = i};
    if (ioctl(fd, VIDIOC_QUERYBUF, &buffer) != 0) {
      ESP_LOGE(TAG, "CAMERA,buffer %d not found", i);
      goto fail;
    }
    lengths[i] = buffer.length;
    buffers[i] = mmap(NULL, buffer.length, PROT_READ | PROT_WRITE, MAP_SHARED,
                      fd, buffer.m.offset);
    if (!buffers[i] || ioctl(fd, VIDIOC_QBUF, &buffer) != 0) {
      ESP_LOGE(TAG, "CAMERA,buffer %d not mapped or queued", i);
      goto fail;
    }
  }
#ifdef ENCODER_DEVICE
  camera_encoder_t encoder = {.fd = -1};
  if (!encoder_open(&encoder, format.fmt.pix.width, format.fmt.pix.height))
    goto fail;
#endif
  int type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
  if (ioctl(fd, VIDIOC_STREAMON, &type) != 0) {
    ESP_LOGE(TAG, "CAMERA,stream not started");
    goto fail;
  }
  ESP_LOGI(TAG, "CAMERA,streaming into %d buffers", CAMERA_BUFFERS);

  uint32_t captured = 0, window_captured = 0, errors = 0;
  uint64_t window_raw_bytes = 0;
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
    int64_t capture_us = esp_timer_get_time();
    if ((buffer.flags & V4L2_BUF_FLAG_DONE) && buffer.index < CAMERA_BUFFERS) {
      captured++;
      window_captured++;
      window_raw_bytes += buffer.bytesused;
      if (window_captured == 1)
        level = level_of(buffers[buffer.index], buffer.bytesused);
#ifdef ENCODER_DEVICE
      if (!encoder_run(&encoder, buffers[buffer.index], lengths[buffer.index], capture_us))
        errors++;
#endif
    }
    if (ioctl(fd, VIDIOC_QBUF, &buffer) != 0)
      errors++;
    int64_t now = esp_timer_get_time();
    int64_t span = now - window_start;
    if (span >= CAMERA_REPORT_S * 1000000LL) {
      uint32_t tenths = (uint32_t)(window_captured * 10000000LL / span);
#ifdef ENCODER_DEVICE
      uint32_t kbps = (uint32_t)(s_window.bytes * 8000 / span);
      uint32_t encoded = s_window.frames ? s_window.frames : 1;
      ESP_LOGI(TAG,
               "CAMERA,%s,captured %" PRIu32 ",%" PRIu32 ".%" PRIu32 " fps,level %u,encoded %" PRIu32
               ",%" PRIu32 " kbit/s,mean %" PRIu32 " bytes,peak %" PRIu32 " bytes,key frames %" PRIu32
               ",encode mean %" PRId64 " us max %" PRId64 " us,errors %" PRIu32,
               ENCODER_NAME, captured, tenths / 10, tenths % 10, level, s_window.frames, kbps,
               (uint32_t)(s_window.bytes / encoded), s_window.max_bytes, s_window.key_frames,
               s_window.encode_us / encoded, s_window.max_encode_us, errors);
      memset(&s_window, 0, sizeof(s_window));
#if CAMERA_RATE_CONTROL
      ESP_LOGI(TAG,
               "CAMERA,video,queued %" PRIu32 ",not streaming %" PRIu32 ",dropped %" PRIu32
               ",quality %d (lowest %d, down %" PRIu32 ", up %" PRIu32 "),peak %" PRIu32
               "%% of budget %u bytes",
               s_video_window.queued, s_video_window.not_streaming, s_video_window.dropped,
               s_rate.quality, s_rate.lowest_quality, s_rate.steps_down, s_rate.steps_up,
               s_rate.peak_percent, (unsigned)esp_avb_video_frame_budget());
      s_rate.lowest_quality = s_rate.quality;
      s_rate.steps_down = 0;
      s_rate.steps_up = 0;
      s_rate.peak_percent = 0;
#elif CAMERA_VIDEO_STREAM
      ESP_LOGI(TAG,
               "CAMERA,video,queued %" PRIu32 ",not streaming %" PRIu32 ",dropped %" PRIu32
               ",forced IDRs %" PRIu32,
               s_video_window.queued, s_video_window.not_streaming, s_video_window.dropped,
               s_video_window.forced_idrs);
#endif
#if CAMERA_VIDEO_STREAM
      memset(&s_video_window, 0, sizeof(s_video_window));
#endif
#else
      ESP_LOGI(TAG,
               "CAMERA,frames %" PRIu32 ",%" PRIu32 ".%" PRIu32 " fps,%" PRIu32
               " bytes a frame,level %u,errors %" PRIu32,
               captured, tenths / 10, tenths % 10,
               window_captured ? (uint32_t)(window_raw_bytes / window_captured) : 0, level,
               errors);
#endif
      window_captured = 0;
      window_raw_bytes = 0;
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
#if CONFIG_ESP_VIDEO_ENABLE_HW_JPEG_ENC_VIDEO_DEVICE
  static const esp_video_init_jpeg_enc_config_t jpeg = {.enc_handle = NULL};
#endif
  static const esp_video_init_config_t config = {
      .csi = &csi,
#if CONFIG_ESP_VIDEO_ENABLE_HW_JPEG_ENC_VIDEO_DEVICE
      .jpeg_enc = &jpeg,
#endif
  };
  esp_err_t err = esp_video_init(&config);
  if (err != ESP_OK) {
    ESP_LOGE(TAG, "CAMERA,esp_video_init failed (SCCB port %d, SCL %d, SDA %d): %s",
             CONFIG_EXAMPLE_CAMERA_SCCB_PORT, CONFIG_EXAMPLE_CAMERA_SCCB_SCL,
             CONFIG_EXAMPLE_CAMERA_SCCB_SDA, esp_err_to_name(err));
    return err;
  }
  /* Core 0 at a low priority: the AVB talker's busy-waiting task holds
   * core 1 while a stream plays. */
  if (xTaskCreatePinnedToCore(camera_task, "camera", 6144, NULL, 2, NULL, 0) !=
      pdPASS)
    return ESP_ERR_NO_MEM;
  return ESP_OK;
}
