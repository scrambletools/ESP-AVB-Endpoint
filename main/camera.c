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
 *
 * With the video stream, the camera offers every OV5647 mode built in and
 * both encoders: esp_avb lists MJPEG at each size and H.264, and a
 * controller picks the codec with SET_STREAM_FORMAT and the size with the
 * Video size CONTROL. The camera task then takes the pipeline down and
 * builds it again in the new sensor mode and codec.
 */
#include "camera.h"

#include <fcntl.h>
#include <inttypes.h>
#include <stdatomic.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <unistd.h>

#include "driver/i2c_master.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_video_device.h"
#include "esp_video_init.h"
#include "esp_video_ioctl.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "linux/videodev2.h"
#include "sdkconfig.h"
#include "soc/soc_caps.h"

#define CAMERA_BUFFERS 3
#define CAMERA_REPORT_S 5
#define CAMERA_LEVEL_SAMPLES 256
#define CAMERA_NAL_REPORT_FRAMES 3
#define CAMERA_SENSOR_MODES_MAX 16
#define CAMERA_RETRY_MS 1000
#define CAMERA_RAW_WIDTH 320
#define CAMERA_RAW_HEIGHT 240
#define CAMERA_RAW_SCALE 4
#define CAMERA_RAW_LATENCY_US 30000
#define CAMERA_RATE_SLACK_US 500
#define CAMERA_EXPOSURE_EVERY 8

#define OV5647_EXPOSURE_TOP 0x3500
#define OV5647_EXPOSURE_HIGH 0x3501
#define OV5647_EXPOSURE_LOW 0x3502
#define OV5647_VTS_HIGH 0x380e
#define OV5647_VTS_LOW 0x380f
#define OV5647_BAND_STEP50_HIGH 0x3a08
#define OV5647_BAND_STEP50_LOW 0x3a09
#define OV5647_BAND_STEP60_HIGH 0x3a0a
#define OV5647_BAND_STEP60_LOW 0x3a0b
#define OV5647_MAX_BANDS60 0x3a0d
#define OV5647_MAX_BANDS50 0x3a0e
#define OV5647_LIGHT_FREQ 0x3c00
#define OV5647_LIGHT_FREQ_CTRL 0x3c01
#define OV5647_LIGHT_FREQ_50HZ 0x04
#define OV5647_LIGHT_FREQ_MANUAL 0x80
#if CONFIG_EXAMPLE_CAMERA_MAINS_50HZ
#define CAMERA_MAINS_HZ 50
#else
#define CAMERA_MAINS_HZ 60
#endif

#if CONFIG_EXAMPLE_CAMERA_ENCODE_H264 || CONFIG_EXAMPLE_CAMERA_ENCODE_MJPEG
#define CAMERA_ENCODE 1
#endif

/* The codecs, numbered as esp_avb numbers them. */
typedef enum {
  CAMERA_MJPEG = 0,
  CAMERA_H264 = 1,
  CAMERA_RAW = 2,  /* scaled, uncompressed pictures */
  CAMERA_NONE = 3, /* capture only */
} camera_codec_t;

#define CAMERA_CODEC_BIT(codec) (1u << (codec))
#if CAMERA_ENCODE && CONFIG_ESP_VIDEO_ENABLE_HW_H264_VIDEO_DEVICE
#define CAMERA_HAS_H264 1
#else
#define CAMERA_HAS_H264 0
#endif
#if CAMERA_ENCODE && CONFIG_ESP_VIDEO_ENABLE_HW_JPEG_ENC_VIDEO_DEVICE
#define CAMERA_HAS_MJPEG 1
#else
#define CAMERA_HAS_MJPEG 0
#endif
#if CAMERA_VIDEO_STREAM && CONFIG_EXAMPLE_CAMERA_RAW_VIDEO && SOC_PPA_SUPPORTED
#define CAMERA_HAS_RAW 1
#else
#define CAMERA_HAS_RAW 0
#endif
#define CAMERA_CODECS                                                          \
  ((CAMERA_HAS_H264 ? CAMERA_CODEC_BIT(CAMERA_H264) : 0) |                     \
   (CAMERA_HAS_MJPEG ? CAMERA_CODEC_BIT(CAMERA_MJPEG) : 0) |                   \
   (CAMERA_HAS_RAW ? CAMERA_CODEC_BIT(CAMERA_RAW) : 0))

/* The codec it starts in. */
#if CONFIG_EXAMPLE_CAMERA_ENCODE_H264
#define CAMERA_START_CODEC CAMERA_H264
#if !CAMERA_HAS_H264
#error "H.264 needs ESP_VIDEO_ENABLE_HW_H264_VIDEO_DEVICE"
#endif
#elif CONFIG_EXAMPLE_CAMERA_ENCODE_MJPEG
#define CAMERA_START_CODEC CAMERA_MJPEG
#if !CAMERA_HAS_MJPEG
#error "MJPEG needs ESP_VIDEO_ENABLE_HW_JPEG_ENC_VIDEO_DEVICE"
#endif
#else
#define CAMERA_START_CODEC CAMERA_NONE
#endif

#if CAMERA_VIDEO_STREAM
#include "esp_avb.h"
_Static_assert((int)CAMERA_MJPEG == (int)ESP_AVB_VIDEO_CODEC_MJPEG &&
                   (int)CAMERA_H264 == (int)ESP_AVB_VIDEO_CODEC_H264 &&
                   (int)CAMERA_RAW == (int)ESP_AVB_VIDEO_CODEC_RAW,
               "camera and esp_avb number the codecs alike");
#endif

/* A sensor mode: its size, its frame interval as the camera runs it, and
 * the longest time from capture to the encoded frame's push for each
 * codec, which sets the presentation time (one frame interval to send and
 * the max transit time come on top). The RAW8 modes the driver calls 50
 * fps run slower through the ISP: 800x640 and 800x800 at 38.5 fps,
 * 800x1280 at 17.3 fps (measured 12-02). Encode times measured then,
 * mean / most: MJPEG 4.6/5.3 ms, 5.8/7.2, 11.9/15.7, 20.4/23 and
 * 9.1/10.8; H.264 8.2/8.8, 10.4/11.0, 21.2/22.7, 36.9/38.4 and
 * 16.3/16.9. */
typedef struct {
  uint16_t width;
  uint16_t height;
  uint32_t frame_interval_us;
  uint32_t latency_us[2]; /* MJPEG, H.264 */
  uint16_t sensor_height; /* a crop of the sensor mode this high; 0 for none */
} camera_mode_t;

static uint16_t sensor_height(const camera_mode_t *mode) {
  return mode->sensor_height ? mode->sensor_height : mode->height;
}

static const camera_mode_t s_modes[] = {
#if CONFIG_CAMERA_OV5647_MIPI_RAW8_800X640_50FPS
    {800, 640, 26000, {10000, 20000}, 0},
#endif
#if CONFIG_CAMERA_OV5647_MIPI_RAW8_800X800_50FPS
    {800, 800, 26000, {11000, 22000}, 0},
#endif
#if CONFIG_CAMERA_OV5647_MIPI_RAW10_1280X960_BINNING_45FPS
    /* 720p (tsLAN Basic Video): the middle 720 lines of the 960p mode. */
    {1280, 720, 22222, {12000, 28000}, 960},
    /* MJPEG about 13 ms an encode by pixel count: capture + 40 ms.
     * H.264 21 ms an encode, with room to send a ~300 KB spike: capture
     * + 59 ms. */
    {1280, 960, 22222, {16000, 35000}, 0},
#endif
#if CONFIG_CAMERA_OV5647_MIPI_RAW10_1920X1080_30FPS
    /* MJPEG 21-23 ms an encode while streaming, 26 ms at most: capture +
     * 60 ms. H.264 35.5 ms an encode (about 27 fps): capture + 75 ms. */
    {1920, 1080, 33333, {24667, 40000}, 0},
#endif
#if CONFIG_CAMERA_OV5647_MIPI_RAW8_800X1280_50FPS
    {800, 1280, 57800, {15000, 30000}, 0},
#endif
};
#define CAMERA_MODE_COUNT (sizeof(s_modes) / sizeof(s_modes[0]))
_Static_assert(CAMERA_MODE_COUNT > 0, "no OV5647 MIPI mode built in");

/* The mode it starts in: the sensor's default. */
#if CONFIG_CAMERA_OV5647_MIPI_DEFAULT_FMT_RAW10_1920X1080_30FPS
#define CAMERA_START_HEIGHT 1080
#elif CONFIG_CAMERA_OV5647_MIPI_DEFAULT_FMT_RAW10_1280X960_BINNING_45FPS
#define CAMERA_START_HEIGHT 960
#elif CONFIG_CAMERA_OV5647_MIPI_DEFAULT_FMT_RAW8_800X640_50FPS
#define CAMERA_START_HEIGHT 640
#elif CONFIG_CAMERA_OV5647_MIPI_DEFAULT_FMT_RAW8_800X800_50FPS
#define CAMERA_START_HEIGHT 800
#elif CONFIG_CAMERA_OV5647_MIPI_DEFAULT_FMT_RAW8_800X1280_50FPS
#define CAMERA_START_HEIGHT 1280
#else
#error "The camera needs an OV5647 MIPI default mode"
#endif

/* A mode's frame interval once capped at EXAMPLE_CAMERA_MAX_FPS. */
static uint32_t mode_interval_us(size_t mode) {
  uint32_t capped_us = 1000000 / CONFIG_EXAMPLE_CAMERA_MAX_FPS;
  return s_modes[mode].frame_interval_us > capped_us ? s_modes[mode].frame_interval_us
                                                     : capped_us;
}

static uint8_t camera_start_mode(void) {
  for (uint8_t i = 0; i < CAMERA_MODE_COUNT; i++)
    if (s_modes[i].height == CAMERA_START_HEIGHT)
      return i;
  return 0;
}

static const char *TAG = "camera";

static const char *codec_name(camera_codec_t codec) {
  return codec == CAMERA_H264    ? "H.264"
         : codec == CAMERA_MJPEG ? "MJPEG"
         : codec == CAMERA_RAW   ? "raw"
                                 : "capture";
}

/* What the pipeline should run: (codec << 8) | mode. Written by
 * camera_set_mode (the AVB task) and at start, read by the camera task,
 * which rebuilds the pipeline when it changes. */
static _Atomic uint32_t s_want;

static uint32_t camera_want(camera_codec_t codec, uint8_t mode) {
  return ((uint32_t)codec << 8) | mode;
}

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
/* Frames encoded since the pipeline was last built. */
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

/* esp_avb asks for a key frame after it drops one: the decoder's
 * references are broken until the next IDR. The encoder has no force-IDR
 * control, so its I-frame period drops to 1 until an IDR comes out
 * (H.264 only). */
static atomic_bool s_want_idr;
static bool s_forcing_idr; /* camera task */
/* An IDR at least this often (tsLAN Basic Video BV-08), forced if due. */
#define CAMERA_IDR_MAX_US 950000
static int64_t s_last_idr_us;

static void camera_want_keyframe(void *context) {
  (void)context;
  atomic_store(&s_want_idr, true);
}

/* esp_avb's switch, from the AVB task with the stream stopped: the camera
 * task rebuilds the pipeline on its next frame. */
static esp_err_t camera_set_mode(esp_avb_video_codec_t codec, uint8_t mode,
                                 void *context) {
  (void)context;
  if (mode >= CAMERA_MODE_COUNT || !(CAMERA_CODECS & CAMERA_CODEC_BIT(codec)))
    return ESP_ERR_INVALID_ARG;
  atomic_store(&s_want, camera_want((camera_codec_t)codec, mode));
  ESP_LOGI(TAG, "CAMERA,switching to %s %ux%u", codec_name((camera_codec_t)codec),
           s_modes[mode].width, s_modes[mode].height);
  return ESP_OK;
}

esp_err_t camera_video_register(void) {
  esp_avb_video_mode_t modes[CAMERA_MODE_COUNT];
  for (size_t i = 0; i < CAMERA_MODE_COUNT; i++) {
    modes[i] = (esp_avb_video_mode_t){
        .width = s_modes[i].width,
        .height = s_modes[i].height,
        .frame_interval_us = mode_interval_us(i),
        /* Capture is at mid-exposure, up to a frame before the dequeue. */
        .latency_us = {s_modes[i].latency_us[0] + mode_interval_us(i),
                       s_modes[i].latency_us[1] + mode_interval_us(i),
                       CAMERA_RAW_LATENCY_US + mode_interval_us(i)},
    };
  }
  uint8_t start = camera_start_mode();
  atomic_store(&s_want, camera_want(CAMERA_START_CODEC, start));
  const esp_avb_video_source_t source = {
      .codecs = CAMERA_CODECS,
      .codec = (esp_avb_video_codec_t)CAMERA_START_CODEC,
      .mjpeg_type = 1, /* MJPEG: the encoder is set to 4:2:0 */
      .raw_width = CAMERA_RAW_WIDTH,
      .raw_height = CAMERA_RAW_HEIGHT,
      .raw_fps = CONFIG_EXAMPLE_CAMERA_MAX_FPS,
      .want_keyframe = camera_want_keyframe,
      .modes = modes,
      .mode_count = CAMERA_MODE_COUNT,
      .mode = start,
      .set_mode = camera_set_mode,
  };
  return esp_avb_video_register(&source);
}
#endif

#if CAMERA_ENCODE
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

/* The encoded frame: counted for the stats and, with the video stream,
 * handed to esp_avb, which copies it before the encoder's buffer is
 * queued again. capture_us is when the camera frame was dequeued. True
 * for a key frame. */
static bool camera_encoded(camera_codec_t codec, const uint8_t *data, uint32_t length,
                           int64_t capture_us, int64_t encode_us) {
  bool key = true;
  if (codec == CAMERA_MJPEG && s_encoded_total == 1)
    jpeg_probe(data, length);
  if (codec == CAMERA_H264) {
    char names[48];
    key = h264_scan(data, length, names, sizeof(names));
    if (s_encoded_total < CAMERA_NAL_REPORT_FRAMES || (key && s_window.key_frames == 0))
      ESP_LOGI(TAG, "CAMERA,frame %" PRIu32 ",%" PRIu32 " bytes,NAL %s%s",
               s_encoded_total, length, names, key ? " (IDR)" : "");
  }
#if CAMERA_VIDEO_STREAM
  esp_err_t pushed = esp_avb_video_push((esp_avb_video_codec_t)codec, data, length,
                                        capture_us,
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
  camera_codec_t codec;
  uint8_t *capture_buffer;
  uint32_t capture_length;
} camera_encoder_t;

static bool encoder_set(int fd, uint32_t id, int32_t value) {
  struct v4l2_ext_control control = {.id = id, .value = value};
  struct v4l2_ext_controls controls = {
      .ctrl_class = V4L2_CTRL_ID2CLASS(id), .count = 1, .controls = &control};
  return ioctl(fd, VIDIOC_S_EXT_CTRLS, &controls) == 0;
}

#if CAMERA_VIDEO_STREAM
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

static camera_rate_t s_rate;

typedef struct {
  uint32_t bitrate;
  uint32_t ceiling;
  int64_t ceiling_at_us;
  uint32_t calm_idrs;
  bool set_failed;
  /* Per report window. */
  uint32_t lowest_bitrate, steps_down, steps_up, peak_percent;
} camera_h264_rate_t;

static camera_h264_rate_t s_h264_rate;

/* Each MJPEG pipeline starts from the configured quality. */
static void camera_rate_reset(void) {
  memset(&s_rate, 0, sizeof(s_rate));
  s_rate.quality = CONFIG_EXAMPLE_CAMERA_MJPEG_QUALITY;
  s_rate.lowest_quality = CONFIG_EXAMPLE_CAMERA_MJPEG_QUALITY;
  memset(&s_h264_rate, 0, sizeof(s_h264_rate));
  s_h264_rate.bitrate = CONFIG_EXAMPLE_CAMERA_H264_BITRATE;
  s_h264_rate.ceiling = CONFIG_EXAMPLE_CAMERA_H264_BITRATE;
  s_h264_rate.lowest_bitrate = CONFIG_EXAMPLE_CAMERA_H264_BITRATE;
}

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

/* H.264 keeps the same budget by its bitrate, the one setting the encoder takes while it runs. */
#define CAMERA_H264_HIGH_PERCENT 85
#define CAMERA_H264_LOW_PERCENT 60
#define CAMERA_H264_RAISE_IDRS 5
#define CAMERA_H264_MIN_BITRATE 2000000
#define CAMERA_H264_CEILING_HOLD_US 60000000

static void camera_h264_rate_control(int fd, uint32_t length, bool key) {
  size_t budget = esp_avb_video_frame_budget();
  if (budget == 0)
    return;
  uint32_t percent = (uint32_t)((uint64_t)length * 100 / budget);
  if (percent > s_h264_rate.peak_percent)
    s_h264_rate.peak_percent = percent;
  uint32_t bitrate = s_h264_rate.bitrate;
  int64_t now_us = esp_timer_get_time();
  if (percent >= CAMERA_H264_HIGH_PERCENT) {
    /* Climb back no closer than a tenth under what overshot. */
    s_h264_rate.ceiling = bitrate - bitrate / 10;
    s_h264_rate.ceiling_at_us = now_us;
    bitrate = percent >= 100 ? bitrate / 2 : bitrate - bitrate / 4;
    s_h264_rate.calm_idrs = 0;
  } else if (key && percent < CAMERA_H264_LOW_PERCENT) {
    if (++s_h264_rate.calm_idrs >= CAMERA_H264_RAISE_IDRS) {
      s_h264_rate.calm_idrs = 0;
      bitrate += bitrate / 16;
    }
  } else if (key) {
    s_h264_rate.calm_idrs = 0;
  }
  if (s_h264_rate.ceiling < CONFIG_EXAMPLE_CAMERA_H264_BITRATE &&
      now_us - s_h264_rate.ceiling_at_us > CAMERA_H264_CEILING_HOLD_US) {
    s_h264_rate.ceiling += s_h264_rate.ceiling / 10;
    s_h264_rate.ceiling_at_us = now_us;
  }
  if (bitrate > s_h264_rate.ceiling)
    bitrate = s_h264_rate.ceiling;
  if (bitrate > CONFIG_EXAMPLE_CAMERA_H264_BITRATE)
    bitrate = CONFIG_EXAMPLE_CAMERA_H264_BITRATE;
  if (bitrate < CAMERA_H264_MIN_BITRATE)
    bitrate = CAMERA_H264_MIN_BITRATE;
  if (bitrate == s_h264_rate.bitrate)
    return;
  if (!encoder_set(fd, V4L2_CID_MPEG_VIDEO_BITRATE, (int32_t)bitrate)) {
    if (!s_h264_rate.set_failed)
      ESP_LOGW(TAG, "CAMERA,H.264 bitrate %" PRIu32 " not set", bitrate);
    s_h264_rate.set_failed = true;
    return;
  }
  if (bitrate < s_h264_rate.bitrate)
    s_h264_rate.steps_down++;
  else
    s_h264_rate.steps_up++;
  s_h264_rate.bitrate = bitrate;
  if (bitrate < s_h264_rate.lowest_bitrate)
    s_h264_rate.lowest_bitrate = bitrate;
}
#endif

#if CAMERA_HAS_H264
/* Internal RAM kept for the H.264 encoder's line buffers between sessions. */
static void *s_encoder_reserve;

static size_t encoder_reserve_size(void) {
  uint32_t widest = 0;
  for (uint8_t i = 0; i < CAMERA_MODE_COUNT; i++)
    widest = s_modes[i].width > widest ? s_modes[i].width : widest;
  uint32_t macroblocks = (widest + 15) / 16;
  return macroblocks * (3 * 16 * 24 + 128) + 1024;
}

static void encoder_reserve(bool hold) {
  if (!hold) {
    heap_caps_free(s_encoder_reserve);
    s_encoder_reserve = NULL;
  } else if (!s_encoder_reserve) {
    s_encoder_reserve = heap_caps_malloc(encoder_reserve_size(), MALLOC_CAP_INTERNAL);
    if (!s_encoder_reserve)
      ESP_LOGW(TAG, "CAMERA,encoder RAM not reserved (%u bytes), largest internal block %u",
               (unsigned)encoder_reserve_size(),
               (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL));
  }
}
#else
static void encoder_reserve(bool hold) { (void)hold; }
#endif

static bool encoder_open(camera_encoder_t *encoder, camera_codec_t codec, uint32_t width,
                         uint32_t height) {
  bool h264 = codec == CAMERA_H264;
  encoder_reserve(false);
  const char *device = h264 ? ESP_VIDEO_H264_DEVICE_NAME : ESP_VIDEO_JPEG_DEVICE_NAME;
  encoder->codec = codec;
  encoder->capture_buffer = NULL;
  encoder->fd = open(device, O_RDONLY);
  if (encoder->fd < 0) {
    ESP_LOGE(TAG, "CAMERA,open %s failed", device);
    return false;
  }
  int fd = encoder->fd;
  if (h264) {
    /* The maximum first: the driver keeps min <= max. */
    if (!encoder_set(fd, V4L2_CID_MPEG_VIDEO_H264_I_PERIOD, CONFIG_EXAMPLE_CAMERA_H264_GOP) ||
        !encoder_set(fd, V4L2_CID_MPEG_VIDEO_BITRATE, CONFIG_EXAMPLE_CAMERA_H264_BITRATE) ||
        !encoder_set(fd, V4L2_CID_MPEG_VIDEO_H264_MAX_QP, CONFIG_EXAMPLE_CAMERA_H264_MAX_QP) ||
        !encoder_set(fd, V4L2_CID_MPEG_VIDEO_H264_MIN_QP, CONFIG_EXAMPLE_CAMERA_H264_MIN_QP))
      ESP_LOGW(TAG, "CAMERA,H.264 IDR period, bitrate or QP range not set");
  } else {
    if (!encoder_set(fd, V4L2_CID_JPEG_COMPRESSION_QUALITY, CONFIG_EXAMPLE_CAMERA_MJPEG_QUALITY) ||
        !encoder_set(fd, V4L2_CID_JPEG_CHROMA_SUBSAMPLING, V4L2_JPEG_CHROMA_SUBSAMPLING_420))
      ESP_LOGW(TAG, "CAMERA,JPEG quality or subsampling not set");
  }
  struct v4l2_format input = {.type = V4L2_BUF_TYPE_VIDEO_OUTPUT,
                              .fmt.pix = {.width = width,
                                          .height = height,
                                          .pixelformat = V4L2_PIX_FMT_YUV420}};
  struct v4l2_format output = {.type = V4L2_BUF_TYPE_VIDEO_CAPTURE,
                               .fmt.pix = {.width = width,
                                           .height = height,
                                           .pixelformat = h264 ? V4L2_PIX_FMT_H264
                                                               : V4L2_PIX_FMT_JPEG}};
  struct v4l2_requestbuffers in_request = {
      .count = 1, .type = V4L2_BUF_TYPE_VIDEO_OUTPUT, .memory = V4L2_MEMORY_USERPTR};
  struct v4l2_requestbuffers out_request = {
      .count = 1, .type = V4L2_BUF_TYPE_VIDEO_CAPTURE, .memory = V4L2_MEMORY_MMAP};
  if (ioctl(fd, VIDIOC_S_FMT, &input) != 0 || ioctl(fd, VIDIOC_REQBUFS, &in_request) != 0 ||
      ioctl(fd, VIDIOC_S_FMT, &output) != 0 || ioctl(fd, VIDIOC_REQBUFS, &out_request) != 0) {
    ESP_LOGE(TAG, "CAMERA,%s encoder formats or buffers refused", codec_name(codec));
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
    ESP_LOGE(TAG, "CAMERA,%s encoder not started, internal RAM %u free, largest block %u",
             codec_name(codec), (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
             (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL));
    return false;
  }
  ESP_LOGI(TAG, "CAMERA,%s encoder on, %" PRIu32 "x%" PRIu32 ", output buffer %" PRIu32 " bytes",
           codec_name(codec), width, height, encoder->capture_length);
  return true;
}

/* Stops the encoder and frees its buffers, for a pipeline rebuilt in
 * another codec or size. */
static void encoder_close(camera_encoder_t *encoder) {
  if (encoder->fd < 0) {
    encoder_reserve(true);
    return;
  }
  int fd = encoder->fd;
  int type_out = V4L2_BUF_TYPE_VIDEO_OUTPUT, type_cap = V4L2_BUF_TYPE_VIDEO_CAPTURE;
  ioctl(fd, VIDIOC_STREAMOFF, &type_out);
  ioctl(fd, VIDIOC_STREAMOFF, &type_cap);
  if (encoder->capture_buffer)
    munmap(encoder->capture_buffer, encoder->capture_length);
  struct v4l2_requestbuffers none_out = {
      .count = 0, .type = V4L2_BUF_TYPE_VIDEO_OUTPUT, .memory = V4L2_MEMORY_USERPTR};
  struct v4l2_requestbuffers none_cap = {
      .count = 0, .type = V4L2_BUF_TYPE_VIDEO_CAPTURE, .memory = V4L2_MEMORY_MMAP};
  ioctl(fd, VIDIOC_REQBUFS, &none_out);
  ioctl(fd, VIDIOC_REQBUFS, &none_cap);
  close(fd);
  encoder->fd = -1;
  encoder->capture_buffer = NULL;
  encoder_reserve(true);
}

/* One raw frame through the encoder; false on a failure. */
static bool encoder_run(camera_encoder_t *encoder, uint8_t *frame, uint32_t length,
                        int64_t capture_us) {
  int fd = encoder->fd;
  bool h264 = encoder->codec == CAMERA_H264;
#if CAMERA_VIDEO_STREAM
  if (h264 && s_last_idr_us && esp_timer_get_time() - s_last_idr_us > CAMERA_IDR_MAX_US)
    atomic_store(&s_want_idr, true);
  if (h264 && !s_forcing_idr && atomic_exchange(&s_want_idr, false)) {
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
    bool key = camera_encoded(encoder->codec, encoder->capture_buffer, out.bytesused,
                              capture_us, esp_timer_get_time() - start);
#if CAMERA_VIDEO_STREAM
    if (h264 && key)
      s_last_idr_us = esp_timer_get_time();
    /* The IDR is out: back to the configured period. */
    if (h264 && s_forcing_idr && key) {
      encoder_set(fd, V4L2_CID_MPEG_VIDEO_H264_I_PERIOD, CONFIG_EXAMPLE_CAMERA_H264_GOP);
      s_forcing_idr = false;
      s_video_window.forced_idrs++;
    }
    if (h264)
      camera_h264_rate_control(fd, out.bytesused, key);
    else
      camera_rate_control(fd, out.bytesused);
#else
    (void)key;
    (void)h264;
#endif
  }
  out.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
  out.memory = V4L2_MEMORY_MMAP;
  return ioctl(fd, VIDIOC_QBUF, &out) == 0 && ok;
}
#endif /* CAMERA_ENCODE */

#if CAMERA_HAS_RAW
#include "driver/ppa.h"

#define CAMERA_RAW_BYTES (CAMERA_RAW_WIDTH * CAMERA_RAW_HEIGHT * 2)
#define CAMERA_RAW_ALIGN 128

static ppa_client_handle_t s_ppa;
static uint8_t *s_raw_picture;

static bool raw_open(void) {
  ppa_client_config_t config = {.oper_type = PPA_OPERATION_SRM};
  if (!s_ppa && ppa_register_client(&config, &s_ppa) != ESP_OK)
    return false;
  if (!s_raw_picture)
    s_raw_picture = heap_caps_aligned_calloc(CAMERA_RAW_ALIGN, 1, CAMERA_RAW_BYTES,
                                             MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
  return s_raw_picture != NULL;
}

static void raw_close(void) {
  heap_caps_free(s_raw_picture);
  s_raw_picture = NULL;
  if (s_ppa)
    ppa_unregister_client(s_ppa);
  s_ppa = NULL;
}

/* Scales a captured 4:2:0 frame down to a 4:2:2 UYVY picture and hands it on. */
static bool raw_run(const uint8_t *frame, uint32_t width, uint32_t height,
                    int64_t capture_us) {
  int64_t start = esp_timer_get_time();
  ppa_srm_oper_config_t scale = {
      .in = {.buffer = frame,
             .pic_w = width,
             .pic_h = height,
             .block_w = width,
             .block_h = height,
             .srm_cm = PPA_SRM_COLOR_MODE_YUV420,
             .yuv_range = PPA_COLOR_RANGE_LIMIT,
             .yuv_std = PPA_COLOR_CONV_STD_RGB_YUV_BT709},
      .out = {.buffer = s_raw_picture,
              .buffer_size = CAMERA_RAW_BYTES,
              .pic_w = CAMERA_RAW_WIDTH,
              .pic_h = CAMERA_RAW_HEIGHT,
              .srm_cm = PPA_SRM_COLOR_MODE_YUV422_UYVY,
              .yuv_range = PPA_COLOR_RANGE_LIMIT,
              .yuv_std = PPA_COLOR_CONV_STD_RGB_YUV_BT709},
      .rotation_angle = PPA_SRM_ROTATION_ANGLE_0,
      .scale_x = (float)CAMERA_RAW_WIDTH / (float)width,
      .scale_y = (float)CAMERA_RAW_HEIGHT / (float)height,
      .mode = PPA_TRANS_MODE_BLOCKING,
  };
  if (ppa_do_scale_rotate_mirror(s_ppa, &scale) != ESP_OK)
    return false;
  camera_encoded(CAMERA_RAW, s_raw_picture, CAMERA_RAW_BYTES, capture_us,
                 esp_timer_get_time() - start);
  return true;
}
#endif

/* The capture side and encoder for one codec and sensor mode. */
typedef struct {
  camera_codec_t codec;
  uint8_t mode;
  uint32_t width, height;
  uint32_t encode_height, crop_offset, crop_length;
  uint8_t *buffers[CAMERA_BUFFERS];
  uint32_t lengths[CAMERA_BUFFERS];
  bool buffers_requested;
  bool streaming;
  uint8_t windows;
#if CAMERA_ENCODE
  camera_encoder_t encoder;
#endif
} camera_pipeline_t;

static bool sensor_reg(int fd, uint32_t reg, uint32_t *value, bool set) {
  esp_cam_sensor_reg_val_t access = {.regaddr = reg, .value = set ? *value : 0};
  struct v4l2_ext_control control = {
      .id = set ? ESP_CAM_SENSOR_IOC_S_REG : ESP_CAM_SENSOR_IOC_G_REG,
      .size = sizeof(access),
      .p_u8 = (uint8_t *)&access,
  };
  struct v4l2_ext_controls controls = {
      .ctrl_class = V4L2_CTRL_CLASS_ESP_CAM_IOCTL, .count = 1, .controls = &control};
  if (ioctl(fd, VIDIOC_S_EXT_CTRLS, &controls) != 0)
    return false;
  if (!set)
    *value = access.value;
  return true;
}

static bool sensor_reg16(int fd, uint32_t high_reg, uint32_t *value) {
  uint32_t high, low;
  if (!sensor_reg(fd, high_reg, &high, false) || !sensor_reg(fd, high_reg + 1, &low, false))
    return false;
  *value = (high << 8) | low;
  return true;
}

/* Time from the middle row's mid-exposure to the frame's dequeue. */
static int64_t exposure_offset_us(int fd, const camera_mode_t *mode, int64_t interval_us) {
  uint32_t vts, top, high, low;
  if (!sensor_reg16(fd, OV5647_VTS_HIGH, &vts) || !vts ||
      !sensor_reg(fd, OV5647_EXPOSURE_TOP, &top, false) ||
      !sensor_reg(fd, OV5647_EXPOSURE_HIGH, &high, false) ||
      !sensor_reg(fd, OV5647_EXPOSURE_LOW, &low, false))
    return -1;
  uint32_t exposure_lines = (((top & 0x0f) << 16) | (high << 8) | low) >> 4;
  uint32_t lines = sensor_height(mode) / 2 + exposure_lines / 2;
  return interval_us * lines / vts;
}

/* The current mode's own frame length and rate, before the cap. */
static uint32_t s_native_vts;
static uint8_t s_native_fps;

static void sensor_note_native(int fd, uint8_t fps) {
  s_native_fps = sensor_reg16(fd, OV5647_VTS_HIGH, &s_native_vts) ? fps : 0;
}

static void sensor_set_max_bands(int fd, uint32_t vts, uint32_t step_reg, uint32_t max_reg) {
  uint32_t step;
  if (sensor_reg16(fd, step_reg, &step) && step) {
    uint32_t bands = (vts - 4) / step;
    sensor_reg(fd, max_reg, &bands, true);
  }
}

/* Caps the frame rate and fixes the anti-banding to the mains frequency. */

/* The trimmed frame length and line rate of each sensor mode, kept for its next start. */
typedef struct {
  uint16_t width, height;
  uint32_t vts, lines_per_s;
} sensor_rate_t;
static sensor_rate_t s_sensor_rates[CAMERA_MODE_COUNT];

static sensor_rate_t *sensor_rate_slot(const camera_mode_t *mode, bool add) {
  for (size_t i = 0; i < CAMERA_MODE_COUNT; i++) {
    sensor_rate_t *rate = &s_sensor_rates[i];
    if (rate->width == mode->width && rate->height == sensor_height(mode))
      return rate;
    if (add && rate->width == 0) {
      rate->width = mode->width;
      rate->height = sensor_height(mode);
      return rate;
    }
  }
  return NULL;
}

static void sensor_write_rate(int fd, uint32_t vts, uint32_t lines_per_s, uint32_t steps[2]) {
  uint32_t high = vts >> 8, low = vts & 0xff;
  sensor_reg(fd, OV5647_VTS_HIGH, &high, true);
  sensor_reg(fd, OV5647_VTS_LOW, &low, true);
  const uint32_t regs[2] = {OV5647_BAND_STEP60_HIGH, OV5647_BAND_STEP50_HIGH};
  steps[0] = lines_per_s / 120;
  steps[1] = lines_per_s / 100;
  for (int i = 0; i < 2; i++) {
    high = steps[i] >> 8;
    low = steps[i] & 0xff;
    sensor_reg(fd, regs[i], &high, true);
    sensor_reg(fd, regs[i] + 1, &low, true);
  }
  sensor_set_max_bands(fd, vts, OV5647_BAND_STEP60_HIGH, OV5647_MAX_BANDS60);
  sensor_set_max_bands(fd, vts, OV5647_BAND_STEP50_HIGH, OV5647_MAX_BANDS50);
}

/* Trims the frame length and band steps to the measured frame rate. */
static void sensor_trim_rate(int fd, const camera_mode_t *mode, uint32_t measured_mfps) {
  uint32_t vts;
  uint32_t cap_mfps = CONFIG_EXAMPLE_CAMERA_MAX_FPS * 1000;
  uint32_t expected_mfps = s_native_fps < CONFIG_EXAMPLE_CAMERA_MAX_FPS ? s_native_fps * 1000 : cap_mfps;
  if (!expected_mfps || (uint64_t)measured_mfps * 100 < (uint64_t)expected_mfps * 97 ||
      !sensor_reg16(fd, OV5647_VTS_HIGH, &vts) || !vts)
    return;
  uint32_t lines_per_s = (uint32_t)((uint64_t)measured_mfps * vts / 1000);
  uint32_t new_vts = vts;
  if (measured_mfps > cap_mfps)
    new_vts = (uint32_t)(((uint64_t)measured_mfps * vts + cap_mfps - 1) / cap_mfps);
  uint32_t steps[2];
  sensor_write_rate(fd, new_vts, lines_per_s, steps);
  sensor_rate_t *rate = sensor_rate_slot(mode, true);
  if (rate) {
    rate->vts = new_vts;
    rate->lines_per_s = lines_per_s;
  }
  ESP_LOGI(TAG,
           "CAMERA,measured %" PRIu32 ".%03" PRIu32 " fps: VTS %" PRIu32 " to %" PRIu32
           ", band steps %" PRIu32 "/%" PRIu32 " lines",
           measured_mfps / 1000, measured_mfps % 1000, vts, new_vts, steps[0], steps[1]);
}

static void sensor_apply_limits(int fd, const camera_mode_t *mode) {
  uint32_t vts = s_native_vts;
  if (s_native_fps > CONFIG_EXAMPLE_CAMERA_MAX_FPS && s_native_vts) {
    vts = s_native_vts * s_native_fps / CONFIG_EXAMPLE_CAMERA_MAX_FPS;
    uint32_t high = vts >> 8, low = vts & 0xff;
    if (!sensor_reg(fd, OV5647_VTS_HIGH, &high, true) ||
        !sensor_reg(fd, OV5647_VTS_LOW, &low, true))
      ESP_LOGW(TAG, "CAMERA,frame length not set");
  }
  if (vts) {
    sensor_set_max_bands(fd, vts, OV5647_BAND_STEP60_HIGH, OV5647_MAX_BANDS60);
    sensor_set_max_bands(fd, vts, OV5647_BAND_STEP50_HIGH, OV5647_MAX_BANDS50);
  }
  uint32_t freq, ctrl;
  if (sensor_reg(fd, OV5647_LIGHT_FREQ, &freq, false) &&
      sensor_reg(fd, OV5647_LIGHT_FREQ_CTRL, &ctrl, false)) {
    if (CAMERA_MAINS_HZ == 50)
      freq |= OV5647_LIGHT_FREQ_50HZ;
    else
      freq &= ~OV5647_LIGHT_FREQ_50HZ;
    ctrl |= OV5647_LIGHT_FREQ_MANUAL;
    sensor_reg(fd, OV5647_LIGHT_FREQ, &freq, true);
    sensor_reg(fd, OV5647_LIGHT_FREQ_CTRL, &ctrl, true);
  }
  ESP_LOGI(TAG, "CAMERA,sensor %u fps (VTS %" PRIu32 " to %" PRIu32 "), anti-banding %d Hz",
           s_native_fps, s_native_vts, vts, CAMERA_MAINS_HZ);
  const sensor_rate_t *rate = sensor_rate_slot(mode, false);
  if (rate && rate->vts) {
    uint32_t steps[2];
    sensor_write_rate(fd, rate->vts, rate->lines_per_s, steps);
    ESP_LOGI(TAG, "CAMERA,trimmed VTS %" PRIu32 " kept", rate->vts);
  }
}

/* Puts the sensor in a mode by its size, unless it is in it already. The
 * capture buffers must be freed first. */
static bool sensor_set_mode(int fd, const camera_mode_t *mode) {
  esp_cam_sensor_format_t current = {0};
  if (ioctl(fd, VIDIOC_G_SENSOR_FMT, &current) == 0 && current.width == mode->width &&
      current.height == sensor_height(mode)) {
    if (!s_native_vts)
      sensor_note_native(fd, current.fps);
    return true;
  }
  for (uint32_t i = 0; i < CAMERA_SENSOR_MODES_MAX; i++) {
    struct v4l2_sensor_format_enum entry = {.index = i};
    if (ioctl(fd, VIDIOC_ENUM_SENSOR_FMT, &entry) != 0)
      break;
    if (entry.format.width != mode->width || entry.format.height != sensor_height(mode))
      continue;
    if (ioctl(fd, VIDIOC_S_SENSOR_FMT, &entry.format) != 0) {
      ESP_LOGE(TAG, "CAMERA,sensor refused mode %s",
               entry.format.name ? entry.format.name : "?");
      return false;
    }
    ESP_LOGI(TAG, "CAMERA,sensor mode %s", entry.format.name ? entry.format.name : "?");
    sensor_note_native(fd, entry.format.fps);
    return true;
  }
  ESP_LOGE(TAG, "CAMERA,sensor has no %ux%u mode", mode->width, mode->height);
  return false;
}

static void pipeline_close(int fd, camera_pipeline_t *pipe) {
#if CAMERA_ENCODE
  encoder_close(&pipe->encoder);
#endif
#if CAMERA_HAS_RAW
  if (pipe->codec == CAMERA_RAW)
    raw_close();
#endif
  int type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
  if (pipe->streaming)
    ioctl(fd, VIDIOC_STREAMOFF, &type);
  pipe->streaming = false;
  for (int i = 0; i < CAMERA_BUFFERS; i++) {
    if (pipe->buffers[i])
      munmap(pipe->buffers[i], pipe->lengths[i]);
    pipe->buffers[i] = NULL;
  }
  if (pipe->buffers_requested) {
    struct v4l2_requestbuffers none = {
        .count = 0, .type = V4L2_BUF_TYPE_VIDEO_CAPTURE, .memory = V4L2_MEMORY_MMAP};
    ioctl(fd, VIDIOC_REQBUFS, &none);
  }
  pipe->buffers_requested = false;
}

/* Builds the pipeline for want ((codec << 8) | mode); false, with the
 * pipeline closed again, on a failure. */
static bool pipeline_open(int fd, uint32_t want, camera_pipeline_t *pipe) {
  memset(pipe, 0, sizeof(*pipe));
  pipe->codec = (camera_codec_t)(want >> 8);
  pipe->mode = (uint8_t)(want & 0xff);
#if CAMERA_HAS_RAW
  if (pipe->codec == CAMERA_RAW) {
    pipe->mode = CAMERA_MODE_COUNT;
    for (uint8_t i = 0; i < CAMERA_MODE_COUNT; i++)
      if (s_modes[i].width == CAMERA_RAW_WIDTH * CAMERA_RAW_SCALE &&
          s_modes[i].height == CAMERA_RAW_HEIGHT * CAMERA_RAW_SCALE)
        pipe->mode = i;
    if (pipe->mode == CAMERA_MODE_COUNT || !raw_open()) {
      ESP_LOGE(TAG, "CAMERA,raw needs the %ux%u mode and the PPA",
               CAMERA_RAW_WIDTH * CAMERA_RAW_SCALE, CAMERA_RAW_HEIGHT * CAMERA_RAW_SCALE);
      return false;
    }
  }
#endif
#if CAMERA_ENCODE
  pipe->encoder.fd = -1;
#endif
  if (pipe->mode >= CAMERA_MODE_COUNT || !sensor_set_mode(fd, &s_modes[pipe->mode]))
    return false;
  sensor_apply_limits(fd, &s_modes[pipe->mode]);

  struct v4l2_format format = {.type = V4L2_BUF_TYPE_VIDEO_CAPTURE};
  if (ioctl(fd, VIDIOC_G_FMT, &format) != 0) {
    ESP_LOGE(TAG, "CAMERA,no format");
    return false;
  }
  /* ISP output: 4:2:0, full-range BT.601 for JPEG, BT.709 limited otherwise. */
  format.fmt.pix.pixelformat = V4L2_PIX_FMT_YUV420;
  bool jfif = pipe->codec == CAMERA_MJPEG;
  format.fmt.pix.quantization = jfif ? V4L2_QUANTIZATION_FULL_RANGE : V4L2_QUANTIZATION_LIM_RANGE;
  format.fmt.pix.ycbcr_enc = jfif ? V4L2_YCBCR_ENC_601 : V4L2_YCBCR_ENC_709;
  if (ioctl(fd, VIDIOC_S_FMT, &format) != 0) {
    ESP_LOGW(TAG, "CAMERA,YUV 4:2:0 refused; keeping the default format");
    ioctl(fd, VIDIOC_G_FMT, &format);
  }
  pipe->width = format.fmt.pix.width;
  pipe->height = format.fmt.pix.height;
  pipe->encode_height = s_modes[pipe->mode].height < pipe->height ? s_modes[pipe->mode].height
                                                                  : pipe->height;
  pipe->crop_offset = (pipe->height - pipe->encode_height) / 4 * 2 * pipe->width * 3 / 2;
  pipe->crop_length = pipe->width * pipe->encode_height * 3 / 2;
  char name[5];
  fourcc(format.fmt.pix.pixelformat, name);
  ESP_LOGI(TAG, "CAMERA,format %" PRIu32 "x%" PRIu32 " %s", pipe->width, pipe->height, name);

  struct v4l2_requestbuffers request = {.count = CAMERA_BUFFERS,
                                        .type = V4L2_BUF_TYPE_VIDEO_CAPTURE,
                                        .memory = V4L2_MEMORY_MMAP};
  if (ioctl(fd, VIDIOC_REQBUFS, &request) != 0) {
    ESP_LOGE(TAG, "CAMERA,no buffers");
    goto fail;
  }
  pipe->buffers_requested = true;
  for (int i = 0; i < CAMERA_BUFFERS; i++) {
    struct v4l2_buffer buffer = {.type = V4L2_BUF_TYPE_VIDEO_CAPTURE,
                                 .memory = V4L2_MEMORY_MMAP,
                                 .index = i};
    if (ioctl(fd, VIDIOC_QUERYBUF, &buffer) != 0) {
      ESP_LOGE(TAG, "CAMERA,buffer %d not found", i);
      goto fail;
    }
    pipe->lengths[i] = buffer.length;
    pipe->buffers[i] = mmap(NULL, buffer.length, PROT_READ | PROT_WRITE, MAP_SHARED,
                            fd, buffer.m.offset);
    if (!pipe->buffers[i] || ioctl(fd, VIDIOC_QBUF, &buffer) != 0) {
      ESP_LOGE(TAG, "CAMERA,buffer %d not mapped or queued", i);
      goto fail;
    }
  }
#if CAMERA_ENCODE
  if ((pipe->codec == CAMERA_MJPEG || pipe->codec == CAMERA_H264) &&
      !encoder_open(&pipe->encoder, pipe->codec, pipe->width, pipe->encode_height))
    goto fail;
#endif
  int type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
  if (ioctl(fd, VIDIOC_STREAMON, &type) != 0) {
    ESP_LOGE(TAG, "CAMERA,stream not started");
    goto fail;
  }
  pipe->streaming = true;
  /* A new pipeline starts its counts, rate control and key frame afresh. */
  s_encoded_total = 0;
  memset(&s_window, 0, sizeof(s_window));
#if CAMERA_VIDEO_STREAM
  camera_rate_reset();
  s_forcing_idr = false;
  s_last_idr_us = 0;
  atomic_store(&s_want_idr, false);
#endif
  uint32_t tenths = 10000000 / mode_interval_us(pipe->mode);
  ESP_LOGI(TAG, "CAMERA,streaming %s %" PRIu32 "x%" PRIu32 " at %" PRIu32 ".%" PRIu32
           " fps into %d buffers",
           codec_name(pipe->codec), pipe->width, pipe->encode_height, tenths / 10, tenths % 10,
           CAMERA_BUFFERS);
  return true;

fail:
  pipeline_close(fd, pipe);
  return false;
}

/* Snaps the dequeue time to the frame grid and nudges the grid toward it. */
static int64_t capture_time(int64_t dequeued_us, int64_t *estimate_us,
                            int64_t *interval_us) {
  if (*estimate_us == 0 || dequeued_us - *estimate_us > 8 * *interval_us ||
      dequeued_us < *estimate_us) {
    *estimate_us = dequeued_us;
    return dequeued_us;
  }
  int64_t frames = (dequeued_us - *estimate_us + *interval_us / 2) / *interval_us;
  if (frames < 1)
    frames = 1;
  int64_t predicted = *estimate_us + frames * *interval_us;
  int64_t error = dequeued_us - predicted;
  *estimate_us = predicted + error / 8;
  *interval_us += error / (64 * frames);
  return *estimate_us;
}

/* Runs the pipeline until a different one is wanted. */
static void pipeline_run(int fd, camera_pipeline_t *pipe, uint32_t want) {
  uint32_t captured = 0, window_captured = 0, errors = 0;
  uint64_t window_raw_bytes = 0;
  unsigned level = 0;
  int64_t window_start = esp_timer_get_time();
  int64_t estimate_us = 0, interval_us = mode_interval_us(pipe->mode);
  /* Frames over the rate cap are skipped until the sensor is trimmed. */
  const int64_t cap_us = 1000000 / CONFIG_EXAMPLE_CAMERA_MAX_FPS;
  int64_t last_capture_us = 0, credit_us = 0, offset_us = 0;
  while (atomic_load(&s_want) == want) {
    struct v4l2_buffer buffer = {.type = V4L2_BUF_TYPE_VIDEO_CAPTURE,
                                 .memory = V4L2_MEMORY_MMAP};
    if (ioctl(fd, VIDIOC_DQBUF, &buffer) != 0) {
      errors++;
      vTaskDelay(pdMS_TO_TICKS(10));
      continue;
    }
    int64_t dequeued_us = capture_time(esp_timer_get_time(), &estimate_us, &interval_us);
    if (captured % CAMERA_EXPOSURE_EVERY == 0) {
      int64_t offset = exposure_offset_us(fd, &s_modes[pipe->mode], interval_us);
      if (offset >= 0 && offset <= interval_us)
        offset_us = offset;
    }
    int64_t capture_us = dequeued_us - offset_us;
    bool keep = true;
    if (last_capture_us) {
      credit_us += dequeued_us - last_capture_us;
      if (credit_us > 2 * cap_us)
        credit_us = 2 * cap_us;
      keep = credit_us >= cap_us - CAMERA_RATE_SLACK_US;
      if (keep)
        credit_us -= cap_us;
    }
    last_capture_us = dequeued_us;
    if ((buffer.flags & V4L2_BUF_FLAG_DONE) && buffer.index < CAMERA_BUFFERS) {
      captured++;
      window_captured++;
      window_raw_bytes += buffer.bytesused;
      if (window_captured == 1)
        level = level_of(pipe->buffers[buffer.index], buffer.bytesused);
    }
    if (keep && (buffer.flags & V4L2_BUF_FLAG_DONE) && buffer.index < CAMERA_BUFFERS) {
#if CAMERA_HAS_RAW
      if (pipe->codec == CAMERA_RAW &&
          !raw_run(pipe->buffers[buffer.index], pipe->width, pipe->height, capture_us))
        errors++;
#endif
#if CAMERA_ENCODE
      if ((pipe->codec == CAMERA_MJPEG || pipe->codec == CAMERA_H264) &&
          !encoder_run(&pipe->encoder, pipe->buffers[buffer.index] + pipe->crop_offset,
                       pipe->crop_length, capture_us))
        errors++;
#else
      (void)capture_us;
#endif
    }
    if (ioctl(fd, VIDIOC_QBUF, &buffer) != 0)
      errors++;
    int64_t now = esp_timer_get_time();
    int64_t span = now - window_start;
    if (span < CAMERA_REPORT_S * 1000000LL)
      continue;
    uint32_t tenths = (uint32_t)(window_captured * 10000000LL / span);
    if (++pipe->windows == 2)
      sensor_trim_rate(fd, &s_modes[pipe->mode], (uint32_t)(1000000000LL / interval_us));
    if (pipe->codec != CAMERA_NONE) {
      uint32_t kbps = (uint32_t)(s_window.bytes * 8000 / span);
      uint32_t encoded = s_window.frames ? s_window.frames : 1;
      ESP_LOGI(TAG,
               "CAMERA,%s %" PRIu32 "x%" PRIu32 ",captured %" PRIu32 ",%" PRIu32 ".%" PRIu32
               " fps,level %u,encoded %" PRIu32 ",%" PRIu32 " kbit/s,mean %" PRIu32
               " bytes,peak %" PRIu32 " bytes,key frames %" PRIu32 ",encode mean %" PRId64
               " us max %" PRId64 " us,errors %" PRIu32,
               codec_name(pipe->codec), pipe->width, pipe->encode_height, captured, tenths / 10,
               tenths % 10, level, s_window.frames, kbps, (uint32_t)(s_window.bytes / encoded),
               s_window.max_bytes, s_window.key_frames, s_window.encode_us / encoded,
               s_window.max_encode_us, errors);
      memset(&s_window, 0, sizeof(s_window));
#if CAMERA_VIDEO_STREAM
      if (pipe->codec == CAMERA_MJPEG) {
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
      } else {
        ESP_LOGI(TAG,
                 "CAMERA,video,queued %" PRIu32 ",not streaming %" PRIu32 ",dropped %" PRIu32
                 ",forced IDRs %" PRIu32 ",bitrate %" PRIu32 " kbit/s (ceiling %" PRIu32
                 ", lowest %" PRIu32 ", down %" PRIu32 ", up %" PRIu32 "),peak %" PRIu32
                 "%% of budget %u bytes",
                 s_video_window.queued, s_video_window.not_streaming, s_video_window.dropped,
                 s_video_window.forced_idrs, s_h264_rate.bitrate / 1000,
                 s_h264_rate.ceiling / 1000, s_h264_rate.lowest_bitrate / 1000,
                 s_h264_rate.steps_down,
                 s_h264_rate.steps_up, s_h264_rate.peak_percent,
                 (unsigned)esp_avb_video_frame_budget());
        s_h264_rate.lowest_bitrate = s_h264_rate.bitrate;
        s_h264_rate.steps_down = 0;
        s_h264_rate.steps_up = 0;
        s_h264_rate.peak_percent = 0;
      }
      memset(&s_video_window, 0, sizeof(s_video_window));
#endif
    } else {
      ESP_LOGI(TAG,
               "CAMERA,frames %" PRIu32 ",%" PRIu32 ".%" PRIu32 " fps,%" PRIu32
               " bytes a frame,level %u,errors %" PRIu32,
               captured, tenths / 10, tenths % 10,
               window_captured ? (uint32_t)(window_raw_bytes / window_captured) : 0, level,
               errors);
    }
    window_captured = 0;
    window_raw_bytes = 0;
    window_start = now;
  }
}

static void camera_task(void *arg) {
  (void)arg;
  int fd = open(ESP_VIDEO_MIPI_CSI_DEVICE_NAME, O_RDONLY);
  if (fd < 0) {
    ESP_LOGE(TAG, "CAMERA,open %s failed", ESP_VIDEO_MIPI_CSI_DEVICE_NAME);
    vTaskDelete(NULL);
  }
  encoder_reserve(true);
  struct v4l2_capability capability = {0};
  if (ioctl(fd, VIDIOC_QUERYCAP, &capability) == 0)
    ESP_LOGI(TAG, "CAMERA,device %s, driver %s", (const char *)capability.card,
             (const char *)capability.driver);
  for (;;) {
    uint32_t want = atomic_load(&s_want);
    const camera_mode_t *mode = &s_modes[(want & 0xff) % CAMERA_MODE_COUNT];
    camera_pipeline_t pipe;
    if (!pipeline_open(fd, want, &pipe)) {
      ESP_LOGE(TAG, "CAMERA,%s %ux%u not started; trying again",
               codec_name((camera_codec_t)(want >> 8)), mode->width, mode->height);
      vTaskDelay(pdMS_TO_TICKS(CAMERA_RETRY_MS));
      continue;
    }
    pipeline_run(fd, &pipe, want);
    pipeline_close(fd, &pipe);
  }
}

esp_err_t camera_start(void) {
  static esp_video_init_csi_config_t csi = {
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
  /* Without the video stream nothing switches: start in the configured
   * codec and the sensor's default mode. */
#if !CAMERA_VIDEO_STREAM
  atomic_store(&s_want, camera_want(CAMERA_START_CODEC, camera_start_mode()));
#endif
  /* The codec may share the SCCB pins: use its bus where it made one. */
  i2c_master_bus_handle_t shared;
#if !CONFIG_EXAMPLE_AVB_CODEC_DISABLED && !CONFIG_EXAMPLE_AVB_CODEC_NONE
  /* Let the codec make the bus and finish its setup before the sensor's. */
  for (int waited_ms = 0; waited_ms < 10000 &&
                          i2c_master_get_bus_handle(CONFIG_EXAMPLE_CAMERA_SCCB_PORT, &shared) != ESP_OK;
       waited_ms += 100)
    vTaskDelay(pdMS_TO_TICKS(100));
  vTaskDelay(pdMS_TO_TICKS(1000));
#endif
  if (i2c_master_get_bus_handle(CONFIG_EXAMPLE_CAMERA_SCCB_PORT, &shared) == ESP_OK) {
    csi.sccb_config.init_sccb = false;
    csi.sccb_config.i2c_handle = shared;
  }
  esp_err_t err = esp_video_init(&config);
  if (err != ESP_OK && csi.sccb_config.init_sccb &&
      i2c_master_get_bus_handle(CONFIG_EXAMPLE_CAMERA_SCCB_PORT, &shared) == ESP_OK) {
    csi.sccb_config.init_sccb = false;
    csi.sccb_config.i2c_handle = shared;
    err = esp_video_init(&config);
  }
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
