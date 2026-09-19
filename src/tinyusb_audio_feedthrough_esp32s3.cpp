#include <Arduino.h>
#include <jescore.h>
#include <math.h>
#include <string.h>

#include "tusb_config.h"
#include "tusb.h"
#include "audio.h"
#include "usb_audio_esp32s3.h"
#include "usb_descriptors_esp32s3.h"

extern "C" bool tud_audio_n_mounted(uint8_t func_id);
extern "C" uint16_t tud_audio_n_available(uint8_t func_id);
extern "C" uint16_t tud_audio_n_read(uint8_t func_id, void *buffer, uint16_t bufsize);
extern "C" uint16_t tud_audio_n_write(uint8_t func_id, const void *data, uint16_t len);
extern "C" bool tud_audio_buffer_and_schedule_control_xfer(uint8_t rhport, tusb_control_request_t const *req, void *data, uint16_t len);

const usb_audio_esp32s3_device_config_t usb_audio_esp32s3_device_config = {
  .vid = 0x303A,
  .pid = 0x5732,
  .bcd_device = 0x0100,
  .manufacturer = "jesdev",
  .product = "JES TinyUSB S3 Feedthrough",
  .serial = "ESP32S3FEEDTHRU",
  .function = "JES UAC2 S3 Feedthrough",
};

#define MIC_RING_FRAMES 64U

static uint8_t out_buf[ESP32S3_USB_OUT_BYTES_PER_MS];
static uint8_t in_buf[ESP32S3_USB_IN_BYTES_PER_MS];
static int16_t mic_ring[MIC_RING_FRAMES][ESP32S3_USB_SAMPLES_PER_MS];
static volatile uint32_t mic_ring_head;
static volatile uint32_t mic_ring_tail;
static volatile uint32_t mic_ring_count;
static volatile uint32_t tx_packets, rx_packets, bytes_in, bytes_out, worker_loops;
static volatile uint32_t fresh_writes, silence_writes, multi_read_calls, max_reads_per_call, ring_overflows, max_ring_fill;
static volatile bool stream_enabled = true;
static volatile bool usb_started;
static volatile uint8_t audio_mute[3];
static volatile int16_t audio_volume_db256[3];
static volatile int32_t audio_gain_q15 = 32767;

static void update_audio_gain_from_volume_controls() {
  float db = (float)(audio_volume_db256[0] + audio_volume_db256[1]) / 256.0f;
  float gain = powf(10.0f, db / 20.0f);
  if (gain > 1.995f) gain = 1.995f;
  if (gain < 0.0f) gain = 0.0f;
  audio_gain_q15 = (int32_t)(gain * 32767.0f);
}

static int16_t user_dsp_sample(int16_t left, int16_t right) {
  (void)right;
  int32_t y = left;
  if (audio_mute[0] || audio_mute[1]) return 0;
  y = (y * audio_gain_q15) / 32767;
  if (y > INT16_MAX) return INT16_MAX;
  if (y < INT16_MIN) return INT16_MIN;
  return (int16_t)y;
}

static void reset_stream_counters() {
  tx_packets = rx_packets = bytes_in = bytes_out = worker_loops = 0;
  fresh_writes = silence_writes = multi_read_calls = max_reads_per_call = 0;
  ring_overflows = max_ring_fill = 0;
  mic_ring_head = mic_ring_tail = mic_ring_count = 0;
}

static void push_mic_frame_from_out(uint8_t const *buf, uint16_t nbytes) {
  int16_t *dst = mic_ring[mic_ring_head];
  uint16_t frames = nbytes / (ESP32S3_USB_SPEAKER_CHANNELS * ESP32S3_USB_BYTES_PER_SAMPLE);
  if (frames > ESP32S3_USB_SAMPLES_PER_MS) frames = ESP32S3_USB_SAMPLES_PER_MS;
  for (uint16_t i = 0; i < frames; ++i) {
    int16_t left, right;
    memcpy(&left, &buf[(i * 2U + 0U) * 2U], sizeof(left));
    memcpy(&right, &buf[(i * 2U + 1U) * 2U], sizeof(right));
    dst[i] = user_dsp_sample(left, right);
  }
  for (uint16_t i = frames; i < ESP32S3_USB_SAMPLES_PER_MS; ++i) dst[i] = 0;

  if (mic_ring_count >= MIC_RING_FRAMES) {
    mic_ring_tail = (mic_ring_tail + 1U) % MIC_RING_FRAMES;
    mic_ring_count--;
    ring_overflows++;
  }
  mic_ring_head = (mic_ring_head + 1U) % MIC_RING_FRAMES;
  mic_ring_count++;
  if (mic_ring_count > max_ring_fill) max_ring_fill = mic_ring_count;
}

static bool pop_mic_frame(int16_t *dst) {
  if (mic_ring_count == 0) {
    memset(dst, 0, ESP32S3_USB_IN_BYTES_PER_MS);
    return false;
  }
  memcpy(dst, mic_ring[mic_ring_tail], ESP32S3_USB_IN_BYTES_PER_MS);
  mic_ring_tail = (mic_ring_tail + 1U) % MIC_RING_FRAMES;
  mic_ring_count--;
  return true;
}

static void tinyusb_audio_worker(void *p) {
  (void)p;
  while (true) {
    worker_loops++;
    uint32_t reads = 0;
    if (stream_enabled && tud_audio_n_mounted(0)) {
      while (tud_audio_n_available(0) >= ESP32S3_USB_OUT_BYTES_PER_MS) {
        uint16_t n = tud_audio_n_read(0, out_buf, sizeof(out_buf));
        if (n == 0) break;
        rx_packets++;
        bytes_out += n;
        push_mic_frame_from_out(out_buf, n);
        reads++;
      }
      if (reads > 1) multi_read_calls++;
      if (reads > max_reads_per_call) max_reads_per_call = reads;

      if (pop_mic_frame((int16_t *)in_buf)) fresh_writes++; else silence_writes++;
      uint16_t written = tud_audio_n_write(0, in_buf, sizeof(in_buf));
      if (written) {
        tx_packets++;
        bytes_in += written;
      }
    }
    vTaskDelay(pdMS_TO_TICKS(1));
  }
}

static void tinyusb_audio_status(void *p) {
  (void)p;
  jes_print("usb product=\"%s\"\n\r", usb_audio_esp32s3_device_config.product);
  jes_print("usb en=%u started=%u mounted=%u loops=%lu\n\r", stream_enabled, usb_started, tud_audio_n_mounted(0), worker_loops);
  jes_print("usb rx=%lu in=%lu out=%lu fresh=%lu zero=%lu multi=%lu max=%lu\n\r", rx_packets, bytes_in, bytes_out, fresh_writes, silence_writes, multi_read_calls, max_reads_per_call);
  jes_print("usb ring now=%lu max=%lu ovf=%lu\n\r", mic_ring_count, max_ring_fill, ring_overflows);
  jes_print("usb mixer mute=%u,%u,%u vol_db=%ld,%ld,%ld\n\r", audio_mute[0], audio_mute[1], audio_mute[2], (long)(audio_volume_db256[0]/256), (long)(audio_volume_db256[1]/256), (long)(audio_volume_db256[2]/256));
}

static void tinyusb_audio_on(void *p) { (void)p; stream_enabled = true; jes_print("tinyusb_audio stream on\n\r"); }
static void tinyusb_audio_off(void *p) { (void)p; stream_enabled = false; mic_ring_count = 0; jes_print("tinyusb_audio stream off\n\r"); }
static void tinyusb_audio_zero(void *p) { (void)p; reset_stream_counters(); jes_print("tinyusb_audio counters zeroed\n\r"); }

extern "C" bool tud_audio_set_itf_cb(uint8_t rhport, tusb_control_request_t const *req) { (void)rhport; (void)req; return true; }
extern "C" bool tud_audio_set_itf_close_EP_cb(uint8_t rhport, tusb_control_request_t const *req) { (void)rhport; (void)req; return true; }
extern "C" bool tud_audio_set_req_ep_cb(uint8_t rhport, tusb_control_request_t const *req, uint8_t *buf) { (void)rhport; (void)req; (void)buf; return false; }
extern "C" bool tud_audio_get_req_ep_cb(uint8_t rhport, tusb_control_request_t const *req) { (void)rhport; (void)req; return false; }
extern "C" bool tud_audio_set_req_itf_cb(uint8_t rhport, tusb_control_request_t const *req, uint8_t *buf) { (void)rhport; (void)req; (void)buf; return false; }
extern "C" bool tud_audio_get_req_itf_cb(uint8_t rhport, tusb_control_request_t const *req) { (void)rhport; (void)req; return false; }

static uint8_t audio_ch(tusb_control_request_t const *req) { uint8_t ch = TU_U16_LOW(req->wValue); return ch < 3 ? ch : 0; }

extern "C" bool tud_audio_set_req_entity_cb(uint8_t rhport, tusb_control_request_t const *req, uint8_t *buf) {
  (void)rhport;
  audio_control_request_t const *ar = (audio_control_request_t const *)req;
  uint8_t ch = audio_ch(req);
  if (ar->bRequest == AUDIO_CS_REQ_CUR && ar->bControlSelector == AUDIO_FU_CTRL_MUTE && req->wLength == 1) {
    audio_mute[ch] = buf[0] ? 1 : 0;
    return true;
  }
  if (ar->bRequest == AUDIO_CS_REQ_CUR && ar->bControlSelector == AUDIO_FU_CTRL_VOLUME && req->wLength == 2) {
    int16_t vol;
    memcpy(&vol, buf, sizeof(vol));
    audio_volume_db256[ch] = vol;
    update_audio_gain_from_volume_controls();
    return true;
  }
  return false;
}

extern "C" bool tud_audio_get_req_entity_cb(uint8_t rhport, tusb_control_request_t const *req) {
  audio_control_request_t const *ar = (audio_control_request_t const *)req;
  uint8_t ch = audio_ch(req);
  if (ar->bEntityID == 0x04 && ar->bControlSelector == AUDIO_CS_CTRL_SAM_FREQ) {
    static audio_control_cur_4_t cur = { ESP32S3_USB_AUDIO_SAMPLE_RATE };
    static audio_control_range_4_n_t(1) range = { 1, {{ ESP32S3_USB_AUDIO_SAMPLE_RATE, ESP32S3_USB_AUDIO_SAMPLE_RATE, 0 }} };
    if (ar->bRequest == AUDIO_CS_REQ_CUR) return tud_audio_buffer_and_schedule_control_xfer(rhport, req, &cur, sizeof(cur));
    if (ar->bRequest == AUDIO_CS_REQ_RANGE) return tud_audio_buffer_and_schedule_control_xfer(rhport, req, &range, sizeof(range));
  }
  if (ar->bControlSelector == AUDIO_FU_CTRL_MUTE && ar->bRequest == AUDIO_CS_REQ_CUR) {
    static audio_control_cur_1_t cur;
    cur.bCur = audio_mute[ch];
    return tud_audio_buffer_and_schedule_control_xfer(rhport, req, &cur, sizeof(cur));
  }
  if (ar->bControlSelector == AUDIO_FU_CTRL_VOLUME) {
    static audio_control_cur_2_t cur;
    static audio_control_range_2_n_t(1) range = { 1, {{ (int16_t)(-60*256), (int16_t)(6*256), (uint16_t)(1*256) }} };
    cur.bCur = audio_volume_db256[ch];
    if (ar->bRequest == AUDIO_CS_REQ_CUR) return tud_audio_buffer_and_schedule_control_xfer(rhport, req, &cur, sizeof(cur));
    if (ar->bRequest == AUDIO_CS_REQ_RANGE) return tud_audio_buffer_and_schedule_control_xfer(rhport, req, &range, sizeof(range));
  }
  return false;
}

void setup() {
  Serial.begin(115200);
  jes_init();
  usb_audio_esp32s3_begin();
  usb_started = true;
  jes_register_job("tinyusb_audio", 2048, 1, tinyusb_audio_status, 0, 0);
  jes_register_job("tinyusb_audio_on", 1024, 1, tinyusb_audio_on, 0, 0);
  jes_register_job("tinyusb_audio_off", 1024, 1, tinyusb_audio_off, 0, 0);
  jes_register_job("tinyusb_audio_zero", 1024, 1, tinyusb_audio_zero, 0, 0);
  jes_register_and_launch_job("_tinyusb_audio", 4096, 3, tinyusb_audio_worker, 1, 0);
}

void loop() {
  delay(1000);
}
