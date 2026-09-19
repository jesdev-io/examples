#ifndef USB_AUDIO_ESP32S3_H_
#define USB_AUDIO_ESP32S3_H_

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
  uint16_t vid;
  uint16_t pid;
  uint16_t bcd_device;
  const char *manufacturer;
  const char *product;
  const char *serial;
  const char *function;
} usb_audio_esp32s3_device_config_t;

extern const usb_audio_esp32s3_device_config_t usb_audio_esp32s3_device_config;

void usb_audio_esp32s3_begin(void);

#ifdef __cplusplus
}
#endif

#endif
