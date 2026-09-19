#include "usb_audio_esp32s3.h"
#include "usb_descriptors_esp32s3.h"
#include "esp32-hal-tinyusb.h"

void usb_audio_esp32s3_begin(void) {
  tinyusb_enable_interface(USB_INTERFACE_CUSTOM, usb_audio_esp32s3_descriptor_len(), usb_audio_esp32s3_descriptor_cb);
  tinyusb_device_config_t cfg = TINYUSB_CONFIG_DEFAULT();
  cfg.vid = usb_audio_esp32s3_device_config.vid;
  cfg.pid = usb_audio_esp32s3_device_config.pid;
  cfg.product_name = usb_audio_esp32s3_device_config.product;
  cfg.manufacturer_name = usb_audio_esp32s3_device_config.manufacturer;
  cfg.serial_number = usb_audio_esp32s3_device_config.serial;
  cfg.fw_version = usb_audio_esp32s3_device_config.bcd_device;
  cfg.usb_class = TUSB_CLASS_MISC;
  cfg.usb_subclass = MISC_SUBCLASS_COMMON;
  cfg.usb_protocol = MISC_PROTOCOL_IAD;
  tinyusb_init(&cfg);
}
