#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

void usb_audio_init(void);
void usb_audio_submit(const uint8_t *data, size_t len);
void usb_audio_stop(void);
void usb_audio_atvv_start(uint8_t codec);
void usb_audio_atvv_data(const uint8_t *data, size_t len);
void usb_audio_atvv_sync(int16_t predictor, uint8_t index);
void usb_audio_atvv_stop(void);
