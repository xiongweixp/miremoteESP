#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

void usb_audio_init(void);
void usb_audio_submit(const uint8_t *data, size_t len);
void usb_audio_stop(void);
