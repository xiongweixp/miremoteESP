#pragma once
#include <stdint.h>

typedef struct { int32_t predictor; int index; } atvv_adpcm_t;
void atvv_adpcm_reset(atvv_adpcm_t *state, int16_t predictor, uint8_t index);
int16_t atvv_adpcm_decode(atvv_adpcm_t *state, uint8_t nibble);
