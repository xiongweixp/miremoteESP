#pragma once
#include <stdint.h>

typedef struct { int32_t predictor; int index; } atvv_adpcm_t;
/**
 * @brief 设置 ADPCM 解码器的预测值和步长索引。
 * @param state ADPCM 解码器状态。
 * @param predictor ADPCM 预测值。
 * @param index ADPCM 步长索引，超出范围时限制为 88。
 */
void atvv_adpcm_reset(atvv_adpcm_t *state, int16_t predictor, uint8_t index);
/**
 * @brief 解码一个 ADPCM 四位数据并更新状态。
 * @param state ADPCM 解码器状态。
 * @param nibble 待解码的四位 ADPCM 数据。
 * @return 解码得到的 16 位 PCM 采样。
 */
int16_t atvv_adpcm_decode(atvv_adpcm_t *state, uint8_t nibble);
